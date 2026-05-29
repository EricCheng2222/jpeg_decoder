`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// huffman_decoder.sv -- decodes one 8x8 block per blk_start into 64 zig-zag
// order coefficients (spec 3.6, docs/INTERFACES.md).
//
// Instantiates bit_reader internally and holds 4 derived Huffman tables
// (DC0,DC1,AC0,AC1) loaded via the ld_* write port.
//
// Decode algorithm (ITU-T T.81 / spec 3.6):
//   DC: code=0; for len=1..16: code=(code<<1)|bit;
//       if maxcode[len]>=0 && code<=maxcode[len]
//          -> sym = huffval[(valbase[len]+code)[7:0]]; break.
//       diff = receive_extend(sym); dc = dc_pred_in + diff;
//       coeff[0] = dc; dc_pred_out = dc.
//   AC: k=1; while k<64: decode rs; r=rs[7:4]; s=rs[3:0];
//       if s==0: if r==15 -> k+=16 (ZRL) else break (EOB);
//       else k+=r; if k>63 break; coeff[k]=receive_extend(s); k++.
//   receive_extend(sz): sz==0->0; read sz bits MSB-first into v;
//       if v < (1<<(sz-1)) return v-(1<<sz)+1 else return v.
// ===========================================================================
module huffman_decoder
  import jpeg_pkg::*;
(
  input  wire        clk, rst_n,
  // table load (driven by header_parser, or directly by a TB)
  input  wire        ld_en,
  input  wire [1:0]  ld_kind,    // 0=maxcode, 1=valbase, 2=huffval
  input  wire        ld_class,   // 0=DC, 1=AC
  input  wire        ld_id,      // table id 0/1
  input  wire [7:0]  ld_addr,    // maxcode/valbase: 1..16 ; huffval: 0..n-1
  input  wire signed [31:0] ld_data,
  // byte memory (forwarded to internal bit_reader)
  output wire [31:0] o_baddr,
  input  wire [7:0]  i_bdata,
  // control
  input  wire        scan_start,   // pulse: (re)start entropy at start_addr
  input  wire [31:0] start_addr,
  input  wire        blk_start,    // pulse: decode one block
  input  wire        sel_td,       // DC table id for this block
  input  wire        sel_ta,       // AC table id for this block
  input  wire signed [COEF_W-1:0] dc_pred_in,
  input  wire        do_align,     // pulse with blk_start: byte-align first (restart)
  output logic       blk_done,     // pulse when the block is complete
  output logic signed [COEF_W-1:0] coeff [0:63],   // zig-zag order
  output logic signed [COEF_W-1:0] dc_pred_out,
  output logic       marker_seen,
  output logic [7:0] marker_code
);

  // ---- derived Huffman table storage ---------------------------------------
  //   indexed [class][id], lengths 1..16 (index 0 unused for maxcode/valbase)
  logic signed [31:0] maxcode [0:1][0:1][0:16];
  logic signed [31:0] valbase [0:1][0:1][0:16];
  logic        [7:0]  huffval [0:1][0:1][0:255];

  // ---- bit_reader instance --------------------------------------------------
  logic        br_start;
  logic [31:0] br_start_addr;
  logic        br_pop;
  logic        br_align;
  logic        br_cur_valid;
  logic        br_cur_bit;
  logic        br_marker_seen;
  logic [7:0]  br_marker_code;

  bit_reader u_bit_reader (
    .clk         (clk),
    .rst_n       (rst_n),
    .start       (br_start),
    .start_addr  (br_start_addr),
    .pop         (br_pop),
    .align       (br_align),
    .o_baddr     (o_baddr),
    .i_bdata     (i_bdata),
    .cur_valid   (br_cur_valid),
    .cur_bit     (br_cur_bit),
    .marker_seen (br_marker_seen),
    .marker_code (br_marker_code)
  );

  // ---- table load -----------------------------------------------------------
  always_ff @(posedge clk) begin
    if (ld_en) begin
      case (ld_kind)
        2'd0: maxcode[ld_class][ld_id][ld_addr[4:0]] <= ld_data;
        2'd1: valbase[ld_class][ld_id][ld_addr[4:0]] <= ld_data;
        2'd2: huffval[ld_class][ld_id][ld_addr]      <= ld_data[7:0];
        default: ;
      endcase
    end
  end

  // ---- per-block FSM --------------------------------------------------------
  typedef enum logic [3:0] {
    ST_IDLE,        // waiting for blk_start
    ST_ALIGN,       // issue bit_reader.align (do_align case)
    ST_DC_BIT,      // accumulate one DC code bit
    ST_DC_LOOKUP,   // (combinational decision folded into ST_DC_BIT)
    ST_DC_EXT,      // receive_extend for DC diff
    ST_AC_BIT,      // accumulate one AC code bit
    ST_AC_DECIDE,   // act on decoded run/size
    ST_AC_EXT,      // receive_extend for AC coeff
    ST_DC_EXTW,     // 1-cycle settle after popping a DC extend bit
    ST_AC_EXTW,     // 1-cycle settle after popping an AC extend bit
    ST_DONE         // emit blk_done
  } state_t;

  state_t state;

  // working registers
  logic [4:0]         len;       // current code length being tried (1..16)
  logic [31:0]        code;      // accumulated Huffman code
  logic               cls;       // 0=DC,1=AC for the active table lookup
  logic               tid;       // table id for the active lookup
  logic [7:0]         sym;       // decoded symbol (run/size byte or DC size)
  logic [6:0]         k;         // current coefficient index (can reach 64)
  logic [4:0]         ext_sz;    // size for receive_extend
  logic [4:0]         ext_cnt;   // bits read so far in receive_extend
  logic [31:0]        ext_v;     // value accumulated in receive_extend
  logic               after_ext; // 0 -> DC path, 1 -> AC path (where to go after extend)
  logic [3:0]         ac_run;    // run length r from AC symbol
  logic               saw_marker;// latched marker during this block

  // helper: compute receive_extend result from a raw sz-bit value v
  function automatic logic signed [COEF_W-1:0] rx_extend
      (input int unsigned sz, input logic [31:0] v);
    logic signed [31:0] vv;
    begin
      if (sz == 0) begin
        rx_extend = '0;
      end else begin
        vv = $signed(v);
        if (vv < (32'sd1 <<< (sz-1)))
          vv = vv - (32'sd1 <<< sz) + 32'sd1;
        rx_extend = vv[COEF_W-1:0];
      end
    end
  endfunction

  integer ci;
  logic [7:0]         dc_sym;
  logic signed [31:0] hv_idx;   // valbase[len] + code, truncated to index huffval

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state         <= ST_IDLE;
      br_start      <= 1'b0;
      br_start_addr <= 32'd0;
      br_pop        <= 1'b0;
      br_align      <= 1'b0;
      blk_done      <= 1'b0;
      dc_pred_out   <= '0;
      marker_seen   <= 1'b0;
      marker_code   <= 8'd0;
      len           <= 5'd0;
      code          <= 32'd0;
      cls           <= 1'b0;
      tid           <= 1'b0;
      sym           <= 8'd0;
      k             <= 7'd0;
      ext_sz        <= 5'd0;
      ext_cnt       <= 5'd0;
      ext_v         <= 32'd0;
      after_ext     <= 1'b0;
      ac_run        <= 4'd0;
      saw_marker    <= 1'b0;
      for (ci = 0; ci < 64; ci = ci + 1) coeff[ci] <= '0;
    end else begin
      // default 1-cycle pulses
      br_start <= 1'b0;
      br_pop   <= 1'b0;
      br_align <= 1'b0;
      blk_done <= 1'b0;

      // re-(start) entropy source
      if (scan_start) begin
        br_start      <= 1'b1;
        br_start_addr <= start_addr;
        marker_seen   <= 1'b0;
        marker_code   <= 8'd0;
      end

      case (state)
        // -----------------------------------------------------------------
        ST_IDLE: begin
          if (blk_start) begin
            // clear coefficients for the new block
            for (ci = 0; ci < 64; ci = ci + 1) coeff[ci] <= '0;
            saw_marker <= 1'b0;
            code       <= 32'd0;
            len        <= 5'd0;
            cls        <= 1'b0;        // DC
            tid        <= sel_td;
            if (do_align) begin
              br_align <= 1'b1;
              state    <= ST_ALIGN;
            end else begin
              state    <= ST_DC_BIT;
            end
          end
        end

        // -----------------------------------------------------------------
        ST_ALIGN: begin
          // one cycle for bit_reader to consume the align and refetch
          state <= ST_DC_BIT;
        end

        // -----------------------------------------------------------------
        // DC: accumulate code bits until a matching length is found.
        ST_DC_BIT: begin
          if (br_marker_seen) begin
            marker_seen <= 1'b1;
            marker_code <= br_marker_code;
            saw_marker  <= 1'b1;
            // finish block with whatever we have (coeffs already 0)
            state       <= ST_DONE;
          end else if (br_cur_valid) begin
            // shift in the next bit, consume it
            code  <= (code << 1) | {31'd0, br_cur_bit};
            len   <= len + 5'd1;
            br_pop <= 1'b1;
            state <= ST_DC_LOOKUP;
          end
        end

        ST_DC_LOOKUP: begin
          // 'code'/'len' updated; check for a match at this length.
          if ((maxcode[0][tid][len] >= 0) &&
              ($signed({1'b0, code}) <= maxcode[0][tid][len])) begin
            hv_idx    = valbase[0][tid][len] + $signed({1'b0,code});
            dc_sym    = huffval[0][tid][ hv_idx[7:0] ];
            sym       <= dc_sym;
            // begin receive_extend with size = sym
            ext_sz    <= dc_sym[4:0];
            ext_cnt   <= 5'd0;
            ext_v     <= 32'd0;
            after_ext <= 1'b0;   // DC
            state     <= ST_DC_EXT;
          end else if (len >= 5'd16) begin
            // no match within 16 bits -> treat as done (defensive)
            state <= ST_DONE;
          end else begin
            state <= ST_DC_BIT;  // read another bit
          end
        end

        // -----------------------------------------------------------------
        // receive_extend (shared by DC and AC via after_ext).
        ST_DC_EXT: begin
          if (ext_cnt == ext_sz) begin
            // done reading sz bits; apply extend and store DC
            coeff[0]    <= dc_pred_in + rx_extend(ext_sz, ext_v);
            dc_pred_out <= dc_pred_in + rx_extend(ext_sz, ext_v);
            // move on to AC decode
            k    <= 7'd1;
            code <= 32'd0;
            len  <= 5'd0;
            cls  <= 1'b1;       // AC
            tid  <= sel_ta;
            state <= ST_AC_BIT;
          end else if (br_marker_seen) begin
            marker_seen <= 1'b1;
            marker_code <= br_marker_code;
            saw_marker  <= 1'b1;
            state       <= ST_DONE;
          end else if (br_cur_valid) begin
            ext_v   <= (ext_v << 1) | {31'd0, br_cur_bit};
            ext_cnt <= ext_cnt + 5'd1;
            br_pop  <= 1'b1;
            state   <= ST_DC_EXTW;   // settle one cycle so pop advances the bit
          end
        end

        // settle cycle after a DC extend bit pop
        ST_DC_EXTW: state <= ST_DC_EXT;

        // -----------------------------------------------------------------
        // AC: accumulate code bits until a matching length is found.
        ST_AC_BIT: begin
          if (k >= 7'd64) begin
            state <= ST_DONE;
          end else if (br_marker_seen) begin
            marker_seen <= 1'b1;
            marker_code <= br_marker_code;
            saw_marker  <= 1'b1;
            state       <= ST_DONE;
          end else if (br_cur_valid) begin
            code  <= (code << 1) | {31'd0, br_cur_bit};
            len   <= len + 5'd1;
            br_pop <= 1'b1;
            state <= ST_AC_DECIDE;
          end
        end

        ST_AC_DECIDE: begin
          if ((maxcode[1][tid][len] >= 0) &&
              ($signed({1'b0, code}) <= maxcode[1][tid][len])) begin
            // matched -> decode run/size
            hv_idx = valbase[1][tid][len] + $signed({1'b0,code});
            sym = huffval[1][tid][ hv_idx[7:0] ];
            // r = sym[7:4]; s = sym[3:0]
            if (sym[3:0] == 4'd0) begin
              if (sym[7:4] == 4'd15) begin
                // ZRL: skip 16 zeros
                k    <= k + 7'd16;
                code <= 32'd0;
                len  <= 5'd0;
                state <= ST_AC_BIT;
              end else begin
                // EOB
                state <= ST_DONE;
              end
            end else begin
              // run of r zeros then a coefficient of size s
              if ((k + {3'd0, sym[7:4]}) > 7'd63) begin
                state <= ST_DONE;     // out of range -> stop
              end else begin
                k         <= k + {3'd0, sym[7:4]};
                ac_run    <= sym[7:4];
                ext_sz    <= {1'b0, sym[3:0]};
                ext_cnt   <= 5'd0;
                ext_v     <= 32'd0;
                after_ext <= 1'b1;    // AC
                code      <= 32'd0;
                len       <= 5'd0;
                state     <= ST_AC_EXT;
              end
            end
          end else if (len >= 5'd16) begin
            state <= ST_DONE;
          end else begin
            state <= ST_AC_BIT;
          end
        end

        // -----------------------------------------------------------------
        ST_AC_EXT: begin
          if (ext_cnt == ext_sz) begin
            coeff[k] <= rx_extend(ext_sz, ext_v);
            k        <= k + 7'd1;
            state    <= ST_AC_BIT;
          end else if (br_marker_seen) begin
            marker_seen <= 1'b1;
            marker_code <= br_marker_code;
            saw_marker  <= 1'b1;
            state       <= ST_DONE;
          end else if (br_cur_valid) begin
            ext_v   <= (ext_v << 1) | {31'd0, br_cur_bit};
            ext_cnt <= ext_cnt + 5'd1;
            br_pop  <= 1'b1;
            state   <= ST_AC_EXTW;   // settle one cycle so pop advances the bit
          end
        end

        // settle cycle after an AC extend bit pop
        ST_AC_EXTW: state <= ST_AC_EXT;

        // -----------------------------------------------------------------
        ST_DONE: begin
          blk_done <= 1'b1;
          state    <= ST_IDLE;
        end

        default: state <= ST_IDLE;
      endcase
    end
  end

endmodule

`default_nettype wire
