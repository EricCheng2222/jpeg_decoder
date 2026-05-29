`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// header_parser.sv  (spec 3.7)
// Walks a baseline JPEG file from byte 0 over an async byte memory, parses the
// markers (APPn/COM skip, DQT, SOF0, DHT, DRI, SOS), derives Huffman tables per
// Annex C, and streams quant + Huffman tables out on the q_* / h_* write buses.
// Exposes frame/scan params; asserts done with scan_addr = first entropy byte.
//
// Timing model: the byte memory is asynchronous (i_bdata == mem[o_baddr] in the
// same cycle).  o_baddr is driven combinationally from `ptr`.  Each byte read
// takes two cycles in a state: on the first ("fetch") cycle we have just (last
// cycle) updated ptr, so i_bdata is settling; on the second cycle i_bdata holds
// mem[ptr] and we consume it and advance ptr.  We model this with `fetching`.
// ===========================================================================
module header_parser
  import jpeg_pkg::*;
(
  input  wire        clk, rst_n,
  input  wire        start,
  output logic [31:0] o_baddr,
  input  wire [7:0]  i_bdata,
  output logic       done,
  output logic [15:0] img_width, img_height,
  output logic [1:0] num_comp,       // 1 or 3
  output logic [31:0] scan_addr,      // first entropy byte (after SOS header)
  output logic [15:0] restart_interval,
  output logic [7:0] comp_id [0:2],
  output logic [3:0] comp_h  [0:2],
  output logic [3:0] comp_v  [0:2],
  output logic [1:0] comp_tq [0:2],
  output logic [1:0] comp_td [0:2],
  output logic [1:0] comp_ta [0:2],
  // quant-table write bus
  output logic       q_we,
  output logic [1:0] q_sel,           // tq
  output logic [5:0] q_addr,          // 0..63 (zig-zag storage order)
  output logic [15:0] q_data,
  // Huffman-table write bus (same encoding as huffman_decoder load port)
  output logic       h_we,
  output logic [1:0] h_kind,          // 0=maxcode,1=valbase,2=huffval
  output logic       h_class,
  output logic       h_id,
  output logic [7:0] h_addr,
  output logic signed [31:0] h_data
);

  // FSM states ---------------------------------------------------------------
  typedef enum logic [5:0] {
    S_IDLE,
    S_M0,          // expect 0xFF
    S_M1,          // read marker code
    S_LEN_HI,
    S_LEN_LO,
    S_DISPATCH,
    S_SKIP,        // jump past a skipped segment
    // DQT
    S_DQT_PQTQ,
    S_DQT_RD,
    S_DQT_RD16LO,
    // SOF0
    S_SOF_PREC,
    S_SOF_HH,
    S_SOF_HL,
    S_SOF_WH,
    S_SOF_WL,
    S_SOF_NC,
    S_SOF_CID,
    S_SOF_CHV,
    S_SOF_CTQ,
    // DRI
    S_DRI_HI,
    S_DRI_LO,
    // DHT
    S_DHT_TCTH,
    S_DHT_BITS,
    S_DHT_VALS,
    S_DHT_DERIVE,
    S_DHT_EMIT,
    // SOS
    S_SOS_NS,
    S_SOS_CS,
    S_SOS_TDTA,
    S_SOS_SS,
    S_SOS_SE,
    S_SOS_AH,
    S_DONE
  } state_t;

  state_t state;

  // address / fetch handshake
  logic [31:0] ptr;            // current parse pointer into the file
  logic        fetching;       // 1 => address just changed, data settling

  // segment bookkeeping
  logic [15:0] seg_len;        // current marker segment length
  logic [31:0] seg_end;        // byte index one-past the end of current segment
  logic [7:0]  marker;         // current marker code

  // generic counters
  integer cnt;                 // counts items within a sub-loop
  integer cidx;                // component index

  // ---- DQT working regs ----
  logic        dqt_pq;         // 0 => 8-bit, 1 => 16-bit values
  logic [1:0]  dqt_tq;
  integer      dqt_k;          // 0..63
  logic [7:0]  dqt_hi;         // hi byte of a 16-bit entry

  // ---- DHT working regs / derivation storage ----
  logic        dht_tc;
  logic        dht_th;
  integer      bits_cnt [1:16];     // counts per length 1..16
  integer      bits_idx;            // which length we are reading (1..16)
  integer      nval;                // total symbols in current table
  logic [7:0]  huffval [0:255];
  integer      val_idx;             // symbol read index
  logic signed [31:0] dht_maxcode [1:16];
  logic signed [31:0] dht_valbase [1:16];
  integer      emit_phase;          // 0=maxcode,1=valbase,2=huffval
  integer      emit_idx;            // index within current emit phase

  // ---- SOS working regs ----
  integer      sos_ns;
  logic [7:0]  sos_cs;

  // o_baddr is combinational on ptr
  always_comb o_baddr = ptr;

  // locals for the (single-cycle) canonical derivation
  integer li;
  integer code_l, k_l, si_l, p_l, hs_total;
  logic [4:0]  huffsize [0:256];
  integer      huffcode [0:255];

  // total number of huffman symbols (sum of the 16 BITS counts)
  function automatic integer dht_total_vals();
    integer s, j;
    begin
      s = 0;
      for (j = 1; j <= 16; j = j + 1) s = s + bits_cnt[j];
      dht_total_vals = s;
    end
  endfunction

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state            <= S_IDLE;
      ptr              <= 32'd0;
      fetching         <= 1'b0;
      done             <= 1'b0;
      img_width        <= 16'd0;
      img_height       <= 16'd0;
      num_comp         <= 2'd0;
      scan_addr        <= 32'd0;
      restart_interval <= 16'd0;
      q_we             <= 1'b0;
      q_sel            <= 2'd0;
      q_addr           <= 6'd0;
      q_data           <= 16'd0;
      h_we             <= 1'b0;
      h_kind           <= 2'd0;
      h_class          <= 1'b0;
      h_id             <= 1'b0;
      h_addr           <= 8'd0;
      h_data           <= 32'sd0;
      for (li = 0; li < 3; li = li + 1) begin
        comp_id[li] <= 8'd0;
        comp_h[li]  <= 4'd0;
        comp_v[li]  <= 4'd0;
        comp_tq[li] <= 2'd0;
        comp_td[li] <= 2'd0;
        comp_ta[li] <= 2'd0;
      end
    end else begin
      q_we <= 1'b0;   // one-cycle strobes default low
      h_we <= 1'b0;

      case (state)
        // -----------------------------------------------------------------
        S_IDLE: begin
          done <= 1'b0;
          if (start) begin
            ptr      <= 32'd0;
            fetching <= 1'b1;
            state    <= S_M0;
          end
        end

        // ---- read the 0xFF of a marker ----------------------------------
        S_M0: begin
          if (fetching) fetching <= 1'b0;
          else begin
            // i_bdata == mem[ptr] (should be 0xFF); advance to marker code
            ptr      <= ptr + 1;
            fetching <= 1'b1;
            state    <= S_M1;
          end
        end

        // ---- read marker code -------------------------------------------
        S_M1: begin
          if (fetching) fetching <= 1'b0;
          else begin
            marker <= i_bdata;
            ptr    <= ptr + 1;
            if (i_bdata == 8'hD8) begin              // SOI, no length
              fetching <= 1'b1; state <= S_M0;
            end else if (i_bdata == 8'hD9) begin      // EOI
              state <= S_DONE;
            end else if (i_bdata >= 8'hD0 && i_bdata <= 8'hD7) begin // RSTn
              fetching <= 1'b1; state <= S_M0;
            end else begin
              fetching <= 1'b1; state <= S_LEN_HI;
            end
          end
        end

        // ---- length high byte -------------------------------------------
        S_LEN_HI: begin
          if (fetching) fetching <= 1'b0;
          else begin
            seg_len[15:8] <= i_bdata;
            ptr      <= ptr + 1;
            fetching <= 1'b1; state <= S_LEN_LO;
          end
        end

        // ---- length low byte --------------------------------------------
        S_LEN_LO: begin
          if (fetching) fetching <= 1'b0;
          else begin
            seg_len[7:0] <= i_bdata;
            // length field includes its own 2 bytes. The hi byte was at ptr-1.
            seg_end  <= (ptr - 1) + {16'd0, seg_len[15:8], i_bdata};
            ptr      <= ptr + 1;
            state    <= S_DISPATCH;   // ptr now points at first body byte; no fetch yet
          end
        end

        // ---- dispatch on marker (ptr already at first body byte) --------
        S_DISPATCH: begin
          fetching <= 1'b1;
          case (marker)
            8'hDB:   state <= S_DQT_PQTQ;
            8'hC0:   state <= S_SOF_PREC;
            8'hC4:   state <= S_DHT_TCTH;
            8'hDD:   state <= S_DRI_HI;
            8'hDA:   state <= S_SOS_NS;
            default: begin
              ptr   <= seg_end;       // skip APPn/COM/etc.
              state <= S_SKIP;
            end
          endcase
        end

        S_SKIP: begin
          fetching <= 1'b1;
          state    <= S_M0;
        end

        // =================================================================
        // DQT
        // =================================================================
        S_DQT_PQTQ: begin
          if (fetching) fetching <= 1'b0;
          else begin
            dqt_pq  <= i_bdata[4];
            dqt_tq  <= i_bdata[1:0];
            dqt_k   <= 0;
            ptr     <= ptr + 1; fetching <= 1'b1; state <= S_DQT_RD;
          end
        end

        S_DQT_RD: begin
          if (fetching) fetching <= 1'b0;
          else begin
            if (dqt_pq == 1'b0) begin
              q_we   <= 1'b1;
              q_sel  <= dqt_tq;
              q_addr <= dqt_k[5:0];
              q_data <= {8'd0, i_bdata};
              ptr    <= ptr + 1;
              if (dqt_k == 63) begin
                fetching <= 1'b1;
                if ((ptr + 1) >= seg_end) state <= S_M0;
                else                      state <= S_DQT_PQTQ;
              end else begin
                dqt_k <= dqt_k + 1; fetching <= 1'b1; state <= S_DQT_RD;
              end
            end else begin
              dqt_hi <= i_bdata;
              ptr    <= ptr + 1; fetching <= 1'b1; state <= S_DQT_RD16LO;
            end
          end
        end

        S_DQT_RD16LO: begin
          if (fetching) fetching <= 1'b0;
          else begin
            q_we   <= 1'b1;
            q_sel  <= dqt_tq;
            q_addr <= dqt_k[5:0];
            q_data <= {dqt_hi, i_bdata};
            ptr    <= ptr + 1;
            if (dqt_k == 63) begin
              fetching <= 1'b1;
              if ((ptr + 1) >= seg_end) state <= S_M0;
              else                      state <= S_DQT_PQTQ;
            end else begin
              dqt_k <= dqt_k + 1; fetching <= 1'b1; state <= S_DQT_RD;
            end
          end
        end

        // =================================================================
        // SOF0
        // =================================================================
        S_SOF_PREC: begin
          if (fetching) fetching <= 1'b0;
          else begin ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOF_HH; end
        end
        S_SOF_HH: begin
          if (fetching) fetching <= 1'b0;
          else begin img_height[15:8] <= i_bdata; ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOF_HL; end
        end
        S_SOF_HL: begin
          if (fetching) fetching <= 1'b0;
          else begin img_height[7:0] <= i_bdata; ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOF_WH; end
        end
        S_SOF_WH: begin
          if (fetching) fetching <= 1'b0;
          else begin img_width[15:8] <= i_bdata; ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOF_WL; end
        end
        S_SOF_WL: begin
          if (fetching) fetching <= 1'b0;
          else begin img_width[7:0] <= i_bdata; ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOF_NC; end
        end
        S_SOF_NC: begin
          if (fetching) fetching <= 1'b0;
          else begin num_comp <= i_bdata[1:0]; cidx <= 0; ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOF_CID; end
        end
        S_SOF_CID: begin
          if (fetching) fetching <= 1'b0;
          else begin comp_id[cidx] <= i_bdata; ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOF_CHV; end
        end
        S_SOF_CHV: begin
          if (fetching) fetching <= 1'b0;
          else begin
            comp_h[cidx] <= i_bdata[7:4];
            comp_v[cidx] <= i_bdata[3:0];
            ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOF_CTQ;
          end
        end
        S_SOF_CTQ: begin
          if (fetching) fetching <= 1'b0;
          else begin
            comp_tq[cidx] <= i_bdata[1:0];
            ptr <= ptr + 1;
            if ((cidx + 1) >= num_comp) begin fetching <= 1'b1; state <= S_M0; end
            else begin cidx <= cidx + 1; fetching <= 1'b1; state <= S_SOF_CID; end
          end
        end

        // =================================================================
        // DRI
        // =================================================================
        S_DRI_HI: begin
          if (fetching) fetching <= 1'b0;
          else begin restart_interval[15:8] <= i_bdata; ptr <= ptr + 1; fetching <= 1'b1; state <= S_DRI_LO; end
        end
        S_DRI_LO: begin
          if (fetching) fetching <= 1'b0;
          else begin restart_interval[7:0] <= i_bdata; ptr <= ptr + 1; fetching <= 1'b1; state <= S_M0; end
        end

        // =================================================================
        // DHT
        // =================================================================
        S_DHT_TCTH: begin
          if (fetching) fetching <= 1'b0;
          else begin
            dht_tc   <= i_bdata[4];
            dht_th   <= i_bdata[0];
            bits_idx <= 1;
            ptr      <= ptr + 1; fetching <= 1'b1; state <= S_DHT_BITS;
          end
        end
        S_DHT_BITS: begin
          if (fetching) fetching <= 1'b0;
          else begin
            bits_cnt[bits_idx] <= i_bdata;
            ptr <= ptr + 1;
            if (bits_idx == 16) begin
              val_idx  <= 0; fetching <= 1'b1; state <= S_DHT_VALS;
            end else begin
              bits_idx <= bits_idx + 1; fetching <= 1'b1; state <= S_DHT_BITS;
            end
          end
        end
        S_DHT_VALS: begin
          if (fetching) fetching <= 1'b0;
          else begin
            huffval[val_idx] <= i_bdata;
            ptr   <= ptr + 1;
            if ((val_idx + 1) >= dht_total_vals()) begin
              nval  <= dht_total_vals();
              state <= S_DHT_DERIVE;   // no fetch; pure compute next cycle
            end else begin
              val_idx <= val_idx + 1; fetching <= 1'b1; state <= S_DHT_VALS;
            end
          end
        end

        // ---- derive canonical codes (single combinational pass) ----------
        S_DHT_DERIVE: begin
          // Build HUFFSIZE
          hs_total = 0;
          for (li = 1; li <= 16; li = li + 1)
            for (k_l = 0; k_l < bits_cnt[li]; k_l = k_l + 1) begin
              huffsize[hs_total] = li[4:0];
              hs_total = hs_total + 1;
            end
          huffsize[hs_total] = 5'd0;   // terminator
          // Build canonical HUFFCODE
          code_l = 0;
          k_l    = 0;
          if (hs_total > 0) begin
            si_l = huffsize[0];
            while (huffsize[k_l] != 5'd0) begin
              while ((huffsize[k_l] != 5'd0) && (huffsize[k_l] == si_l[4:0])) begin
                huffcode[k_l] = code_l;
                code_l = code_l + 1;
                k_l    = k_l + 1;
              end
              if (huffsize[k_l] != 5'd0) begin
                while (huffsize[k_l] != si_l[4:0]) begin
                  code_l = code_l << 1;
                  si_l   = si_l + 1;
                end
              end
            end
          end
          // per-length maxcode / valbase
          p_l = 0;
          for (li = 1; li <= 16; li = li + 1) begin
            if (bits_cnt[li] > 0) begin
              dht_maxcode[li] <= huffcode[p_l + bits_cnt[li] - 1];
              dht_valbase[li] <= p_l - huffcode[p_l];
              p_l = p_l + bits_cnt[li];
            end else begin
              dht_maxcode[li] <= -32'sd1;
              dht_valbase[li] <= 32'sd0;
            end
          end
          emit_phase <= 0;
          emit_idx   <= 1;
          state      <= S_DHT_EMIT;
        end

        // ---- emit derived tables on h_* bus ------------------------------
        S_DHT_EMIT: begin
          h_we    <= 1'b1;
          h_class <= dht_tc;
          h_id    <= dht_th;
          if (emit_phase == 0) begin
            h_kind <= 2'd0;
            h_addr <= emit_idx[7:0];
            h_data <= dht_maxcode[emit_idx];
            if (emit_idx == 16) begin emit_phase <= 1; emit_idx <= 1; end
            else                      emit_idx   <= emit_idx + 1;
          end else if (emit_phase == 1) begin
            h_kind <= 2'd1;
            h_addr <= emit_idx[7:0];
            h_data <= dht_valbase[emit_idx];
            if (emit_idx == 16) begin emit_phase <= 2; emit_idx <= 0; end
            else                      emit_idx   <= emit_idx + 1;
          end else begin
            h_kind <= 2'd2;
            h_addr <= emit_idx[7:0];
            h_data <= {24'd0, huffval[emit_idx]};
            if ((emit_idx + 1) >= nval) begin
              fetching <= 1'b1;
              if (ptr >= seg_end) state <= S_M0;
              else                state <= S_DHT_TCTH;
            end else begin
              emit_idx <= emit_idx + 1;
            end
          end
        end

        // =================================================================
        // SOS
        // =================================================================
        S_SOS_NS: begin
          if (fetching) fetching <= 1'b0;
          else begin sos_ns <= i_bdata; cnt <= 0; ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOS_CS; end
        end
        S_SOS_CS: begin
          if (fetching) fetching <= 1'b0;
          else begin sos_cs <= i_bdata; ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOS_TDTA; end
        end
        S_SOS_TDTA: begin
          if (fetching) fetching <= 1'b0;
          else begin
            for (li = 0; li < 3; li = li + 1)
              if (comp_id[li] == sos_cs) begin
                comp_td[li] <= i_bdata[5:4];   // td in hi nibble (2-bit field)
                comp_ta[li] <= i_bdata[1:0];   // ta in lo nibble
              end
            ptr <= ptr + 1;
            if ((cnt + 1) >= sos_ns) begin fetching <= 1'b1; state <= S_SOS_SS; end
            else begin cnt <= cnt + 1; fetching <= 1'b1; state <= S_SOS_CS; end
          end
        end
        S_SOS_SS: begin
          if (fetching) fetching <= 1'b0;
          else begin ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOS_SE; end
        end
        S_SOS_SE: begin
          if (fetching) fetching <= 1'b0;
          else begin ptr <= ptr + 1; fetching <= 1'b1; state <= S_SOS_AH; end
        end
        S_SOS_AH: begin
          if (fetching) fetching <= 1'b0;
          else begin
            // last SOS-header byte (Ah/Al); next byte is first entropy byte.
            scan_addr <= ptr + 1;
            state     <= S_DONE;
          end
        end

        S_DONE: begin
          done <= 1'b1;
          if (start) begin
            done <= 1'b0; ptr <= 32'd0; fetching <= 1'b1; state <= S_M0;
          end
        end

        default: state <= S_DONE;
      endcase
    end
  end

endmodule

`default_nettype wire
