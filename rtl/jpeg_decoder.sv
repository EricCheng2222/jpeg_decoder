`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// jpeg_decoder.sv  (spec 3.8) -- baseline sequential-DCT + Huffman JPEG top.
//
// Single control FSM stitches together the unit modules:
//   header_parser  -> (params, quant tables -> qmem, Huffman tables -> huffman)
//   huffman_decoder -> dequant_zigzag -> idct_2d -> plane RAMs
//   plane RAMs -> nearest-neighbour upsample -> ycbcr_to_rgb -> px_* stream
//
// The single async byte-memory port (o_baddr / i_bdata) is multiplexed between
// the header_parser (HEADER phase) and the huffman_decoder (DECODE phase).
// ===========================================================================
module jpeg_decoder
  import jpeg_pkg::*;
(
  input  wire        clk, rst_n,
  input  wire        start,
  output logic [31:0] o_baddr,      // into the file byte memory (async read)
  input  wire [7:0]  i_bdata,
  input  wire [31:0] file_len,
  output logic        px_valid,
  output logic [15:0] px_x, px_y,
  output logic [7:0]  px_r, px_g, px_b,
  output logic        done,
  output logic [15:0] out_width, out_height
);

  // =========================================================================
  // Top-level control state
  // =========================================================================
  typedef enum logic [3:0] {
    T_IDLE,
    T_HDR_START,
    T_HDR_RUN,
    T_DEC_START,
    T_DEC_PRIME,
    T_DEC_BLK_START,
    T_DEC_BLK_WAIT,
    T_DEC_DEQ,
    T_DEC_IDCT,
    T_DEC_STORE,
    T_DEC_NEXT,
    T_OUT_SETUP,
    T_OUT_EMIT,
    T_DONE
  } tstate_t;

  tstate_t tstate;

  // =========================================================================
  // header_parser
  // =========================================================================
  logic        hp_start;
  logic [31:0] hp_baddr;
  logic        hp_done;
  logic [15:0] hp_width, hp_height;
  logic [1:0]  hp_num_comp;
  logic [31:0] hp_scan_addr;
  logic [15:0] hp_restart;
  logic [7:0]  hp_comp_id [0:2];
  logic [3:0]  hp_comp_h  [0:2];
  logic [3:0]  hp_comp_v  [0:2];
  logic [1:0]  hp_comp_tq [0:2];
  logic [1:0]  hp_comp_td [0:2];
  logic [1:0]  hp_comp_ta [0:2];
  logic        hp_q_we;
  logic [1:0]  hp_q_sel;
  logic [5:0]  hp_q_addr;
  logic [15:0] hp_q_data;
  logic        hp_h_we;
  logic [1:0]  hp_h_kind;
  logic        hp_h_class;
  logic        hp_h_id;
  logic [7:0]  hp_h_addr;
  logic signed [31:0] hp_h_data;

  header_parser u_hdr (
    .clk(clk), .rst_n(rst_n), .start(hp_start),
    .o_baddr(hp_baddr), .i_bdata(i_bdata), .done(hp_done),
    .img_width(hp_width), .img_height(hp_height),
    .num_comp(hp_num_comp), .scan_addr(hp_scan_addr),
    .restart_interval(hp_restart),
    .comp_id(hp_comp_id), .comp_h(hp_comp_h), .comp_v(hp_comp_v),
    .comp_tq(hp_comp_tq), .comp_td(hp_comp_td), .comp_ta(hp_comp_ta),
    .q_we(hp_q_we), .q_sel(hp_q_sel), .q_addr(hp_q_addr), .q_data(hp_q_data),
    .h_we(hp_h_we), .h_kind(hp_h_kind), .h_class(hp_h_class), .h_id(hp_h_id),
    .h_addr(hp_h_addr), .h_data(hp_h_data)
  );

  // =========================================================================
  // huffman_decoder  (Huffman tables loaded from header_parser h_* bus)
  // =========================================================================
  logic        hd_baddr_en;          // when DECODE phase drives the byte port
  logic [31:0] hd_baddr;
  logic        hd_scan_start;
  logic [31:0] hd_start_addr;
  logic        hd_blk_start;
  logic        hd_sel_td, hd_sel_ta;
  logic signed [COEF_W-1:0] hd_dc_pred_in;
  logic        hd_do_align;
  logic        hd_blk_done;
  logic signed [COEF_W-1:0] hd_coeff [0:63];
  logic signed [COEF_W-1:0] hd_dc_pred_out;
  logic        hd_marker_seen;
  logic [7:0]  hd_marker_code;

  // huffman table load port is fed directly by the header_parser h_* bus.
  huffman_decoder u_huff (
    .clk(clk), .rst_n(rst_n),
    .ld_en   (hp_h_we),
    .ld_kind (hp_h_kind),
    .ld_class(hp_h_class),
    .ld_id   (hp_h_id),
    .ld_addr (hp_h_addr),
    .ld_data (hp_h_data),
    .o_baddr (hd_baddr),
    .i_bdata (i_bdata),
    .scan_start(hd_scan_start),
    .start_addr(hd_start_addr),
    .blk_start (hd_blk_start),
    .sel_td    (hd_sel_td),
    .sel_ta    (hd_sel_ta),
    .dc_pred_in(hd_dc_pred_in),
    .do_align  (hd_do_align),
    .blk_done  (hd_blk_done),
    .coeff     (hd_coeff),
    .dc_pred_out(hd_dc_pred_out),
    .marker_seen(hd_marker_seen),
    .marker_code(hd_marker_code)
  );

  // byte-port mux: header_parser during header, huffman during decode.
  always_comb begin
    if (hd_baddr_en) o_baddr = hd_baddr;
    else             o_baddr = hp_baddr;
  end

  // =========================================================================
  // quant memory: 4 tables x 64 (zig-zag storage order)
  // =========================================================================
  logic [15:0] qmem [0:3][0:63];
  always_ff @(posedge clk) begin
    if (hp_q_we) qmem[hp_q_sel][hp_q_addr] <= hp_q_data;
  end

  // =========================================================================
  // dequant_zigzag
  // =========================================================================
  logic                     dq_in_valid;
  logic signed [COEF_W-1:0] dq_coeff [0:63];
  logic [QUANT_W-1:0]       dq_qtab  [0:63];
  logic                     dq_out_valid;
  logic signed [DEQ_W-1:0]  dq_deq   [0:63];

  dequant_zigzag u_deq (
    .clk(clk), .rst_n(rst_n),
    .in_valid(dq_in_valid),
    .coeff_zz(dq_coeff),
    .qtab    (dq_qtab),
    .out_valid(dq_out_valid),
    .deq_blk  (dq_deq)
  );

  // =========================================================================
  // idct_2d
  // =========================================================================
  logic                    id_in_valid;
  logic signed [DEQ_W-1:0] id_in_blk [0:63];
  logic                    id_out_valid;
  logic [PIX_W-1:0]        id_out_pix [0:63];

  idct_2d u_idct (
    .clk(clk), .rst_n(rst_n),
    .in_valid(id_in_valid),
    .in_blk  (id_in_blk),
    .out_valid(id_out_valid),
    .out_pix (id_out_pix)
  );

  // =========================================================================
  // plane RAMs (3 components)
  // =========================================================================
  logic [7:0] plane0 [0:MAX_PLANE-1];
  logic [7:0] plane1 [0:MAX_PLANE-1];
  logic [7:0] plane2 [0:MAX_PLANE-1];

  // =========================================================================
  // Latched frame parameters
  // =========================================================================
  logic [15:0] f_width, f_height;
  logic [1:0]  f_num_comp;
  logic [31:0] f_scan_addr;
  logic [15:0] f_restart;
  logic [3:0]  f_comp_h  [0:2];
  logic [3:0]  f_comp_v  [0:2];
  logic [1:0]  f_comp_tq [0:2];
  logic [1:0]  f_comp_td [0:2];
  logic [1:0]  f_comp_ta [0:2];

  logic [4:0]  hmax, vmax;            // small (1..4)
  logic [15:0] mcux, mcuy;
  // per-component plane stride (= mcux*comp_h[c]*8) and height
  logic [15:0] stride0, stride1, stride2;

  // =========================================================================
  // DECODE iteration state
  // =========================================================================
  logic signed [COEF_W-1:0] pred [0:2];
  logic [15:0] my, mx;               // MCU coords
  logic [1:0]  cc;                   // component index 0..2
  logic [3:0]  by, bx;               // sub-block coords within MCU
  logic [31:0] mcu_index;            // running MCU number (for restart)
  logic        need_align;           // pending do_align for next block
  logic [15:0] cur_stride;           // stride for current component

  // captured pixel block staged into plane RAM
  logic [15:0] blk_base_row, blk_base_col;

  // =========================================================================
  // OUTPUT iteration state
  // =========================================================================
  logic [15:0] oy, ox;

  integer ii;

  // helpers ----------------------------------------------------------------
  function automatic [15:0] ceil_div(input [31:0] a, input [31:0] b);
    ceil_div = (a + b - 1) / b;
  endfunction

  // YCbCr->RGB combinational helper for output
  logic [7:0] y_in, cb_in, cr_in;
  logic [7:0] rgb_r, rgb_g, rgb_b;
  ycbcr_to_rgb u_color (
    .y(y_in), .cb(cb_in), .cr(cr_in),
    .r(rgb_r), .g(rgb_g), .b(rgb_b)
  );

  // output index computation (combinational, registered consumers below)
  logic [15:0] up_row0, up_col0, up_row1, up_col1, up_row2, up_col2;
  always_comb begin
    // nearest-neighbour chroma upsampling
    up_row0 = (oy * f_comp_v[0]) / vmax;
    up_col0 = (ox * f_comp_h[0]) / hmax;
    up_row1 = (oy * f_comp_v[1]) / vmax;
    up_col1 = (ox * f_comp_h[1]) / hmax;
    up_row2 = (oy * f_comp_v[2]) / vmax;
    up_col2 = (ox * f_comp_h[2]) / hmax;
  end

  // =========================================================================
  // Main control FSM
  // =========================================================================
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tstate        <= T_IDLE;
      hp_start      <= 1'b0;
      hd_baddr_en   <= 1'b0;
      hd_scan_start <= 1'b0;
      hd_start_addr <= 32'd0;
      hd_blk_start  <= 1'b0;
      hd_sel_td     <= 1'b0;
      hd_sel_ta     <= 1'b0;
      hd_dc_pred_in <= '0;
      hd_do_align   <= 1'b0;
      dq_in_valid   <= 1'b0;
      id_in_valid   <= 1'b0;
      px_valid      <= 1'b0;
      px_x          <= 16'd0;
      px_y          <= 16'd0;
      px_r          <= 8'd0;
      px_g          <= 8'd0;
      px_b          <= 8'd0;
      done          <= 1'b0;
      out_width     <= 16'd0;
      out_height    <= 16'd0;
      need_align    <= 1'b0;
      mcu_index     <= 32'd0;
      for (ii = 0; ii < 3; ii = ii + 1) pred[ii] <= '0;
    end else begin
      // default 1-cycle strobes
      hp_start      <= 1'b0;
      hd_scan_start <= 1'b0;
      hd_blk_start  <= 1'b0;
      hd_do_align   <= 1'b0;
      dq_in_valid   <= 1'b0;
      id_in_valid   <= 1'b0;
      px_valid      <= 1'b0;

      case (tstate)
        // -----------------------------------------------------------------
        T_IDLE: begin
          done <= 1'b0;
          if (start) begin
            hp_start    <= 1'b1;
            hd_baddr_en <= 1'b0;   // header owns the byte port
            tstate      <= T_HDR_START;
          end
        end

        // header_parser running; wait for done.
        T_HDR_START: begin
          tstate <= T_HDR_RUN;
        end

        T_HDR_RUN: begin
          if (hp_done) begin
            // latch frame params
            f_width     <= hp_width;
            f_height    <= hp_height;
            f_num_comp  <= hp_num_comp;
            f_scan_addr <= hp_scan_addr;
            f_restart   <= hp_restart;
            for (ii = 0; ii < 3; ii = ii + 1) begin
              f_comp_h[ii]  <= hp_comp_h[ii];
              f_comp_v[ii]  <= hp_comp_v[ii];
              f_comp_tq[ii] <= hp_comp_tq[ii];
              f_comp_td[ii] <= hp_comp_td[ii];
              f_comp_ta[ii] <= hp_comp_ta[ii];
            end
            out_width  <= hp_width;
            out_height <= hp_height;
            tstate     <= T_DEC_START;
          end
        end

        // -----------------------------------------------------------------
        // DECODE: derive geometry, start entropy.
        T_DEC_START: begin
          // compute hmax/vmax across active components
          begin
            logic [4:0] mh, mv;
            mh = 5'd1; mv = 5'd1;
            for (ii = 0; ii < 3; ii = ii + 1) begin
              if (ii < f_num_comp) begin
                if (f_comp_h[ii] > mh) mh = {1'b0, f_comp_h[ii]};
                if (f_comp_v[ii] > mv) mv = {1'b0, f_comp_v[ii]};
              end
            end
            hmax <= mh; vmax <= mv;
            mcux <= ceil_div(f_width,  8*mh);
            mcuy <= ceil_div(f_height, 8*mv);
            // stride for each comp = mcux*comp_h[c]*8
            stride0 <= ceil_div(f_width, 8*mh) * f_comp_h[0] * 16'd8;
            stride1 <= ceil_div(f_width, 8*mh) * f_comp_h[1] * 16'd8;
            stride2 <= ceil_div(f_width, 8*mh) * f_comp_h[2] * 16'd8;
          end
          // start entropy decode at scan_addr
          hd_baddr_en   <= 1'b1;
          hd_scan_start <= 1'b1;
          hd_start_addr <= f_scan_addr;
          for (ii = 0; ii < 3; ii = ii + 1) pred[ii] <= '0;
          my <= 16'd0; mx <= 16'd0;
          cc <= 2'd0;  by <= 4'd0; bx <= 4'd0;
          mcu_index  <= 32'd0;
          need_align <= 1'b0;
          tstate <= T_DEC_PRIME;
        end

        // give bit_reader a few cycles to prime the first byte after scan_start
        T_DEC_PRIME: begin
          // small fixed delay
          mcu_index <= mcu_index + 1;       // reuse as a tiny counter
          if (mcu_index >= 32'd4) begin
            mcu_index <= 32'd0;
            tstate    <= T_DEC_BLK_START;
          end
        end

        // -----------------------------------------------------------------
        // Issue a block. Handle restart alignment at MCU boundaries.
        T_DEC_BLK_START: begin
          cur_stride <= (cc == 2'd0) ? stride0 :
                        (cc == 2'd1) ? stride1 : stride2;
          // base position of this block within the component plane
          blk_base_row <= ({12'd0, by} + my * f_comp_v[cc]) * 16'd8;
          blk_base_col <= ({12'd0, bx} + mx * f_comp_h[cc]) * 16'd8;

          hd_blk_start  <= 1'b1;
          hd_sel_td     <= f_comp_td[cc][0];
          hd_sel_ta     <= f_comp_ta[cc][0];
          hd_dc_pred_in <= pred[cc];
          hd_do_align   <= need_align;
          need_align    <= 1'b0;
          tstate        <= T_DEC_BLK_WAIT;
        end

        T_DEC_BLK_WAIT: begin
          if (hd_blk_done) begin
            pred[cc] <= hd_dc_pred_out;
            // hand the zig-zag coeffs + qtab to dequant
            for (ii = 0; ii < 64; ii = ii + 1) dq_coeff[ii] <= hd_coeff[ii];
            for (ii = 0; ii < 64; ii = ii + 1)
              dq_qtab[ii] <= qmem[f_comp_tq[cc]][ii];
            dq_in_valid <= 1'b1;
            tstate      <= T_DEC_DEQ;
          end
        end

        // wait for dequant output, feed idct
        T_DEC_DEQ: begin
          if (dq_out_valid) begin
            for (ii = 0; ii < 64; ii = ii + 1) id_in_blk[ii] <= dq_deq[ii];
            id_in_valid <= 1'b1;
            tstate      <= T_DEC_IDCT;
          end
        end

        // wait for idct output
        T_DEC_IDCT: begin
          if (id_out_valid) begin
            tstate <= T_DEC_STORE;
          end
        end

        // store the 64 pixels into the proper plane RAM
        T_DEC_STORE: begin
          for (ii = 0; ii < 64; ii = ii + 1) begin
            logic [15:0] r_off, c_off, pidx;
            r_off = blk_base_row + ii[5:3];          // ii/8
            c_off = blk_base_col + {13'd0, ii[2:0]}; // ii%8
            pidx  = r_off * cur_stride + c_off;
            case (cc)
              2'd0: plane0[pidx[$clog2(MAX_PLANE)-1:0]] <= id_out_pix[ii];
              2'd1: plane1[pidx[$clog2(MAX_PLANE)-1:0]] <= id_out_pix[ii];
              default: plane2[pidx[$clog2(MAX_PLANE)-1:0]] <= id_out_pix[ii];
            endcase
          end
          tstate <= T_DEC_NEXT;
        end

        // advance the nested block iteration
        T_DEC_NEXT: begin
          // innermost: bx, then by, then cc, then mx, then my
          if (bx + 1 < f_comp_h[cc]) begin
            bx     <= bx + 4'd1;
            tstate <= T_DEC_BLK_START;
          end else begin
            bx <= 4'd0;
            if (by + 1 < f_comp_v[cc]) begin
              by     <= by + 4'd1;
              tstate <= T_DEC_BLK_START;
            end else begin
              by <= 4'd0;
              if ({14'd0, cc} + 1 < f_num_comp) begin
                cc     <= cc + 2'd1;
                tstate <= T_DEC_BLK_START;
              end else begin
                cc <= 2'd0;
                // finished one MCU -> advance MCU and handle restart
                mcu_index <= mcu_index + 1;
                if (mx + 1 < mcux) begin
                  mx <= mx + 16'd1;
                end else begin
                  mx <= 16'd0;
                  my <= my + 16'd1;
                end
                // restart handling: if restart>0 and the *next* MCU index is a
                // nonzero multiple of restart, align and reset predictors.
                if (f_restart != 16'd0 &&
                    ((mcu_index + 1) % {16'd0, f_restart}) == 32'd0 &&
                    !((mx + 1 >= mcux) && (my + 1 >= mcuy))) begin
                  need_align <= 1'b1;
                  for (ii = 0; ii < 3; ii = ii + 1) pred[ii] <= '0;
                end
                // done with all MCUs?
                if ((mx + 1 >= mcux) && (my + 1 >= mcuy)) begin
                  tstate <= T_OUT_SETUP;
                end else begin
                  tstate <= T_DEC_BLK_START;
                end
              end
            end
          end
        end

        // -----------------------------------------------------------------
        // OUTPUT
        T_OUT_SETUP: begin
          oy <= 16'd0; ox <= 16'd0;
          tstate <= T_OUT_EMIT;
        end

        T_OUT_EMIT: begin
          // combinational up_* / color give r/g/b this cycle; register them out.
          px_valid <= 1'b1;
          px_x     <= ox;
          px_y     <= oy;
          if (f_num_comp == 2'd1) begin
            px_r <= plane0[(up_row0*stride0 + up_col0)];
            px_g <= plane0[(up_row0*stride0 + up_col0)];
            px_b <= plane0[(up_row0*stride0 + up_col0)];
          end else begin
            px_r <= rgb_r;
            px_g <= rgb_g;
            px_b <= rgb_b;
          end
          // advance raster scan
          if (ox + 1 < f_width) begin
            ox <= ox + 16'd1;
          end else begin
            ox <= 16'd0;
            if (oy + 1 < f_height) begin
              oy <= oy + 16'd1;
            end else begin
              tstate <= T_DONE;
            end
          end
        end

        // -----------------------------------------------------------------
        T_DONE: begin
          done <= 1'b1;
          if (start) begin
            done   <= 1'b0;
            tstate <= T_IDLE;
          end
        end

        default: tstate <= T_IDLE;
      endcase
    end
  end

  // YCbCr inputs for the color converter, taken from the plane RAMs at the
  // current output coordinate (combinational; used in T_OUT_EMIT).
  always_comb begin
    y_in  = plane0[(up_row0*stride0 + up_col0)];
    cb_in = plane1[(up_row1*stride1 + up_col1)];
    cr_in = plane2[(up_row2*stride2 + up_col2)];
  end

endmodule

`default_nettype wire
