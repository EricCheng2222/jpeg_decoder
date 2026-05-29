`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// tb_huffman_decoder.sv -- self-checking TB for huffman_decoder (spec 3.6).
//
// Uses gray16 (1 component, td=ta=0, 4 blocks). Loads the DC0/AC0 derived
// tables from vectors/gray16/huff_0_0_{maxcode,valbase,huffval}.hex through
// the ld_* port, loads vectors/gray16/bytes.hex into the async byte memory,
// reads sos_pos from frame.txt, scan_start at sos_pos, then decodes blocks
// 0..3 and compares each 64-coeff block to vectors/gray16/coeffs.hex.
// ===========================================================================
module tb_huffman_decoder
  import jpeg_pkg::*;
();

  // ---- clock / reset --------------------------------------------------------
  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n;

  // ---- async byte memory ----------------------------------------------------
  logic [7:0] mem [0:65535];
  logic [31:0] o_baddr;
  logic [7:0]  i_bdata;
  assign i_bdata = mem[o_baddr];

  // ---- DUT ports ------------------------------------------------------------
  logic        ld_en;
  logic [1:0]  ld_kind;
  logic        ld_class;
  logic        ld_id;
  logic [7:0]  ld_addr;
  logic signed [31:0] ld_data;

  logic        scan_start;
  logic [31:0] start_addr;
  logic        blk_start;
  logic        sel_td, sel_ta;
  logic signed [COEF_W-1:0] dc_pred_in;
  logic        do_align;
  logic        blk_done;
  logic signed [COEF_W-1:0] coeff [0:63];
  logic signed [COEF_W-1:0] dc_pred_out;
  logic        marker_seen;
  logic [7:0]  marker_code;

  huffman_decoder dut (
    .clk        (clk),
    .rst_n      (rst_n),
    .ld_en      (ld_en),
    .ld_kind    (ld_kind),
    .ld_class   (ld_class),
    .ld_id      (ld_id),
    .ld_addr    (ld_addr),
    .ld_data    (ld_data),
    .o_baddr    (o_baddr),
    .i_bdata    (i_bdata),
    .scan_start (scan_start),
    .start_addr (start_addr),
    .blk_start  (blk_start),
    .sel_td     (sel_td),
    .sel_ta     (sel_ta),
    .dc_pred_in (dc_pred_in),
    .do_align   (do_align),
    .blk_done   (blk_done),
    .coeff      (coeff),
    .dc_pred_out(dc_pred_out),
    .marker_seen(marker_seen),
    .marker_code(marker_code)
  );

  // ---- golden data ----------------------------------------------------------
  localparam int NBLK = 4;
  logic signed [31:0] dc_maxcode [0:15];
  logic signed [31:0] dc_valbase [0:15];
  logic        [7:0]  dc_huffval [0:255];
  logic signed [31:0] ac_maxcode [0:15];
  logic signed [31:0] ac_valbase [0:15];
  logic        [7:0]  ac_huffval [0:255];
  logic signed [15:0] gold_coeff [0:NBLK*64-1];

  integer sos_pos;

  // ---- read sos_pos from frame.txt -----------------------------------------
  integer fd, rc;
  logic [8*256-1:0] line;   // one line of text
  logic [8*64-1:0]  kstr;   // key token
  integer val;

  task read_sos_pos;
    begin
      sos_pos = -1;
      fd = $fopen("vectors/gray16/frame.txt", "r");
      if (fd == 0) begin
        $display("FAIL cannot open frame.txt");
        $finish;
      end
      // read line by line; match "sos_pos <int>"
      while (!$feof(fd)) begin
        line = '0;
        rc = $fgets(line, fd);
        if (rc > 0) begin
          val  = 0;
          kstr = '0;
          rc   = $sscanf(line, "%s %d", kstr, val);
          if (rc == 2 && kstr == "sos_pos") sos_pos = val;
        end
      end
      $fclose(fd);
      if (sos_pos < 0) begin
        $display("FAIL sos_pos not found in frame.txt");
        $finish;
      end
    end
  endtask

  // ---- table load helpers ---------------------------------------------------
  task automatic ld_write(input logic [1:0] kind, input logic cls,
                          input logic id, input logic [7:0] addr,
                          input logic signed [31:0] data);
    begin
      @(negedge clk);
      ld_en    = 1'b1;
      ld_kind  = kind;
      ld_class = cls;
      ld_id    = id;
      ld_addr  = addr;
      ld_data  = data;
      @(negedge clk);
      ld_en    = 1'b0;
    end
  endtask

  integer i, b;
  integer mismatches;
  integer first_idx;
  logic signed [15:0] exp_v, got_v;

  initial begin
    // init
    ld_en = 0; ld_kind = 0; ld_class = 0; ld_id = 0; ld_addr = 0; ld_data = 0;
    scan_start = 0; start_addr = 0; blk_start = 0; sel_td = 0; sel_ta = 0;
    dc_pred_in = 0; do_align = 0;
    mismatches = 0; first_idx = -1;

    // load files
    $readmemh("vectors/gray16/bytes.hex",            mem);
    $readmemh("vectors/gray16/huff_0_0_maxcode.hex", dc_maxcode);
    $readmemh("vectors/gray16/huff_0_0_valbase.hex", dc_valbase);
    $readmemh("vectors/gray16/huff_0_0_huffval.hex", dc_huffval);
    $readmemh("vectors/gray16/huff_1_0_maxcode.hex", ac_maxcode);
    $readmemh("vectors/gray16/huff_1_0_valbase.hex", ac_valbase);
    $readmemh("vectors/gray16/huff_1_0_huffval.hex", ac_huffval);
    $readmemh("vectors/gray16/coeffs.hex",           gold_coeff);

    read_sos_pos;

    // reset
    rst_n = 0;
    repeat (4) @(negedge clk);
    rst_n = 1;
    repeat (2) @(negedge clk);

    // ---- load tables through the ld_* port ----
    // maxcode/valbase: file index i (0..15) -> code length len=i+1 -> ld_addr=len
    for (i = 0; i < 16; i = i + 1) begin
      ld_write(2'd0, 1'b0, 1'b0, i[7:0] + 8'd1, dc_maxcode[i]); // DC maxcode
      ld_write(2'd1, 1'b0, 1'b0, i[7:0] + 8'd1, dc_valbase[i]); // DC valbase
      ld_write(2'd0, 1'b1, 1'b0, i[7:0] + 8'd1, ac_maxcode[i]); // AC maxcode
      ld_write(2'd1, 1'b1, 1'b0, i[7:0] + 8'd1, ac_valbase[i]); // AC valbase
    end
    // huffval: ld_addr = symbol index
    for (i = 0; i < 256; i = i + 1) begin
      ld_write(2'd2, 1'b0, 1'b0, i[7:0], $signed({24'd0, dc_huffval[i]})); // DC huffval
      ld_write(2'd2, 1'b1, 1'b0, i[7:0], $signed({24'd0, ac_huffval[i]})); // AC huffval
    end

    // ---- start entropy at sos_pos ----
    @(negedge clk);
    start_addr = sos_pos;
    scan_start = 1'b1;
    @(negedge clk);
    scan_start = 1'b0;
    // give bit_reader a couple cycles to prime the first byte
    repeat (4) @(negedge clk);

    // ---- decode 4 blocks ----
    dc_pred_in = 0;
    for (b = 0; b < NBLK; b = b + 1) begin
      @(negedge clk);
      sel_td    = 1'b0;
      sel_ta    = 1'b0;
      do_align  = 1'b0;
      blk_start = 1'b1;
      @(negedge clk);
      blk_start = 1'b0;

      // wait for completion (with a local bound; global watchdog also guards)
      i = 0;
      while (!blk_done && i < 100000) begin
        @(negedge clk);
        i = i + 1;
      end
      if (!blk_done) begin
        $display("FAIL block %0d never completed", b);
        $finish;
      end

      // compare 64 coeffs
      for (i = 0; i < 64; i = i + 1) begin
        exp_v = gold_coeff[b*64 + i];
        got_v = coeff[i];
        if (exp_v !== got_v) begin
          mismatches = mismatches + 1;
          if (first_idx < 0) begin
            first_idx = b*64 + i;
            $display("FAIL first mismatch: block %0d index %0d expected %0d got %0d",
                     b, i, exp_v, got_v);
          end
        end
      end

      // chain DC predictor
      dc_pred_in = dc_pred_out;
    end

    if (mismatches == 0)
      $display("PASS");
    else
      $display("FAIL %0d mismatches", mismatches);
    $finish;
  end

  // ---- watchdog -------------------------------------------------------------
  initial begin
    repeat (2_000_000) @(posedge clk);
    $display("FAIL timeout");
    $finish;
  end

`ifdef DBG
  integer popcnt = 0;
  always @(posedge clk) begin
    if (rst_n && dut.br_pop && dut.br_cur_valid) begin
      $display("POP #%0d bit=%b state=%0d code=%0d len=%0d ext_cnt=%0d ext_sz=%0d k=%0d",
               popcnt, dut.br_cur_bit, dut.state, dut.code, dut.len,
               dut.ext_cnt, dut.ext_sz, dut.k);
      popcnt = popcnt + 1;
    end
  end
`endif

endmodule

`default_nettype wire
