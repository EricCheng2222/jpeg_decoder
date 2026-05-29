`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// tb_dequant_zigzag.sv -- self-checking TB for dequant_zigzag (spec 3.3)
// Reads N blocks from vectors/dequant/{coeff,qtab,deq}.hex, drives one block
// per clock, and checks each registered output block (raster order).
// Prints exactly "PASS" when all match, else "FAIL" + first mismatch.
// ===========================================================================
module tb_dequant_zigzag;
  import jpeg_pkg::*;

  localparam int NB = 32;  // nblocks from vectors/dequant/meta.txt

  logic clk = 0;
  always #5 clk = ~clk;

  logic rst_n;

  // DUT I/O
  logic                     in_valid;
  logic signed [COEF_W-1:0] coeff_zz [0:63];
  logic [QUANT_W-1:0]       qtab     [0:63];
  logic                     out_valid;
  logic signed [DEQ_W-1:0]  deq_blk  [0:63];

  dequant_zigzag dut (
    .clk      (clk),
    .rst_n    (rst_n),
    .in_valid (in_valid),
    .coeff_zz (coeff_zz),
    .qtab     (qtab),
    .out_valid(out_valid),
    .deq_blk  (deq_blk)
  );

  // Flat golden memories (one value per line, fixed width).
  logic signed [COEF_W-1:0]  coeff_mem [0:NB*64-1];
  logic        [QUANT_W-1:0] qtab_mem  [0:NB*64-1];
  logic signed [DEQ_W-1:0]   deq_mem   [0:NB*64-1];

  integer b, k;
  integer fails;

  // Watchdog
  initial begin
    repeat (2_000_000) @(posedge clk);
    $display("FAIL timeout");
    $finish;
  end

  // Check a completed output block against golden (deq_mem is raster order).
  task automatic check_block(input integer blk);
    integer i;
    integer base;
    begin
      base = blk * 64;
      for (i = 0; i < 64; i = i + 1) begin
        if (deq_blk[i] !== deq_mem[base + i]) begin
          $display("FAIL block %0d raster idx %0d expected %0d got %0d",
                   blk, i, deq_mem[base + i], deq_blk[i]);
          fails = fails + 1;
          if (fails == 1) begin
            $finish;
          end
        end
      end
    end
  endtask

  initial begin
    fails = 0;
    $readmemh("vectors/dequant/coeff.hex", coeff_mem);
    $readmemh("vectors/dequant/qtab.hex",  qtab_mem);
    $readmemh("vectors/dequant/deq.hex",   deq_mem);

    // reset
    rst_n    = 1'b0;
    in_valid = 1'b0;
    for (k = 0; k < 64; k = k + 1) begin
      coeff_zz[k] = '0;
      qtab[k]     = '0;
    end
    repeat (3) @(posedge clk);
    @(negedge clk);
    rst_n = 1'b1;

    // Drive one block per clock; output is registered with 1-cycle latency.
    for (b = 0; b < NB; b = b + 1) begin
      for (k = 0; k < 64; k = k + 1) begin
        coeff_zz[k] = coeff_mem[b*64 + k];
        qtab[k]     = qtab_mem[b*64 + k];
      end
      in_valid = 1'b1;
      @(posedge clk);
      // out_valid / deq_blk now reflect block b after this edge settles.
      #1;
      if (out_valid !== 1'b1) begin
        $display("FAIL block %0d out_valid not asserted", b);
        $finish;
      end
      check_block(b);
    end

    // Deassert and confirm out_valid drops next cycle.
    in_valid = 1'b0;
    @(posedge clk);
    #1;
    if (out_valid !== 1'b0) begin
      $display("FAIL out_valid did not deassert after in_valid low");
      $finish;
    end

    if (fails == 0)
      $display("PASS");
    else
      $display("FAIL %0d mismatches", fails);
    $finish;
  end

endmodule

`default_nettype wire
