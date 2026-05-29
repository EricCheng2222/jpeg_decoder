`timescale 1ns/1ps
// ===========================================================================
// tb_idct2d -- self-checking TB for idct_2d
//   vectors/idct/in.hex  : N blocks x 64, 32-bit signed (raster dequant)
//   vectors/idct/out.hex : N blocks x 64,  8-bit pixels (raster)
//   N (nblocks) from vectors/idct/meta.txt
// ===========================================================================
module tb_idct2d;
  import jpeg_pkg::*;

  // sized to the idct vector set (vectors/idct/meta.txt: nblocks 64)
  localparam int MAXB = 64;

  logic clk = 0;
  always #5 clk = ~clk;

  logic rst_n = 0;

  // flat memories (sized for the max we expect)
  logic signed [DEQ_W-1:0] in_mem  [0:MAXB*64-1];
  logic [PIX_W-1:0]        out_mem [0:MAXB*64-1];

  // DUT ports
  logic                    in_valid;
  logic signed [DEQ_W-1:0] in_blk  [0:63];
  logic                    out_valid;
  logic [PIX_W-1:0]        out_pix [0:63];

  idct_2d dut (
    .clk(clk), .rst_n(rst_n),
    .in_valid(in_valid), .in_blk(in_blk),
    .out_valid(out_valid), .out_pix(out_pix)
  );

  // read nblocks from meta.txt
  int nblocks;
  integer fd, code;
  string key;
  initial begin
    nblocks = 0;
    fd = $fopen("vectors/idct/meta.txt", "r");
    if (fd == 0) begin $display("FAIL cannot open meta.txt"); $finish; end
    while (!$feof(fd)) begin
      code = $fscanf(fd, "%s %d", key, nblocks);
      if (code == 2 && key == "nblocks") break;
    end
    $fclose(fd);
    if (nblocks <= 0) begin $display("FAIL bad nblocks"); $finish; end
  end

  initial begin
    $readmemh("vectors/idct/in.hex",  in_mem);
    $readmemh("vectors/idct/out.hex", out_mem);
  end

  // watchdog
  initial begin
    repeat (2_000_000) @(posedge clk);
    $display("FAIL timeout");
    $finish;
  end

  initial begin
    in_valid = 0;
    for (int i = 0; i < 64; i++) in_blk[i] = '0;
    // reset
    rst_n = 0;
    repeat (3) @(posedge clk);
    @(negedge clk);
    rst_n = 1;
    @(posedge clk);

    // feed one block per clock; out_valid follows by 1 cycle.
    for (int b = 0; b < nblocks; b++) begin
      @(negedge clk);
      for (int i = 0; i < 64; i++) in_blk[i] = in_mem[b*64 + i];
      in_valid = 1;
      @(posedge clk);            // block registered here
      @(negedge clk);
      in_valid = 0;
      // out_valid asserted now (1-cycle latency), out_pix holds result
      if (out_valid !== 1'b1) begin
        $display("FAIL blk=%0d out_valid not asserted", b);
        $finish;
      end
      for (int i = 0; i < 64; i++) begin
        if (out_pix[i] !== out_mem[b*64 + i]) begin
          $display("FAIL blk=%0d idx=%0d expected=%02h got=%02h",
                   b, i, out_mem[b*64 + i], out_pix[i]);
          $finish;
        end
      end
    end
    $display("PASS");
    $finish;
  end

endmodule
