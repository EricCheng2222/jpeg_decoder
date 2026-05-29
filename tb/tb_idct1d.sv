`timescale 1ns/1ps
// ===========================================================================
// tb_idct1d -- self-checking TB for idct_1d
//   vectors/idct1d/{in,out}.hex : 64 vectors x 8, 32-bit signed two's-comp
// ===========================================================================
module tb_idct1d;
  import jpeg_pkg::*;

  localparam int NVEC = 64;

  logic clk = 0;
  always #5 clk = ~clk;

  // flat memories loaded from hex
  logic signed [DEQ_W-1:0] in_mem  [0:NVEC*8-1];
  logic signed [DEQ_W-1:0] out_mem [0:NVEC*8-1];

  // DUT ports (unpacked arrays)
  logic signed [DEQ_W-1:0] din  [0:7];
  logic signed [DEQ_W-1:0] dout [0:7];

  idct_1d dut (.din(din), .dout(dout));

  initial begin
    $readmemh("vectors/idct1d/in.hex",  in_mem);
    $readmemh("vectors/idct1d/out.hex", out_mem);
  end

  // watchdog
  initial begin
    repeat (2_000_000) @(posedge clk);
    $display("FAIL timeout");
    $finish;
  end

  initial begin
    @(posedge clk);
    for (int v = 0; v < NVEC; v++) begin
      for (int i = 0; i < 8; i++) din[i] = in_mem[v*8 + i];
      #1; // let combinational network settle
      for (int i = 0; i < 8; i++) begin
        if (dout[i] !== out_mem[v*8 + i]) begin
          $display("FAIL vec=%0d idx=%0d expected=%08h got=%08h",
                   v, i, out_mem[v*8 + i], dout[i]);
          $finish;
        end
      end
    end
    $display("PASS");
    $finish;
  end

endmodule
