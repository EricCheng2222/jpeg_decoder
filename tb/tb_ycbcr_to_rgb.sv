`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// tb_ycbcr_to_rgb.sv -- self-checking TB for ycbcr_to_rgb (spec 3.4)
// Reads npix pixels from vectors/color/in.hex (Y,Cb,Cr triples) and
// vectors/color/out.hex (R,G,B triples). Prints PASS or FAIL+first mismatch.
// ===========================================================================

module tb_ycbcr_to_rgb;
  import jpeg_pkg::*;

  localparam int NPIX = 256;   // matches vectors/color/meta.txt 'npix'

  logic clk = 0;
  always #5 clk = ~clk;

  // Memories: NPIX*3 byte entries each
  logic [7:0] in_mem  [0:3*NPIX-1];
  logic [7:0] out_mem [0:3*NPIX-1];

  logic [7:0] y, cb, cr;
  logic [7:0] r, g, b;

  ycbcr_to_rgb dut (
    .y (y), .cb (cb), .cr (cr),
    .r (r), .g (g), .b (b)
  );

  integer i;
  logic [7:0] er, eg, eb;

  // Watchdog
  initial begin
    repeat (2_000_000) @(posedge clk);
    $display("FAIL timeout");
    $finish;
  end

  initial begin
    $readmemh("vectors/color/in.hex",  in_mem);
    $readmemh("vectors/color/out.hex", out_mem);

    for (i = 0; i < NPIX; i = i + 1) begin
      y  = in_mem[3*i + 0];
      cb = in_mem[3*i + 1];
      cr = in_mem[3*i + 2];
      #1; // let combinational logic settle

      er = out_mem[3*i + 0];
      eg = out_mem[3*i + 1];
      eb = out_mem[3*i + 2];

      if (r !== er || g !== eg || b !== eb) begin
        $display("FAIL index=%0d Y=%02x Cb=%02x Cr=%02x expected R=%02x G=%02x B=%02x got R=%02x G=%02x B=%02x",
                 i, y, cb, cr, er, eg, eb, r, g, b);
        $finish;
      end
    end

    $display("PASS");
    $finish;
  end

endmodule

`default_nettype wire
