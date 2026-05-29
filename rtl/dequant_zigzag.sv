`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// dequant_zigzag.sv -- spec 3.3
// On in_valid: deq_blk[zigzag(k)] = $signed(coeff_zz[k]) * $signed({1'b0,qtab[k]})
// for k=0..63 (qtab zero-extended -> positive). 1-cycle registered latency.
// coeff_zz is in zig-zag order; deq_blk is emitted in raster order.
// ===========================================================================
module dequant_zigzag
  import jpeg_pkg::*;
(
  input  wire                     clk, rst_n,
  input  wire                     in_valid,
  input  wire signed [COEF_W-1:0] coeff_zz [0:63],  // zig-zag order
  input  wire [QUANT_W-1:0]       qtab     [0:63],  // zig-zag storage order
  output logic                    out_valid,
  output logic signed [DEQ_W-1:0] deq_blk  [0:63]   // raster order
);

  integer k;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      out_valid <= 1'b0;
      for (k = 0; k < 64; k = k + 1)
        deq_blk[k] <= '0;
    end else begin
      out_valid <= in_valid;
      if (in_valid) begin
        for (k = 0; k < 64; k = k + 1)
          deq_blk[zigzag(k)] <=
            $signed(coeff_zz[k]) * $signed({1'b0, qtab[k]});
      end
    end
  end

endmodule

`default_nettype wire
