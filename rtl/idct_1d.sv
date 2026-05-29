`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// idct_1d -- combinational 1-D inverse DCT (spec 3.1)
//   dout[i] = sround(COSQ, sum_{j=0..7} cos_rom[j*8+i] * din[j])
// ===========================================================================
module idct_1d
  import jpeg_pkg::*;
(
  input  wire  signed [DEQ_W-1:0] din  [0:7],
  output logic signed [DEQ_W-1:0] dout [0:7]
);

  // cosine ROM: index = u*8 + x, 16-bit signed two's complement
  logic signed [15:0] cos_rom [0:63];
  initial $readmemh("rtl/idct_cos.hex", cos_rom);

  always_comb begin
    for (int i = 0; i < 8; i++) begin
      longint acc;
      acc = '0;
      for (int j = 0; j < 8; j++) begin
        acc += longint'(cos_rom[j*8 + i]) * longint'(din[j]);
      end
      dout[i] = DEQ_W'(sround(COSQ, acc));
    end
  end

endmodule

`default_nettype wire
