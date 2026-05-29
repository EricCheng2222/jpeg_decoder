`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// idct_2d -- 2-D inverse DCT, two passes (rows then cols), 1-cycle latency
//   (spec 3.2).  Inlines the cosine math; loads the ROM locally.
//   Pass 1 (rows): tmp[r][x] = sround(COSQ, sum_u cos[u*8+x]*in_blk[r*8+u])
//   Pass 2 (cols): res[y]    = sround(COSQ, sum_v cos[v*8+y]*tmp[v][x])
//   out_pix[y*8+x] = clamp8(res[y] + 128)
// ===========================================================================
module idct_2d
  import jpeg_pkg::*;
(
  input  wire                    clk, rst_n,
  input  wire                    in_valid,
  input  wire  signed [DEQ_W-1:0] in_blk  [0:63],
  output logic                   out_valid,
  output logic [PIX_W-1:0]       out_pix [0:63]
);

  // cosine ROM: index = u*8 + x, 16-bit signed two's complement
  logic signed [15:0] cos_rom [0:63];
  initial $readmemh("rtl/idct_cos.hex", cos_rom);

  // combinational 2-D IDCT network
  logic signed [DEQ_W-1:0] tmp     [0:63];   // row-transform result, raster
  logic [PIX_W-1:0]        pix_comb [0:63];

  always_comb begin
    // --- Pass 1: row transform ---
    for (int r = 0; r < 8; r++) begin
      for (int x = 0; x < 8; x++) begin
        longint acc;
        acc = '0;
        for (int u = 0; u < 8; u++) begin
          acc += longint'(cos_rom[u*8 + x]) * longint'(in_blk[r*8 + u]);
        end
        tmp[r*8 + x] = DEQ_W'(sround(COSQ, acc));
      end
    end
    // --- Pass 2: column transform ---
    for (int x = 0; x < 8; x++) begin
      for (int y = 0; y < 8; y++) begin
        longint acc;
        acc = '0;
        for (int v = 0; v < 8; v++) begin
          acc += longint'(cos_rom[v*8 + y]) * longint'(tmp[v*8 + x]);
        end
        pix_comb[y*8 + x] = clamp8(longint'(sround(COSQ, acc)) + 64'sd128);
      end
    end
  end

  // 1-cycle registered output
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      out_valid <= 1'b0;
      for (int i = 0; i < 64; i++) out_pix[i] <= '0;
    end else begin
      out_valid <= in_valid;
      if (in_valid) begin
        for (int i = 0; i < 64; i++) out_pix[i] <= pix_comb[i];
      end
    end
  end

endmodule

`default_nettype wire
