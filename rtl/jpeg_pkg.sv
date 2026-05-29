// ===========================================================================
// jpeg_pkg.sv -- shared constants, fixed-point helpers and the zig-zag table
// for the baseline-JPEG decoder.  Every RTL module and testbench imports this.
//
// The numeric constants here are GENERATED-MATCHED to tools/gen_golden.py:
// the Python golden model uses the identical values, so RTL output is
// bit-identical to the golden vectors.  Do not edit one without the other.
// ===========================================================================
`ifndef JPEG_PKG_SV
`define JPEG_PKG_SV
`timescale 1ns/1ps

package jpeg_pkg;

  // ---- fixed-point fractional bits ----------------------------------------
  localparam int COSQ = 13;   // IDCT cosine ROM fractional bits
  localparam int COLQ = 10;   // YCbCr->RGB constant fractional bits

  // ---- YCbCr->RGB (JFIF full-range) constants, scaled by 2^COLQ -----------
  localparam int C_CR_R = 1436;   // round(1.402000 * 1024)
  localparam int C_CB_G = 352;    // round(0.344136 * 1024)
  localparam int C_CR_G = 731;    // round(0.714136 * 1024)
  localparam int C_CB_B = 1815;   // round(1.772000 * 1024)

  // ---- datapath widths ----------------------------------------------------
  localparam int COEF_W  = 16;    // signed quantised coefficient
  localparam int QUANT_W = 16;    // unsigned quant-table value (8- or 16-bit)
  localparam int DEQ_W   = 32;    // signed dequantised coefficient / IDCT 1-D I/O
  localparam int PIX_W   = 8;     // unsigned pixel
  localparam int IACC_W  = 48;    // IDCT multiply-accumulate accumulator

  // ---- maximum supported geometry (sizes the plane buffers in the top) ----
  localparam int MAX_W      = 64;
  localparam int MAX_H      = 64;
  localparam int MAX_PLANE  = MAX_W * MAX_H;   // bytes per component plane

  // ---- round-by-arithmetic-shift: identical to Python sround(q,val) -------
  //   (val + 2^(q-1)) >>> q   with arithmetic (sign-preserving) shift.
  function automatic longint sround(input int q, input longint val);
    return (val + (longint'(1) <<< (q - 1))) >>> q;
  endfunction

  // ---- clamp a signed value to an unsigned 8-bit pixel [0,255] ------------
  function automatic logic [7:0] clamp8(input longint v);
    if (v < 0)        clamp8 = 8'd0;
    else if (v > 255) clamp8 = 8'd255;
    else              clamp8 = v[7:0];
  endfunction

  // ---- zig-zag position k (0..63) -> raster index (row*8+col) -------------
  //  matches ZIGZAG[] in gen_golden.py exactly.
  function automatic int zigzag(input int k);
    case (k)
       0:zigzag= 0;  1:zigzag= 1;  2:zigzag= 8;  3:zigzag=16;  4:zigzag= 9;
       5:zigzag= 2;  6:zigzag= 3;  7:zigzag=10;  8:zigzag=17;  9:zigzag=24;
      10:zigzag=32; 11:zigzag=25; 12:zigzag=18; 13:zigzag=11; 14:zigzag= 4;
      15:zigzag= 5; 16:zigzag=12; 17:zigzag=19; 18:zigzag=26; 19:zigzag=33;
      20:zigzag=40; 21:zigzag=48; 22:zigzag=41; 23:zigzag=34; 24:zigzag=27;
      25:zigzag=20; 26:zigzag=13; 27:zigzag= 6; 28:zigzag= 7; 29:zigzag=14;
      30:zigzag=21; 31:zigzag=28; 32:zigzag=35; 33:zigzag=42; 34:zigzag=49;
      35:zigzag=56; 36:zigzag=57; 37:zigzag=50; 38:zigzag=43; 39:zigzag=36;
      40:zigzag=29; 41:zigzag=22; 42:zigzag=15; 43:zigzag=23; 44:zigzag=30;
      45:zigzag=37; 46:zigzag=44; 47:zigzag=51; 48:zigzag=58; 49:zigzag=59;
      50:zigzag=52; 51:zigzag=45; 52:zigzag=38; 53:zigzag=31; 54:zigzag=39;
      55:zigzag=46; 56:zigzag=53; 57:zigzag=60; 58:zigzag=61; 59:zigzag=54;
      60:zigzag=47; 61:zigzag=55; 62:zigzag=62; 63:zigzag=63;
      default: zigzag = 0;
    endcase
  endfunction

endpackage

`endif
