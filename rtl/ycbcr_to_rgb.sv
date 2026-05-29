`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// ycbcr_to_rgb.sv -- combinational JFIF full-range YCbCr -> RGB color convert
// Spec 3.4 (docs/INTERFACES.md).
// ===========================================================================

module ycbcr_to_rgb (
  input  wire [7:0] y, cb, cr,
  output logic [7:0] r, g, b
);
  import jpeg_pkg::*;

  // Centered chroma (signed)
  longint cbm, crm;

  always_comb begin
    cbm = $signed({1'b0, cb}) - 128;
    crm = $signed({1'b0, cr}) - 128;

    r = clamp8( longint'($signed({1'b0, y})) + sround(COLQ, C_CR_R * crm) );
    g = clamp8( longint'($signed({1'b0, y})) - sround(COLQ, C_CB_G * cbm + C_CR_G * crm) );
    b = clamp8( longint'($signed({1'b0, y})) + sround(COLQ, C_CB_B * cbm) );
  end

endmodule

`default_nettype wire
