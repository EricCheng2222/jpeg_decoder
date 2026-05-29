`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// tb_bit_reader.sv -- self-checking testbench for bit_reader (spec 3.5).
//
// Loads vectors/bitreader/bytes.hex into an async byte memory, starts at
// addr 0, then repeatedly waits for cur_valid, captures cur_bit, pulses pop,
// collecting `nbits` bits which are compared to vectors/bitreader/bits.hex.
// Then requires marker_seen && marker_code == the expected marker.
// ===========================================================================
module tb_bit_reader;
  import jpeg_pkg::*;

  // ---- meta (from vectors/bitreader/meta.txt) ----
  localparam int START_ADDR = 0;
  localparam int NBITS      = 40;
  localparam logic [7:0] MARKER = 8'hd9;

  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n;

  // DUT signals
  logic        start;
  logic [31:0] start_addr;
  logic        pop;
  logic        align;
  logic [31:0] o_baddr;
  logic [7:0]  i_bdata;
  logic        cur_valid;
  logic        cur_bit;
  logic        marker_seen;
  logic [7:0]  marker_code;

  // async byte memory
  logic [7:0] mem [0:65535];
  assign i_bdata = mem[o_baddr];

  // expected bits
  logic [7:0] exp_bits [0:65535];

  bit_reader dut (
    .clk        (clk),
    .rst_n      (rst_n),
    .start      (start),
    .start_addr (start_addr),
    .pop        (pop),
    .align      (align),
    .o_baddr    (o_baddr),
    .i_bdata    (i_bdata),
    .cur_valid  (cur_valid),
    .cur_bit    (cur_bit),
    .marker_seen(marker_seen),
    .marker_code(marker_code)
  );

  // watchdog
  initial begin
    repeat (2_000_000) @(posedge clk);
    $display("FAIL timeout");
    $finish;
  end

  integer i;
  integer got_bit;

  initial begin
    $readmemh("vectors/bitreader/bytes.hex", mem);
    $readmemh("vectors/bitreader/bits.hex", exp_bits);

    // reset
    start      = 0;
    start_addr = 0;
    pop        = 0;
    align      = 0;
    rst_n      = 0;
    repeat (3) @(posedge clk);
    @(negedge clk);
    rst_n = 1;
    @(negedge clk);

    // start pulse
    start      = 1;
    start_addr = START_ADDR;
    @(negedge clk);
    start = 0;

    // collect NBITS bits
    for (i = 0; i < NBITS; i = i + 1) begin
      // wait for a valid bit
      while (!cur_valid) begin
        if (marker_seen) begin
          $display("FAIL index %0d expected %0d got marker_seen early",
                   i, exp_bits[i][0]);
          $finish;
        end
        @(negedge clk);
      end
      got_bit = cur_bit;
      if (got_bit !== exp_bits[i][0]) begin
        $display("FAIL index %0d expected %0d got %0d",
                 i, exp_bits[i][0], got_bit);
        $finish;
      end
      // pop this bit
      pop = 1;
      @(negedge clk);
      pop = 0;
    end

    // after all data bits, a marker must be reached
    while (!marker_seen && cur_valid == 0) begin
      @(negedge clk);
    end
    // give the fetch FSM time to resolve the marker if still pending
    while (!marker_seen) begin
      if (cur_valid) begin
        $display("FAIL extra data bit after %0d bits (expected marker)", NBITS);
        $finish;
      end
      @(negedge clk);
    end

    if (marker_code !== MARKER) begin
      $display("FAIL marker_code expected %02x got %02x", MARKER, marker_code);
      $finish;
    end

    $display("PASS");
    $finish;
  end

endmodule

`default_nettype wire
