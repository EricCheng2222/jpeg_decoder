`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// bit_reader.sv -- serial MSB-first bit source over an async byte memory.
//
// Spec 3.5 (docs/INTERFACES.md). Single address port; a small fetch FSM
// handles the FF-stuffing case in two cycles:
//   * read mem[ptr]; if != 0xFF -> literal byte, ptr += 1
//   * if 0xFF, read mem[ptr+1]:
//       - if 0x00 -> literal 0xFF, ptr += 2
//       - else    -> marker_seen / marker_code = that byte, stop (no bits)
//
// cur_valid is high whenever a buffered bit is available (MSB first). 'pop'
// advances the bit pointer; when the byte is exhausted a refetch starts
// (cur_valid deasserts during the refetch). 'align' discards the remaining
// bits of the current byte, forcing a fresh byte fetch on the next cycle.
// ===========================================================================
module bit_reader
  import jpeg_pkg::*;
(
  input  wire        clk, rst_n,
  input  wire        start,        // 1-cycle pulse: begin fetching at start_addr
  input  wire [31:0] start_addr,
  input  wire        pop,          // 1-cycle pulse: consume the current bit
  input  wire        align,        // 1-cycle pulse: drop remaining bits of current byte
  output logic [31:0] o_baddr,
  input  wire [7:0]  i_bdata,
  output logic       cur_valid,    // a bit is available on cur_bit
  output logic       cur_bit,      // next bit (MSB-first)
  output logic       marker_seen,  // a marker reached; no more data bits
  output logic [7:0] marker_code
);

  // ---- fetch FSM states ----------------------------------------------------
  typedef enum logic [1:0] {
    S_IDLE,   // nothing being fetched, no valid byte
    S_LOAD,   // present ptr on o_baddr; sample mem[ptr] this cycle
    S_FF,     // saw 0xFF; present ptr+1 on o_baddr; sample mem[ptr+1] this cycle
    S_HOLD    // a literal byte is buffered, bits being emitted
  } state_t;

  state_t     state;
  logic [31:0] ptr;            // address of the byte currently being / about to be fetched
  logic [7:0]  cur_byte;       // the literal byte whose bits we are emitting
  logic [2:0]  bit_idx;        // which bit of cur_byte next (0 = MSB)
  logic        byte_valid;     // cur_byte holds a real literal byte

  // Address presented to the async memory. Combinationally driven from state so
  // i_bdata is valid the same cycle.
  always_comb begin
    case (state)
      S_LOAD:  o_baddr = ptr;
      S_FF:    o_baddr = ptr + 32'd1;
      default: o_baddr = ptr;
    endcase
  end

  // cur_valid: a buffered literal byte exists and still has un-popped bits, and
  // we have not hit a marker.
  assign cur_valid = byte_valid && !marker_seen;
  assign cur_bit   = cur_byte[3'd7 - bit_idx];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state       <= S_IDLE;
      ptr         <= 32'd0;
      cur_byte    <= 8'd0;
      bit_idx     <= 3'd0;
      byte_valid  <= 1'b0;
      marker_seen <= 1'b0;
      marker_code <= 8'd0;
    end else begin
      if (start) begin
        // (re)start the bit source
        ptr         <= start_addr;
        state       <= S_LOAD;
        byte_valid  <= 1'b0;
        bit_idx     <= 3'd0;
        marker_seen <= 1'b0;
        marker_code <= 8'd0;
      end else begin
        // ---- bit consumption on the currently buffered byte ----
        // 'align' wins: drop the rest of this byte and refetch.
        if (align && byte_valid && !marker_seen) begin
          byte_valid <= 1'b0;
          bit_idx    <= 3'd0;
          state      <= S_LOAD;   // ptr already points past the consumed byte
        end else if (pop && byte_valid && !marker_seen) begin
          if (bit_idx == 3'd7) begin
            // last bit consumed -> need a new byte
            byte_valid <= 1'b0;
            bit_idx    <= 3'd0;
            state      <= S_LOAD;
          end else begin
            bit_idx <= bit_idx + 3'd1;
          end
        end

        // ---- byte fetch FSM ----
        // Only advance the fetch when we don't already hold a valid byte (or we
        // just consumed/aligned it away this same cycle handled above by the
        // state<=S_LOAD assignment, which this block then acts on next cycle).
        case (state)
          S_LOAD: begin
            // sample mem[ptr] (on o_baddr = ptr)
            if (i_bdata == 8'hFF) begin
              state <= S_FF;       // need the following byte to disambiguate
            end else begin
              cur_byte   <= i_bdata;
              byte_valid <= 1'b1;
              bit_idx    <= 3'd0;
              ptr        <= ptr + 32'd1;
              state      <= S_HOLD;
            end
          end
          S_FF: begin
            // sample mem[ptr+1] (on o_baddr = ptr+1)
            if (i_bdata == 8'h00) begin
              // stuffed FF -> literal 0xFF
              cur_byte   <= 8'hFF;
              byte_valid <= 1'b1;
              bit_idx    <= 3'd0;
              ptr        <= ptr + 32'd2;
              state      <= S_HOLD;
            end else begin
              // genuine marker: stop
              marker_seen <= 1'b1;
              marker_code <= i_bdata;
              byte_valid  <= 1'b0;
              state       <= S_IDLE;
            end
          end
          S_HOLD: begin
            // nothing to fetch while a byte is buffered. If the bit-consumption
            // logic above set state<=S_LOAD this cycle, that assignment is the
            // last writer and takes effect.
          end
          default: begin // S_IDLE
          end
        endcase
      end
    end
  end

endmodule

`default_nettype wire
