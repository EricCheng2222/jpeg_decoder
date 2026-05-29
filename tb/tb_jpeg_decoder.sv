`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// tb_jpeg_decoder.sv -- end-to-end self-checking TB for the top jpeg_decoder.
//
// Parameterised by image name via +IMG=<name> (default gray8). Loads
// vectors/<img>/bytes.hex into an async byte memory, reads nbytes from
// frame.txt for file_len, runs the decoder, collects px_valid pixels into an
// H*W*3 buffer, then compares to vectors/<img>/rgb.hex (row-major H x W x 3).
// Prints exactly PASS when every pixel matches and the emitted pixel count
// equals out_width*out_height; else FAIL with the first mismatch.
// ===========================================================================
module tb_jpeg_decoder
  import jpeg_pkg::*;
();

  // ---- clock / reset --------------------------------------------------------
  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n;

  // ---- async byte memory ----------------------------------------------------
  logic [7:0] mem [0:65535];
  logic [31:0] o_baddr;
  logic [7:0]  i_bdata;
  assign i_bdata = mem[o_baddr];

  // ---- DUT ports ------------------------------------------------------------
  logic        start;
  logic [31:0] file_len;
  logic        px_valid;
  logic [15:0] px_x, px_y;
  logic [7:0]  px_r, px_g, px_b;
  logic        done;
  logic [15:0] out_width, out_height;

  jpeg_decoder dut (
    .clk(clk), .rst_n(rst_n),
    .start(start),
    .o_baddr(o_baddr), .i_bdata(i_bdata), .file_len(file_len),
    .px_valid(px_valid), .px_x(px_x), .px_y(px_y),
    .px_r(px_r), .px_g(px_g), .px_b(px_b),
    .done(done), .out_width(out_width), .out_height(out_height)
  );

  // ---- image selection ------------------------------------------------------
  string img;
  string dir;

  // ---- golden / capture buffers --------------------------------------------
  // sized for the largest supported image (64x64x3)
  localparam int MAXPIX = 64*64*3;
  logic [7:0] gold [0:MAXPIX-1];
  logic [7:0] cap  [0:MAXPIX-1];
  integer     pix_count;

  // ---- read nbytes from frame.txt -------------------------------------------
  integer fd, rc, val;
  integer e_nbytes;
  logic [8*256-1:0] line;
  logic [8*64-1:0]  kstr;

  task automatic read_nbytes(input string d);
    begin
      e_nbytes = 0;
      fd = $fopen({d, "/frame.txt"}, "r");
      if (fd == 0) begin $display("FAIL cannot open %s/frame.txt", d); $finish; end
      while (!$feof(fd)) begin
        line = '0;
        rc = $fgets(line, fd);
        if (rc > 0) begin
          val  = 0; kstr = '0;
          rc = $sscanf(line, "%s %d", kstr, val);
          if (rc == 2 && kstr == "nbytes") e_nbytes = val;
        end
      end
      $fclose(fd);
    end
  endtask

  integer i, k;
  integer W, H, NTOT;

  // ---- capture pixels as they are emitted -----------------------------------
  always @(posedge clk) begin
    if (rst_n && px_valid) begin
      // index = (y*W + x)*3 + channel
      cap[(px_y*out_width + px_x)*3 + 0] <= px_r;
      cap[(px_y*out_width + px_x)*3 + 1] <= px_g;
      cap[(px_y*out_width + px_x)*3 + 2] <= px_b;
      pix_count <= pix_count + 1;
    end
  end

  initial begin
    if (!$value$plusargs("IMG=%s", img)) img = "gray8";
    dir = {"vectors/", img};

    // init
    start = 0; file_len = 0; pix_count = 0;
    for (k = 0; k < 65536; k = k + 1) mem[k] = 8'h00;
    for (k = 0; k < MAXPIX; k = k + 1) begin cap[k] = 8'hxx; gold[k] = 8'h00; end

    // load bytes + golden rgb
    $readmemh({dir, "/bytes.hex"}, mem);
    $readmemh({dir, "/rgb.hex"},   gold);

    read_nbytes(dir);
    file_len = e_nbytes;

    // reset
    rst_n = 1'b0;
    repeat (4) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);

    // start pulse
    @(negedge clk);
    start = 1'b1;
    @(negedge clk);
    start = 1'b0;

    // wait for done
    while (!done) @(negedge clk);
    @(negedge clk);   // let the final capture settle

    // dimensions
    W = out_width;
    H = out_height;
    NTOT = W * H * 3;

    // ---- compare ----
    if (pix_count != W*H) begin
      $display("FAIL pixel count: expected %0d got %0d", W*H, pix_count);
      $finish;
    end

    for (i = 0; i < NTOT; i = i + 1) begin
      if (cap[i] !== gold[i]) begin
        // decode i -> x,y,channel
        $display("FAIL first mismatch at x=%0d y=%0d ch=%0d exp %02x got %02x",
                 (i/3) % W, (i/3) / W, i % 3, gold[i], cap[i]);
        $finish;
      end
    end

    $display("PASS");
    $finish;
  end

  // ---- watchdog -------------------------------------------------------------
  initial begin
    repeat (5_000_000) @(posedge clk);
    $display("FAIL timeout");
    $finish;
  end

endmodule

`default_nettype wire
