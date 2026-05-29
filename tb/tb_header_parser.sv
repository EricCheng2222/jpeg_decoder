`timescale 1ns/1ps
`default_nettype none
// ===========================================================================
// tb_header_parser.sv
// Self-checking testbench for header_parser (spec 3.7).
// For each image in {gray8, color16}: load bytes.hex into an async byte memory,
// run the parser, then check img_width/img_height/num_comp/restart_interval/
// scan_addr and per-comp id/h/v/tq/td/ta against frame.txt; capture all q_we
// writes and compare to qtab{tq}.hex; capture all h_we writes and compare the
// derived maxcode/valbase/huffval to huff_{c}_{id}_*.hex.  Prints PASS only if
// BOTH images fully match.
// ===========================================================================
module tb_header_parser;
  import jpeg_pkg::*;

  logic clk = 0;
  always #5 clk = ~clk;

  logic rst_n;
  logic start;

  // DUT outputs
  logic [31:0] o_baddr;
  logic [7:0]  i_bdata;
  logic        done;
  logic [15:0] img_width, img_height;
  logic [1:0]  num_comp;
  logic [31:0] scan_addr;
  logic [15:0] restart_interval;
  logic [7:0]  comp_id [0:2];
  logic [3:0]  comp_h  [0:2];
  logic [3:0]  comp_v  [0:2];
  logic [1:0]  comp_tq [0:2];
  logic [1:0]  comp_td [0:2];
  logic [1:0]  comp_ta [0:2];
  logic        q_we;
  logic [1:0]  q_sel;
  logic [5:0]  q_addr;
  logic [15:0] q_data;
  logic        h_we;
  logic [1:0]  h_kind;
  logic        h_class;
  logic        h_id;
  logic [7:0]  h_addr;
  logic signed [31:0] h_data;

  // async byte memory
  logic [7:0] mem [0:65535];
  assign i_bdata = mem[o_baddr];

  header_parser dut (
    .clk(clk), .rst_n(rst_n), .start(start),
    .o_baddr(o_baddr), .i_bdata(i_bdata), .done(done),
    .img_width(img_width), .img_height(img_height),
    .num_comp(num_comp), .scan_addr(scan_addr),
    .restart_interval(restart_interval),
    .comp_id(comp_id), .comp_h(comp_h), .comp_v(comp_v),
    .comp_tq(comp_tq), .comp_td(comp_td), .comp_ta(comp_ta),
    .q_we(q_we), .q_sel(q_sel), .q_addr(q_addr), .q_data(q_data),
    .h_we(h_we), .h_kind(h_kind), .h_class(h_class), .h_id(h_id),
    .h_addr(h_addr), .h_data(h_data)
  );

  // ---- capture buffers ----------------------------------------------------
  logic [15:0] qcap [0:3][0:63];
  // h captures, indexed [class][id]
  logic signed [31:0] hcap_max  [0:1][0:1][1:16];
  logic signed [31:0] hcap_vb   [0:1][0:1][1:16];
  logic        [7:0]  hcap_val  [0:1][0:1][0:255];
  logic               h_present [0:1][0:1];

  integer i, j;

  // capture on the clock as the DUT drives the write strobes
  always @(posedge clk) begin
    if (q_we) qcap[q_sel][q_addr] <= q_data;
    if (h_we) begin
      h_present[h_class][h_id] <= 1'b1;
      case (h_kind)
        2'd0: hcap_max[h_class][h_id][h_addr] <= h_data;
        2'd1: hcap_vb [h_class][h_id][h_addr] <= h_data;
        2'd2: hcap_val[h_class][h_id][h_addr] <= h_data[7:0];
        default: ;
      endcase
    end
  end

  // ---- expected (golden) holders ------------------------------------------
  integer       e_width, e_height, e_ncomp, e_restart, e_sos, e_nbytes;
  integer       e_cid [0:2], e_ch [0:2], e_cv [0:2], e_ctq [0:2], e_ctd [0:2], e_cta [0:2];

  logic [15:0]  gqtab [0:63];
  logic signed [31:0] gmax [1:16];
  logic signed [31:0] gvb  [1:16];
  logic [7:0]   gval [0:255];

  integer errors;

  // parse frame.txt --------------------------------------------------------
  task automatic parse_frame(input string dir);
    integer fd, code, ci;
    string  line, key;
    integer val;
    begin
      e_restart = 0;
      fd = $fopen({dir, "/frame.txt"}, "r");
      if (fd == 0) begin $display("FAIL cannot open %s/frame.txt", dir); $finish; end
      ci = 0;
      while (!$feof(fd)) begin
        line = "";
        code = $fgets(line, fd);
        if (code <= 0) continue;
        // try a "comp ..." line first
        if ($sscanf(line, "comp id=%d h=%d v=%d tq=%d td=%d ta=%d",
                    e_cid[ci], e_ch[ci], e_cv[ci], e_ctq[ci], e_ctd[ci], e_cta[ci]) == 6) begin
          ci = ci + 1;
        end else begin
          key = "";
          if ($sscanf(line, "%s %d", key, val) == 2) begin
            if (key == "width")   e_width   = val;
            else if (key == "height")  e_height  = val;
            else if (key == "ncomp")   e_ncomp   = val;
            else if (key == "restart") e_restart = val;
            else if (key == "sos_pos") e_sos     = val;
            else if (key == "nbytes")  e_nbytes  = val;
          end
        end
      end
      $fclose(fd);
    end
  endtask

  // run one image end-to-end and check everything
  task automatic run_image(input string dir);
    integer ci, k, tq, c, id, fd, v, n;
    string  fn;
    begin
      // reset capture state
      for (i = 0; i < 4; i = i + 1)
        for (j = 0; j < 64; j = j + 1) qcap[i][j] = 16'hxxxx;
      for (i = 0; i < 2; i = i + 1)
        for (j = 0; j < 2; j = j + 1) h_present[i][j] = 1'b0;

      // load bytes
      for (k = 0; k < 65536; k = k + 1) mem[k] = 8'h00;
      $readmemh({dir, "/bytes.hex"}, mem);

      // pulse reset then start
      rst_n = 1'b0; start = 1'b0;
      repeat (3) @(posedge clk);
      rst_n = 1'b1;
      @(posedge clk);
      start = 1'b1;
      @(posedge clk);
      start = 1'b0;

      // wait for done
      while (!done) @(posedge clk);
      @(posedge clk);   // let final captures settle

      // ---- parse golden frame ----
      parse_frame(dir);

      // ---- scalar checks ----
      if (img_width !== e_width[15:0])
        begin errors=errors+1; $display("FAIL %s width exp %0d got %0d", dir, e_width, img_width); end
      if (img_height !== e_height[15:0])
        begin errors=errors+1; $display("FAIL %s height exp %0d got %0d", dir, e_height, img_height); end
      if (num_comp !== e_ncomp[1:0])
        begin errors=errors+1; $display("FAIL %s ncomp exp %0d got %0d", dir, e_ncomp, num_comp); end
      if (restart_interval !== e_restart[15:0])
        begin errors=errors+1; $display("FAIL %s restart exp %0d got %0d", dir, e_restart, restart_interval); end
      if (scan_addr !== e_sos[31:0])
        begin errors=errors+1; $display("FAIL %s scan_addr exp %0d got %0d", dir, e_sos, scan_addr); end

      // ---- per-comp checks ----
      for (ci = 0; ci < e_ncomp; ci = ci + 1) begin
        if (comp_id[ci] !== e_cid[ci][7:0])
          begin errors=errors+1; $display("FAIL %s comp%0d id exp %0d got %0d", dir, ci, e_cid[ci], comp_id[ci]); end
        if (comp_h[ci] !== e_ch[ci][3:0])
          begin errors=errors+1; $display("FAIL %s comp%0d h exp %0d got %0d", dir, ci, e_ch[ci], comp_h[ci]); end
        if (comp_v[ci] !== e_cv[ci][3:0])
          begin errors=errors+1; $display("FAIL %s comp%0d v exp %0d got %0d", dir, ci, e_cv[ci], comp_v[ci]); end
        if (comp_tq[ci] !== e_ctq[ci][1:0])
          begin errors=errors+1; $display("FAIL %s comp%0d tq exp %0d got %0d", dir, ci, e_ctq[ci], comp_tq[ci]); end
        if (comp_td[ci] !== e_ctd[ci][1:0])
          begin errors=errors+1; $display("FAIL %s comp%0d td exp %0d got %0d", dir, ci, e_ctd[ci], comp_td[ci]); end
        if (comp_ta[ci] !== e_cta[ci][1:0])
          begin errors=errors+1; $display("FAIL %s comp%0d ta exp %0d got %0d", dir, ci, e_cta[ci], comp_ta[ci]); end
      end

      // ---- quant tables ----  (one qtab{tq}.hex per used tq)
      for (tq = 0; tq < 4; tq = tq + 1) begin
        $sformat(fn, "%s/qtab%0d.hex", dir, tq);
        fd = $fopen(fn, "r");
        if (fd != 0) begin
          n = 0;
          while (!$feof(fd) && n < 64) begin
            if ($fscanf(fd, "%h", v) == 1) begin gqtab[n] = v[15:0]; n = n + 1; end
            else void'($fgetc(fd));
          end
          $fclose(fd);
          if (n != 64) begin errors=errors+1; $display("FAIL %s qtab%0d only %0d entries", dir, tq, n); end
          for (k = 0; k < 64; k = k + 1) begin
            if (qcap[tq][k] !== gqtab[k]) begin
              errors=errors+1;
              $display("FAIL %s qtab%0d idx %0d exp %04x got %04x", dir, tq, k, gqtab[k], qcap[tq][k]);
            end
          end
        end
      end

      // ---- huffman tables ----
      for (c = 0; c < 2; c = c + 1) begin
        for (id = 0; id < 2; id = id + 1) begin
          $sformat(fn, "%s/huff_%0d_%0d_maxcode.hex", dir, c, id);
          fd = $fopen(fn, "r");
          if (fd != 0) begin
            $fclose(fd);
            // golden file exists -> parser must have emitted this table
            if (!h_present[c][id]) begin
              errors=errors+1; $display("FAIL %s huff %0d_%0d not emitted", dir, c, id);
            end else begin
              // load maxcode (16 signed, len1..16)
              fd = $fopen(fn, "r"); k = 1;
              while (!$feof(fd) && k <= 16) begin
                if ($fscanf(fd, "%h", v) == 1) begin gmax[k] = v; k = k + 1; end
                else void'($fgetc(fd));
              end
              $fclose(fd);
              // valbase
              $sformat(fn, "%s/huff_%0d_%0d_valbase.hex", dir, c, id);
              fd = $fopen(fn, "r"); k = 1;
              while (!$feof(fd) && k <= 16) begin
                if ($fscanf(fd, "%h", v) == 1) begin gvb[k] = v; k = k + 1; end
                else void'($fgetc(fd));
              end
              $fclose(fd);
              // huffval
              $sformat(fn, "%s/huff_%0d_%0d_huffval.hex", dir, c, id);
              fd = $fopen(fn, "r"); n = 0;
              while (!$feof(fd) && n < 256) begin
                if ($fscanf(fd, "%h", v) == 1) begin gval[n] = v[7:0]; n = n + 1; end
                else void'($fgetc(fd));
              end
              $fclose(fd);
              // compare maxcode / valbase (len 1..16)
              for (k = 1; k <= 16; k = k + 1) begin
                if (hcap_max[c][id][k] !== gmax[k]) begin
                  errors=errors+1;
                  $display("FAIL %s huff %0d_%0d maxcode len %0d exp %08x got %08x",
                           dir, c, id, k, gmax[k], hcap_max[c][id][k]);
                end
                if (hcap_vb[c][id][k] !== gvb[k]) begin
                  errors=errors+1;
                  $display("FAIL %s huff %0d_%0d valbase len %0d exp %08x got %08x",
                           dir, c, id, k, gvb[k], hcap_vb[c][id][k]);
                end
              end
              // compare huffval
              for (k = 0; k < n; k = k + 1) begin
                if (hcap_val[c][id][k] !== gval[k]) begin
                  errors=errors+1;
                  $display("FAIL %s huff %0d_%0d huffval[%0d] exp %02x got %02x",
                           dir, c, id, k, gval[k], hcap_val[c][id][k]);
                end
              end
            end
          end
        end
      end
    end
  endtask

  // watchdog
  initial begin
    repeat (2_000_000) @(posedge clk);
    $display("FAIL timeout");
    $finish;
  end

  initial begin
    errors = 0;
    run_image("vectors/gray8");
    run_image("vectors/color16");
    if (errors == 0) $display("PASS");
    else             $display("FAIL %0d mismatch(es)", errors);
    $finish;
  end

endmodule

`default_nettype wire
