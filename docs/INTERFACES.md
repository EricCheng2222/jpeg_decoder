# JPEG Decoder — RTL Interface Contract

This document is the **authoritative contract** for every RTL module. All
modules must match these port lists and semantics exactly so the top-level
integrates without rework. The Python golden model (`tools/gen_golden.py`)
already produced bit-exact vectors for every stage; RTL must reproduce them.

This is a **baseline (ITU-T T.81) sequential DCT, Huffman** JPEG decoder.
Language is **SystemVerilog-2012** (`iverilog -g2012`). It is written for
clarity/verifiability, not minimal area (the IDCT is combinational).

---

## 0. Global conventions

* Every file starts with `` `timescale 1ns/1ps `` and (for modules)
  `` `default_nettype none ``.
* Every module/TB does `import jpeg_pkg::*;` and is compiled together with
  `rtl/jpeg_pkg.sv`.
* **Run everything from the project root.** `$readmemh` paths are relative to
  the root, e.g. `"rtl/idct_cos.hex"`, `"vectors/idct/in.hex"`.
* Compile to a unique artifact in `build/`, e.g.
  `iverilog -g2012 -Wall -o build/idct.vvp rtl/jpeg_pkg.sv rtl/idct_1d.sv rtl/idct_2d.sv tb/tb_idct2d.sv && vvp build/idct.vvp`.
  Add `export PATH="/usr/local/bin:$PATH"` first (that is where iverilog/vvp live).
* Reset is **active-low** `rst_n`, synchronous sampling on `posedge clk`.
* Each testbench must **self-check** and print exactly `PASS` (all vectors
  matched) or `FAIL` with diagnostics, then `$finish`. A `FAIL` must also
  print the first mismatch (index, expected, got).
* Clock in TBs: `logic clk=0; always #5 clk=~clk;` (10 ns period).
* Treat **all `$readmemh` data as two's-complement** of the stated width;
  read into `logic signed [W-1:0]` arrays where signedness matters.

## 1. Fixed-point semantics (from `jpeg_pkg`)

* `sround(q, val)` = `(val + (1<<(q-1))) >>> q` on signed `longint` — round-half-up
  toward +∞ via arithmetic shift. **Use this for every rounding.**
* `clamp8(v)` clamps signed `longint` to `[0,255]`.
* `zigzag(k)` maps zig-zag index `k` (0..63) to raster index `row*8+col`.
* IDCT cosine ROM `rtl/idct_cos.hex`: 64 entries, 16-bit signed two's-complement,
  index `= u*8 + x`, value `K[u][x] = round(0.5*C(u)*cos((2x+1)u·π/16)*2^COSQ)`,
  `C(0)=1/√2` else `1`. Range −4017..4017.

## 2. Vector file formats (under `vectors/`)

All `.hex` files are one fixed-width hex value per line (for `$readmemh`).

| file | width | meaning |
|---|---|---|
| `idct1d/in.hex`,`out.hex` | 32 | 64 vectors × 8 signed; out = `sround(Σ K[j][i]·in[j], COSQ)` |
| `idct/in.hex` | 32 | N blocks × 64 signed, **raster** dequant coeffs `[row*8+col]` |
| `idct/out.hex` | 8 | N blocks × 64 pixels, raster, level-shifted+clamped |
| `color/in.hex`,`out.hex` | 8 | N pixels × {Y,Cb,Cr} → {R,G,B} |
| `dequant/coeff.hex` | 16 | N blocks × 64 signed, **zig-zag** order |
| `dequant/qtab.hex` | 16 | N blocks × 64 unsigned, zig-zag storage order |
| `dequant/deq.hex` | 32 | N blocks × 64 signed, **raster**; `deq[zigzag(k)] = coeff[k]*qtab[k]` |
| `bitreader/bytes.hex` | 8 | raw bytes of a crafted stream |
| `bitreader/bits.hex` | 1 | expected MSB-first bits until marker |
| `<img>/bytes.hex` | 8 | the whole `.jpg` file, one byte/line |
| `<img>/qtab{tq}.hex` | 16 | quant table `tq`, 64 entries, zig-zag storage order |
| `<img>/huff_{c}_{id}_maxcode.hex` | 32 | 16 entries (lengths 1..16), signed, **−1 = no code** |
| `<img>/huff_{c}_{id}_valbase.hex` | 32 | 16 entries, signed; `symbol = huffval[valbase[len]+code]` |
| `<img>/huff_{c}_{id}_huffval.hex` | 8 | symbol table |
| `<img>/coeffs.hex` | 16 | nblocks × 64 signed, **zig-zag** order (Huffman output) |
| `<img>/deq.hex` | 32 | nblocks × 64 signed, raster (dequantised) |
| `<img>/idct.hex` | 8 | nblocks × 64 pixels, raster |
| `<img>/rgb.hex` | 8 | H×W × {R,G,B} row-major (final image) |
| `<img>/frame.txt` | — | `key value` lines + `comp id= h= v= tq= td= ta=` lines |
| `<img>/blockmeta.txt` | — | `cid blkrow blkcol` per decoded block, in decode order |
| `<img>/meta.txt` (generic dirs) | — | counts (`nblocks`, `npix`, `nvec`, `nbits`, `marker`, …) |

`frame.txt` keys: `width height ncomp hmax vmax mcux mcuy restart nbytes sos_pos nblocks`.
Images: `gray8` (8×8 gray, 1 block), `gray16` (16×16 gray, 4 blocks),
`color16` (16×16 4:4:4, 12 blocks), `color32` (32×32 4:4:4, 48 blocks),
`color32_420` (32×32 4:2:0, 24 blocks: Y h=2,v=2 → 4 blocks/MCU + 1 Cb + 1 Cr).

---

## 3. Module specifications

### 3.1 `idct_1d` (combinational) — `rtl/idct_1d.sv`
```systemverilog
module idct_1d (
  input  wire signed [DEQ_W-1:0] din  [0:7],   // DEQ_W=32
  output logic signed [DEQ_W-1:0] dout [0:7]
);
```
* Loads `rtl/idct_cos.hex` into `logic signed [15:0] cos_rom [0:63]` in an
  `initial` block.
* Combinational: `dout[i] = sround(COSQ, Σ_{j=0..7} cos_rom[j*8+i]*din[j])`.
  Accumulate in a signed `longint`.
* **TB `tb/tb_idct1d.sv`**: read `vectors/idct1d/{in,out}.hex` (64 vecs × 8),
  drive `din`, after settling compare `dout` to golden. Print `PASS`/`FAIL`.

### 3.2 `idct_2d` — `rtl/idct_2d.sv`
```systemverilog
module idct_2d (
  input  wire                    clk, rst_n,
  input  wire                    in_valid,
  input  wire signed [DEQ_W-1:0] in_blk  [0:63],   // raster dequant coeffs
  output logic                   out_valid,
  output logic [PIX_W-1:0]       out_pix [0:63]     // raster pixels (0..255)
);
```
* Two 1-D passes with the **same** cosine math as `idct_1d` (inline the loops,
  loading `rtl/idct_cos.hex` locally — do NOT pass unpacked-array slices into a
  submodule port):
  1. Rows: `tmp[r][x] = sround(COSQ, Σ_u cos[u*8+x]*in_blk[r*8+u])` for r=0..7.
  2. Cols: `res[y] = sround(COSQ, Σ_v cos[v*8+y]*tmp[v][x])` for each col x.
     `out_pix[y*8+x] = clamp8(res[y] + 128)`.
* 1-cycle latency: register `out_pix`/`out_valid` from `in_valid` (the combinational
  network feeds the register). `out_valid` follows `in_valid` by one clock.
* **TB `tb/tb_idct2d.sv`**: feed each of the N blocks from `vectors/idct/in.hex`,
  one per clock or with handshake, compare `out_pix` to `vectors/idct/out.hex`.

### 3.3 `dequant_zigzag` — `rtl/dequant_zigzag.sv`
```systemverilog
module dequant_zigzag (
  input  wire                     clk, rst_n,
  input  wire                     in_valid,
  input  wire signed [COEF_W-1:0] coeff_zz [0:63],  // zig-zag order
  input  wire [QUANT_W-1:0]       qtab     [0:63],  // zig-zag storage order
  output logic                    out_valid,
  output logic signed [DEQ_W-1:0] deq_blk  [0:63]   // raster order
);
```
* On `in_valid`: `deq_blk[zigzag(k)] = $signed(coeff_zz[k]) * $signed({1'b0, qtab[k]})`
  for k=0..63 (qtab zero-extended → positive). 1-cycle registered latency.
* **TB `tb/tb_dequant_zigzag.sv`**: loop N blocks from `vectors/dequant/{coeff,qtab,deq}.hex`.

### 3.4 `ycbcr_to_rgb` (combinational) — `rtl/ycbcr_to_rgb.sv`
```systemverilog
module ycbcr_to_rgb (
  input  wire [7:0] y, cb, cr,
  output logic [7:0] r, g, b
);
```
* `cbm = $signed({1'b0,cb}) - 128;  crm = $signed({1'b0,cr}) - 128;` (signed)
* `r = clamp8( y + sround(COLQ, C_CR_R*crm) )`
* `g = clamp8( y - sround(COLQ, C_CB_G*cbm + C_CR_G*crm) )`
* `b = clamp8( y + sround(COLQ, C_CB_B*cbm) )`
* **TB `tb/tb_ycbcr_to_rgb.sv`**: loop pixels from `vectors/color/{in,out}.hex`.

### 3.5 `bit_reader` — `rtl/bit_reader.sv`
Serial MSB-first bit source over an **async byte memory** (`i_bdata` is valid the
same cycle as `o_baddr`). Handles `FF 00`→literal `FF`, and stops at a real
marker (`FF xx`, xx≠00).
```systemverilog
module bit_reader (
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
```
* Internal byte-fetch FSM (single address port → 2-cycle fetch for the `FF`
  case): to load a byte read `mem[ptr]`; if `0xFF`, read `mem[ptr+1]`; if `0x00`
  the byte is a literal `0xFF` (advance ptr by 2); otherwise assert
  `marker_seen`/`marker_code` and stop (leave `cur_valid` low). Else literal
  byte (advance ptr by 1).
* `cur_valid` high when a buffered bit exists; deasserts during refetch. `pop`
  advances the bit pointer (MSB first); when the byte is exhausted, refetch.
* `align`: discard the remaining bits of the current byte (used after RSTn so the
  next byte boundary is fresh).
* **TB `tb/tb_bit_reader.sv`**: load `vectors/bitreader/bytes.hex` into a byte
  mem, `start` at addr 0, then repeatedly wait for `cur_valid`, capture
  `cur_bit`, `pop`; compare the captured bit sequence to `vectors/bitreader/bits.hex`
  (`nbits` from meta), then check `marker_seen` && `marker_code==marker`.

### 3.6 `huffman_decoder` — `rtl/huffman_decoder.sv`
Decodes **one 8×8 block** per `blk_start`, producing 64 zig-zag-order coeffs.
Instantiates `bit_reader` internally. Holds 4 derived tables
(DC0,DC1,AC0,AC1), loaded through a write port.
```systemverilog
module huffman_decoder (
  input  wire        clk, rst_n,
  // table load (driven by header_parser, or directly by a TB)
  input  wire        ld_en,
  input  wire [1:0]  ld_kind,    // 0=maxcode, 1=valbase, 2=huffval
  input  wire        ld_class,   // 0=DC, 1=AC
  input  wire        ld_id,      // table id 0/1
  input  wire [7:0]  ld_addr,    // maxcode/valbase: 1..16 ; huffval: 0..n-1
  input  wire signed [31:0] ld_data,
  // byte memory (forwarded to internal bit_reader)
  output wire [31:0] o_baddr,
  input  wire [7:0]  i_bdata,
  // control
  input  wire        scan_start,   // pulse: (re)start entropy at start_addr
  input  wire [31:0] start_addr,
  input  wire        blk_start,    // pulse: decode one block
  input  wire        sel_td,       // DC table id for this block
  input  wire        sel_ta,       // AC table id for this block
  input  wire signed [COEF_W-1:0] dc_pred_in,
  input  wire        do_align,     // pulse with blk_start: byte-align first (restart)
  output logic       blk_done,     // pulse when the block is complete
  output logic signed [COEF_W-1:0] coeff [0:63],   // zig-zag order
  output logic signed [COEF_W-1:0] dc_pred_out,
  output logic       marker_seen,
  output logic [7:0] marker_code
);
```
Storage: `maxcode[2][2][1:16]` signed, `valbase[2][2][1:16]` signed, `huffval[2][2][0:255]`
(indexed `[class][id]`). `ld_addr` for maxcode/valbase is the code length 1..16.
Per-block FSM (let `bit` = next bit via `cur_bit`/`pop`, waiting for `cur_valid`):
* **DC**: decode symbol `s` from table `[0][sel_td]`: `code=0; for len=1..16: code=(code<<1)|bit; if maxcode[len]>=0 && code<=maxcode[len] then sym=huffval[ (valbase[len]+code)[7:0] ]; break.`
  Then `diff = receive_extend(s)`; `dc = dc_pred_in + diff`; `coeff[0]=dc`; `dc_pred_out=dc`.
* **AC**: `k=1; while k<64:` decode `rs` from `[1][sel_ta]`; `r=rs[7:4]; ss=rs[3:0];`
  if `ss==0`: if `r==15` then `k+=16` (ZRL) else **break** (EOB);
  else `k+=r`; if `k>63` break; `coeff[k]=receive_extend(ss); k++`.
  Zero all coeffs not written.
* `receive_extend(sz)`: if `sz==0` return 0; read `sz` bits MSB-first into `v`;
  if `v < (1<<(sz-1))` return `v - (1<<sz) + 1` else return `v`.
* On `scan_start`: pulse `bit_reader.start` with `start_addr`. On `do_align`+`blk_start`:
  pulse `bit_reader.align` first. If `marker_seen` mid-decode, raise `marker_seen`
  and finish the block (remaining coeffs 0).
* **TB `tb/tb_huffman_decoder.sv`**: use **gray16** (1 component, td=ta=0, 4 blocks).
  Load DC0/AC0 tables from `vectors/gray16/huff_0_0_*.hex` via the load port,
  load `vectors/gray16/bytes.hex` into byte mem, `scan_start` at `sos_pos`
  (from `frame.txt`), then for block 0..3: `blk_start` with `sel_td=sel_ta=0`,
  `dc_pred_in` = previous `dc_pred_out` (start 0); on `blk_done` compare `coeff`
  to the matching 64-entry slice of `vectors/gray16/coeffs.hex`.

### 3.7 `header_parser` — `rtl/header_parser.sv`
Walks the file from byte 0 over the async byte memory, parses markers, **derives**
Huffman tables from BITS+HUFFVAL (Annex C), and streams quant + Huffman tables
out on write buses; exposes frame/scan params.
```systemverilog
module header_parser (
  input  wire        clk, rst_n,
  input  wire        start,
  output logic [31:0] o_baddr,
  input  wire [7:0]  i_bdata,
  output logic       done,
  output logic [15:0] img_width, img_height,
  output logic [1:0] num_comp,       // 1 or 3
  output logic [31:0] scan_addr,      // first entropy byte (after SOS header)
  output logic [15:0] restart_interval,
  output logic [7:0] comp_id [0:2],
  output logic [3:0] comp_h  [0:2],
  output logic [3:0] comp_v  [0:2],
  output logic [1:0] comp_tq [0:2],
  output logic [1:0] comp_td [0:2],
  output logic [1:0] comp_ta [0:2],
  // quant-table write bus
  output logic       q_we,
  output logic [1:0] q_sel,           // tq
  output logic [5:0] q_addr,          // 0..63 (zig-zag storage order)
  output logic [15:0] q_data,
  // Huffman-table write bus (same encoding as huffman_decoder load port)
  output logic       h_we,
  output logic [1:0] h_kind,          // 0=maxcode,1=valbase,2=huffval
  output logic       h_class,
  output logic       h_id,
  output logic [7:0] h_addr,
  output logic signed [31:0] h_data
);
```
Markers to handle: `SOI(D8)`, `APPn(E0..EF)/COM(FE)`→skip by length, `DQT(DB)`,
`SOF0(C0)`, `DHT(C4)`, `DRI(DD)`, `SOS(DA)`→capture `scan_addr` = position right
after the SOS header (2-byte len + 1 + 2·Ns + 3) then assert `done`. Each segment
after a marker (except SOI/EOI/RSTn) begins with a 2-byte big-endian length.
* **DQT**: for each table in the segment: `pq=hi nibble, tq=lo`. Emit 64 values on
  `q_we/q_sel=tq/q_addr=0..63/q_data` (8-bit values zero-extended; 16-bit if pq=1).
* **SOF0**: precision, height(2B), width(2B), Nc, then per comp {id, h:hi v:lo, tq}.
* **DHT**: `tc=hi, th=lo`, 16 BITS counts, then Σ symbols. Derive per Annex C:
  build HUFFSIZE/HUFFCODE; then for len 1..16 with `bits[len]>0`:
  `mincode=first code of len`, `maxcode=last code of len`, `valptr=index into huffval`,
  `valbase=valptr-mincode`; emit `maxcode` (=-1 where bits[len]==0), `valbase`, and
  the symbols on the `h_*` bus (h_kind 0/1 use `h_addr=len`; h_kind 2 uses `h_addr=symbol index`).
* **SOS**: Ns, then per scanned comp {Cs, td:hi ta:lo}; set comp_td/comp_ta by matching Cs to comp_id.
* **TB `tb/tb_header_parser.sv`**: load `<img>/bytes.hex`, run, then check
  `img_width/img_height/num_comp/restart_interval/scan_addr` and per-comp fields
  against `frame.txt`; capture all `q_we` writes and compare to `qtab{tq}.hex`;
  capture all `h_we` writes and compare maxcode/valbase/huffval to `huff_{c}_{id}_*.hex`.
  Test at least `gray8` and `color16`.

### 3.8 `jpeg_decoder` (top) — `rtl/jpeg_decoder.sv`
```systemverilog
module jpeg_decoder (
  input  wire        clk, rst_n,
  input  wire        start,
  output logic [31:0] o_baddr,      // into the file byte memory (async read)
  input  wire [7:0]  i_bdata,
  input  wire [31:0] file_len,
  output logic        px_valid,
  output logic [15:0] px_x, px_y,
  output logic [7:0]  px_r, px_g, px_b,
  output logic        done,
  output logic [15:0] out_width, out_height
);
```
Sequencing (single control FSM):
1. **HEADER**: run `header_parser` (mux the byte-memory port to it). On `done`,
   latch params; quant tables written into a local `qmem[tq][0:63]`; Huffman
   tables forwarded to `huffman_decoder`'s load port.
2. **DECODE**: mux byte-memory port to `huffman_decoder`; `scan_start` at `scan_addr`.
   Init `pred[c]=0`. For `my=0..mcuy-1`, `mx=0..mcux-1`:
   * if `restart_interval>0` and MCU index is a nonzero multiple of it: pulse
     `do_align` and reset `pred[c]=0` (RSTn marker is consumed by bit_reader’s
     marker/align handling — skip the 2 marker bytes by advancing past them).
   * for `c=0..num_comp-1`, for `by=0..comp_v[c]-1`, for `bx=0..comp_h[c]-1`:
     `blk_start` (sel_td=comp_td[c], sel_ta=comp_ta[c], dc_pred_in=pred[c]);
     on `blk_done`: `pred[c]=dc_pred_out`; push `coeff` → `dequant_zigzag`
     (qtab = qmem[comp_tq[c]]) → `idct_2d` → write 64 `out_pix` into plane RAM
     `plane[c]` at row `(my*comp_v[c]+by)*8 + r`, col `(mx*comp_h[c]+bx)*8 + cc`,
     stride `mcux*comp_h[c]*8`.
3. **OUTPUT**: for `y=0..H-1`, `x=0..W-1`: fetch each component with
   nearest-neighbour upsampling — `row = y*comp_v[c]/vmax`, `col = x*comp_h[c]/hmax`,
   index `row*stride[c]+col`. If `num_comp==1`: `px_r=px_g=px_b=Y`. Else
   `ycbcr_to_rgb(Y,Cb,Cr)`. Emit `px_valid` with `px_x=x, px_y=y`. Then `done`.
   `out_width/out_height` = image dims.
* Plane RAMs sized `MAX_PLANE` (4096) bytes each, 3 of them.
* **TB `tb/tb_jpeg_decoder.sv`**: parameterised by image name; load `<img>/bytes.hex`
  into byte mem + `nbytes` from `frame.txt`; run; collect `px_valid` pixels into an
  H×W×3 buffer; compare to `<img>/rgb.hex`. Must pass **bit-exact** for
  gray8, gray16, color16, color32, color32_420.

---

## 4. Build / test driver
A `Makefile` (and `run_all.sh`) at root must build and run every TB and report a
single summary. Targets: `make idct1d idct2d dequant color bitreader huffman header top`
and `make test` (all). Each target greps the TB output for `PASS`.
