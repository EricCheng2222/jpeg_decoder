# Baseline JPEG Decoder (SystemVerilog)

A synthesizable, fully verified **baseline (ITU-T T.81) JPEG decoder** written in
SystemVerilog-2012. It decodes sequential-DCT, Huffman-coded JPEG images —
grayscale and YCbCr color at **4:4:4** and **4:2:0** chroma subsampling — from the
raw file bytes all the way to RGB pixels, entirely in hardware: header parsing,
entropy (Huffman) decoding, dequantization, inverse DCT, chroma upsampling, and
YCbCr-to-RGB conversion.

The design is written for clarity and bit-exact verifiability rather than minimal
area. Its arithmetic is matched, bit-for-bit, to a Python golden model
(`tools/gen_golden.py`) that is itself cross-checked against PIL/libjpeg.

---

## Features

- Baseline ITU-T T.81 **sequential DCT**, Huffman entropy coding.
- **Grayscale** (1 component) and **YCbCr color** (3 components).
- Chroma subsampling: **4:4:4** and **4:2:0** (nearest-neighbour upsampling).
- Full marker parsing: `SOI`, `APPn`/`COM` (skipped), `DQT`, `SOF0`, `DHT`,
  `DRI`, `SOS`, `EOI`.
- Huffman table **derivation from BITS + HUFFVAL** in hardware (Annex C).
- Restart-marker (`DRI`/`RSTn`) handling with byte realignment and DC-predictor
  reset.
- 8-bit quantization tables (and 16-bit DQT entries) read in zig-zag storage order.
- JFIF full-range YCbCr-to-RGB color conversion.
- Reads the entire `.jpg` from an async byte memory; streams out RGB pixels with
  `(x, y)` coordinates.

### Supported subset

| Item | Supported |
|---|---|
| Coding | Baseline sequential DCT, Huffman |
| Components | 1 (grayscale) or 3 (YCbCr) |
| Subsampling | 4:4:4, 4:2:0 |
| Sample precision | 8-bit |
| Restart intervals | Yes (`DRI`/`RSTn`) |
| IDCT | Combinational 2-D (two 1-D passes) |

### Limitations

- **No progressive** JPEG.
- **No arithmetic coding** (Huffman only).
- **No 12-bit** sample precision (8-bit only).
- The **IDCT is combinational** (clarity over area; not a pipelined/multiplier-shared core).
- Default build supports images up to **64x64** (`MAX_W = MAX_H = 64`,
  `MAX_PLANE = 4096` bytes per component plane, in `rtl/jpeg_pkg.sv`).
- Chroma upsampling is **nearest-neighbour** (not libjpeg "fancy" upsampling),
  which is why the 4:2:0 path is golden-anchored rather than PIL-anchored (see
  Verification).

---

## Repository layout

```
JPEG_Decoder/
  rtl/        SystemVerilog RTL: all decoder modules + jpeg_pkg + idct_cos.hex ROM
  tb/         Self-checking testbenches (one per module + the end-to-end top)
  tools/      gen_golden.py — golden model + test-vector generator
  vectors/    Bit-exact $readmemh test vectors emitted by gen_golden.py
  docs/       INTERFACES.md — authoritative RTL port/semantics contract
  build/      Compiled .vvp artifacts and per-test logs (generated)
  run_all.sh  Build + run every testbench, print a pass/fail summary
  Makefile    Thin wrapper over run_all.sh (make test / vectors / clean)
```

### RTL modules (`rtl/`)

| File | Module |
|---|---|
| `jpeg_pkg.sv` | `jpeg_pkg` — shared params, fixed-point helpers (`sround`, `clamp8`), zig-zag table |
| `bit_reader.sv` | `bit_reader` — MSB-first bit source over the byte memory; `FF 00` stuffing + marker detect |
| `huffman_decoder.sv` | `huffman_decoder` — one 8x8 block of zig-zag coeffs per `blk_start` |
| `header_parser.sv` | `header_parser` — marker walk, quant + derived Huffman table emit, frame/scan params |
| `dequant_zigzag.sv` | `dequant_zigzag` — coefficient * quant table, de-zigzag to raster order |
| `idct_1d.sv` | `idct_1d` — combinational 8-point 1-D IDCT |
| `idct_2d.sv` | `idct_2d` — two 1-D passes, level-shift + clamp to pixels |
| `ycbcr_to_rgb.sv` | `ycbcr_to_rgb` — combinational JFIF full-range color conversion |
| `jpeg_decoder.sv` | `jpeg_decoder` — top-level control FSM tying the pipeline together |
| `idct_cos.hex` | IDCT cosine ROM (64 x 16-bit signed), emitted by `gen_golden.py` |

---

## Architecture

The top-level `jpeg_decoder` runs a single control FSM through three phases —
HEADER, DECODE, OUTPUT — driving the following pipeline:

1. **`header_parser`** — walks the file from byte 0, parses all markers, derives
   the Huffman tables from BITS+HUFFVAL, streams quant tables and Huffman tables
   out on write buses, and exposes frame/scan parameters (dimensions, component
   sampling factors, table selectors, restart interval, scan start address).
2. **`bit_reader`** — serial MSB-first bit source over the async byte memory;
   handles `FF 00` byte-stuffing, byte alignment, and stops at real markers.
3. **`huffman_decoder`** — decodes one 8x8 block per request into 64 zig-zag-order
   coefficients (DC differential + AC run/size), using the derived tables and the
   internal `bit_reader`.
4. **`dequant_zigzag`** — multiplies each coefficient by its quant-table entry and
   de-zigzags from zig-zag to raster order.
5. **`idct_2d`** (uses the same cosine math as **`idct_1d`**) — two 1-D IDCT passes
   (rows then columns), then level-shift (+128) and clamp to 8-bit pixels.
6. **Plane assembly + upsampling** — pixels are written into per-component plane
   RAMs; on output, chroma is upsampled (nearest-neighbour) to full resolution.
7. **`ycbcr_to_rgb`** — JFIF full-range conversion to RGB (grayscale passes Y
   through to R=G=B). Pixels stream out with their `(px_x, px_y)` coordinates.

The authoritative contract for every module's ports and semantics is
[`docs/INTERFACES.md`](docs/INTERFACES.md) — RTL must match it exactly.

---

## Quickstart

### Prerequisites

- **Icarus Verilog** (`iverilog` / `vvp`), for SystemVerilog-2012 (`-g2012`):

  ```sh
  brew install icarus-verilog
  ```

  The build expects the tools on `PATH` at `/usr/local/bin` (run_all.sh prepends it).

- **Python 3** with **numpy** and **pillow** (only needed to regenerate vectors):

  ```sh
  pip3 install numpy pillow
  ```

### Regenerate the golden vectors (optional)

The `vectors/` directory and `rtl/idct_cos.hex` are checked in, but you can
regenerate them (and re-run the golden model's self-check against PIL):

```sh
python3 tools/gen_golden.py
```

### Run all tests

From the project root:

```sh
./run_all.sh
```

This compiles and runs every testbench and prints a single pass/fail summary.
(`make test` does the same.)

### Run a single test

Pass one or more test names to `run_all.sh`:

```sh
./run_all.sh idct2d
./run_all.sh top_color16
```

Or invoke a compiled artifact directly (image selected via plusarg):

```sh
vvp build/top_color16.vvp +IMG=color16
```

Available end-to-end image names: `gray8`, `gray16`, `color16`, `color32`,
`color32_420`.

---

## Verification methodology

- **Golden model as single source of truth.** `tools/gen_golden.py` is a
  from-scratch baseline-JPEG decoder whose arithmetic (fixed-point IDCT, de-zigzag,
  YCbCr-to-RGB constants and rounding) is bit-identical to the RTL datapath. It
  generates the test images, decodes them, and emits **bit-exact `$readmemh`
  vectors at every pipeline stage** (entropy bytes, Huffman coefficients,
  dequantized blocks, IDCT pixel blocks, final RGB) plus the shared IDCT cosine ROM.
- **Cross-check against PIL.** The golden model verifies its own correctness by
  comparing its final RGB against PIL/libjpeg (a few-LSB tolerance, since libjpeg
  uses a different integer IDCT). This proves the golden reference itself is sound.
- **Per-module tests.** Each RTL block has a self-checking testbench that drives
  the stage-level golden vectors and compares outputs exactly: `idct1d`, `idct2d`,
  `dequant`, `color`, `bitreader`, `huffman`, `header`.
- **End-to-end tests.** `tb_jpeg_decoder.sv` decodes a whole `.jpg` (loaded as
  bytes) and compares the streamed RGB to the golden `rgb.hex`, **bit-exact**, for
  all five images.
- **4:2:0 is golden-anchored.** Because the RTL uses nearest-neighbour chroma
  upsampling while libjpeg uses "fancy" upsampling, the `color32_420` case is
  anchored to the golden model (which uses the identical upsampling), with the PIL
  diff reported as informational only. All other images are PIL-anchored.
- Each testbench prints exactly `PASS` or `FAIL` (with the first mismatch:
  index / expected / got); `run_all.sh` greps for `PASS` and tallies the result.
- Every golden vector was **mutation-tested**: corrupting a single byte of any
  stage's golden output flips the corresponding test to `FAIL`, confirming the
  testbenches compare exactly (no vacuous passes).

### Coverage note

The bundled test images are all generated by Pillow at small sizes, so two
implemented features are **not exercised by the regression**:

- **Restart intervals (`DRI`/`RSTn`).** The RTL implements restart handling
  (byte realignment + DC-predictor reset), but Pillow emits no `DRI` for these
  images, so every bundled image has `restart = 0`. This path is unverified by
  the current vectors.
- **16-bit `DQT` precision.** The parser handles `pq = 1` quant entries, but the
  bundled images all use 8-bit tables.

Adding a JPEG with a restart interval (or a 16-bit quant table) and a matching
golden vector would close these gaps.

### Test results

Full regression (`./run_all.sh`):

| Test | Scope | Result |
|---|---|---|
| `idct1d` | 1-D IDCT (module) | PASS |
| `idct2d` | 2-D IDCT (module) | PASS |
| `dequant` | Dequant + de-zigzag (module) | PASS |
| `color` | YCbCr-to-RGB (module) | PASS |
| `bitreader` | Bit reader / stuffing / marker (module) | PASS |
| `huffman` | Huffman block decode (module) | PASS |
| `header` | Header / table parsing (module) | PASS |
| `top_gray8` | End-to-end 8x8 grayscale | PASS |
| `top_gray16` | End-to-end 16x16 grayscale (4 blocks) | PASS |
| `top_color16` | End-to-end 16x16 4:4:4 | PASS |
| `top_color32` | End-to-end 32x32 4:4:4 | PASS |
| `top_color32_420` | End-to-end 32x32 4:2:0 (golden-anchored) | PASS |

```
======================================================
  12 passed, 0 failed
======================================================
```

---

## Fixed-point details

All scaling constants live in `rtl/jpeg_pkg.sv` and are matched, value-for-value,
to `tools/gen_golden.py`:

- **IDCT cosine ROM** — `COSQ = 13` fractional bits. ROM entry
  `K[u][x] = round(0.5 * C(u) * cos((2x+1)u*pi/16) * 2^COSQ)`, with `C(0)=1/sqrt(2)`,
  else 1; 64 entries, 16-bit signed (range -4017..4017). After each 1-D pass the
  accumulator is rounded back down by `COSQ`.
- **Color conversion** — `COLQ = 10` fractional bits, JFIF full-range constants
  scaled by `2^COLQ`: `C_CR_R=1436`, `C_CB_G=352`, `C_CR_G=731`, `C_CB_B=1815`.
- **Rounding** — `sround(q, val) = (val + (1 << (q-1))) >>> q` (round-half-up via
  arithmetic shift), used uniformly for every rounded result.
- **Clamping** — `clamp8(v)` saturates a signed value to `[0, 255]`.
- **Datapath widths** — `COEF_W=16` (quantized coeff), `QUANT_W=16` (quant entry),
  `DEQ_W=32` (dequantized / IDCT 1-D I/O), `PIX_W=8` (pixel), `IACC_W=48` (IDCT MAC).

The constants and the IDCT ROM are **generated by `tools/gen_golden.py`** — it is
the single source of truth; do not change a constant on one side without the other.
