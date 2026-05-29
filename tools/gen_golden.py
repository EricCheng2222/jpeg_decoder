#!/usr/bin/env python3
"""
gen_golden.py  --  Golden reference model + test-vector generator for the
                   SystemVerilog baseline-JPEG decoder.

This module is the single source of truth for the hardware:

  1. It generates small baseline JPEG test images with Pillow (PIL).
  2. It decodes them with a *from-scratch* baseline JPEG decoder whose
     arithmetic is bit-identical to the RTL datapath (same fixed-point IDCT,
     same de-zigzag, same YCbCr->RGB constants and rounding).
  3. It cross-checks its own final RGB output against PIL's decoder (tolerance
     a few LSB, since PIL/libjpeg use a different integer IDCT) -- this proves
     the golden model itself is correct.
  4. It emits golden vectors at every pipeline stage (entropy bytes, decoded
     coefficients, dequantised blocks, IDCT pixel blocks, final RGB) plus the
     shared IDCT cosine ROM, all consumed by the RTL testbenches via $readmemh.

All multi-bit signed values are emitted as fixed-width two's-complement hex,
one entry per line, so SystemVerilog `$readmemh` reads them straight into
sized `logic signed` arrays.

Run:  python3 tools/gen_golden.py
"""

import os, math, struct, sys
import numpy as np
from PIL import Image

ROOT     = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VEC      = os.path.join(ROOT, "vectors")
RTL      = os.path.join(ROOT, "rtl")
os.makedirs(VEC, exist_ok=True)
os.makedirs(RTL, exist_ok=True)

# ----------------------------------------------------------------------------
# Fixed-point parameters  (MUST match rtl/jpeg_defs.svh)
# ----------------------------------------------------------------------------
COSQ = 13          # IDCT cosine fractional bits
COLQ = 10          # colour-conversion fractional bits

# YCbCr -> RGB (JFIF full-range) constants, scaled by 2^COLQ
C_CR_R = round(1.402000 * (1 << COLQ))      # 1436
C_CB_G = round(0.344136 * (1 << COLQ))      # 352
C_CR_G = round(0.714136 * (1 << COLQ))      # 731
C_CB_B = round(1.772000 * (1 << COLQ))      # 1815

# Natural (row-major) <-> zig-zag ordering.
# ZIGZAG[k] = raster index (0..63) that holds the k-th zig-zag coefficient.
ZIGZAG = [
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63,
]

def sround(val, q):
    """Round-by-shift identical to RTL `(val + (1<<(q-1))) >>> q` on signed.
    Python's >> floors toward -inf, matching SystemVerilog arithmetic >>>."""
    return (val + (1 << (q - 1))) >> q

def clamp8(v):
    return 0 if v < 0 else (255 if v > 255 else v)

# ----------------------------------------------------------------------------
# Shared IDCT cosine ROM:  K[u][x] = round(0.5 * C(u) * cos((2x+1)u pi/16) * 2^Q)
#   1-D IDCT:   out[i] = sum_j K[j][i] * in[j]        (out = K^T . in)
#   2-D IDCT is two 1-D passes (rows then columns), >>Q after each pass.
# ----------------------------------------------------------------------------
def build_cos_rom():
    K = [[0] * 8 for _ in range(8)]
    for u in range(8):
        cu = (1.0 / math.sqrt(2.0)) if u == 0 else 1.0
        for x in range(8):
            val = 0.5 * cu * math.cos((2 * x + 1) * u * math.pi / 16.0)
            K[u][x] = int(round(val * (1 << COSQ)))
    return K

COS = build_cos_rom()

def idct_1d(inp):
    """inp[0..7] -> out[0..7], out[i] = sround(sum_j K[j][i]*inp[j], COSQ)."""
    out = [0] * 8
    for i in range(8):
        acc = 0
        for j in range(8):
            acc += COS[j][i] * inp[j]
        out[i] = sround(acc, COSQ)
    return out

def idct_2d(block):
    """block: 8x8 list (raster, [row][col]) of dequantised coeffs ->
       8x8 list of level-shifted, clamped pixels (0..255)."""
    # Pass 1: 1-D IDCT along each row (horizontal frequency u -> x)
    tmp = [idct_1d(block[r]) for r in range(8)]
    # Pass 2: 1-D IDCT along each column (vertical frequency v -> y)
    out = [[0] * 8 for _ in range(8)]
    for x in range(8):
        col = [tmp[v][x] for v in range(8)]
        res = idct_1d(col)
        for y in range(8):
            out[y][x] = clamp8(res[y] + 128)
    return out

def ycbcr_to_rgb(Y, Cb, Cr):
    cr = Cr - 128
    cb = Cb - 128
    R = Y + sround(C_CR_R * cr, COLQ)
    G = Y - sround(C_CB_G * cb + C_CR_G * cr, COLQ)
    B = Y + sround(C_CB_B * cb, COLQ)
    return clamp8(R), clamp8(G), clamp8(B)

# ----------------------------------------------------------------------------
# Baseline-JPEG bit reader + Huffman table derivation
# ----------------------------------------------------------------------------
class BitReader:
    """Feeds bits MSB-first from the entropy-coded segment, transparently
    un-stuffing 0xFF00 and stopping at any other marker."""
    def __init__(self, data, pos):
        self.data = data
        self.pos  = pos          # index into data[]
        self.bits = 0            # bit buffer
        self.cnt  = 0            # valid bits in buffer
        self.marker = None       # set when a marker is hit (FFxx, xx!=00)

    def _fill(self):
        b = self.data[self.pos]; self.pos += 1
        if b == 0xFF:
            b2 = self.data[self.pos]
            if b2 == 0x00:
                self.pos += 1            # stuffed zero -> literal 0xFF
            else:
                self.marker = b2         # real marker; do not consume
                b = 0                    # feed zeros after marker
                self.pos -= 1            # leave FF in place
        self.bits = (self.bits << 8) | b
        self.cnt += 8

    def get_bit(self):
        if self.cnt == 0:
            self._fill()
        self.cnt -= 1
        return (self.bits >> self.cnt) & 1

    def receive(self, n):
        v = 0
        for _ in range(n):
            v = (v << 1) | self.get_bit()
        return v

    def reset_byte(self):
        self.bits = 0; self.cnt = 0

def receive_extend(reader, s):
    if s == 0:
        return 0
    v = reader.receive(s)
    # value extension (JPEG Annex F / "EXTEND")
    if v < (1 << (s - 1)):
        v += (-1 << s) + 1
    return v

def derive_huff(bits, huffval):
    """bits: 16 counts BITS[1..16]; huffval: symbol list.
    Returns (maxcode[1..16], valbase[1..16], mincode) following Annex C/F.
    valbase[l] = valptr[l] - mincode[l]  so  symbol = huffval[valbase[l]+code]."""
    huffsize = []
    for l in range(1, 17):
        huffsize += [l] * bits[l - 1]
    huffcode = [0] * len(huffsize)
    code = 0; k = 0
    if huffsize:
        si = huffsize[0]
        while True:
            while k < len(huffsize) and huffsize[k] == si:
                huffcode[k] = code; code += 1; k += 1
            if k >= len(huffsize):
                break
            while huffsize[k] != si:
                code <<= 1; si += 1
    mincode = [0] * 17; maxcode = [-1] * 17; valptr = [0] * 17
    p = 0
    for l in range(1, 17):
        if bits[l - 1]:
            valptr[l]  = p
            mincode[l] = huffcode[p]
            p += bits[l - 1]
            maxcode[l] = huffcode[p - 1]
        else:
            maxcode[l] = -1
    valbase = [0] * 17
    for l in range(1, 17):
        valbase[l] = valptr[l] - mincode[l] if maxcode[l] >= 0 else 0
    return maxcode, valbase, mincode

def huff_decode(reader, maxcode, valbase, huffval):
    code = 0
    for l in range(1, 17):
        code = (code << 1) | reader.get_bit()
        if maxcode[l] >= 0 and code <= maxcode[l]:
            return huffval[valbase[l] + code]
    raise ValueError("bad Huffman code")

# ----------------------------------------------------------------------------
# Full baseline-JPEG parser/decoder (golden model)
# ----------------------------------------------------------------------------
class Component:
    __slots__ = ("cid", "h", "v", "tq", "td", "ta", "pred")
    def __init__(self, cid, h, v, tq):
        self.cid = cid; self.h = h; self.v = v; self.tq = tq
        self.td = 0; self.ta = 0; self.pred = 0

def decode_jpeg(data):
    """Returns a dict with all intermediate results + final RGB image."""
    qtab = {}                     # tq -> [64] in zig-zag storage order
    huff = {}                     # (cls,id) -> (bits, huffval, maxcode, valbase)
    comps = []
    width = height = 0
    restart_interval = 0

    pos = 0
    assert data[pos] == 0xFF and data[pos + 1] == 0xD8, "no SOI"
    pos += 2
    sos_pos = None
    while pos < len(data):
        if data[pos] != 0xFF:
            pos += 1; continue
        marker = data[pos + 1]; pos += 2
        if marker in (0xD8, 0xD9):           # SOI/EOI
            continue
        if 0xD0 <= marker <= 0xD7:           # standalone RSTn
            continue
        seg_len = (data[pos] << 8) | data[pos + 1]
        seg = data[pos + 2: pos + seg_len]
        nxt = pos + seg_len
        if marker == 0xDB:                   # DQT
            i = 0
            while i < len(seg):
                pq = seg[i] >> 4; tq = seg[i] & 0xF; i += 1
                tbl = []
                for _ in range(64):
                    if pq:
                        tbl.append((seg[i] << 8) | seg[i + 1]); i += 2
                    else:
                        tbl.append(seg[i]); i += 1
                qtab[tq] = tbl               # stored in zig-zag order
        elif marker == 0xC0:                 # SOF0 (baseline)
            prec = seg[0]
            height = (seg[1] << 8) | seg[2]
            width  = (seg[3] << 8) | seg[4]
            nc = seg[5]; i = 6
            for _ in range(nc):
                cid = seg[i]; hv = seg[i + 1]; tq = seg[i + 2]; i += 3
                comps.append(Component(cid, hv >> 4, hv & 0xF, tq))
        elif marker == 0xC4:                 # DHT
            i = 0
            while i < len(seg):
                tc = seg[i] >> 4; th = seg[i] & 0xF; i += 1
                bits = list(seg[i:i + 16]); i += 16
                n = sum(bits)
                huffval = list(seg[i:i + n]); i += n
                maxcode, valbase, _ = derive_huff(bits, huffval)
                huff[(tc, th)] = (bits, huffval, maxcode, valbase)
        elif marker == 0xDD:                 # DRI
            restart_interval = (seg[0] << 8) | seg[1]
        elif marker == 0xDA:                 # SOS
            ns = seg[0]; i = 1
            for _ in range(ns):
                cs = seg[i]; tdta = seg[i + 1]; i += 2
                for c in comps:
                    if c.cid == cs:
                        c.td = tdta >> 4; c.ta = tdta & 0xF
            # Ss, Se, Ah/Al follow (3 bytes) -- ignored for baseline
            sos_pos = pos + seg_len
            break
        pos = nxt

    assert sos_pos is not None, "no SOS"

    Hmax = max(c.h for c in comps)
    Vmax = max(c.v for c in comps)
    mcux = (width  + 8 * Hmax - 1) // (8 * Hmax)
    mcuy = (height + 8 * Vmax - 1) // (8 * Vmax)

    # component planes sized to whole MCUs (block units)
    planes = {}
    for c in comps:
        pw = mcux * c.h * 8
        ph = mcuy * c.v * 8
        planes[c.cid] = np.zeros((ph, pw), dtype=np.int32)

    reader = BitReader(data, sos_pos)

    # captured stage vectors, in block-decode order
    coeff_blocks  = []   # 64 zig-zag quantised coeffs
    deq_blocks    = []   # 64 raster dequantised coeffs
    idct_blocks   = []   # 64 raster level-shifted pixels
    block_meta    = []   # (cid, blk_row, blk_col)

    def decode_block(c):
        zz = [0] * 64
        dctab = huff[(0, c.td)]
        actab = huff[(1, c.ta)]
        t = huff_decode(reader, dctab[2], dctab[3], dctab[1])
        diff = receive_extend(reader, t)
        c.pred += diff
        zz[0] = c.pred
        k = 1
        while k < 64:
            rs = huff_decode(reader, actab[2], actab[3], actab[1])
            r = rs >> 4; s = rs & 0xF
            if s == 0:
                if r == 15:
                    k += 16; continue
                break                       # EOB
            k += r
            if k >= 64:
                break
            zz[k] = receive_extend(reader, s)
            k += 1
        return zz

    mcu_count = 0
    for my in range(mcuy):
        for mx in range(mcux):
            if restart_interval and mcu_count > 0 and mcu_count % restart_interval == 0:
                reader.reset_byte()
                # consume RSTn marker
                while reader.data[reader.pos] != 0xFF:
                    reader.pos += 1
                reader.pos += 2
                reader.marker = None
                for c in comps:
                    c.pred = 0
            for c in comps:
                for by in range(c.v):
                    for bx in range(c.h):
                        zz = decode_block(c)
                        coeff_blocks.append(zz[:])
                        # dequant + de-zigzag -> raster block
                        q = qtab[c.tq]
                        blk = [[0] * 8 for _ in range(8)]
                        deq_raster = [0] * 64
                        for kk in range(64):
                            dq = zz[kk] * q[kk]
                            raster = ZIGZAG[kk]
                            deq_raster[raster] = dq
                            blk[raster >> 3][raster & 7] = dq
                        deq_blocks.append(deq_raster)
                        # IDCT
                        pix = idct_2d(blk)
                        idct_raster = [pix[r][cc] for r in range(8) for cc in range(8)]
                        idct_blocks.append(idct_raster)
                        # place into plane
                        prow = (my * c.v + by) * 8
                        pcol = (mx * c.h + bx) * 8
                        for r in range(8):
                            for cc in range(8):
                                planes[c.cid][prow + r][pcol + cc] = pix[r][cc]
                        block_meta.append((c.cid, prow // 8, pcol // 8))
            mcu_count += 1

    # upsample chroma to full resolution (nearest / replicate) and colour-convert
    rgb = np.zeros((height, width, 3), dtype=np.uint8)
    is_color = len(comps) == 3
    if is_color:
        cy, ccb, ccr = comps[0], comps[1], comps[2]
        for y in range(height):
            for x in range(width):
                Y  = planes[cy.cid][y * cy.v // Vmax][x * cy.h // Hmax]
                Cb = planes[ccb.cid][y * ccb.v // Vmax][x * ccb.h // Hmax]
                Cr = planes[ccr.cid][y * ccr.v // Vmax][x * ccr.h // Hmax]
                R, G, B = ycbcr_to_rgb(Y, Cb, Cr)
                rgb[y][x] = (R, G, B)
    else:
        g = comps[0]
        for y in range(height):
            for x in range(width):
                v = planes[g.cid][y][x]
                rgb[y][x] = (v, v, v)

    return dict(width=width, height=height, comps=comps, qtab=qtab, huff=huff,
                Hmax=Hmax, Vmax=Vmax, mcux=mcux, mcuy=mcuy,
                restart_interval=restart_interval,
                coeff_blocks=coeff_blocks, deq_blocks=deq_blocks,
                idct_blocks=idct_blocks, block_meta=block_meta,
                planes=planes, rgb=rgb, sos_pos=sos_pos, is_color=is_color)

# ----------------------------------------------------------------------------
# Hex emitters
# ----------------------------------------------------------------------------
def tohex(v, nbits):
    mask = (1 << nbits) - 1
    return f"{v & mask:0{(nbits + 3) // 4}x}"

def write_hex(path, vals, nbits):
    with open(path, "w") as f:
        for v in vals:
            f.write(tohex(v, nbits) + "\n")

def write_lines(path, lines):
    with open(path, "w") as f:
        for ln in lines:
            f.write(str(ln) + "\n")

# ----------------------------------------------------------------------------
# Test-image generation + vector emission
# ----------------------------------------------------------------------------
def make_images():
    imgs = {}

    # 8x8 grayscale gradient+pattern (1 block, single MCU)
    a = np.zeros((8, 8), dtype=np.uint8)
    for y in range(8):
        for x in range(8):
            a[y][x] = (x * 16 + y * 8 + ((x ^ y) << 3)) & 0xFF
    imgs["gray8"] = ("L", a, dict(quality=75))

    # 16x16 grayscale (4 blocks -> exercises DC prediction across blocks)
    b = np.zeros((16, 16), dtype=np.uint8)
    for y in range(16):
        for x in range(16):
            b[y][x] = (128 + 60 * math.sin(x / 2.0) + 50 * math.cos(y / 3.0))
    imgs["gray16"] = ("L", b, dict(quality=80))

    # 16x16 colour 4:4:4 (no chroma subsampling -> tight PIL match)
    c = np.zeros((16, 16, 3), dtype=np.uint8)
    for y in range(16):
        for x in range(16):
            c[y][x] = ((x * 16) & 0xFF, (y * 16) & 0xFF, ((x + y) * 8) & 0xFF)
    imgs["color16"] = ("RGB", c, dict(quality=85, subsampling=0))

    # 32x32 colour 4:4:4 (multiple MCUs, multiple blocks per component)
    d = np.zeros((32, 32, 3), dtype=np.uint8)
    for y in range(32):
        for x in range(32):
            d[y][x] = ((128 + 100 * math.sin(x / 4.0)) % 256,
                       (128 + 100 * math.cos(y / 4.0)) % 256,
                       (x * 8 + y * 4) % 256)
    imgs["color32"] = ("RGB", d, dict(quality=80, subsampling=0))

    # 32x32 colour 4:2:0 (h2v2 luma -> 6 blocks/MCU, exercises chroma
    # upsampling + multi-block-per-component MCUs).  Golden-anchored only:
    # PIL/libjpeg use "fancy" (triangle) upsampling, so its RGB differs from
    # our nearest-neighbour result; the RTL must match THIS model bit-exactly.
    imgs["color32_420"] = ("RGB", d, dict(quality=80, subsampling=2))

    return imgs

def emit_for(name, mode, arr, save_kwargs, anchor_pil=True):
    out_dir = os.path.join(VEC, name)
    os.makedirs(out_dir, exist_ok=True)
    jpg = os.path.join(out_dir, name + ".jpg")
    Image.fromarray(arr, mode=mode).save(jpg, format="JPEG",
                                          optimize=False, **save_kwargs)
    data = open(jpg, "rb").read()

    res = decode_jpeg(data)

    # ---- cross-check golden vs PIL on final RGB ----
    pil = Image.open(jpg).convert("RGB")
    pil_arr = np.array(pil, dtype=np.int32)
    diff = np.abs(pil_arr - res["rgb"].astype(np.int32))
    maxdiff = int(diff.max())
    meandiff = float(diff.mean())
    if anchor_pil:
        status = "PASS" if maxdiff <= 4 else "FAIL"
        tag = f"vs PIL: maxdiff={maxdiff} meandiff={meandiff:.3f}  {status}"
    else:
        status = "PASS"     # golden-anchored; PIL diff is informational only
        tag = f"vs PIL (info, fancy-upsample): maxdiff={maxdiff} meandiff={meandiff:.3f}"
    print(f"[{name:11s}] {res['width']}x{res['height']} "
          f"{'color' if res['is_color'] else 'gray'} "
          f"blocks={len(res['coeff_blocks'])} {tag}")

    # ---- emit entropy bytes (whole file) ----
    write_hex(os.path.join(out_dir, "bytes.hex"), list(data), 8)

    # ---- frame / scan parameters (human + machine readable) ----
    lines = [f"width {res['width']}", f"height {res['height']}",
             f"ncomp {len(res['comps'])}", f"hmax {res['Hmax']}",
             f"vmax {res['Vmax']}", f"mcux {res['mcux']}", f"mcuy {res['mcuy']}",
             f"restart {res['restart_interval']}",
             f"nbytes {len(data)}", f"sos_pos {res['sos_pos']}",
             f"nblocks {len(res['coeff_blocks'])}"]
    for c in res["comps"]:
        lines.append(f"comp id={c.cid} h={c.h} v={c.v} tq={c.tq} td={c.td} ta={c.ta}")
    write_lines(os.path.join(out_dir, "frame.txt"), lines)

    # ---- quant tables (zig-zag storage order, 16-bit) ----
    for tq, tbl in res["qtab"].items():
        write_hex(os.path.join(out_dir, f"qtab{tq}.hex"), tbl, 16)

    # ---- Huffman derived tables ----
    for (tc, th), (bits, huffval, maxcode, valbase) in res["huff"].items():
        base = os.path.join(out_dir, f"huff_{tc}_{th}")
        write_hex(base + "_maxcode.hex", [maxcode[l] for l in range(1, 17)], 32)
        write_hex(base + "_valbase.hex", [valbase[l] for l in range(1, 17)], 32)
        write_hex(base + "_huffval.hex", huffval, 8)
        write_lines(base + "_meta.txt", [f"nval {len(huffval)}",
                                         f"bits {' '.join(map(str, bits))}"])

    # ---- per-block coefficient / dequant / idct golden (flattened) ----
    flat_coeff = [v for blk in res["coeff_blocks"] for v in blk]
    write_hex(os.path.join(out_dir, "coeffs.hex"), flat_coeff, 16)
    flat_deq = [v for blk in res["deq_blocks"] for v in blk]
    write_hex(os.path.join(out_dir, "deq.hex"), flat_deq, 32)
    flat_idct = [v for blk in res["idct_blocks"] for v in blk]
    write_hex(os.path.join(out_dir, "idct.hex"), flat_idct, 8)
    write_lines(os.path.join(out_dir, "blockmeta.txt"),
                [f"{cid} {br} {bc}" for (cid, br, bc) in res["block_meta"]])

    # ---- final RGB (row-major R,G,B,R,G,B,...) ----
    rgb = res["rgb"]
    flat_rgb = []
    for y in range(res["height"]):
        for x in range(res["width"]):
            flat_rgb += [int(rgb[y][x][0]), int(rgb[y][x][1]), int(rgb[y][x][2])]
    write_hex(os.path.join(out_dir, "rgb.hex"), flat_rgb, 8)

    return status == "PASS"

# ----------------------------------------------------------------------------
# Generic datapath vectors (IDCT / colour / upsample) -- random + edge cases
# ----------------------------------------------------------------------------
def emit_idct_vectors():
    """N random dequantised 8x8 blocks -> golden pixel blocks."""
    rng = np.random.RandomState(12345)
    out_dir = os.path.join(VEC, "idct"); os.makedirs(out_dir, exist_ok=True)
    N = 64
    ins, outs = [], []
    for n in range(N):
        if n == 0:
            blk = [[0]*8 for _ in range(8)]          # all-zero -> flat 128
        elif n == 1:
            blk = [[0]*8 for _ in range(8)]; blk[0][0] = 1024  # DC only
        else:
            blk = [[int(rng.randint(-2048, 2048)) for _ in range(8)] for _ in range(8)]
        pix = idct_2d(blk)
        ins += [blk[r][c] for r in range(8) for c in range(8)]
        outs += [pix[r][c] for r in range(8) for c in range(8)]
    write_hex(os.path.join(out_dir, "in.hex"), ins, 32)
    write_hex(os.path.join(out_dir, "out.hex"), outs, 8)
    write_lines(os.path.join(out_dir, "meta.txt"), [f"nblocks {N}"])
    print(f"[idct    ] emitted {N} random blocks")

def emit_idct1d_vectors():
    rng = np.random.RandomState(222)
    out_dir = os.path.join(VEC, "idct1d"); os.makedirs(out_dir, exist_ok=True)
    N = 64; ins, outs = [], []
    for n in range(N):
        v = [int(rng.randint(-100000, 100000)) for _ in range(8)]
        o = idct_1d(v)
        ins += v; outs += o
    write_hex(os.path.join(out_dir, "in.hex"), ins, 32)
    write_hex(os.path.join(out_dir, "out.hex"), outs, 32)
    write_lines(os.path.join(out_dir, "meta.txt"), [f"nvec {N}"])
    print(f"[idct1d  ] emitted {N} vectors")

def emit_color_vectors():
    rng = np.random.RandomState(777)
    out_dir = os.path.join(VEC, "color"); os.makedirs(out_dir, exist_ok=True)
    N = 256
    ins, outs = [], []
    samples = [(0,0,0),(255,255,255),(128,128,128),(255,0,0),(0,255,0),(0,0,255),
               (76,84,255),(150,200,40)]
    for i in range(N):
        if i < len(samples):
            Y, Cb, Cr = samples[i]
        else:
            Y  = int(rng.randint(0, 256)); Cb = int(rng.randint(0, 256)); Cr = int(rng.randint(0, 256))
        R, G, B = ycbcr_to_rgb(Y, Cb, Cr)
        ins += [Y, Cb, Cr]; outs += [R, G, B]
    write_hex(os.path.join(out_dir, "in.hex"), ins, 8)
    write_hex(os.path.join(out_dir, "out.hex"), outs, 8)
    write_lines(os.path.join(out_dir, "meta.txt"), [f"npix {N}"])
    print(f"[color   ] emitted {N} pixels")

def emit_cos_rom():
    flat = [COS[u][x] for u in range(8) for x in range(8)]   # index = u*8+x
    write_hex(os.path.join(RTL, "idct_cos.hex"), flat, 16)
    print(f"[cosrom     ] emitted rtl/idct_cos.hex (range {min(flat)}..{max(flat)})")

def emit_dequant_vectors():
    """Self-contained dequant+de-zigzag vectors: N blocks, each with its own
    quant table.  in: coeff_zz[64] (signed16), qtab[64] (uint16, zig-zag order)
    out: deq[64] raster-order (signed32) = coeff_zz[k]*qtab[k] placed at ZIGZAG[k]."""
    rng = np.random.RandomState(909)
    out_dir = os.path.join(VEC, "dequant"); os.makedirs(out_dir, exist_ok=True)
    N = 32
    coeffs, qtabs, deqs = [], [], []
    for n in range(N):
        cz = [int(rng.randint(-1024, 1024)) for _ in range(64)]
        q  = [int(rng.randint(1, 256)) for _ in range(64)]
        if n == 0:                      # edge: DC only, unit quant
            cz = [0] * 64; cz[0] = 7; q = [1] * 64
        raster = [0] * 64
        for k in range(64):
            raster[ZIGZAG[k]] = cz[k] * q[k]
        coeffs += cz; qtabs += q; deqs += raster
    write_hex(os.path.join(out_dir, "coeff.hex"), coeffs, 16)
    write_hex(os.path.join(out_dir, "qtab.hex"),  qtabs, 16)
    write_hex(os.path.join(out_dir, "deq.hex"),   deqs, 32)
    write_lines(os.path.join(out_dir, "meta.txt"), [f"nblocks {N}"])
    print(f"[dequant    ] emitted {N} blocks")

def _unstuff_until_marker(byts, start):
    """Return (data_bytes, marker_code) -- unstuff FF00, stop at first FFxx (xx!=0)."""
    out = []; i = start
    while i < len(byts):
        b = byts[i]
        if b == 0xFF:
            b2 = byts[i + 1]
            if b2 == 0x00:
                out.append(0xFF); i += 2
            else:
                return out, b2
        else:
            out.append(b); i += 1
    return out, None

def emit_bitreader_vectors():
    """Crafted byte stream with byte-stuffing + trailing marker.
    Emits the file bytes, the expected MSB-first bit sequence (one bit/line)
    up to the marker, and the marker code."""
    out_dir = os.path.join(VEC, "bitreader"); os.makedirs(out_dir, exist_ok=True)
    byts = [0xA5, 0x3C, 0xFF, 0x00, 0x96, 0x10, 0xFF, 0xD9]
    data_bytes, marker = _unstuff_until_marker(byts, 0)
    bits = []
    for b in data_bytes:
        for k in range(7, -1, -1):
            bits.append((b >> k) & 1)
    write_hex(os.path.join(out_dir, "bytes.hex"), byts, 8)
    write_hex(os.path.join(out_dir, "bits.hex"), bits, 1)
    write_lines(os.path.join(out_dir, "meta.txt"),
                [f"start_addr 0", f"nbits {len(bits)}",
                 f"marker {marker:02x}", f"nbytes {len(byts)}"])
    print(f"[bitreader  ] emitted {len(bits)} bits, marker={marker:02x}")

# ----------------------------------------------------------------------------
def main():
    print("=== JPEG decoder golden model / vector generator ===")
    emit_cos_rom()
    emit_idct1d_vectors()
    emit_idct_vectors()
    emit_color_vectors()
    emit_dequant_vectors()
    emit_bitreader_vectors()
    imgs = make_images()
    ok = True
    for name, (mode, arr, kw) in imgs.items():
        ok &= emit_for(name, mode, arr, kw, anchor_pil=not name.endswith("_420"))
    print("=== overall:", "ALL GOLDEN PASS" if ok else "GOLDEN MISMATCH", "===")
    # also dump constants for cross-checking with RTL defines
    print(f"COSQ={COSQ} COLQ={COLQ} C_CR_R={C_CR_R} C_CB_G={C_CB_G} "
          f"C_CR_G={C_CR_G} C_CB_B={C_CB_B}")
    sys.exit(0 if ok else 1)

if __name__ == "__main__":
    main()
