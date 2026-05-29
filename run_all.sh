#!/usr/bin/env bash
# Build + run every testbench with Icarus Verilog and print a summary.
# Usage:  ./run_all.sh            (run everything)
#         ./run_all.sh idct1d ... (run only named tests)
set -u
export PATH="/usr/local/bin:$PATH"
cd "$(dirname "$0")"
mkdir -p build
IV="iverilog -g2012 -Wall"
PKG="rtl/jpeg_pkg.sv"
pass=0; fail=0; only="$*"

run() {  # name  "source files"  ["plusargs"]
  local name="$1" files="$2" args="${3:-}"
  if [ -n "$only" ] && ! grep -qw "$name" <<<"$only"; then return; fi
  if ! $IV -o "build/$name.vvp" $files 2> "build/$name.compile.log"; then
    echo "[COMPILE-FAIL] $name"; sed 's/^/    /' "build/$name.compile.log"; fail=$((fail+1)); return
  fi
  vvp "build/$name.vvp" $args > "build/$name.log" 2>&1
  if grep -q PASS "build/$name.log" && ! grep -q FAIL "build/$name.log"; then
    echo "[PASS] $name"; pass=$((pass+1))
  else
    echo "[FAIL] $name"; tail -8 "build/$name.log" | sed 's/^/    /'; fail=$((fail+1))
  fi
}

run idct1d    "$PKG rtl/idct_1d.sv tb/tb_idct1d.sv"
run idct2d    "$PKG rtl/idct_2d.sv tb/tb_idct2d.sv"
run dequant   "$PKG rtl/dequant_zigzag.sv tb/tb_dequant_zigzag.sv"
run color     "$PKG rtl/ycbcr_to_rgb.sv tb/tb_ycbcr_to_rgb.sv"
run bitreader "$PKG rtl/bit_reader.sv tb/tb_bit_reader.sv"
run huffman   "$PKG rtl/bit_reader.sv rtl/huffman_decoder.sv tb/tb_huffman_decoder.sv"
run header    "$PKG rtl/header_parser.sv tb/tb_header_parser.sv"

ALL_RTL="$PKG rtl/bit_reader.sv rtl/huffman_decoder.sv rtl/header_parser.sv \
         rtl/dequant_zigzag.sv rtl/idct_1d.sv rtl/idct_2d.sv \
         rtl/ycbcr_to_rgb.sv rtl/jpeg_decoder.sv"
for img in gray8 gray16 color16 color32 color32_420; do
  run "top_$img" "$ALL_RTL tb/tb_jpeg_decoder.sv" "+IMG=$img"
done

echo "======================================================"
echo "  $pass passed, $fail failed"
echo "======================================================"
[ $fail -eq 0 ]
