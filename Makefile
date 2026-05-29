# Baseline-JPEG decoder — build/test driver (thin wrapper over run_all.sh).
# Requires: Icarus Verilog (iverilog/vvp) on PATH; Python3 + numpy + pillow.
SHELL := /bin/bash

.PHONY: test vectors clean \
        idct1d idct2d dequant color bitreader huffman header \
        top top_gray8 top_gray16 top_color16 top_color32 top_color32_420

# Run the full regression (all unit + end-to-end tests).
test:
	@./run_all.sh

# Regenerate the golden model output + all test vectors + the IDCT cosine ROM.
vectors:
	@python3 tools/gen_golden.py

# Individual test groups (delegate name-filtering to run_all.sh).
idct1d idct2d dequant color bitreader huffman header \
top_gray8 top_gray16 top_color16 top_color32 top_color32_420:
	@./run_all.sh $@

# All five end-to-end image decodes.
top:
	@./run_all.sh top_gray8 top_gray16 top_color16 top_color32 top_color32_420

clean:
	@rm -rf build
	@echo "cleaned build/"
