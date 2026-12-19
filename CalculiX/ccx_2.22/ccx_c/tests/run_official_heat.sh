#!/bin/sh
# 只读运行阶段138支持的官方稳态热传导算例，并在新项目目录内比较 .dat 结果。

set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
OFFICIAL_TEST_DIR="$PROJECT_DIR/../test"
CCX_C=${CCX_C:-"$PROJECT_DIR/ccx_c"}

for CASE in oneel20df oneel20df2 oneel20cf oneel20fi oneel20fi2 oneel20fi3 oneel8ra ax6ht contact7; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/heat/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_heat_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done
