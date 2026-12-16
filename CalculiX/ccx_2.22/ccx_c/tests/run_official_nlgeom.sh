#!/bin/sh
# 只读运行阶段5支持的官方几何非线性弹簧算例，并在新项目目录内比较结果。

set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
OFFICIAL_TEST_DIR="$PROJECT_DIR/../test"
CCX_C=${CCX_C:-"$PROJECT_DIR/ccx_c"}

for CASE in spring1 spring6 spring2 spring7; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/nlgeom/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage5_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat"
done
