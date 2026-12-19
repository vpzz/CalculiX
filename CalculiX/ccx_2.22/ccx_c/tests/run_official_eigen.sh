#!/bin/sh
# 只读运行阶段4支持的官方模态与屈曲算例，并在新项目目录内比较结果。

set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
OFFICIAL_TEST_DIR="$PROJECT_DIR/../test"
CCX_C=${CCX_C:-"$PROJECT_DIR/ccx_c"}

for CASE in beam8f beam8b mass2 spring4 beamf2 beamf3 beamft dloadlinIf spring3; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/eigen/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage4_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat"
done

# 阶段162：ARPACK 屈曲模式（MODE=4）官方 C3D20R 梁算例。
OUTPUT_DIR="$PROJECT_DIR/tests/output/eigen/beamb"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamb.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_stage162_examples.py" beamb \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
