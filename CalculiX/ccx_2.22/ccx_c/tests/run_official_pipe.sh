#!/bin/sh
# 只读运行支持 PIPE 截面的官方 B32R 梁算例，并在新项目目录内比较结果。

set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
OFFICIAL_TEST_DIR="$PROJECT_DIR/../test"
CCX_C=${CCX_C:-"$PROJECT_DIR/ccx_c"}
OUTPUT_DIR="$PROJECT_DIR/tests/output/pipe"

rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/simplebeampipe1.inp" > run1.log
    "$CCX_C" "$OFFICIAL_TEST_DIR/simplebeampipe2.inp" > run2.log
    "$CCX_C" "$OFFICIAL_TEST_DIR/simplebeampipe3.inp" > run3.log
    "$CCX_C" "$OFFICIAL_TEST_DIR/simplebeampipe5.inp" > run5.log
)
python3 "$SCRIPT_DIR/compare_pipe_examples.py" static simplebeampipe1 \
    "$OFFICIAL_TEST_DIR/simplebeampipe1.dat.ref" \
    "$OUTPUT_DIR/simplebeampipe1.dat"
python3 "$SCRIPT_DIR/compare_pipe_examples.py" static simplebeampipe2 \
    "$OFFICIAL_TEST_DIR/simplebeampipe2.dat.ref" \
    "$OUTPUT_DIR/simplebeampipe2.dat"
python3 "$SCRIPT_DIR/compare_pipe_examples.py" modal simplebeampipe3 \
    "$OFFICIAL_TEST_DIR/simplebeampipe3.dat.ref" \
    "$OUTPUT_DIR/simplebeampipe3.dat"
python3 "$SCRIPT_DIR/compare_section_forces_examples.py" simplebeampipe5 \
    "$OFFICIAL_TEST_DIR/simplebeampipe5.frd.ref" \
    "$OUTPUT_DIR/simplebeampipe5.frd"
