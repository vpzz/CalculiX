#!/bin/sh
# 只读运行官方 truss.inp，在阶段1目录内比较官方参考结果。

set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
OFFICIAL_TEST_DIR="$PROJECT_DIR/../test"
OUTPUT_DIR="$PROJECT_DIR/tests/output/truss"
CCX_C=${CCX_C:-"$PROJECT_DIR/ccx_c"}

rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"

(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/truss.inp" > run.log
)

python3 "$SCRIPT_DIR/compare_truss.py" "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段142：CPE8 + T2D2 混合官方算例（按旧 3D 展开节点 xy 聚合比较）。
OUTPUT_DIR="$PROJECT_DIR/tests/output/truss/oneeltruss"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/oneeltruss.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_oneeltruss.py" \
    "$OFFICIAL_TEST_DIR/oneeltruss.frd.ref" "$OUTPUT_DIR/oneeltruss.frd"
