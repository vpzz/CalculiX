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

# 阶段150：多步几何非线性接触延续与 *CHANGE SURFACE BEHAVIOR /
# *CHANGE FRICTION 官方算例。
for CASE in changesurfbeh changefric fricloop; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/nlgeom/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_nlgeom_contact_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段151：多步几何非线性接触 *MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE/ADD
# 与温度/热膨胀官方算例（contact13/contact14/contact2）。
for CASE in contact13 contact14 contact2; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/nlgeom/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_nlgeom_contact_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段154：多步接触静力载荷振幅、*CONTACT PRINT 多步输出与
# *STATIC,SOLVER=ITERATIVE SCALING 官方算例。
for CASE in friction2 friction3; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/nlgeom/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage154_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat"
done

# 阶段155：瞬态耦合温度-位移 *COUPLED TEMPERATURE-DISPLACEMENT、
# 接触间隙导热与机械接触（contact8/contact9）官方算例。
for CASE in contact8 contact9; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/nlgeom/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_coupled_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat"
done

# 阶段162：NLGEOM 与 *EQUATION 组合官方 C3D20R 梁算例。
OUTPUT_DIR="$PROJECT_DIR/tests/output/nlgeom/beamnlmpc"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamnlmpc.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_stage162_examples.py" beamnlmpc \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段163：三维实体 MORTAR 接触官方算例（默认 HARD、LINEAR、摩擦与
# 粗网格接触，含空 DAT 参考与 FRD 接触块比较）。
for CASE in testmortar cubesmortar contact4_mortar \
            hueeber1_mortar hueeber2_mortar hueeber3_mortar \
            hueeber4_mortar; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/nlgeom/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage163_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done
