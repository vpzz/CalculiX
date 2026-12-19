#!/bin/sh
# 只读运行阶段3支持的官方 B31 梁算例，并在新项目目录内比较结果。

set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
OFFICIAL_TEST_DIR="$PROJECT_DIR/../test"
CCX_C=${CCX_C:-"$PROJECT_DIR/ccx_c"}
OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/b31"

rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/b31.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_stage3_examples.py" \
    "$OFFICIAL_TEST_DIR/b31.frd.ref" "$OUTPUT_DIR/b31.frd"

OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/shell1lin"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/shell1lin.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_shell_examples.py" shell1lin \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段79：绑定接触梁算例（节点从面、ADJUST=NO/位置容差、面从面）。
for CASE in beamptied1 beamptied1noadjust beamptied2; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/contact/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_contact_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段128：接触/绑定参考状态与预载扰动频率算例。
for CASE in potied beamptied3 beamptied4 beamptied5 beamptied6 beamptied7; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/contact/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_contact_eigen_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat"
done

# 阶段111/112/116：节点面与实体面面接触官方算例。
for CASE in contact1 contact3 contact6 contact4 contact5 contactenergy plate ring1 ring2; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/contact/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_contact_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段84/90/110：耦合官方算例（*SECTION PRINT 统计块比较）。
for CASE in coupling1 coupling2 coupling6 coupling7 coupling8 coupling9 coupling10 coupling11 coupling12 coupling3 cyl; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/coupling/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_coupling_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段90：独立 *DISTRIBUTING COUPLING/DCOUP3D 官方算例。
for CASE in distcoup distcoup2 distcoupspring; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/coupling/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_dcoup_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段91：B32 线性静力 beamlin（仅位移比较，应力参考为三维展开梁截面分布）。
OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/beamlin"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamlin.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_solid_examples.py" beamlin \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段97：三维实体模态 beamf（特征值表与 FRD 各阶振型）。
OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/beamf"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamf.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_solid_examples.py" beamf \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段152：boxprofile2（B32R BOX 截面静态，空 DAT 与 FRD STRESS）。
OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/boxprofile2"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/boxprofile2.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_stage152_examples.py" boxprofile2 \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段160：柱坐标变换与级联 MPC 官方算例（位移、反力、积分点应力）。
for CASE in segment1 segment2 segmentf segmentm; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/structures/segment/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage160_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done
