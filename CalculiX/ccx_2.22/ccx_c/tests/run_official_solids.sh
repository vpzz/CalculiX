#!/bin/sh
# 只读运行阶段2支持的官方实体算例，并在新项目目录内比较结果。

set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
OFFICIAL_TEST_DIR="$PROJECT_DIR/../test"
CCX_C=${CCX_C:-"$PROJECT_DIR/ccx_c"}

for CASE in planestrain planestrain2 planestress planestress2 planestress4 beam8p beam10p beam20p beamd beamnlp beam8p_mpc beamog beamt beamt2 beamt3 beamt4 beam8t achtelc achteld achtelg achtelp axial beamd3 ax6 aniso beampo1 beampo2 beampo3 beampo4 beampo5 beampo6 beamhf mass1 mass3 beamp beam20t beamd2 beamnh axiplane beamp1rotate beamidset beamp2stage beampdepmpc dloadlin20f dloadlinI mpcforce oneel solidshell1 beamprot disk2 gap2 mohr1 mohr2 beamrb beamrb2; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_solid_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

for CASE in pret1 pret2 pret3 pret4 pret5 pret6; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_pretension_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/beamprb"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamprb.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_rigidbody_examples.py" \
    "$OFFICIAL_TEST_DIR/beamprb.frd.ref" "$OUTPUT_DIR/beamprb.frd"

for CASE in beamcr; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_visco_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

for CASE in anipla anipla2 anipla3 anipla4; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_anipla_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段134：两步线性静力与 *CHANGE SOLID SECTION 官方算例。
OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/changesolidsection"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/changesolidsection.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_static_multistep_examples.py" changesolidsection \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段137：初始塑性应变与 *INITIAL STRAIN INCREASE 官方算例。
for CASE in inistrain inistrain2; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_initial_strain_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段140：*MPC 几何约束 BEAM/STRAIGHT/PLANE 官方算例。
for CASE in beammpc beamstraight beamplane; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_solid_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段141：*MPC 平均转动约束 MEANROT 官方算例（线性/NLGEOM/FIELD 控制）。
for CASE in beammrlin beammr beammrco; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_solid_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段145：两步几何非线性静力延续与 *MPC,DIST 官方算例。
OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/dist"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/dist.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_solid_examples.py" dist \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段146：两步几何非线性静力 *MODEL CHANGE,TYPE=ELEMENT 元素移除与
# ADD=WITH STRAIN 重新激活官方算例。
OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/modelchel"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/modelchel.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_solid_examples.py" modelchel \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段147：三步几何非线性静力延续与元素应力-free 重新激活官方算例。
OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/modelchel2"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/modelchel2.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_solid_examples.py" modelchel2 \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段148：五步几何非线性静力延续、MECHSTRAINTORESIDUAL 与
# *BOUNDARY,FIXED/OP=NEW 官方算例。
OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/modelchel3"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/modelchel3.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_solid_examples.py" modelchel3 \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段149：*INITIAL CONDITIONS,TYPE=STRESS 显式初始残余应力官方算例。
OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/resstress1"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/resstress1.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_solid_examples.py" resstress1 \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段156：静态+耦合稳态两步混合序列官方算例 beamt6。
OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/beamt6"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamt6.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_stage156_examples.py" beamt6 \
    "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"

# 阶段161：大批剩余可运行官方静态算例（FRD 应变、面面接触、NLGEOM 梁）。
for CASE in largerot1 largerot3 punch1 punch2 beamnld; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage161_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段162：*STATIC,SOLVER=ITERATIVE CHOLESKY/SCALING 官方 C3D20R 梁算例。
for CASE in beampic beampis; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/solids/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage162_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done
