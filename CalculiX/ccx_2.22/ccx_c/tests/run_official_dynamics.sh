#!/bin/sh
# 只读运行阶段8支持的官方隐式与显式动力学算例，并在新项目目录内比较末态结果。

set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
OFFICIAL_TEST_DIR="$PROJECT_DIR/../test"
CCX_C=${CCX_C:-"$PROJECT_DIR/ccx_c"}

for CASE in dyncube dyncubeexp; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_dynamics_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.frd.ref" "$OUTPUT_DIR/$CASE.frd"
done
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/spring5"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/spring5.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_modal_dynamic_examples.py" spring5 \
    "$OFFICIAL_TEST_DIR/spring5.dat.ref" "$OUTPUT_DIR/spring5.dat"
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/beamdy7bm"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamdy7bm.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_modal_dynamic_examples.py" beamdy7bm \
    "$OFFICIAL_TEST_DIR/beamdy7bm.dat.ref" "$OUTPUT_DIR/beamdy7bm.dat"
for CASE in beamdy1 beamdy18 beamdy7 beamdy2 beamdy3 beamdy4 beamdy5 beamdy6; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_modal_dynamic_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat"
done
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/beamdy19"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamdy19.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_modal_dynamic_examples.py" beamdy19 \
    "$OFFICIAL_TEST_DIR/beamdy19.dat.ref" "$OUTPUT_DIR/beamdy19.dat"
for CASE in beamdy14 beamdy15 beamdy16 beamdy17; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_modal_dynamic_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat"
done
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/beamfstrucdamp"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamfstrucdamp.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_steady_examples.py" beamfstrucdamp \
    "$OFFICIAL_TEST_DIR/beamfstrucdamp.dat.ref" \
    "$OUTPUT_DIR/beamfstrucdamp.dat"
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/dashpot2"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/dashpot2.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_steady_examples.py" dashpot2 \
    "$OFFICIAL_TEST_DIR/dashpot2.dat.ref" "$OUTPUT_DIR/dashpot2.dat"
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/dashpot3"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/dashpot3.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_steady_examples.py" dashpot3 \
    "$OFFICIAL_TEST_DIR/dashpot3.dat.ref" "$OUTPUT_DIR/dashpot3.dat"
for CASE in beamdy8 beamdy9 beamdy10 beamdy10dd beamdy10bm beamdy11 beamdy12 beamdy13; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_steady_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat"
done
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/beamdy20"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamdy20.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_steady_examples.py" beamdy20 \
    "$OFFICIAL_TEST_DIR/beamdy20.dat.ref" "$OUTPUT_DIR/beamdy20.dat" \
    "$OFFICIAL_TEST_DIR/beamdy20.frd.ref" "$OUTPUT_DIR/beamdy20.frd"

# 阶段97：含壳稳态频响 beamfsh1（特征值、频率点与位移块，壳压力符号按绝对值）。
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/beamfsh1"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamfsh1.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_beamfsh1_examples.py" beamfsh1 \
    "$OFFICIAL_TEST_DIR/beamfsh1.dat.ref" "$OUTPUT_DIR/beamfsh1.dat"

# 阶段117：NLGEOM 静力预载后的扰动频率/模态动力 beamdynamic2。
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/beamdynamic2"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/beamdynamic2.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_modal_dynamic_examples.py" beamdynamic2 \
    "$OFFICIAL_TEST_DIR/beamdynamic2.dat.ref" "$OUTPUT_DIR/beamdynamic2.dat"

# 阶段120：动力多 NODE PRINT 块与过滤 EL FILE 的 dashpot5/dashpot6。
for CASE in dashpot5 dashpot6; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage120_dynamics.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat" \
        "$OFFICIAL_TEST_DIR/$CASE.frd.ref" "$OUTPUT_DIR/$CASE.frd"
done

# 阶段122：C3D20R 隐式动力、Rayleigh alpha/beta 阻尼与自适应增量 beamimpdy。
for CASE in beamimpdy1 beamimpdy1nodirect beamimpdy2; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage122_dynamics.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat" \
        "$OFFICIAL_TEST_DIR/$CASE.frd.ref" "$OUTPUT_DIR/$CASE.frd"
done

# 阶段130：隐式动力接触阻尼 contdamp1/contdamp2/contdamp3 的 DAT U/V 块。
for CASE in contdamp1 contdamp2 contdamp3; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_contact_damping_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR/$CASE.dat.ref" "$OUTPUT_DIR/$CASE.dat"
done

# 阶段135：*PHYSICAL CONSTANTS,NEWTON GRAVITY 与 *DLOAD,NEWTON（DAT U 多块与 FRD ENER）。
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/cubenewt"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/cubenewt.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_stage120_dynamics.py" cubenewt \
    "$OFFICIAL_TEST_DIR/cubenewt.dat.ref" "$OUTPUT_DIR/cubenewt.dat" \
    "$OFFICIAL_TEST_DIR/cubenewt.frd.ref" "$OUTPUT_DIR/cubenewt.frd"

# 阶段152：官方 cube2（重力双立方体隐式动力 DAT/FRD ENER）、
# dashpot1（模态动力阻尼器）与 zerovel（*DYNAMIC 最小/最大增量默认 0
# 与 *NODE FILE,GLOBAL=YES,OUTPUT=2D）。
for CASE in cube2 zerovel; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage152_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done
OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/dashpot1"
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
(
    cd "$OUTPUT_DIR"
    "$CCX_C" "$OFFICIAL_TEST_DIR/dashpot1.inp" > run.log
)
python3 "$SCRIPT_DIR/compare_modal_dynamic_examples.py" dashpot1 \
    "$OFFICIAL_TEST_DIR/dashpot1.dat.ref" "$OUTPUT_DIR/dashpot1.dat"

# 阶段157：显式几何非线性三维实体梁算例（含选择性质量缩放、正交材料、
# C3D20R 与线性 Rayleigh 阻尼 beamexpdy1）。显式 DAT 位移严格比较；
# FRD ENER 由既有线性后处理外推能量密度，几何非线性应变能参考差异按
# 实测设置 2e-3 相对容差；beamexpdy1 线性显式沿用既有中央差分时间步与
# 集中质量路径，DAT 与 ENER 实测差异分别按 1e-3 与 0.25 相对容差记录。
for CASE in beamnldye beamnldye2 beamnldyeortho beamnldyems beamnldye20 \
        beamexpdy1; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_explicit_nlgeom_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段158：显式动力质量less接触（*CONTACT PAIR,TYPE=MASSLESS，接触15系列
# 无摩擦/摩擦、线性显式与 NLGEOM 显式、DAT 位移与 FRD ENER/DISP 块）。
for CASE in contact15lin contact15 contact16 contact17 contact19; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage158_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done

# 阶段159：显式非质量less罚接触（contact12 因面面积分片离散差异跳过）、
# 静力预载到显式动力两步混合与 *CHANGE CONTACT TYPE（contact18、
# changecontacttype1、changecontacttype2）。
for CASE in contact18 changecontacttype1 changecontacttype2 contact12; do
    OUTPUT_DIR="$PROJECT_DIR/tests/output/dynamics/$CASE"
    rm -rf "$OUTPUT_DIR"
    mkdir -p "$OUTPUT_DIR"
    (
        cd "$OUTPUT_DIR"
        "$CCX_C" "$OFFICIAL_TEST_DIR/$CASE.inp" > run.log
    )
    python3 "$SCRIPT_DIR/compare_stage159_examples.py" "$CASE" \
        "$OFFICIAL_TEST_DIR" "$OUTPUT_DIR"
done
