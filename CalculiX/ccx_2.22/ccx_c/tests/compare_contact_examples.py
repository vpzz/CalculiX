#!/usr/bin/env python3
"""比较绑定接触官方算例的 .dat 节点位移和单元平均应力。"""

import math
import sys
from pathlib import Path


# 绑定接触在实现中按罚函数近似，使用默认绑定罚刚度时位移与官方精确
# 绑定 MPC 参考存在约 1e-7 量级的绝对差（小分量约 1e-8、显著分量相对差
# 约 1e-6）。位移容差采用 rel 1e-4 / abs 1e-7；应力按单元平均后使用
# 既有实体比较默认容差 rel 1e-4 / abs 5e-3。
DISP_REL_TOL = 1.0e-4
DISP_ABS_TOL = 1.0e-7
STRESS_REL_TOL = 1.0e-4
STRESS_ABS_TOL = 5.0e-3
SIGNIFICANT_DISP = 1.0e-3
SIGNIFICANT_STRESS = 5.0e-3


def parse_dat_blocks(path):
    """读取 .dat 位移块与应力块，兼容参考无列标题和输出带 node 标题格式。"""
    blocks = {}
    kind = None
    rows = []
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for line in handle:
            stripped = line.strip()
            if not stripped:
                continue
            lowered = line.lower()
            if "displacements (" in lowered:
                if kind is not None:
                    blocks[kind] = rows
                kind = "disp"
                rows = []
                continue
            if "stresses (" in lowered:
                if kind is not None:
                    blocks[kind] = rows
                kind = "stress"
                rows = []
                continue
            if stripped.startswith("forces") or "rotations (" in lowered or \
                    "strains (" in lowered:
                if kind is not None:
                    blocks[kind] = rows
                kind = None
                rows = []
                continue
            fields = stripped.split()
            try:
                numbers = [float(item) for item in fields]
            except ValueError:
                # 当前输出位移块含 "node vx vy vz" 列标题行，跳过非数值行。
                continue
            if kind == "disp" and len(numbers) == 4:
                rows.append((int(numbers[0]), numbers[1:4]))
            elif kind == "stress" and len(numbers) == 8:
                rows.append((int(numbers[0]), int(numbers[1]),
                             numbers[2:8]))
    if kind is not None:
        blocks[kind] = rows
    return blocks


def average_by_element(rows):
    """对同一单元的积分点应力按分量求平均，避免积分点排列差异影响比较。"""
    grouped = {}
    for element, _point, values in rows:
        grouped.setdefault(element, []).append(values)
    averaged = {}
    for element, samples in grouped.items():
        averaged[element] = [
            sum(sample[index] for sample in samples) / len(samples)
            for index in range(6)
        ]
    return averaged


def compare_values(ref_values, out_values, abs_tol, rel_tol, significant,
                   label):
    """逐分量比较两个数值列表，返回最大绝对差和显著值最大相对差。"""
    if len(ref_values) != len(out_values):
        raise RuntimeError(f"{label} 分量数量不一致")
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref_value, out_value) in enumerate(zip(ref_values,
                                                       out_values)):
        if not (math.isfinite(ref_value) and math.isfinite(out_value)):
            raise RuntimeError(
                f"{label} 分量 {index} 含非有限值：官方 {ref_value}，"
                f"输出 {out_value}"
            )
        difference = abs(out_value - ref_value)
        if difference > max_abs:
            max_abs = difference
        if abs(ref_value) > significant:
            relative = difference / abs(ref_value)
            if relative > max_rel:
                max_rel = relative
        if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                            abs_tol=abs_tol):
            raise RuntimeError(
                f"{label} 分量 {index} 不一致：官方 {ref_value:.9e}，"
                f"输出 {out_value:.9e}"
            )
    return max_abs, max_rel


def compare_case(case, ref_path, out_path):
    """比较一个算例的 .dat 位移块和单元平均应力块并写出 PASS 行。"""
    if not ref_path.exists():
        raise RuntimeError(f"官方参考文件不存在：{ref_path}")
    if not out_path.exists():
        raise RuntimeError(f"输出文件不存在：{out_path}")
    ref_blocks = parse_dat_blocks(ref_path)
    out_blocks = parse_dat_blocks(out_path)
    if "disp" not in ref_blocks or "disp" not in out_blocks:
        raise RuntimeError(".dat 位移块缺失")
    ref_disp = {node: values for node, values in ref_blocks["disp"]}
    out_disp = {node: values for node, values in out_blocks["disp"]}
    if set(ref_disp) != set(out_disp):
        raise RuntimeError(".dat 位移节点集合不一致")
    max_abs = 0.0
    max_rel = 0.0
    for node in sorted(ref_disp):
        abs_diff, rel_diff = compare_values(
            ref_disp[node], out_disp[node], DISP_ABS_TOL, DISP_REL_TOL,
            SIGNIFICANT_DISP, f"{case} 节点 {node} 位移")
        max_abs = max(max_abs, abs_diff)
        max_rel = max(max_rel, rel_diff)
    print(f"PASS {case} .dat 位移与官方参考一致："
          f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}")

    if "stress" not in ref_blocks or "stress" not in out_blocks:
        raise RuntimeError(".dat 应力块缺失")
    ref_average = average_by_element(ref_blocks["stress"])
    out_average = average_by_element(out_blocks["stress"])
    if set(ref_average) != set(out_average):
        raise RuntimeError(".dat 应力单元集合不一致")
    max_abs = 0.0
    max_rel = 0.0
    for element in sorted(ref_average):
        abs_diff, rel_diff = compare_values(
            ref_average[element], out_average[element], STRESS_ABS_TOL,
            STRESS_REL_TOL, SIGNIFICANT_STRESS,
            f"{case} 单元 {element} 单元平均应力")
        max_abs = max(max_abs, abs_diff)
        max_rel = max(max_rel, rel_diff)
    print(f"PASS {case} .dat 单元平均应力与官方参考一致："
          f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}")


def main():
    """命令行入口：算例名、参考目录、输出目录。"""
    if len(sys.argv) != 4:
        print("用法：compare_contact_examples.py 算例名 参考目录 输出目录",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    try:
        compare_case(case, ref_dir / f"{case}.dat.ref",
                     out_dir / f"{case}.dat")
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
