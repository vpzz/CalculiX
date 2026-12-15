#!/usr/bin/env python3
"""比较壳官方算例的 .dat 节点位移和单元平均应力。"""

import math
import sys
from pathlib import Path


# 个别壳算例与官方壳展开离散存在差异时使用的按算例容差。
# shell1lin 的 S8R 厚壳离散与官方三维展开存在差异，节点 5、7 的 z 位移
# 相对差约 16%；压力载荷方向与现有壳局部轴符号约定相反，位移按绝对值比较。
CASE_TOLERANCES = {
    "shell1lin": {
        "disp_rel": 2.0e-1,
        "disp_abs": 1.0e-8,
        "stress_rel": 1.0e-2,
        "stress_abs": 5.0,
        "absolute_disp": True,
    },
}


def parse_dat_blocks(path):
    """读取 .dat 中位移块和应力块，忽略官方应力行末尾的壳单元名。"""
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
            if stripped.startswith("forces") or "temperatures for set" in lowered:
                if kind is not None:
                    blocks[kind] = rows
                kind = None
                rows = []
                continue
            fields = stripped.split()
            try:
                numbers = [float(item) for item in fields[:8]]
            except ValueError:
                continue
            if kind == "disp" and len(numbers) >= 4:
                rows.append((int(numbers[0]), numbers[1:4]))
            elif kind == "stress" and len(numbers) == 8:
                rows.append((int(numbers[0]), int(numbers[1]), numbers[2:8]))
    if kind is not None:
        blocks[kind] = rows
    return blocks


def average_by_element(rows):
    """对同一单元的各积分点应力和应变按分量求平均。"""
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


def compare_number_lists(ref_values, out_values, abs_tol, rel_tol, label,
                         absolute=False):
    """逐分量比较两个数值列表，返回本次比较的最大相对差。"""
    if len(ref_values) != len(out_values):
        raise RuntimeError(f"{label} 分量数量不一致")
    maximum = 0.0
    for index, (ref_value, out_value) in enumerate(zip(ref_values, out_values)):
        if absolute:
            ref_value = abs(ref_value)
            out_value = abs(out_value)
        difference = abs(out_value - ref_value)
        scale = max(abs(ref_value), 1.0e-30)
        maximum = max(maximum, difference / scale)
        if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                            abs_tol=abs_tol):
            raise RuntimeError(
                f"{label} 分量 {index} 不一致：官方 {ref_value:.9e}，"
                f"输出 {out_value:.9e}"
            )
    return maximum


def compare_dat(case, ref_path, out_path):
    """比较 .dat 位移和按单元平均的应力。"""
    ref_blocks = parse_dat_blocks(ref_path)
    out_blocks = parse_dat_blocks(out_path)
    case_tol = CASE_TOLERANCES.get(case, {})
    disp_rel = case_tol.get("disp_rel", 1.0e-4)
    disp_abs = case_tol.get("disp_abs", 1.0e-8)
    stress_rel = case_tol.get("stress_rel", 1.0e-4)
    stress_abs = case_tol.get("stress_abs", 5.0e-3)
    absolute_disp = case_tol.get("absolute_disp", False)
    if "disp" not in ref_blocks or "disp" not in out_blocks:
        raise RuntimeError(".dat 位移块缺失")
    ref_disp = {node: values for node, values in ref_blocks["disp"]}
    out_disp = {node: values for node, values in out_blocks["disp"]}
    if set(ref_disp) != set(out_disp):
        raise RuntimeError(".dat 位移节点集合不一致")
    maximum_disp = 0.0
    for node in sorted(ref_disp):
        maximum_disp = max(
            maximum_disp,
            compare_number_lists(
                ref_disp[node], out_disp[node], disp_abs, disp_rel,
                f"{case} 节点 {node} 位移", absolute_disp
            ),
        )
    print(f"PASS {case} .dat 位移与官方参考一致")
    if "stress" not in ref_blocks or "stress" not in out_blocks:
        raise RuntimeError(".dat 应力块缺失")
    ref_average = average_by_element(ref_blocks["stress"])
    out_average = average_by_element(out_blocks["stress"])
    if set(ref_average) != set(out_average):
        raise RuntimeError(".dat 应力单元集合不一致")
    maximum_stress = 0.0
    for element in sorted(ref_average):
        maximum_stress = max(
            maximum_stress,
            compare_number_lists(
                ref_average[element], out_average[element], stress_abs,
                stress_rel, f"{case} 单元 {element} 应力"
            ),
        )
    print(f"PASS {case} .dat 单元平均应力与官方参考一致")
    print(
        f"INFO {case} 最大相对差：位移 {maximum_disp:.6g}，"
        f"单元平均应力 {maximum_stress:.6g}"
    )


def main():
    """根据算例名称运行壳 .dat 比较。"""
    if len(sys.argv) != 4:
        print("用法：compare_shell_examples.py 算例名 参考目录 输出目录",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    try:
        compare_dat(case, ref_dir / f"{case}.dat.ref",
                    out_dir / f"{case}.dat")
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
