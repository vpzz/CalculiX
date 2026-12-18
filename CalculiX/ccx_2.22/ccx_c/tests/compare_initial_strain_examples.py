#!/usr/bin/env python3
"""比较初始塑性应变官方算例 .dat 中各分析步/单元/积分点应力块。"""

import math
import sys
from pathlib import Path


def parse_stress_steps(path):
    """解析 S T E P 标题下的 stresses 积分点行，返回 {步号: [(单元, 点, 值)]}。"""
    steps = {}
    current_step = None
    in_stress = False
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            line = raw.strip()
            if not line:
                continue
            if "S T E P" in raw:
                try:
                    current_step = int(line.split()[-1])
                except (ValueError, IndexError):
                    current_step = None
                in_stress = False
                continue
            if "stresses (" in line.lower():
                in_stress = current_step is not None
                if in_stress:
                    steps.setdefault(current_step, [])
                continue
            if not in_stress:
                continue
            fields = line.split()
            if len(fields) != 8:
                in_stress = False
                continue
            try:
                element = int(fields[0])
                point = int(fields[1])
                values = [float(item) for item in fields[2:]]
            except ValueError:
                in_stress = False
                continue
            steps[current_step].append((element, point, values))
    return steps


def group_by_element(rows):
    """按单元号分组应力积分点行。"""
    grouped = {}
    for element, point, values in rows:
        grouped.setdefault(element, []).append((point, values))
    return grouped


def compare_case(case, ref_dir, out_dir):
    """比较参考与输出 .dat 各步应力块，积分点按数值最近匹配处理点序差异。"""
    ref_path = ref_dir / f"{case}.dat.ref"
    out_path = out_dir / f"{case}.dat"
    ref_steps = parse_stress_steps(ref_path)
    out_steps = parse_stress_steps(out_path)
    if not ref_steps:
        raise RuntimeError(f"{case} 官方参考缺少 stresses 块")
    abs_tol = 1.0e-8 if case == "inistrain" else 1.0e-4
    rel_tol = 1.0e-4
    max_abs = 0.0
    max_rel = 0.0
    for step in sorted(ref_steps):
        if step not in out_steps:
            raise RuntimeError(f"{case} 输出缺少第 {step} 步应力块")
        ref_elements = group_by_element(ref_steps[step])
        out_elements = group_by_element(out_steps[step])
        if set(ref_elements) != set(out_elements):
            raise RuntimeError(
                f"{case} 第 {step} 步应力单元集合不一致："
                f"官方 {sorted(ref_elements)}，输出 {sorted(out_elements)}")
        for element in sorted(ref_elements):
            ref_rows = ref_elements[element]
            out_rows = out_elements[element]
            if len(ref_rows) != len(out_rows):
                raise RuntimeError(
                    f"{case} 第 {step} 步单元 {element} 积分点数量不一致："
                    f"官方 {len(ref_rows)}，输出 {len(out_rows)}")
            unused = list(range(len(out_rows)))
            for ref_point, ref_values in ref_rows:
                best_index = None
                best_diff = None
                for index in unused:
                    out_point, out_values = out_rows[index]
                    diff = max(abs(a - b) for a, b in
                               zip(ref_values, out_values))
                    if best_diff is None or diff < best_diff:
                        best_diff = diff
                        best_index = index
                out_point, out_values = out_rows[best_index]
                unused.remove(best_index)
                for ref_value, out_value in zip(ref_values, out_values):
                    if not math.isclose(out_value, ref_value,
                                        rel_tol=rel_tol, abs_tol=abs_tol):
                        raise RuntimeError(
                            f"{case} 第 {step} 步单元 {element} 积分点 "
                            f"{ref_point}->{out_point} 应力不一致："
                            f"官方 {ref_value:.9e}，输出 {out_value:.9e}")
                    diff = abs(out_value - ref_value)
                    max_abs = max(max_abs, diff)
                    if abs(ref_value) > abs_tol:
                        max_rel = max(max_rel, diff / abs(ref_value))
    print(f"PASS {case} .dat 两步/单步应力与官方参考一致："
          f"最大绝对差 {max_abs:.3e}，显著值最大相对差 {max_rel:.3e}")


def main():
    """按命令行给出的算例名、参考目录和输出目录执行比较。"""
    if len(sys.argv) != 4:
        print("用法：compare_initial_strain_examples.py 算例名 参考目录 输出目录",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    try:
        compare_case(case, ref_dir, out_dir)
    except (OSError, RuntimeError, ValueError, IndexError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
