#!/usr/bin/env python3
"""比较稳态热传导官方算例的温度、节点热生成与积分点热流 DAT 块。"""

import math
import sys
from pathlib import Path


def parse_heat_dat(path):
    """按标题块读取温度、热生成和热流数据，返回三类映射表。"""
    blocks = {"temp": {}, "rfl": {}, "hfl": {}}
    kind = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            stripped = raw.strip()
            if not stripped:
                continue
            lowered = raw.lower()
            if "temperatures for set" in lowered:
                kind = "temp"
                continue
            if "heat generation for set" in lowered:
                kind = "rfl"
                continue
            if "heat flux (elem, integ.pnt." in lowered:
                kind = "hfl"
                continue
            if "for set" in lowered or "s t e p" in lowered or \
                    "increment" in lowered:
                kind = None
                continue
            if kind is None:
                continue
            fields = stripped.split()
            try:
                numbers = [float(item) for item in fields]
            except ValueError:
                continue
            if kind in ("temp", "rfl") and len(numbers) == 2:
                blocks[kind][int(numbers[0])] = numbers[1:]
            elif kind == "hfl" and len(numbers) == 5:
                blocks[kind][(int(numbers[0]), int(numbers[1]))] = \
                    numbers[2:5]
    return blocks


def average_hfl_by_element(hfl_map):
    """按单元对所有积分点热流分量取算术平均，用于不同积分点数参考比较。"""
    collected = {}
    for (element, _point), values in hfl_map.items():
        collected.setdefault(element, []).append(values)
    averaged = {}
    for element, rows in collected.items():
        averaged[element] = [
            sum(row[component] for row in rows) / len(rows)
            for component in range(3)
        ]
    return averaged


def compare_block(case, label, ref_map, out_map, abs_tol, rel_tol):
    """逐键逐分量比较数值映射，并报告最大绝对差和显著相对差。"""
    if set(ref_map) != set(out_map):
        raise RuntimeError(f"{case} {label}条目集合不一致："
                           f"参考 {len(ref_map)}，输出 {len(out_map)}")
    max_abs = 0.0
    max_rel = 0.0
    for key in sorted(ref_map):
        ref_values = ref_map[key]
        out_values = out_map[key]
        if len(ref_values) != len(out_values):
            raise RuntimeError(f"{case} {label} {key} 分量数量不一致")
        for index, (ref_value, out_value) in enumerate(
                zip(ref_values, out_values)):
            if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                                abs_tol=abs_tol):
                raise RuntimeError(
                    f"{case} {label} {key} 分量 {index} 不一致："
                    f"官方 {ref_value:.9e}，输出 {out_value:.9e}"
                )
            diff = abs(out_value - ref_value)
            if diff > max_abs:
                max_abs = diff
            if abs(ref_value) > abs_tol:
                rel = diff / abs(ref_value)
                if rel > max_rel:
                    max_rel = rel
    print(f"PASS {case} .dat {label}块与官方参考一致："
          f"最大绝对差 {max_abs:.3e}，显著值最大相对差 {max_rel:.3e}")


def main():
    """根据算例名称比较稳态热传导 .dat 三个输出块。"""
    if len(sys.argv) != 4:
        print("用法：compare_heat_examples.py 算例名 参考目录 输出目录",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    ref_path = ref_dir / f"{case}.dat.ref"
    out_path = out_dir / f"{case}.dat"
    try:
        ref_blocks = parse_heat_dat(ref_path)
        out_blocks = parse_heat_dat(out_path)
        if case == "ax6ht":
            if not ref_blocks["hfl"]:
                raise RuntimeError(f"{case} 参考 .dat 缺少热流块")
            if not out_blocks["hfl"]:
                raise RuntimeError(f"{case} 输出 .dat 缺少热流块")
            compare_block(case, "单元平均积分点热流 HFL",
                          average_hfl_by_element(ref_blocks["hfl"]),
                          average_hfl_by_element(out_blocks["hfl"]),
                          1.0e-8, 1.0e-4)
        else:
            if not all(ref_blocks[kind]
                       for kind in ("temp", "rfl", "hfl")):
                raise RuntimeError(
                    f"{case} 参考 .dat 缺少温度、热生成或热流块")
            if not all(out_blocks[kind]
                       for kind in ("temp", "rfl", "hfl")):
                raise RuntimeError(
                    f"{case} 输出 .dat 缺少温度、热生成或热流块")
            compare_block(case, "温度 NT", ref_blocks["temp"],
                          out_blocks["temp"], 1.0e-8, 1.0e-4)
            compare_block(case, "节点热生成 RFL", ref_blocks["rfl"],
                          out_blocks["rfl"], 1.0e-8, 1.0e-4)
            compare_block(case, "积分点热流 HFL", ref_blocks["hfl"],
                          out_blocks["hfl"], 1.0e-8, 1.0e-4)
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
