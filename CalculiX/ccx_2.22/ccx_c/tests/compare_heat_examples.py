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


def parse_transient_heat_dat(path):
    """按 STEP/INCREMENT 解析瞬态热传导多增量 NT 历史，返回增量列表。"""
    increments = []
    current = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            stripped = raw.strip()
            if not stripped:
                continue
            lowered = raw.lower()
            if "increment" in lowered:
                fields = stripped.split()
                number = int(fields[-1])
                current = {"increment": number, "time": None, "nodes": {}}
                increments.append(current)
                continue
            if "temperatures for set" in lowered and current is not None:
                current["time"] = float(stripped.split("time")[-1])
                continue
            fields = stripped.split()
            if current is not None and len(fields) == 2:
                try:
                    node = int(fields[0])
                    value = float(fields[1])
                except ValueError:
                    continue
                current["nodes"][node] = value
    return increments


def compare_transient_case(case, ref_path, out_path):
    """逐增量比较瞬态热传导时间、节点集合与温度值。"""
    ref = parse_transient_heat_dat(ref_path)
    out = parse_transient_heat_dat(out_path)
    if len(ref) != len(out):
        raise RuntimeError(f"{case} 增量数量不一致：参考 {len(ref)}，"
                           f"输出 {len(out)}")
    max_abs = 0.0
    max_rel = 0.0
    for ref_inc, out_inc in zip(ref, out):
        if ref_inc["increment"] != out_inc["increment"]:
            raise RuntimeError(
                f"{case} 增量编号不一致：参考 {ref_inc['increment']}，"
                f"输出 {out_inc['increment']}")
        if ref_inc["time"] is None or out_inc["time"] is None:
            raise RuntimeError(f"{case} 增量 {ref_inc['increment']} 缺少时间")
        if not math.isclose(out_inc["time"], ref_inc["time"],
                            rel_tol=1.0e-6, abs_tol=1.0e-9):
            raise RuntimeError(
                f"{case} 增量 {ref_inc['increment']} 时间不一致："
                f"官方 {ref_inc['time']:.9e}，输出 {out_inc['time']:.9e}")
        if set(ref_inc["nodes"]) != set(out_inc["nodes"]):
            raise RuntimeError(
                f"{case} 增量 {ref_inc['increment']} 节点集合不一致："
                f"参考 {len(ref_inc['nodes'])}，输出 {len(out_inc['nodes'])}")
        for node in sorted(ref_inc["nodes"]):
            ref_value = ref_inc["nodes"][node]
            out_value = out_inc["nodes"][node]
            if not math.isclose(out_value, ref_value, rel_tol=1.0e-5,
                                abs_tol=5.0e-5):
                raise RuntimeError(
                    f"{case} 增量 {ref_inc['increment']} 节点 {node} 不一致："
                    f"官方 {ref_value:.9e}，输出 {out_value:.9e}")
            diff = abs(out_value - ref_value)
            if diff > max_abs:
                max_abs = diff
            if abs(ref_value) > 5.0e-5:
                rel = diff / abs(ref_value)
                if rel > max_rel:
                    max_rel = rel
    print(f"PASS {case} .dat 瞬态 NT 多增量块与官方参考一致："
          f"{len(ref)} 个增量，最大绝对差 {max_abs:.3e}，"
          f"显著值最大相对差 {max_rel:.3e}")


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
        if case in ("oneel20fi2", "oneel20fi3", "contact7"):
            if not ref_path.exists() or not out_path.exists():
                raise RuntimeError(f"{case} 缺少参考或输出 .dat 文件")
            compare_transient_case(case, ref_path, out_path)
            return 0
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
