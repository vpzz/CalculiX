#!/usr/bin/env python3
"""比较阶段1结果与官方 truss 基准的物理量。"""

import math
import sys
from pathlib import Path


FRD_RESULT_COMPONENTS = {"DISP": 3, "FORC": 3, "STRESS": 6}


def parse_dat_stress(path):
    """读取 .dat 中单元积分点应力并按单元号分组。"""
    rows = {}
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for line in handle:
            fields = line.split()
            if len(fields) != 8:
                continue
            try:
                element = int(fields[0])
                int(fields[1])
                values = [float(item) for item in fields[2:]]
            except ValueError:
                continue
            rows.setdefault(element, []).append(values)
    return rows


def parse_frd(path):
    """按 FRD 固定列宽读取节点坐标以及 DISP、FORC、STRESS 结果块。"""
    nodes = {}
    results = {}
    mode = None
    current = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            line = raw.rstrip("\n")
            if line.startswith("    2C"):
                mode = "mesh"
                current = None
                continue
            if line.startswith("    3C"):
                mode = "elements"
                current = None
                continue
            if line.startswith(" -4"):
                fields = line.split()
                if len(fields) >= 2 and fields[1] in FRD_RESULT_COMPONENTS:
                    mode = fields[1]
                    current = results.setdefault(mode, {})
                else:
                    mode = None
                    current = None
                continue
            if line.startswith(" -3"):
                mode = None
                current = None
                continue
            if not line.startswith(" -1"):
                continue
            try:
                node_id = int(line[3:13])
            except ValueError:
                continue
            if mode == "mesh":
                try:
                    nodes[node_id] = [
                        float(line[13 + 12 * index:25 + 12 * index])
                        for index in range(3)
                    ]
                except ValueError:
                    continue
            elif current is not None and mode in FRD_RESULT_COMPONENTS:
                count = FRD_RESULT_COMPONENTS[mode]
                try:
                    current[node_id] = [
                        float(line[13 + 12 * index:25 + 12 * index])
                        for index in range(count)
                    ]
                except ValueError:
                    continue
    return nodes, results


def average_rows(rows):
    """对同一单元的多行结果逐分量取平均。"""
    count = len(rows)
    return [
        sum(row[index] for row in rows) / count
        for index in range(len(rows[0]))
    ]


def close_enough(left, right, abs_tol, rel_tol):
    """按绝对和相对容差比较两个浮点数。"""
    return math.isclose(left, right, rel_tol=rel_tol, abs_tol=abs_tol)


def aggregate_near(nodes, results, origin, radius=0.25):
    """汇总官方扩张网格中靠近原始节点的所有结果，还原原始节点物理量。"""
    selected = []
    for node_id, xyz in nodes.items():
        if all(abs(xyz[index] - origin[index]) <= radius for index in range(3)):
            if node_id not in results:
                raise RuntimeError(f"节点 {node_id} 缺少结果")
            selected.append(results[node_id])
    if not selected:
        raise RuntimeError(f"原始节点 {origin} 附近没有官方结果")
    component_count = len(selected[0])
    return [
        sum(row[index] for row in selected) / len(selected)
        for index in range(component_count)
    ]


def compare_dat(ref_path, out_path):
    """比较本程序与官方基准的单元应力平均量。"""
    ref_rows = parse_dat_stress(ref_path)
    out_rows = parse_dat_stress(out_path)
    if not ref_rows:
        raise RuntimeError("官方 .dat 中没有应力数据")
    if set(ref_rows) != set(out_rows):
        raise RuntimeError(
            f".dat 单元集合不一致：官方 {sorted(ref_rows)}，输出 {sorted(out_rows)}"
        )
    for element in sorted(ref_rows):
        ref_values = average_rows(ref_rows[element])
        out_values = average_rows(out_rows[element])
        if len(ref_values) != len(out_values):
            raise RuntimeError(f"单元 {element} 应力分量数量不一致")
        for index, (ref_value, out_value) in enumerate(zip(ref_values, out_values)):
            if not close_enough(out_value, ref_value, abs_tol=2.0e-5, rel_tol=1.0e-5):
                raise RuntimeError(
                    f"单元 {element} 应力分量 {index} 不一致："
                    f"官方 {ref_value:.9e}，输出 {out_value:.9e}"
                )
    print("PASS dat 单元应力与官方参考一致")


def compare_frd(ref_path, out_path):
    """比较原始节点位移和节点平均应力与官方扩张网格聚合结果。"""
    ref_nodes, ref_results = parse_frd(ref_path)
    out_nodes, out_results = parse_frd(out_path)
    originals = {
        1: (0.0, 0.0, 0.0),
        2: (5.0, 0.0, 5.0),
        3: (0.0, 0.0, 10.0),
    }
    if "DISP" not in out_results or "STRESS" not in out_results:
        raise RuntimeError("输出 .frd 缺少 DISP 或 STRESS 结果块")
    for node_id, origin in originals.items():
        if node_id not in out_nodes or node_id not in out_results["DISP"]:
            raise RuntimeError(f"输出 .frd 缺少节点 {node_id} 位移")
        for index, (coord, expected) in enumerate(zip(out_nodes[node_id], origin)):
            if not close_enough(coord, expected, abs_tol=1.0e-9, rel_tol=0.0):
                raise RuntimeError(
                    f"输出节点 {node_id} 坐标分量 {index} 错误：{coord}"
                )

    for result_name, abs_tol, rel_tol in (("DISP", 1.0e-8, 1.0e-4),
                                           ("STRESS", 5.0e-3, 1.0e-3)):
        ref_block = ref_results.get(result_name)
        out_block = out_results.get(result_name)
        if ref_block is None:
            raise RuntimeError(f"官方 .frd 缺少 {result_name} 结果块")
        for node_id, origin in originals.items():
            expected = aggregate_near(ref_nodes, ref_block, origin)
            actual = out_block[node_id]
            if len(expected) != len(actual):
                raise RuntimeError(
                    f"{result_name} 节点 {node_id} 分量数量不一致"
                )
            for index, (ref_value, out_value) in enumerate(zip(expected, actual)):
                if not close_enough(out_value, ref_value, abs_tol=abs_tol,
                                    rel_tol=rel_tol):
                    raise RuntimeError(
                        f"{result_name} 节点 {node_id} 分量 {index} 不一致："
                        f"官方聚合 {ref_value:.9e}，输出 {out_value:.9e}"
                    )
    print("PASS frd 原始节点位移与官方参考聚合值一致")
    print("PASS frd 原始节点应力与官方参考聚合值一致")


def main():
    """执行官方 truss 算例的 .dat 和 .frd 比较。"""
    if len(sys.argv) != 3:
        print("用法：compare_truss.py 参考目录 输出目录", file=sys.stderr)
        return 2
    ref_dir = Path(sys.argv[1])
    out_dir = Path(sys.argv[2])
    try:
        compare_dat(ref_dir / "truss.dat.ref", out_dir / "truss.dat")
        compare_frd(ref_dir / "truss.frd.ref", out_dir / "truss.frd")
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
