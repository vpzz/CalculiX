#!/usr/bin/env python3
"""比较 oneeltruss 官方展开参考与原始 9 节点二维混合模型输出。"""

import math
import sys
from pathlib import Path


ORIGINAL_NODES = {
    1: (0.0, 0.0),
    2: (1.0, 0.0),
    3: (1.0, 1.0),
    4: (0.0, 1.0),
    5: (0.5, 0.0),
    6: (1.0, 0.5),
    7: (0.5, 1.0),
    8: (0.0, 0.5),
    9: (0.5, 1.5),
}

# 节点 3、4 同时连接 CPE8 与 T2D2 单元，本实现 FRD 节点应力按单元平均，
# 而旧展开参考中 CPE8 与 T2D2 各自有独立展开节点，因此应力只比较非混合节点。
STRESS_NODES = (1, 2, 5, 6, 7, 8, 9)
COMPONENT_COUNT = {"DISP": 3, "STRESS": 6}


def parse_frd(path):
    """按固定列宽读取 FRD 节点坐标与 DISP/STRESS 节点结果块。"""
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
                if len(fields) >= 2 and fields[1] in COMPONENT_COUNT:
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
            elif mode in COMPONENT_COUNT and current is not None:
                count = COMPONENT_COUNT[mode]
                try:
                    current[node_id] = [
                        float(line[13 + 12 * index:25 + 12 * index])
                        for index in range(count)
                    ]
                except ValueError:
                    continue
    return nodes, results


def aggregate_xy(nodes, block, origin, radius=0.15):
    """聚合参考网格中与原始节点 xy 坐标接近的展开节点结果。"""
    selected = []
    for node_id, xyz in nodes.items():
        if abs(xyz[0] - origin[0]) <= radius and \
                abs(xyz[1] - origin[1]) <= radius and node_id in block:
            selected.append(block[node_id])
    if not selected:
        raise RuntimeError(f"原始节点 {origin} 附近没有官方结果")
    count = len(selected[0])
    return [
        sum(row[index] for row in selected) / len(selected)
        for index in range(count)
    ]


def compare_block(name, ref_nodes, ref_block, out_block, node_ids,
                  rel_tol, abs_tol):
    """比较指定原始节点块并输出节点数、最大绝对差与显著分量最大相对差。"""
    if not out_block:
        raise RuntimeError(f"输出缺少 {name} 块")
    scales = [0.0] * COMPONENT_COUNT[name]
    expected = {}
    for node_id in node_ids:
        values = aggregate_xy(ref_nodes, ref_block, ORIGINAL_NODES[node_id])
        expected[node_id] = values
        for component, value in enumerate(values):
            scales[component] = max(scales[component], abs(value))
    block_scale = max(scales) if scales else 0.0
    max_abs = 0.0
    max_rel = 0.0
    for node_id in node_ids:
        if node_id not in out_block:
            raise RuntimeError(f"输出 {name} 缺少节点 {node_id}")
        actual = out_block[node_id]
        values = expected[node_id]
        for component, ref_value in enumerate(values):
            out_value = actual[component]
            difference = abs(out_value - ref_value)
            max_abs = max(max_abs, difference)
            if scales[component] > 1.0e-3 * block_scale and \
                    abs(ref_value) > 1.0e-4 * scales[component]:
                max_rel = max(max_rel, difference / abs(ref_value))
            allowed = abs_tol + rel_tol * max(scales[component],
                                              abs(ref_value))
            if not math.isfinite(out_value) or difference > allowed:
                raise RuntimeError(
                    f"{name} 节点 {node_id} 分量 {component + 1} 不一致："
                    f"参考聚合 {ref_value:.6e}，输出 {out_value:.6e}，"
                    f"绝对差 {difference:.3e}，允许 {allowed:.3e}"
                )
    print(f"PASS oneeltruss {name} {len(node_ids)} 节点 "
          f"max_abs={max_abs:.3e} max_rel={max_rel:.3e}")


def main():
    """执行 oneeltruss 参考 FRD 与输出 FRD 的 DISP/STRESS 比较。"""
    if len(sys.argv) != 3:
        print("用法：compare_oneeltruss.py 参考FRD 输出FRD", file=sys.stderr)
        return 2
    reference = Path(sys.argv[1])
    output = Path(sys.argv[2])
    try:
        ref_nodes, ref_results = parse_frd(reference)
        out_nodes, out_results = parse_frd(output)
        for node_id, origin in ORIGINAL_NODES.items():
            if node_id not in out_nodes:
                raise RuntimeError(f"输出缺少原始节点 {node_id}")
            for axis in (0, 1):
                if not math.isclose(out_nodes[node_id][axis],
                                    origin[axis], rel_tol=0.0, abs_tol=1e-9):
                    raise RuntimeError(f"输出节点 {node_id} 坐标错误")
        compare_block("DISP", ref_nodes, ref_results["DISP"],
                      out_results.get("DISP"), tuple(ORIGINAL_NODES),
                      1.0e-4, 1.0e-8)
        compare_block("STRESS", ref_nodes, ref_results["STRESS"],
                      out_results.get("STRESS"), STRESS_NODES,
                      1.0e-4, 1.0e-4)
    except (OSError, KeyError, RuntimeError, ValueError) as error:
        print(f"FAIL {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
