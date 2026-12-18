#!/usr/bin/env python3
"""比较梁 SECTION FORCES 官方算例的 FRD 位移与截面力块。"""

import math
import sys
from pathlib import Path


def read_frd_blocks(path, wanted):
    """按固定宽度读取 FRD 中指定结果块的节点号和各分量值。"""
    blocks = {}
    current = None
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if raw.startswith(" -4"):
            fields = raw.split()
            current = fields[1] if len(fields) > 1 else None
            if current in wanted:
                blocks[current] = []
            continue
        if raw.startswith(" -3"):
            current = None
            continue
        if current not in wanted or not raw.startswith(" -1"):
            continue
        try:
            node = int(raw[3:13])
            count = 3 if current == "DISP" else 6
            values = [float(raw[13 + 12 * i:25 + 12 * i])
                      for i in range(count)]
        except ValueError:
            continue
        blocks[current].append((node, values))
    return blocks


def compare_block(name, ref_rows, out_rows, rel_tol, abs_tol):
    """比较一个结果块的全部节点、全部分量并输出最大差。"""
    if not ref_rows:
        print(f"FAIL {name} 参考块缺失", file=sys.stderr)
        return False
    ref_map = {node: values for node, values in ref_rows}
    out_map = {node: values for node, values in out_rows}
    if set(ref_map) != set(out_map):
        print(f"FAIL {name} 节点号不一致：参考 {len(ref_map)}，"
              f"输出 {len(out_map)}", file=sys.stderr)
        return False
    component_count = len(next(iter(ref_map.values())))
    component_scales = [
        max(abs(values[component]) for values in ref_map.values())
        for component in range(component_count)
    ]
    block_scale = max(component_scales) if component_scales else 0.0
    max_abs = 0.0
    max_rel = 0.0
    for node, ref_values in ref_map.items():
        out_values = out_map[node]
        if len(out_values) != component_count:
            print(f"FAIL {name} 节点 {node} 分量数不一致", file=sys.stderr)
            return False
        for component in range(component_count):
            ref_value = ref_values[component]
            out_value = out_values[component]
            difference = abs(out_value - ref_value)
            max_abs = max(max_abs, difference)
            if (component_scales[component] > 1.0e-3 * block_scale and
                    abs(ref_value) > 1.0e-4 * component_scales[component]):
                max_rel = max(max_rel, difference / abs(ref_value))
            scale = component_scales[component]
            allowed = abs_tol + rel_tol * max(scale, abs(ref_value))
            if not math.isfinite(out_value) or difference > allowed:
                print(f"FAIL {name} 节点 {node} 分量 {component + 1}："
                      f"参考 {ref_value:.6e}，输出 {out_value:.6e}，"
                      f"绝对差 {difference:.3e}，允许 {allowed:.3e}",
                      file=sys.stderr)
                return False
    print(f"PASS {name} {len(ref_map)} 节点 "
          f"max_abs={max_abs:.3e} max_rel={max_rel:.3e}")
    return True


def main():
    """按算例名称比较参考 FRD 与当前输出 FRD。"""
    if len(sys.argv) != 4:
        print("用法：compare_section_forces_examples.py 算例 参考FRD 输出FRD",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    reference = Path(sys.argv[2])
    output = Path(sys.argv[3])
    cases = {
        "simplebeampipe5": {
            "DISP": (0.02, 1.0e-8),
            "STRESS": (1.0e-3, 1.0e-4),
        },
    }
    if case not in cases:
        print(f"未知算例：{case}", file=sys.stderr)
        return 2
    wanted = set(cases[case])
    try:
        ref_blocks = read_frd_blocks(reference, wanted)
        out_blocks = read_frd_blocks(output, wanted)
    except OSError as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    passed = True
    for block in cases[case]:
        rel_tol, abs_tol = cases[case][block]
        if block not in out_blocks:
            print(f"FAIL {case} 输出缺少 {block} 块", file=sys.stderr)
            passed = False
            continue
        if not compare_block(f"{case} {block}", ref_blocks.get(block, []),
                             out_blocks[block], rel_tol, abs_tol):
            passed = False
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
