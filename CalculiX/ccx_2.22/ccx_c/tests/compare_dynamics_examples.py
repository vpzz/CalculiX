#!/usr/bin/env python3
"""比较阶段8官方隐式/显式动力学算例的末态 FRD 位移和速度。"""

import math
import re
import sys
from pathlib import Path

TIME_PATTERN = re.compile(r"100CL\s+\d+\s+([+-]?\d+\.\d+)")
VECTOR_PATTERN = re.compile(
    r"^\s*-1\s*(\d+)\s*([+-]?\d+\.\d+E[+-]\d+)\s*"
    r"([+-]?\d+\.\d+E[+-]\d+)\s*([+-]?\d+\.\d+E[+-]\d+)"
)


def read_frd_blocks(path):
    """读取 FRD 中的 DISP/VELO 块，返回分量到末态快照的映射。"""
    blocks = {"DISP": [], "VELO": []}
    current_time = None
    current_type = None
    current_nodes = {}

    def flush():
        nonlocal current_type, current_nodes
        if current_type is not None and current_time is not None:
            blocks[current_type].append((current_time, current_nodes))
        current_type = None
        current_nodes = {}

    for raw in path.open("r", encoding="ascii", errors="replace"):
        time_match = TIME_PATTERN.search(raw)
        if time_match:
            flush()
            current_time = float(time_match.group(1))
            continue
        if raw.startswith(" -4  DISP"):
            flush()
            current_type = "DISP"
            current_nodes = {}
            continue
        if raw.startswith(" -4  VELO"):
            flush()
            current_type = "VELO"
            current_nodes = {}
            continue
        if raw.startswith(" -3"):
            flush()
            continue
        if current_type is not None:
            match = VECTOR_PATTERN.match(raw)
            if match:
                current_nodes[int(match.group(1))] = tuple(
                    float(match.group(i)) for i in range(2, 5)
                )
    flush()
    return blocks


def latest_snapshot(blocks, block_type):
    """返回指定结果块的最后时间快照；不存在时返回 None。"""
    entries = blocks.get(block_type, [])
    return entries[-1] if entries else None


def compare_case(case, reference_path, output_path):
    """比较指定官方算例末态位移和速度的 x 分量。"""
    reference = read_frd_blocks(reference_path)
    output = read_frd_blocks(output_path)
    failures = 0
    for block_type, label in (("DISP", "位移"), ("VELO", "速度")):
        ref_snapshot = latest_snapshot(reference, block_type)
        out_snapshot = latest_snapshot(output, block_type)
        if ref_snapshot is None or out_snapshot is None:
            print(f"FAIL {case} 末态{label}块缺失", file=sys.stderr)
            failures += 1
            continue
        ref_time, ref_nodes = ref_snapshot
        out_time, out_nodes = out_snapshot
        if not math.isclose(out_time, ref_time, rel_tol=0.0, abs_tol=1.0e-6):
            print(
                f"FAIL {case} 末态{label}时间：官方 {ref_time:.9g}，"
                f"当前 {out_time:.9g}",
                file=sys.stderr,
            )
            failures += 1
            continue
        if set(ref_nodes) != set(out_nodes):
            print(f"FAIL {case} 末态{label}节点集合不一致", file=sys.stderr)
            failures += 1
            continue
        max_error = 0.0
        for node, values in ref_nodes.items():
            error = abs(out_nodes[node][0] - values[0])
            max_error = max(max_error, error)
        if max_error > 1.0e-6:
            print(
                f"FAIL {case} 末态{label} x 分量最大误差 {max_error:.3e}",
                file=sys.stderr,
            )
            failures += 1
            continue
        print(
            f"PASS {case} 末态{label}：t={out_time:.6g}，"
            f"节点1 x={out_nodes[min(out_nodes)][0]:.6e}，最大误差 {max_error:.1e}"
        )
    return failures


def main():
    """解析命令行并运行比较。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_dynamics_examples.py dyncube|dyncubeexp 参考FRD 输出FRD",
            file=sys.stderr,
        )
        return 2
    case = sys.argv[1]
    if case not in ("dyncube", "dyncubeexp"):
        print(f"未知算例：{case}", file=sys.stderr)
        return 2
    try:
        failures = compare_case(case, Path(sys.argv[2]), Path(sys.argv[3]))
    except OSError as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
