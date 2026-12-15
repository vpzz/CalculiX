#!/usr/bin/env python3
"""比较官方 beamprb 线性刚性体算例的 FRD 节点位移块。"""

import math
import sys
from pathlib import Path


def read_displacements(path):
    """读取 FRD 文件 DISP 块中的节点平移位移。"""
    values = {}
    in_disp = False
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if raw.startswith(" -4"):
            fields = raw.split()
            in_disp = len(fields) >= 2 and fields[1] == "DISP"
            continue
        if raw.startswith(" -3"):
            in_disp = False
            continue
        if not in_disp or not raw.startswith(" -1"):
            continue
        try:
            node = int(raw[3:13])
            components = [float(raw[13 + 12 * index:25 + 12 * index])
                          for index in range(3)]
        except ValueError:
            continue
        values[node] = components
    return values


def main():
    """比较官方参考和当前输出的全部参考节点位移。"""
    if len(sys.argv) != 3:
        print("用法：compare_rigidbody_examples.py 参考FRD 输出FRD",
              file=sys.stderr)
        return 2
    try:
        reference = read_displacements(Path(sys.argv[1]))
        output = read_displacements(Path(sys.argv[2]))
    except OSError as error:
        print(f"FAIL beamprb: {error}", file=sys.stderr)
        return 1
    if not reference or not set(reference).issubset(output):
        print(
            f"FAIL beamprb：节点集合不完整，官方 {len(reference)} 个，"
            f"当前 {len(output)} 个",
            file=sys.stderr,
        )
        return 1
    max_relative = 0.0
    max_absolute = 0.0
    for node in sorted(reference):
        for component in range(3):
            expected = reference[node][component]
            actual = output[node][component]
            if not math.isclose(actual, expected, rel_tol=1.0e-4,
                                abs_tol=1.0e-8):
                print(
                    f"FAIL beamprb 位移 节点 {node} 分量 {component + 1}："
                    f"官方 {expected:.7e}，当前 {actual:.7e}",
                    file=sys.stderr,
                )
                return 1
            difference = abs(actual - expected)
            scale = max(abs(expected), abs(actual))
            relative = difference / scale if scale > 1.0e-12 else 0.0
            max_relative = max(max_relative, relative)
            max_absolute = max(max_absolute, difference)
    print(
        f"PASS beamprb 节点位移与官方参考一致"
        f"（最大相对差 {max_relative:.3e}，最大绝对差 {max_absolute:.3e}）"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
