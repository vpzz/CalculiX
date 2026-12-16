#!/usr/bin/env python3
"""比较阶段5官方几何非线性弹簧算例的节点位移表。"""

import math
import re
import sys
from pathlib import Path


def read_displacements(path):
    """读取 .dat 文件中第一组节点位移表。"""
    values = {}
    in_table = False
    row = re.compile(
        r"^\s*(\d+)\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)"
        r"\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)"
        r"\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)"
    )
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if "displacements" in raw:
            in_table = True
            continue
        if not in_table:
            continue
        match = row.match(raw)
        if match:
            values[int(match.group(1))] = tuple(
                float(match.group(index).replace("D", "E").replace("d", "e"))
                for index in range(2, 5)
            )
        elif values and raw.strip() == "":
            break
    return values


def read_forces(path):
    """读取 .dat 文件中第一组节点力/反力表。"""
    values = {}
    in_table = False
    row = re.compile(
        r"^\s*(\d+)\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)"
        r"\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)"
        r"\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)"
    )
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if "forces (fx,fy,fz)" in raw:
            in_table = True
            continue
        if not in_table:
            continue
        match = row.match(raw)
        if match:
            values[int(match.group(1))] = tuple(
                float(match.group(index).replace("D", "E").replace("d", "e"))
                for index in range(2, 5)
            )
        elif values and raw.strip() == "":
            break
    return values


def compare_table(label, reference, output):
    """按相对 1e-5、绝对 1e-8 容差比较节点三分量表。"""
    if not reference or set(reference) != set(output):
        print(
            f"FAIL {label}：节点集合不一致，"
            f"官方 {len(reference)} 个，当前 {len(output)} 个",
            file=sys.stderr,
        )
        return 1
    for node in sorted(reference):
        for component in range(3):
            if not math.isclose(
                output[node][component],
                reference[node][component],
                rel_tol=1.0e-5,
                abs_tol=1.0e-8,
            ):
                print(
                    f"FAIL {label} 节点 {node} 分量 {component + 1}："
                    f"官方 {reference[node][component]:.7e}，"
                    f"当前 {output[node][component]:.7e}",
                    file=sys.stderr,
                )
                return 1
    print(f"PASS {label}与官方参考一致")
    return 0


def main():
    """比较官方参考和当前输出的全部节点位移或反力。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_stage5_examples.py spring1|spring6|spring2|spring7 "
            "参考DAT 输出DAT",
            file=sys.stderr,
        )
        return 2
    case = sys.argv[1]
    labels = {
        "spring1": "spring1 SPRINGA 非线性位移",
        "spring6": "spring6 SPRING1 非线性位移",
        "spring2": "spring2 SPRINGA 非线性曲线弹簧位移",
        "spring7": "spring7 SPRING2 全固定模型反力",
    }
    if case not in labels:
        print(f"未知算例：{case}", file=sys.stderr)
        return 2
    if case == "spring7":
        try:
            reference = read_forces(Path(sys.argv[2]))
            output = read_forces(Path(sys.argv[3]))
        except OSError as error:
            print(f"FAIL {labels[case]}: {error}", file=sys.stderr)
            return 1
        return compare_table(labels[case], reference, output)
    try:
        reference = read_displacements(Path(sys.argv[2]))
        output = read_displacements(Path(sys.argv[3]))
    except OSError as error:
        print(f"FAIL {labels[case]}: {error}", file=sys.stderr)
        return 1
    if not reference or set(reference) != set(output):
        print(
            f"FAIL {labels[case]}：节点集合不一致，"
            f"官方 {len(reference)} 个，当前 {len(output)} 个",
            file=sys.stderr,
        )
        return 1
    for node in sorted(reference):
        for component in range(3):
            if not math.isclose(
                output[node][component],
                reference[node][component],
                rel_tol=1.0e-5,
                abs_tol=1.0e-8,
            ):
                print(
                    f"FAIL {labels[case]} 节点 {node} 分量 {component + 1}："
                    f"官方 {reference[node][component]:.7e}，"
                    f"当前 {output[node][component]:.7e}",
                    file=sys.stderr,
                )
                return 1
    print(f"PASS {labels[case]}与官方参考一致")
    return 0


if __name__ == "__main__":
    sys.exit(main())
