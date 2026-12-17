#!/usr/bin/env python3
"""比较阶段4官方模态与屈曲算例的特征值输出表。"""

import math
import re
import sys
from pathlib import Path


def read_values(path, buckle):
    """读取官方或当前 .dat 输出表中的特征值/屈曲因子。"""
    values = []
    in_table = False
    marker = ("B U C K L I N G   F A C T O R" if buckle
              else "E I G E N V A L U E   O U T P U T")
    row = re.compile(r"^\s*(\d+)\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)")
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if marker in raw:
            in_table = True
            continue
        if not in_table:
            continue
        match = row.match(raw)
        if match:
            values.append(float(match.group(2).replace("D", "E").replace("d", "e")))
    return values


def read_displacements(path):
    """读取 .dat 文件中的节点位移表。"""
    values = {}
    in_table = False
    row = re.compile(
        r"^\s*(\d+)\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)"
        r"\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)"
        r"\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)"
    )
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if "displacements (vx,vy,vz)" in raw:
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


def compare_displacements(reference, output):
    """比较预载步节点位移表，返回是否全部一致。"""
    if not reference or set(reference) != set(output):
        print(
            f"FAIL spring4 静力预载位移：节点集合不一致，"
            f"官方 {len(reference)} 个，当前 {len(output)} 个",
            file=sys.stderr,
        )
        return False
    for node in sorted(reference):
        for component in range(3):
            if not math.isclose(
                output[node][component],
                reference[node][component],
                rel_tol=1.0e-5,
                abs_tol=1.0e-8,
            ):
                print(
                    f"FAIL spring4 静力预载位移 节点 {node} 分量 "
                    f"{component + 1}：官方 {reference[node][component]:.7e}，"
                    f"当前 {output[node][component]:.7e}",
                    file=sys.stderr,
                )
                return False
    return True


def main():
    """比较官方参考和当前输出的首组特征值（spring4 另比较预载位移）。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_stage4_examples.py beam8f|beam8b|mass2|spring4|"
            "beamf2|beamf3|beamft|dloadlinIf|spring3 "
            "参考DAT 输出DAT",
            file=sys.stderr,
        )
        return 2
    case = sys.argv[1]
    if case == "beam8f":
        buckle = False
        compare_count = 10
        label = "beam8f 十阶模态"
    elif case == "beam8b":
        buckle = True
        compare_count = 2
        label = "beam8b 前两阶屈曲因子"
    elif case == "mass2":
        buckle = False
        compare_count = 10
        label = "mass2 十阶模态"
    elif case == "beamf2":
        buckle = False
        compare_count = 10
        label = "beamf2 十阶模态"
    elif case == "beamf3":
        buckle = False
        compare_count = 10
        label = "beamf3 十阶模态"
    elif case == "beamft":
        buckle = False
        compare_count = 10
        label = "beamft 十阶模态"
    elif case == "spring4":
        buckle = False
        compare_count = 1
        label = "spring4 特征值"
    elif case == "dloadlinIf":
        buckle = False
        compare_count = 10
        label = "dloadlinIf 十阶模态"
    elif case == "spring3":
        buckle = False
        compare_count = 1
        label = "spring3 特征值"
    else:
        print(f"未知算例：{case}", file=sys.stderr)
        return 2
    try:
        reference = read_values(Path(sys.argv[2]), buckle)
        output = read_values(Path(sys.argv[3]), buckle)
    except OSError as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    if len(reference) < compare_count or len(output) < compare_count:
        print(
            f"FAIL {label}：官方 {len(reference)} 个输出，当前 {len(output)} 个输出",
            file=sys.stderr,
        )
        return 1
    if case in ("spring4", "spring3"):
        try:
            reference_u = read_displacements(Path(sys.argv[2]))
            output_u = read_displacements(Path(sys.argv[3]))
        except OSError as error:
            print(f"FAIL {case} 静力预载位移: {error}", file=sys.stderr)
            return 1
        if not compare_displacements(reference_u, output_u):
            return 1
        print(f"PASS {case} 静力预载位移与官方参考一致")
    for index in range(compare_count):
        if not math.isclose(
            output[index], reference[index], rel_tol=1.0e-4, abs_tol=1.0e-10
        ):
            print(
                f"FAIL {label} 第 {index + 1} 阶："
                f"官方 {reference[index]:.7e}，当前 {output[index]:.7e}",
                file=sys.stderr,
            )
            return 1
    print(f"PASS {label}与官方参考一致")
    return 0


if __name__ == "__main__":
    sys.exit(main())
