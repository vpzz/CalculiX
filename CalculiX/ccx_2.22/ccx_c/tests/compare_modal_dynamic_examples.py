#!/usr/bin/env python3
"""比较 spring5 官方模态动力算例的特征值和位移时间历程。"""

import math
import re
import sys
from pathlib import Path

NUMBER = r"[+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?"
TIME_HEADER = re.compile(
    r"displacements \(vx,vy,vz\) for set .* and time\s+(" + NUMBER + r")"
)
NODE_ROW = re.compile(
    r"^\s*(\d+)\s+(" + NUMBER + r")\s+(" + NUMBER + r")\s+(" + NUMBER + r")"
)
EIGEN_ROW = re.compile(r"^\s*(\d+)\s+(" + NUMBER + r")")


def parse_number(text):
    """把 Fortran 风格的 D 指数或普通浮点文本转为 float。"""
    return float(text.replace("D", "E").replace("d", "e"))


def read_eigenvalues(path):
    """读取 .dat 中 EIGENVALUE OUTPUT 表的首列特征值。"""
    values = []
    inside = False
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if "E I G E N V A L U E   O U T P U T" in raw:
            inside = True
            continue
        if not inside:
            continue
        match = EIGEN_ROW.match(raw)
        if match:
            values.append(parse_number(match.group(2)))
        elif values and raw.strip() == "":
            break
    return values


def read_displacements(path):
    """读取全部 NODE PRINT 位移块的 (时间, 节点号, vx, vy, vz) 序列。"""
    entries = []
    current_time = None
    in_block = False
    row_seen = False
    for raw in path.open("r", encoding="ascii", errors="replace"):
        match = TIME_HEADER.search(raw)
        if match:
            current_time = parse_number(match.group(1))
            in_block = True
            row_seen = False
            continue
        if not in_block:
            continue
        row = NODE_ROW.match(raw)
        if row and not raw.lstrip().startswith("node"):
            entries.append(
                (
                    current_time,
                    int(row.group(1)),
                    parse_number(row.group(2)),
                    parse_number(row.group(3)),
                    parse_number(row.group(4)),
                )
            )
            row_seen = True
        elif row_seen and raw.strip() == "":
            in_block = False
    return entries


def compare_eigenvalues(reference, output):
    """比较参考与当前输出中的特征值表，返回是否通过。"""
    if not reference:
        print("FAIL spring5 特征值：参考表为空", file=sys.stderr)
        return False
    if len(output) < len(reference):
        print(
            f"FAIL spring5 特征值：参考 {len(reference)} 阶，当前 {len(output)} 阶",
            file=sys.stderr,
        )
        return False
    max_relative = 0.0
    for index, expected in enumerate(reference):
        actual = output[index]
        relative = abs(actual - expected) / abs(expected)
        max_relative = max(max_relative, relative)
        if not math.isclose(actual, expected, rel_tol=1.0e-4, abs_tol=1.0e-10):
            print(
                f"FAIL spring5 特征值 第 {index + 1} 阶：官方 {expected:.7e}，"
                f"当前 {actual:.7e}",
                file=sys.stderr,
            )
            return False
    print(
        f"PASS spring5 特征值：{len(reference)} 阶，"
        f"最大相对差 {max_relative:.3e}"
    )
    return True


def compare_displacements(reference, output):
    """比较参考与当前输出的位移时间历程，返回是否通过。"""
    if not reference:
        print("FAIL spring5 位移时间历程：参考为空", file=sys.stderr)
        return False
    if len(reference) != len(output):
        print(
            f"FAIL spring5 位移时间历程：参考 {len(reference)} 个时刻，"
            f"当前 {len(output)} 个",
            file=sys.stderr,
        )
        return False
    max_time_error = 0.0
    max_abs = 0.0
    max_rel = 0.0
    for expected, actual in zip(reference, output):
        time_error = abs(actual[0] - expected[0])
        max_time_error = max(max_time_error, time_error)
        if time_error > 1.0e-12 or actual[1] != expected[1]:
            print(
                f"FAIL spring5 位移时间历程：时间或节点不一致 "
                f"（官方 {expected[0]:.7e}/{expected[1]}，"
                f"当前 {actual[0]:.7e}/{actual[1]}）",
                file=sys.stderr,
            )
            return False
        for component in range(2, 5):
            difference = abs(actual[component] - expected[component])
            max_abs = max(max_abs, difference)
            if abs(expected[component]) > 1.0e-12:
                max_rel = max(
                    max_rel, difference / abs(expected[component])
                )
            if not math.isclose(
                actual[component],
                expected[component],
                rel_tol=1.0e-4,
                abs_tol=1.0e-8,
            ):
                print(
                    f"FAIL spring5 位移时间历程 节点 {expected[1]} 时刻 "
                    f"{expected[0]:.7e} 分量 {component - 1}：官方 "
                    f"{expected[component]:.7e}，当前 {actual[component]:.7e}",
                    file=sys.stderr,
                )
                return False
    print(
        f"PASS spring5 位移时间历程：{len(reference)} 个时刻，"
        f"最大绝对差 {max_abs:.3e}，最大相对差 {max_rel:.3e}，"
        f"最大时间差 {max_time_error:.3e}"
    )
    return True


def main():
    """解析命令行并运行 spring5 比较。"""
    if len(sys.argv) != 4 or sys.argv[1] != "spring5":
        print(
            "用法：compare_modal_dynamic_examples.py spring5 参考DAT 输出DAT",
            file=sys.stderr,
        )
        return 2
    reference_path = Path(sys.argv[2])
    output_path = Path(sys.argv[3])
    try:
        reference_eigen = read_eigenvalues(reference_path)
        output_eigen = read_eigenvalues(output_path)
        reference_u = read_displacements(reference_path)
        output_u = read_displacements(output_path)
    except OSError as error:
        print(f"FAIL spring5: {error}", file=sys.stderr)
        return 1
    eigen_ok = compare_eigenvalues(reference_eigen, output_eigen)
    displacement_ok = compare_displacements(reference_u, output_u)
    return 0 if eigen_ok and displacement_ok else 1


if __name__ == "__main__":
    sys.exit(main())
