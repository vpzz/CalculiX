#!/usr/bin/env python3
"""比较 beamfstrucdamp 官方稳态结构阻尼算例的特征值与 N1 位移响应。"""

import math
import re
import sys
from pathlib import Path

NUMBER = r"[+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?"
EIG_ROW = re.compile(r"^\s*(\d+)\s+(" + NUMBER + r")")
TIME_HEADER = re.compile(
    r"displacements \(vx,vy,vz\) for set .* and time\s+(" + NUMBER + r")"
)
FREQ_HEADER = re.compile(
    r"P A R T I C I P A T I O N   F A C T O R S   F O R   F R E Q U E N C Y"
    r"\s+(" + NUMBER + r") \(CYCLES/TIME\)"
)
NODE_ROW = re.compile(
    r"^\s*(\d+)\s+(" + NUMBER + r")\s+(" + NUMBER + r")\s+(" + NUMBER + r")"
)


def parse_number(text):
    """把 Fortran 风格的 D 指数或普通浮点文本转为 float。"""
    return float(text.replace("D", "E").replace("d", "e"))


def read_eigenvalues(path):
    """读取 .dat 中 STEP 1 特征值表的首列特征值。"""
    values = []
    inside = False
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if "E I G E N V A L U E   O U T P U T" in raw:
            inside = True
            continue
        if not inside:
            continue
        match = EIG_ROW.match(raw)
        if match:
            values.append(parse_number(match.group(2)))
        elif values and raw.strip() == "":
            break
    return values


def read_frequency_headers(path):
    """读取 STEP 2 各频率点参与坐标表中的频率值序列。"""
    values = []
    for raw in path.open("r", encoding="ascii", errors="replace"):
        match = FREQ_HEADER.search(raw)
        if match:
            values.append(parse_number(match.group(1)))
    return values


def read_displacement_blocks(path):
    """读取全部 N1 位移块的 (时间, [(节点号, vx, vy, vz), ...]) 序列。"""
    blocks = []
    current = None
    for raw in path.open("r", encoding="ascii", errors="replace"):
        match = TIME_HEADER.search(raw)
        if match:
            current = (parse_number(match.group(1)), [])
            blocks.append(current)
            continue
        if current is None:
            continue
        stripped = raw.strip()
        if stripped == "":
            if current[1]:
                current = None
            continue
        if stripped.startswith("node"):
            continue
        row = NODE_ROW.match(raw)
        if row is None:
            current = None
            continue
        current[1].append(
            (
                int(row.group(1)),
                parse_number(row.group(2)),
                parse_number(row.group(3)),
                parse_number(row.group(4)),
            )
        )
    return blocks


def compare_eigenvalues(reference, output):
    """比较参考与当前输出中的特征值表，返回是否通过。"""
    if not reference:
        print("FAIL beamfstrucdamp 特征值：参考表为空", file=sys.stderr)
        return False
    if len(output) < len(reference):
        print(
            f"FAIL beamfstrucdamp 特征值：参考 {len(reference)} 阶，"
            f"当前 {len(output)} 阶",
            file=sys.stderr,
        )
        return False
    max_relative = 0.0
    for index, expected in enumerate(reference):
        actual = output[index]
        relative = abs(actual - expected) / abs(expected)
        max_relative = max(max_relative, relative)
        if not math.isclose(actual, expected, rel_tol=1.0e-4, abs_tol=1.0e-8):
            print(
                f"FAIL beamfstrucdamp 特征值 第 {index + 1} 阶：官方 "
                f"{expected:.7e}，当前 {actual:.7e}",
                file=sys.stderr,
            )
            return False
    print(
        f"PASS beamfstrucdamp 特征值：{len(reference)} 阶，"
        f"最大相对差 {max_relative:.3e}"
    )
    return True


def compare_response(reference_freq, output_freq, reference, output):
    """比较 STEP 2 频率点序列与全部 N1 位移块，返回是否通过。"""
    if not reference_freq:
        print("FAIL beamfstrucdamp 频响：参考频率点为空", file=sys.stderr)
        return False
    if len(reference_freq) != len(output_freq):
        print(
            f"FAIL beamfstrucdamp 频响 频率点：参考 {len(reference_freq)} 个，"
            f"当前 {len(output_freq)} 个",
            file=sys.stderr,
        )
        return False
    max_freq_rel = 0.0
    for index, (expected, actual) in enumerate(zip(reference_freq, output_freq)):
        relative = abs(actual - expected) / abs(expected)
        max_freq_rel = max(max_freq_rel, relative)
        if not math.isclose(actual, expected, rel_tol=1.0e-4, abs_tol=1.0e-8):
            print(
                f"FAIL beamfstrucdamp 频响 频率点 第 {index + 1} 个：官方 "
                f"{expected:.7e}，当前 {actual:.7e}",
                file=sys.stderr,
            )
            return False
    if not reference:
        print("FAIL beamfstrucdamp 频响 位移块：参考为空", file=sys.stderr)
        return False
    if len(reference) != len(output):
        print(
            f"FAIL beamfstrucdamp 频响 位移块：参考 {len(reference)} 个，"
            f"当前 {len(output)} 个",
            file=sys.stderr,
        )
        return False
    max_abs = 0.0
    max_rel = 0.0
    max_time_rel = 0.0
    for block_index, (expected_block, actual_block) in enumerate(
        zip(reference, output)
    ):
        expected_time, expected_rows = expected_block
        actual_time, actual_rows = actual_block
        time_rel = abs(actual_time - expected_time) / abs(expected_time)
        max_time_rel = max(max_time_rel, time_rel)
        if not math.isclose(
            actual_time, expected_time, rel_tol=1.0e-4, abs_tol=1.0e-8
        ):
            print(
                f"FAIL beamfstrucdamp 频响 位移块 第 {block_index + 1} 块时间："
                f"官方 {expected_time:.7e}，当前 {actual_time:.7e}",
                file=sys.stderr,
            )
            return False
        if len(expected_rows) != len(actual_rows):
            print(
                f"FAIL beamfstrucdamp 频响 位移块 第 {block_index + 1} 块节点数："
                f"官方 {len(expected_rows)}，当前 {len(actual_rows)}",
                file=sys.stderr,
            )
            return False
        for expected_row, actual_row in zip(expected_rows, actual_rows):
            if expected_row[0] != actual_row[0]:
                print(
                    f"FAIL beamfstrucdamp 频响 位移块 第 {block_index + 1} 块节点号："
                    f"官方 {expected_row[0]}，当前 {actual_row[0]}",
                    file=sys.stderr,
                )
                return False
            for component in range(1, 4):
                difference = abs(actual_row[component] -
                                 expected_row[component])
                max_abs = max(max_abs, difference)
                if abs(expected_row[component]) > 1.0e-6:
                    max_rel = max(
                        max_rel,
                        difference / abs(expected_row[component]),
                    )
                if not math.isclose(
                    actual_row[component],
                    expected_row[component],
                    rel_tol=1.0e-4,
                    abs_tol=1.0e-8,
                ):
                    print(
                        f"FAIL beamfstrucdamp 频响 位移块 第 {block_index + 1} 块 "
                        f"节点 {expected_row[0]} 分量 {component}：官方 "
                        f"{expected_row[component]:.7e}，当前 "
                        f"{actual_row[component]:.7e}",
                        file=sys.stderr,
                    )
                    return False
    print(
        f"PASS beamfstrucdamp 频响：{len(reference_freq)} 个频率点，"
        f"{len(reference)} 个位移块，最大频率相对差 {max_freq_rel:.3e}，"
        f"最大位移绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}，"
        f"最大时间相对差 {max_time_rel:.3e}"
    )
    return True


def main():
    """解析命令行并运行 beamfstrucdamp 比较。"""
    if len(sys.argv) != 4 or sys.argv[1] != "beamfstrucdamp":
        print(
            "用法：compare_steady_examples.py beamfstrucdamp 参考DAT 输出DAT",
            file=sys.stderr,
        )
        return 2
    reference_path = Path(sys.argv[2])
    output_path = Path(sys.argv[3])
    try:
        reference_eigen = read_eigenvalues(reference_path)
        output_eigen = read_eigenvalues(output_path)
        reference_freq = read_frequency_headers(reference_path)
        output_freq = read_frequency_headers(output_path)
        reference_blocks = read_displacement_blocks(reference_path)
        output_blocks = read_displacement_blocks(output_path)
    except OSError as error:
        print(f"FAIL beamfstrucdamp: {error}", file=sys.stderr)
        return 1
    eigen_ok = compare_eigenvalues(reference_eigen, output_eigen)
    response_ok = compare_response(
        reference_freq, output_freq, reference_blocks, output_blocks
    )
    return 0 if eigen_ok and response_ok else 1


if __name__ == "__main__":
    sys.exit(main())
