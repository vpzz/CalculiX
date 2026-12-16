#!/usr/bin/env python3
"""比较官方 beamfsh1 稳态频响算例的特征值、频率点与位移块。

已知壳压力方向与官方壳局部轴符号约定相反（与 shell1lin 相同），
位移响应按分量绝对值比较；频率与特征值按普通数值容差比较。
"""

import math
import re
import sys
from pathlib import Path

NUMBER = r"[+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?"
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
    """把 Fortran 风格指数或普通浮点文本转换为 float。"""
    return float(text.replace("D", "E").replace("d", "e"))


def read_eigenvalues(path):
    """读取 .dat 特征值表每行五字段中的特征值与频率。"""
    rows = []
    inside = False
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if "E I G E N V A L U E   O U T P U T" in raw:
            inside = True
            continue
        if not inside:
            continue
        fields = raw.split()
        if len(fields) != 5:
            if rows and raw.strip() == "":
                break
            continue
        try:
            mode = int(fields[0])
            values = [parse_number(item) for item in fields[1:]]
        except ValueError:
            continue
        rows.append((mode, values))
    return rows


def read_frequency_headers(path):
    """读取参与坐标表中的频率点序列。"""
    values = []
    for raw in path.open("r", encoding="ascii", errors="replace"):
        match = FREQ_HEADER.search(raw)
        if match:
            values.append(parse_number(match.group(1)))
    return values


def read_displacement_blocks(path):
    """读取全部 N100 位移块的 (时间, [(节点号, vx, vy, vz), ...])。"""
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
            (int(row.group(1)), parse_number(row.group(2)),
             parse_number(row.group(3)), parse_number(row.group(4)))
        )
    return blocks


def compare_eigenvalues(case, reference, output):
    """比较特征值表各列。"""
    if not reference or len(reference) != len(output):
        print(f"FAIL {case} 特征值表行数不一致", file=sys.stderr)
        return False
    max_relative = 0.0
    for (ref_mode, ref_values), (out_mode, out_values) in zip(
            reference, output):
        if ref_mode != out_mode:
            print(f"FAIL {case} 模态号不一致", file=sys.stderr)
            return False
        for index, (expected, actual) in enumerate(
                zip(ref_values, out_values)):
            if not math.isclose(actual, expected, rel_tol=1.0e-4,
                                abs_tol=1.0e-8):
                print(
                    f"FAIL {case} 模态 {ref_mode} 特征值列 {index}："
                    f"官方 {expected:.7e}，当前 {actual:.7e}",
                    file=sys.stderr,
                )
                return False
            if abs(expected) > 1.0e-8:
                max_relative = max(
                    max_relative, abs(actual - expected) / abs(expected)
                )
    print(f"PASS {case} 特征值表：{len(reference)} 阶，"
          f"最大相对差 {max_relative:.3e}")
    return True


def compare_response(case, ref_freq, out_freq, ref_blocks, out_blocks):
    """比较频率点序列全部 N100 位移块（按分量绝对值）。"""
    if not ref_freq or len(ref_freq) != len(out_freq):
        print(f"FAIL {case} 频率点数量不一致", file=sys.stderr)
        return False
    max_freq_rel = 0.0
    for index, (expected, actual) in enumerate(zip(ref_freq, out_freq)):
        if not math.isclose(actual, expected, rel_tol=1.0e-4,
                            abs_tol=1.0e-8):
            print(
                f"FAIL {case} 频率点 {index + 1}：官方 {expected:.7e}，"
                f"当前 {actual:.7e}",
                file=sys.stderr,
            )
            return False
        max_freq_rel = max(max_freq_rel,
                           abs(actual - expected) / abs(expected))
    if len(ref_blocks) != len(out_blocks) or not ref_blocks:
        print(f"FAIL {case} 位移块数量不一致", file=sys.stderr)
        return False
    max_abs = 0.0
    max_rel = 0.0
    max_time_rel = 0.0
    for block_index, (ref_block, out_block) in enumerate(
            zip(ref_blocks, out_blocks)):
        ref_time, ref_rows = ref_block
        out_time, out_rows = out_block
        if not math.isclose(out_time, ref_time, rel_tol=1.0e-4,
                            abs_tol=1.0e-8):
            print(
                f"FAIL {case} 第 {block_index + 1} 块时间：官方 "
                f"{ref_time:.7e}，当前 {out_time:.7e}",
                file=sys.stderr,
            )
            return False
        max_time_rel = max(max_time_rel,
                           abs(out_time - ref_time) / abs(ref_time))
        if len(ref_rows) != len(out_rows):
            print(f"FAIL {case} 第 {block_index + 1} 块节点数不一致",
                  file=sys.stderr)
            return False
        for ref_row, out_row in zip(ref_rows, out_rows):
            if ref_row[0] != out_row[0]:
                print(f"FAIL {case} 节点号不一致", file=sys.stderr)
                return False
            for ref_value, out_value in zip(ref_row[1:], out_row[1:]):
                expected = abs(ref_value)
                actual = abs(out_value)
                difference = abs(actual - expected)
                max_abs = max(max_abs, difference)
                if expected > 1.0e-8:
                    max_rel = max(max_rel, difference / expected)
                if not math.isclose(actual, expected, rel_tol=1.0e-4,
                                    abs_tol=1.0e-8):
                    print(
                        f"FAIL {case} 第 {block_index + 1} 块节点 "
                        f"{ref_row[0]}：官方 {ref_value:.7e}，"
                        f"当前 {out_value:.7e}",
                        file=sys.stderr,
                    )
                    return False
    print(
        f"PASS {case} 频响：{len(ref_freq)} 个频率点，"
        f"{len(ref_blocks)} 个位移块，最大频率相对差 {max_freq_rel:.3e}，"
        f"最大位移绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}，"
        f"最大时间相对差 {max_time_rel:.3e}"
    )
    return True


def main():
    """根据命令行参数运行 beamfsh1 比较。"""
    if len(sys.argv) != 4 or sys.argv[1] != "beamfsh1":
        print("用法：compare_beamfsh1_examples.py beamfsh1 参考DAT 输出DAT",
              file=sys.stderr)
        return 2
    reference_path = Path(sys.argv[2])
    output_path = Path(sys.argv[3])
    try:
        ref_eigen = read_eigenvalues(reference_path)
        out_eigen = read_eigenvalues(output_path)
        ref_freq = read_frequency_headers(reference_path)
        out_freq = read_frequency_headers(output_path)
        ref_blocks = read_displacement_blocks(reference_path)
        out_blocks = read_displacement_blocks(output_path)
    except OSError as error:
        print(f"FAIL beamfsh1: {error}", file=sys.stderr)
        return 1
    eigen_ok = compare_eigenvalues("beamfsh1", ref_eigen, out_eigen)
    response_ok = compare_response("beamfsh1", ref_freq, out_freq,
                                   ref_blocks, out_blocks)
    return 0 if eigen_ok and response_ok else 1


if __name__ == "__main__":
    sys.exit(main())
