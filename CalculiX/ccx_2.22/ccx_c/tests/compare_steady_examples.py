#!/usr/bin/env python3
"""比较官方稳态频响算例的特征值、参与坐标表与 N1 位移/反力块。"""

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


BLOCK_HEADER = re.compile(
    r"^\s*(displacements \(vx,vy,vz\)|rotations \(rotx,roty,rotz\)|"
    r"forces \(fx,fy,fz\)) for set (\S+) and time\s+(" + NUMBER + r")"
)


def read_participation_tables(path):
    """读取 STEP2 每个频率点的参与坐标表与频率序列。"""
    tables = []
    current = None
    in_table = False
    for raw in path.open("r", encoding="ascii", errors="replace"):
        header = FREQ_HEADER.search(raw)
        if header:
            current = (parse_number(header.group(1)), [])
            tables.append(current)
            in_table = True
            continue
        if in_table:
            if raw.lstrip().startswith(("displacements ", "forces ",
                                        "rotations ")) or "S T E P" in raw:
                in_table = False
                continue
            match = NODE_ROW.match(raw)
            if match and len(match.groups()) == 4:
                current[1].append(
                    (
                        int(match.group(1)),
                        parse_number(match.group(2)),
                        parse_number(match.group(3)),
                        parse_number(match.group(4)),
                    )
                )
    return tables


def read_result_blocks(path):
    """读取全部节点位移/转角/反力结果块，保留类型、集合、时间和节点行。"""
    blocks = []
    current = None
    for raw in path.open("r", encoding="ascii", errors="replace"):
        header = BLOCK_HEADER.match(raw)
        if header:
            current = (header.group(1), header.group(2),
                       parse_number(header.group(3)), [])
            blocks.append(current)
            continue
        if current is None:
            continue
        stripped = raw.strip()
        if stripped == "":
            if current[3]:
                current = None
            continue
        if stripped.startswith("node"):
            continue
        row = NODE_ROW.match(raw)
        if row is None:
            current = None
            continue
        current[3].append(
            (
                int(row.group(1)),
                parse_number(row.group(2)),
                parse_number(row.group(3)),
                parse_number(row.group(4)),
            )
        )
    return blocks


def compare_case_eigenvalues(case_name, reference, output):
    """比较通用稳态算例的特征值表，返回是否通过。"""
    if not reference:
        print(f"FAIL {case_name} 特征值：参考表为空", file=sys.stderr)
        return False
    if len(output) < len(reference):
        print(
            f"FAIL {case_name} 特征值：参考 {len(reference)} 阶，"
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
                f"FAIL {case_name} 特征值 第 {index + 1} 阶：官方 "
                f"{expected:.7e}，当前 {actual:.7e}",
                file=sys.stderr,
            )
            return False
    print(
        f"PASS {case_name} 特征值：{len(reference)} 阶，"
        f"最大相对差 {max_relative:.3e}"
    )
    return True


def compare_participation(case_name, reference_tables, output_tables):
    """比较频率点序列和参与坐标表数值，返回是否通过。"""
    if not reference_tables:
        print(f"FAIL {case_name} 频率点与参与坐标表：参考为空",
              file=sys.stderr)
        return False
    if len(reference_tables) != len(output_tables):
        print(
            f"FAIL {case_name} 频率点与参与坐标表：参考 "
            f"{len(reference_tables)} 个频率点，当前 "
            f"{len(output_tables)} 个",
            file=sys.stderr,
        )
        return False
    max_freq_rel = 0.0
    max_abs = 0.0
    max_rel = 0.0
    for index, (expected, actual) in enumerate(
        zip(reference_tables, output_tables)
    ):
        expected_freq, expected_rows = expected
        actual_freq, actual_rows = actual
        freq_rel = abs(actual_freq - expected_freq) / abs(expected_freq)
        max_freq_rel = max(max_freq_rel, freq_rel)
        if not math.isclose(actual_freq, expected_freq, rel_tol=1.0e-4,
                            abs_tol=1.0e-8):
            print(
                f"FAIL {case_name} 频率点 第 {index + 1} 个：官方 "
                f"{expected_freq:.7e}，当前 {actual_freq:.7e}",
                file=sys.stderr,
            )
            return False
        if len(expected_rows) != len(actual_rows):
            print(
                f"FAIL {case_name} 参与坐标表 第 {index + 1} 个频率点："
                f"官方 {len(expected_rows)} 行，当前 {len(actual_rows)} 行",
                file=sys.stderr,
            )
            return False
        for expected_row, actual_row in zip(expected_rows, actual_rows):
            if expected_row[0] != actual_row[0]:
                print(
                    f"FAIL {case_name} 参与坐标表 第 {index + 1} 个频率点"
                    f"模态号：官方 {expected_row[0]}，当前 {actual_row[0]}",
                    file=sys.stderr,
                )
                return False
            for column in range(1, 4):
                difference = abs(actual_row[column] - expected_row[column])
                max_abs = max(max_abs, difference)
                if abs(expected_row[column]) > 1.0e-12:
                    max_rel = max(
                        max_rel,
                        difference / abs(expected_row[column]),
                    )
                if not math.isclose(actual_row[column],
                                    expected_row[column],
                                    rel_tol=1.0e-4, abs_tol=1.0e-8):
                    print(
                        f"FAIL {case_name} 参与坐标表 第 {index + 1} 个"
                        f"频率点模态 {expected_row[0]} 列 {column}：官方 "
                        f"{expected_row[column]:.7e}，当前 "
                        f"{actual_row[column]:.7e}",
                        file=sys.stderr,
                    )
                    return False
    print(
        f"PASS {case_name} 频率点与参与坐标表：{len(reference_tables)} 个"
        f"频率点，最大频率相对差 {max_freq_rel:.3e}，参与坐标最大绝对差 "
        f"{max_abs:.3e}，显著值最大相对差 {max_rel:.3e}"
    )
    return True


def compare_result_blocks(case_name, reference_blocks, output_blocks):
    """按块类型和节点集合比较全部位移/转角/反力块，返回是否通过。"""
    keys = []
    for kind, set_name, _time, _rows in reference_blocks:
        key = (kind, set_name)
        if key not in keys:
            keys.append(key)
    output_keys = []
    for kind, set_name, _time, _rows in output_blocks:
        key = (kind, set_name)
        if key not in output_keys:
            output_keys.append(key)
    for key in output_keys:
        if key not in keys:
            print(
                f"FAIL {case_name} 结果块：当前多出 {key[0]} 集合 {key[1]}",
                file=sys.stderr,
            )
            return False
    for key in keys:
        reference_group = [
            block for block in reference_blocks
            if (block[0], block[1]) == key
        ]
        output_group = [
            block for block in output_blocks
            if (block[0], block[1]) == key
        ]
        if len(reference_group) != len(output_group):
            print(
                f"FAIL {case_name} {key[0]} 集合 {key[1]} 块数：官方 "
                f"{len(reference_group)}，当前 {len(output_group)}",
                file=sys.stderr,
            )
            return False
        max_abs = 0.0
        max_rel = 0.0
        max_time_rel = 0.0
        for block_index, (expected_block, actual_block) in enumerate(
            zip(reference_group, output_group)
        ):
            expected_time = expected_block[2]
            actual_time = actual_block[2]
            time_rel = abs(actual_time - expected_time) / abs(expected_time)
            max_time_rel = max(max_time_rel, time_rel)
            if not math.isclose(actual_time, expected_time, rel_tol=1.0e-4,
                                abs_tol=1.0e-8):
                print(
                    f"FAIL {case_name} {key[0]} 集合 {key[1]} 第 "
                    f"{block_index + 1} 块时间：官方 {expected_time:.7e}，"
                    f"当前 {actual_time:.7e}",
                    file=sys.stderr,
                )
                return False
            expected_rows = expected_block[3]
            actual_rows = actual_block[3]
            if len(expected_rows) != len(actual_rows):
                print(
                    f"FAIL {case_name} {key[0]} 集合 {key[1]} 第 "
                    f"{block_index + 1} 块节点数：官方 {len(expected_rows)}，"
                    f"当前 {len(actual_rows)}",
                    file=sys.stderr,
                )
                return False
            for expected_row, actual_row in zip(expected_rows, actual_rows):
                if expected_row[0] != actual_row[0]:
                    print(
                        f"FAIL {case_name} {key[0]} 集合 {key[1]} 第 "
                        f"{block_index + 1} 块节点号：官方 {expected_row[0]}，"
                        f"当前 {actual_row[0]}",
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
                    if not math.isclose(actual_row[component],
                                        expected_row[component],
                                        rel_tol=1.0e-4, abs_tol=1.0e-8):
                        print(
                            f"FAIL {case_name} {key[0]} 集合 {key[1]} 第 "
                            f"{block_index + 1} 块节点 {expected_row[0]} "
                            f"分量 {component}：官方 "
                            f"{expected_row[component]:.7e}，当前 "
                            f"{actual_row[component]:.7e}",
                            file=sys.stderr,
                        )
                        return False
        print(
            f"PASS {case_name} {key[0]} 集合 {key[1]}："
            f"{len(reference_group)} 个块，最大绝对差 {max_abs:.3e}，"
            f"显著分量最大相对差 {max_rel:.3e}，最大时间相对差 "
            f"{max_time_rel:.3e}"
        )
    return True


def run_generic_case(case_name, reference_path, output_path):
    """比较通用稳态频响算例：特征值、频率点/参与坐标表和结果块。"""
    try:
        reference_eigen = read_eigenvalues(reference_path)
        output_eigen = read_eigenvalues(output_path)
        reference_tables = read_participation_tables(reference_path)
        output_tables = read_participation_tables(output_path)
        reference_blocks = read_result_blocks(reference_path)
        output_blocks = read_result_blocks(output_path)
    except OSError as error:
        print(f"FAIL {case_name}: {error}", file=sys.stderr)
        return 1
    eigen_ok = compare_case_eigenvalues(
        case_name, reference_eigen, output_eigen
    )
    table_ok = compare_participation(
        case_name, reference_tables, output_tables
    )
    block_ok = compare_result_blocks(
        case_name, reference_blocks, output_blocks
    )
    return 0 if eigen_ok and table_ok and block_ok else 1


def compare_participation_modal_sign(case_name, reference_tables,
                                     output_tables):
    """比较参与坐标表，允许每阶模态因特征向量符号约定不同而整体反号。

    特征值求解器给出的质量归一化振型可相差一个任意符号，参与坐标
    q_i=phi_i^T F/denom 对同一阶模态的实部和虚部会同时反号；这里按每阶
    模态统一确定符号翻转后仍以 rel 1e-4/abs 1e-8 比较全部数值，并返回
    是否通过以及发生翻转的模态号列表。
    """
    flips = set()
    if not reference_tables:
        print(f"FAIL {case_name} 频率点与参与坐标表：参考为空",
              file=sys.stderr)
        return False
    if len(reference_tables) != len(output_tables):
        print(
            f"FAIL {case_name} 频率点与参与坐标表：参考 "
            f"{len(reference_tables)} 个频率点，当前 "
            f"{len(output_tables)} 个",
            file=sys.stderr,
        )
        return False
    max_freq_rel = 0.0
    for index, (expected, actual) in enumerate(
        zip(reference_tables, output_tables)
    ):
        expected_freq, expected_rows = expected
        actual_freq, actual_rows = actual
        freq_rel = abs(actual_freq - expected_freq) / abs(expected_freq)
        max_freq_rel = max(max_freq_rel, freq_rel)
        if not math.isclose(actual_freq, expected_freq, rel_tol=1.0e-4,
                            abs_tol=1.0e-8):
            print(
                f"FAIL {case_name} 频率点 第 {index + 1} 个：官方 "
                f"{expected_freq:.7e}，当前 {actual_freq:.7e}",
                file=sys.stderr,
            )
            return False
        if len(expected_rows) != len(actual_rows):
            print(
                f"FAIL {case_name} 参与坐标表 第 {index + 1} 个频率点："
                f"官方 {len(expected_rows)} 行，当前 {len(actual_rows)} 行",
                file=sys.stderr,
            )
            return False
        for expected_row, actual_row in zip(expected_rows, actual_rows):
            if expected_row[0] != actual_row[0]:
                print(
                    f"FAIL {case_name} 参与坐标表 第 {index + 1} 个频率点"
                    f"模态号：官方 {expected_row[0]}，当前 {actual_row[0]}",
                    file=sys.stderr,
                )
                return False
    entries = {}
    for index, (expected, actual) in enumerate(
        zip(reference_tables, output_tables)
    ):
        for expected_row, actual_row in zip(expected[1], actual[1]):
            mode = expected_row[0]
            bucket = entries.setdefault(mode, [])
            for column in (2, 3):
                bucket.append(
                    (index, column, expected_row[column],
                     actual_row[column])
                )
    signs = {}
    for mode, bucket in entries.items():
        def matches(sign):
            for index, column, expected_value, actual_value in bucket:
                if not math.isclose(actual_value, sign * expected_value,
                                    rel_tol=1.0e-4, abs_tol=1.0e-8):
                    return (index, column, expected_value, actual_value)
            return None

        failure = matches(1.0)
        if failure is None:
            signs[mode] = 1.0
            continue
        largest = max(bucket,
                      key=lambda item: abs(item[2]))
        if (largest[2] != 0.0 and largest[3] != 0.0 and
                largest[2] * largest[3] < 0.0):
            if matches(-1.0) is None:
                signs[mode] = -1.0
                flips.add(mode)
                continue
        signs[mode] = 1.0
        index, column, expected_value, actual_value = failure
        print(
            f"FAIL {case_name} 参与坐标表 第 {index + 1} 个"
            f"频率点模态 {mode} 列 {column}：官方 "
            f"{expected_value:.7e}，当前 {actual_value:.7e}",
            file=sys.stderr,
        )
        return False
    max_abs = 0.0
    max_rel = 0.0
    for index, (expected, actual) in enumerate(
        zip(reference_tables, output_tables)
    ):
        expected_freq, expected_rows = expected
        actual_freq, actual_rows = actual
        for expected_row, actual_row in zip(expected_rows, actual_rows):
            mode = expected_row[0]
            sign = signs.get(mode, 1.0)
            for column in (2, 3):
                expected_value = sign * expected_row[column]
                actual_value = actual_row[column]
                difference = abs(actual_value - expected_value)
                max_abs = max(max_abs, difference)
                if abs(expected_value) > 1.0e-12:
                    max_rel = max(
                        max_rel,
                        difference / abs(expected_value),
                    )
    flip_text = ",".join(str(mode) for mode in sorted(flips)) or "无"
    print(
        f"PASS {case_name} 频率点与参与坐标表：{len(reference_tables)} 个"
        f"频率点，最大频率相对差 {max_freq_rel:.3e}，参与坐标最大绝对差 "
        f"{max_abs:.3e}，显著值最大相对差 {max_rel:.3e}，模态符号翻转 "
        f"[{flip_text}]"
    )
    return True


def run_beamdy_case(case_name, reference_path, output_path):
    """比较 beamdy8/beamdy9/beamdy10/beamdy10dd/beamdy10bm 稳态算例：特征值、
    频率点/参与坐标表和全部 N1 位移块（实部/虚部），参与坐标表允许
    模态特征向量符号翻转。"""
    try:
        reference_eigen = read_eigenvalues(reference_path)
        output_eigen = read_eigenvalues(output_path)
        reference_tables = read_participation_tables(reference_path)
        output_tables = read_participation_tables(output_path)
        reference_blocks = read_result_blocks(reference_path)
        output_blocks = read_result_blocks(output_path)
    except OSError as error:
        print(f"FAIL {case_name}: {error}", file=sys.stderr)
        return 1
    eigen_ok = compare_case_eigenvalues(
        case_name, reference_eigen, output_eigen
    )
    table_ok = compare_participation_modal_sign(
        case_name, reference_tables, output_tables
    )
    block_ok = compare_result_blocks(
        case_name, reference_blocks, output_blocks
    )
    return 0 if eigen_ok and table_ok and block_ok else 1


def run_beamdy_nonharmonic_case(case_name, reference_path, output_path):
    """比较 beamdy11/12/13 非简谐周期响应算例：特征值表与 STEP 2 全部
    时间历史位移块（时间、节点号、vx/vy/vz），容差 rel 1e-4/abs 1e-8。"""
    try:
        reference_eigen = read_eigenvalues(reference_path)
        output_eigen = read_eigenvalues(output_path)
        reference_blocks = read_result_blocks(reference_path)
        output_blocks = read_result_blocks(output_path)
    except OSError as error:
        print(f"FAIL {case_name}: {error}", file=sys.stderr)
        return 1
    eigen_ok = compare_case_eigenvalues(
        case_name, reference_eigen, output_eigen
    )
    block_ok = compare_nonharmonic_blocks(
        case_name, reference_blocks, output_blocks
    )
    return 0 if eigen_ok and block_ok else 1


def compare_nonharmonic_blocks(case_name, reference_blocks, output_blocks):
    """按块顺序比较非简谐周期响应的全部时间历史结果块，允许时间为零的
    首块并输出绝对/相对/时间差统计。"""
    if not reference_blocks:
        print(f"FAIL {case_name} 时间历史位移：参考为空", file=sys.stderr)
        return False
    if len(reference_blocks) != len(output_blocks):
        print(
            f"FAIL {case_name} 时间历史位移块数：参考 "
            f"{len(reference_blocks)}，当前 {len(output_blocks)}",
            file=sys.stderr,
        )
        return False
    max_abs = 0.0
    max_rel = 0.0
    max_time_rel = 0.0
    for block_index, (expected_block, actual_block) in enumerate(
        zip(reference_blocks, output_blocks)
    ):
        expected_kind, expected_set, expected_time, expected_rows = (
            expected_block
        )
        actual_kind, actual_set, actual_time, actual_rows = actual_block
        if expected_kind != actual_kind or expected_set != actual_set:
            print(
                f"FAIL {case_name} 时间历史位移 第 {block_index + 1} 块类型："
                f"官方 {expected_kind}/{expected_set}，当前 "
                f"{actual_kind}/{actual_set}",
                file=sys.stderr,
            )
            return False
        time_difference = abs(actual_time - expected_time)
        if expected_time != 0.0:
            max_time_rel = max(
                max_time_rel, time_difference / abs(expected_time)
            )
        if not math.isclose(actual_time, expected_time, rel_tol=1.0e-4,
                            abs_tol=1.0e-8):
            print(
                f"FAIL {case_name} 时间历史位移 第 {block_index + 1} 块时间："
                f"官方 {expected_time:.7e}，当前 {actual_time:.7e}",
                file=sys.stderr,
            )
            return False
        if len(expected_rows) != len(actual_rows):
            print(
                f"FAIL {case_name} 时间历史位移 第 {block_index + 1} 块节点数："
                f"官方 {len(expected_rows)}，当前 {len(actual_rows)}",
                file=sys.stderr,
            )
            return False
        for expected_row, actual_row in zip(expected_rows, actual_rows):
            if expected_row[0] != actual_row[0]:
                print(
                    f"FAIL {case_name} 时间历史位移 第 {block_index + 1} 块"
                    f"节点号：官方 {expected_row[0]}，当前 {actual_row[0]}",
                    file=sys.stderr,
                )
                return False
            for component in range(1, 4):
                difference = abs(
                    actual_row[component] - expected_row[component]
                )
                max_abs = max(max_abs, difference)
                if abs(expected_row[component]) > 1.0e-6:
                    max_rel = max(
                        max_rel,
                        difference / abs(expected_row[component]),
                    )
                if not math.isclose(
                    actual_row[component], expected_row[component],
                    rel_tol=1.0e-4, abs_tol=1.0e-8
                ):
                    print(
                        f"FAIL {case_name} 时间历史位移 第 {block_index + 1} 块 "
                        f"节点 {expected_row[0]} 分量 {component}：官方 "
                        f"{expected_row[component]:.7e}，当前 "
                        f"{actual_row[component]:.7e}",
                        file=sys.stderr,
                    )
                    return False
    print(
        f"PASS {case_name} 时间历史位移：{len(reference_blocks)} 个时间块，"
        f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}，"
        f"最大时间相对差 {max_time_rel:.3e}"
    )
    return True


def parse_frd_result_blocks(path):
    """解析 FRD 结果块及其记录头，返回块名、头字段与节点行列表。

    每个结果块保存前一条 1PSTEP/100CL 头中的块序号、kode、频率时间、
    节点数量和步号，以及后续 -1 节点行的节点号与六个数值分量。
    """
    blocks = []
    header = None
    lines = path.read_text(encoding="ascii", errors="replace").splitlines()
    index = 0
    while index < len(lines):
        line = lines[index]
        if line.startswith("    1PSTEP"):
            pstep_counter = int(line[24:36])
            pstep_increment = int(line[36:48])
            pstep_step = int(line[48:60])
            header = None
            index += 1
            if index < len(lines) and lines[index].startswith("  100CL"):
                cl_line = lines[index]
                header = {
                    "pstep_counter": pstep_counter,
                    "pstep_increment": pstep_increment,
                    "pstep_step": pstep_step,
                    "kode_field": cl_line[7:12].strip(),
                    "time": parse_number(cl_line[12:24]),
                    "node_count": int(cl_line[24:36]),
                    "kode": cl_line[58:63].strip(),
                }
                index += 1
            continue
        if line.startswith(" -4"):
            name = line[3:].split()[0]
            index += 1
            component_lines = []
            while index < len(lines) and lines[index].startswith(" -5"):
                component_lines.append(lines[index].rstrip())
                index += 1
            rows = []
            while index < len(lines) and lines[index].startswith(" -1"):
                row = lines[index]
                node_id = int(row[3:13])
                values = [
                    parse_number(row[13 + 12 * k:13 + 12 * (k + 1)])
                    for k in range(6)
                ]
                rows.append((node_id, values))
                index += 1
            if index >= len(lines) or not lines[index].startswith(" -3"):
                raise ValueError("FRD 结果块缺少 -3 结束行")
            index += 1
            blocks.append(
                {
                    "name": name,
                    "header": header,
                    "components": component_lines,
                    "rows": rows,
                }
            )
            header = None
            continue
        index += 1
    return blocks


def compare_frd_block_group(case_name, label, block_name, reference_blocks,
                            output_blocks, abs_tol=2.0e-7):
    """比较指定名称的 FRD 结果块序列、记录头与六分量节点数值。"""
    expected = [block for block in reference_blocks
                if block["name"] == block_name]
    actual = [block for block in output_blocks
              if block["name"] == block_name]
    if not expected:
        print(f"FAIL {case_name} FRD {label}：参考块为空", file=sys.stderr)
        return False
    if len(expected) != len(actual):
        print(
            f"FAIL {case_name} FRD {label}：参考 {len(expected)} 个块，"
            f"当前 {len(actual)} 个",
            file=sys.stderr,
        )
        return False
    max_abs = 0.0
    max_rel = 0.0
    max_time_rel = 0.0
    row_count = 0
    for block_index, (expected_block, actual_block) in enumerate(
        zip(expected, actual)
    ):
        exp_header = expected_block["header"]
        act_header = actual_block["header"]
        if exp_header is None or act_header is None:
            print(
                f"FAIL {case_name} FRD {label} 第 {block_index + 1} 块："
                f"缺少 1PSTEP/100CL 记录头",
                file=sys.stderr,
            )
            return False
        for key in ("pstep_counter", "pstep_step", "kode_field", "node_count",
                    "kode"):
            if exp_header[key] != act_header[key]:
                print(
                    f"FAIL {case_name} FRD {label} 第 {block_index + 1} 块"
                    f"记录头字段 {key}：官方 {exp_header[key]}，"
                    f"当前 {act_header[key]}",
                    file=sys.stderr,
                )
                return False
        time_rel = (
            abs(act_header["time"] - exp_header["time"])
            / abs(exp_header["time"])
        )
        max_time_rel = max(max_time_rel, time_rel)
        if not math.isclose(act_header["time"], exp_header["time"],
                            rel_tol=1.0e-4, abs_tol=1.0e-8):
            print(
                f"FAIL {case_name} FRD {label} 第 {block_index + 1} 块时间："
                f"官方 {exp_header['time']:.7e}，"
                f"当前 {act_header['time']:.7e}",
                file=sys.stderr,
            )
            return False
        if expected_block["components"] != actual_block["components"]:
            print(
                f"FAIL {case_name} FRD {label} 第 {block_index + 1} 块："
                f"分量行定义与参考不一致",
                file=sys.stderr,
            )
            return False
        expected_rows = expected_block["rows"]
        actual_rows = actual_block["rows"]
        if len(expected_rows) != len(actual_rows):
            print(
                f"FAIL {case_name} FRD {label} 第 {block_index + 1} 块节点数："
                f"官方 {len(expected_rows)}，当前 {len(actual_rows)}",
                file=sys.stderr,
            )
            return False
        for expected_row, actual_row in zip(expected_rows, actual_rows):
            if expected_row[0] != actual_row[0]:
                print(
                    f"FAIL {case_name} FRD {label} 第 {block_index + 1} 块"
                    f"节点号：官方 {expected_row[0]}，当前 {actual_row[0]}",
                    file=sys.stderr,
                )
                return False
            for component in range(6):
                expected_value = expected_row[1][component]
                actual_value = actual_row[1][component]
                difference = abs(actual_value - expected_value)
                max_abs = max(max_abs, difference)
                if abs(expected_value) > 1.0e-6:
                    max_rel = max(
                        max_rel, difference / abs(expected_value)
                    )
                if not math.isclose(actual_value, expected_value,
                                    rel_tol=1.0e-4, abs_tol=abs_tol):
                    print(
                        f"FAIL {case_name} FRD {label} 第 {block_index + 1} 块 "
                        f"节点 {expected_row[0]} 分量 {component + 1}：官方 "
                        f"{expected_value:.7e}，当前 {actual_value:.7e}",
                        file=sys.stderr,
                    )
                    return False
            row_count += 1
    print(
        f"PASS {case_name} FRD {label}：{len(expected)} 个块，{row_count} 行，"
        f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}，"
        f"最大时间相对差 {max_time_rel:.3e}"
    )
    return True


def compare_beamdy20_frd(reference_blocks, output_blocks):
    """比较 beamdy20 FRD 的块顺序及应变实部/虚部和位移幅相块。"""
    reference_sequence = [block["name"] for block in reference_blocks]
    output_sequence = [block["name"] for block in output_blocks]
    if reference_sequence != output_sequence:
        print(
            f"FAIL beamdy20 FRD 块顺序：官方 {reference_sequence}，"
            f"当前 {output_sequence}",
            file=sys.stderr,
        )
        return False
    strain_real_ok = compare_frd_block_group(
        "beamdy20", "应变实部 TOSTRAIN", "TOSTRAIN",
        reference_blocks, output_blocks
    )
    strain_imag_ok = compare_frd_block_group(
        "beamdy20", "应变虚部 TOSTRAII", "TOSTRAII",
        reference_blocks, output_blocks
    )
    pdisp_ok = compare_frd_block_group(
        "beamdy20", "位移幅值/相位 PDISP", "PDISP",
        reference_blocks, output_blocks
    )
    return strain_real_ok and strain_imag_ok and pdisp_ok


def run_beamdy20_case(reference_dat, output_dat, reference_frd, output_frd):
    """比较 beamdy20 的特征值、参与坐标表以及 FRD 结果块。"""
    try:
        reference_eigen = read_eigenvalues(reference_dat)
        output_eigen = read_eigenvalues(output_dat)
        reference_tables = read_participation_tables(reference_dat)
        output_tables = read_participation_tables(output_dat)
        reference_blocks = parse_frd_result_blocks(reference_frd)
        output_blocks = parse_frd_result_blocks(output_frd)
    except (OSError, ValueError) as error:
        print(f"FAIL beamdy20: {error}", file=sys.stderr)
        return 1
    eigen_ok = compare_case_eigenvalues(
        "beamdy20", reference_eigen, output_eigen
    )
    table_ok = compare_participation_modal_sign(
        "beamdy20", reference_tables, output_tables
    )
    frd_ok = compare_beamdy20_frd(reference_blocks, output_blocks)
    return 0 if eigen_ok and table_ok and frd_ok else 1


def main():
    """解析命令行并运行稳态频响算例比较。"""
    usage = (
        "用法：compare_steady_examples.py "
        "{beamfstrucdamp,dashpot2,dashpot3,beamdy8,beamdy9,"
        "beamdy10,beamdy10dd,beamdy10bm,beamdy11,beamdy12,beamdy13,"
        "beamdy20} 参考DAT 输出DAT"
    )
    if len(sys.argv) == 6 and sys.argv[1] == "beamdy20":
        return run_beamdy20_case(
            Path(sys.argv[2]), Path(sys.argv[3]),
            Path(sys.argv[4]), Path(sys.argv[5])
        )
    if len(sys.argv) != 4:
        print(
            usage + "（beamdy20 另需 参考FRD 输出FRD）",
            file=sys.stderr,
        )
        return 2
    if sys.argv[1] in ("dashpot2", "dashpot3"):
        return run_generic_case(sys.argv[1], Path(sys.argv[2]),
                                Path(sys.argv[3]))
    if sys.argv[1] in ("beamdy8", "beamdy9", "beamdy10", "beamdy10dd",
                       "beamdy10bm"):
        return run_beamdy_case(sys.argv[1], Path(sys.argv[2]),
                               Path(sys.argv[3]))
    if sys.argv[1] in ("beamdy11", "beamdy12", "beamdy13"):
        return run_beamdy_nonharmonic_case(
            sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
        )
    if sys.argv[1] != "beamfstrucdamp":
        print(
            usage + "（beamdy20 另需 参考FRD 输出FRD）",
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
