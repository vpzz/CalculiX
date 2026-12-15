#!/usr/bin/env python3
"""比较 PIPE 梁官方算例的位移和模态频率与参考结果。"""

import math
import sys
from pathlib import Path


def read_tip_displacement(path):
    """读取 .dat 位移块中节点 1 的 vx 分量。"""
    in_displacement = False
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if "displacements (vx,vy,vz)" in raw:
            in_displacement = True
            continue
        if not in_displacement:
            continue
        fields = raw.split()
        if len(fields) < 4:
            continue
        try:
            node = int(fields[0])
            values = [float(fields[index]) for index in range(1, 4)]
        except ValueError:
            continue
        if node == 1:
            return values[0]
    raise ValueError(f"{path} 缺少节点 1 位移")


def read_modal_frequencies(path):
    """读取 .dat 模态表，返回 (模态号, cycles/time) 列表。"""
    in_table = False
    modes = []
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if "E I G E N V A L U E" in raw:
            in_table = True
            continue
        if not in_table:
            continue
        fields = raw.split()
        if len(fields) < 5:
            if modes:
                break
            continue
        try:
            mode = int(fields[0])
            frequency = float(fields[3])
        except ValueError:
            if modes:
                break
            continue
        modes.append((mode, frequency))
    if not modes:
        raise ValueError(f"{path} 缺少模态频率表")
    return modes


def check_static(name, reference, output, tolerance):
    """比较一个静力算例的节点 1 vx。"""
    ref_value = read_tip_displacement(reference)
    out_value = read_tip_displacement(output)
    if not math.isclose(out_value, ref_value, rel_tol=tolerance,
                        abs_tol=1.0e-10):
        print(f"FAIL {name} 节点1 vx：官方 {ref_value:.9e}，"
              f"输出 {out_value:.9e}，容差 {tolerance:.1%}",
              file=sys.stderr)
        return False
    print(f"PASS {name} 节点1 vx 与官方参考一致（容差 {tolerance:.1%}）")
    return True


def check_modal(name, reference, output, tolerance):
    """比较全部参考模态频率。"""
    ref_modes = read_modal_frequencies(reference)
    out_modes = read_modal_frequencies(output)
    out_map = dict(out_modes)
    for mode, ref_value in ref_modes:
        if mode not in out_map:
            print(f"FAIL {name} 缺少第 {mode} 阶模态", file=sys.stderr)
            return False
        out_value = out_map[mode]
        if not math.isclose(out_value, ref_value, rel_tol=tolerance,
                            abs_tol=1.0e-8):
            print(f"FAIL {name} 第 {mode} 阶频率：官方 {ref_value:.9e}，"
                  f"输出 {out_value:.9e}，容差 {tolerance:.1%}",
                  file=sys.stderr)
            return False
    print(f"PASS {name} {len(ref_modes)} 阶模态频率与官方参考一致"
          f"（容差 {tolerance:.1%}）")
    return True


def main():
    """按命令行给出的类型、参考文件和输出文件执行比较。"""
    if len(sys.argv) != 5:
        print("用法：compare_pipe_examples.py static|modal 名称 参考文件 输出文件",
              file=sys.stderr)
        return 2
    kind = sys.argv[1]
    name = sys.argv[2]
    reference = Path(sys.argv[3])
    output = Path(sys.argv[4])
    tolerance = 0.02
    try:
        if kind == "static":
            passed = check_static(name, reference, output, tolerance)
        elif kind == "modal":
            passed = check_modal(name, reference, output, tolerance)
        else:
            print(f"未知比较类型：{kind}", file=sys.stderr)
            return 2
    except (OSError, ValueError) as error:
        print(f"FAIL {name}: {error}", file=sys.stderr)
        return 1
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
