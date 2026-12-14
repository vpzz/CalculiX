#!/usr/bin/env python3
"""比较阶段3官方 B31 梁算例的最大节点位移。"""

import math
import sys
from pathlib import Path


def max_displacement(path):
    """读取 FRD 文件 DISP 块并返回最大平移分量绝对值。"""
    maximum = 0.0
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
            values = [float(raw[13 + 12 * index:25 + 12 * index])
                      for index in range(3)]
        except ValueError:
            continue
        maximum = max(maximum, max(abs(value) for value in values))
    return maximum


def main():
    """比较官方参考与当前输出的最大位移。"""
    if len(sys.argv) != 3:
        print("用法：compare_stage3_examples.py 参考FRD 输出FRD", file=sys.stderr)
        return 2
    reference = Path(sys.argv[1])
    output = Path(sys.argv[2])
    try:
        ref_value = max_displacement(reference)
        out_value = max_displacement(output)
    except OSError as error:
        print(f"FAIL b31: {error}", file=sys.stderr)
        return 1
    if ref_value <= 0.0 or not math.isclose(out_value, ref_value,
                                            rel_tol=0.01, abs_tol=1.0e-8):
        print(f"FAIL b31 最大位移：官方 {ref_value:.9e}，输出 {out_value:.9e}",
              file=sys.stderr)
        return 1
    dat_path = output.with_suffix(".dat")
    if not dat_path.exists() or "stresses" not in dat_path.read_text(
            encoding="ascii", errors="replace"):
        print("FAIL b31 .dat 缺少应力输出块", file=sys.stderr)
        return 1
    print("PASS b31 最大节点位移与官方参考一致")
    return 0


if __name__ == "__main__":
    sys.exit(main())
