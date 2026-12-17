#!/usr/bin/env python3
"""比较阶段122官方 beamimpdy 隐式动力/阻尼算例的 DAT 位移与 FRD ENER。"""

import math
import sys
from pathlib import Path

from compare_stage120_dynamics import compare_dat, parse_ener_frd


def compare_energy(reference, output, case):
    """比较 FRD ENER 块；旧参考外推使用截断 a8 常数，ENER 采用 5e-4 相对容差。"""
    ref_blocks = parse_ener_frd(reference)
    out_blocks = parse_ener_frd(output)
    if not ref_blocks or len(ref_blocks) != len(out_blocks):
        print(
            f"FAIL {case} FRD ENER 块数：官方 {len(ref_blocks)}，"
            f"当前 {len(out_blocks)}",
            file=sys.stderr,
        )
        return False
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref, out) in enumerate(zip(ref_blocks, out_blocks)):
        if (
            ref["increment"] != out["increment"]
            or ref["time"] is None
            or out["time"] is None
            or ref["count"] != out["count"]
            or not math.isclose(
                ref["time"], out["time"], rel_tol=1e-6, abs_tol=1e-18
            )
            or len(ref["nodes"]) != len(out["nodes"])
        ):
            print(
                f"FAIL {case} FRD ENER 第 {index + 1} 块头/增量/时间/节点数"
                "不一致",
                file=sys.stderr,
            )
            return False
        for (rn, rv), (on, ov) in zip(ref["nodes"], out["nodes"]):
            if rn != on:
                print(
                    f"FAIL {case} FRD ENER 第 {index + 1} 块节点顺序不一致",
                    file=sys.stderr,
                )
                return False
            diff = abs(ov - rv)
            max_abs = max(max_abs, diff)
            if abs(rv) > 1.0e-12:
                max_rel = max(max_rel, diff / abs(rv))
            if not math.isclose(ov, rv, rel_tol=5.0e-4, abs_tol=1.0e-10):
                print(
                    f"FAIL {case} FRD ENER 第 {index + 1} 块节点 {rn}："
                    f"官方 {rv:.7e}，当前 {ov:.7e}",
                    file=sys.stderr,
                )
                return False
    print(
        f"PASS {case} FRD ENER：{len(ref_blocks)} 块，"
        f"最大绝对差 {max_abs:.3e}，最大相对差 {max_rel:.3e}"
    )
    return True


def main():
    """解析命令行并比较指定算例的 DAT 与 FRD ENER 参考。"""
    if len(sys.argv) != 6:
        print(
            "用法：compare_stage122_dynamics.py CASE 参考DAT 输出DAT "
            "参考FRD 输出FRD",
            file=sys.stderr,
        )
        return 2
    case = sys.argv[1]
    try:
        ok_dat = compare_dat(Path(sys.argv[2]), Path(sys.argv[3]), case)
        ok_frd = compare_energy(Path(sys.argv[4]), Path(sys.argv[5]), case)
    except OSError as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0 if ok_dat and ok_frd else 1


if __name__ == "__main__":
    sys.exit(main())
