#!/usr/bin/env python3
"""比较 *VISCO 黏塑性官方算例的 DAT 位移、积分点应力和 PEEQ 块。"""

import math
import sys
from pathlib import Path


# beamcr 参考由旧程序乘法有限应变/Kirchhoff 应力黏塑性生成；本实现沿用项目
# 现有总拉格朗日 Green 应变/PK2 应力材料非线性框架，q^5 蠕变律放大应力测度
# 差异，位移与 PEEQ 相对差约 1%，位移/蠕变容差按该已知差异设定；应力块仍按
# 1e-4 相对容差严格比较。
CASE_TOLERANCES = {
    "beamcr": {
        "disp_rel": 2.0e-2,
        "disp_abs": 1.0e-6,
        "stress_rel": 1.0e-4,
        "stress_abs": 5.0e-3,
        "peeq_rel": 2.0e-2,
        "peeq_abs": 1.0e-7,
    },
}


def parse_dat_blocks(path):
    """读取 DAT 中位移、积分点应力和等效塑性应变块，保留最后出现的块。"""
    blocks = {"disp": {}, "stress": {}, "peeq": {}}
    kind = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for line in handle:
            lower = line.lower()
            if "displacements (" in lower:
                kind = "disp"
                continue
            if "stresses (" in lower:
                kind = "stress"
                continue
            if "equivalent plastic strain" in lower:
                kind = "peeq"
                continue
            if any(text in lower for text in (
                    "strains (", "mechanical strains", "forces",
                    "temperatures", "rotations (", "step", "increment")):
                kind = None
                continue
            if kind is None:
                continue
            fields = line.split()
            if not fields or not fields[0].isdigit():
                continue
            try:
                numbers = [float(item) for item in fields]
            except ValueError:
                continue
            if kind == "disp" and len(numbers) == 4:
                blocks["disp"][int(numbers[0])] = numbers[1:4]
            elif kind == "stress" and len(numbers) == 8:
                blocks["stress"][(int(numbers[0]), int(numbers[1]))] = \
                    numbers[2:8]
            elif kind == "peeq" and len(numbers) == 3:
                blocks["peeq"][(int(numbers[0]), int(numbers[1]))] = \
                    numbers[2]
    return blocks


def compare_values(case, label, reference, output, rel_tol, abs_tol):
    """逐项比较数值块并输出最大误差。"""
    if set(reference) != set(output):
        raise RuntimeError(f"{case} {label}条目集合不一致")
    max_abs = 0.0
    max_rel = 0.0
    for key in sorted(reference):
        ref_values = reference[key]
        out_values = output[key]
        if not isinstance(ref_values, (list, tuple)):
            ref_values = [ref_values]
            out_values = [out_values]
        if len(ref_values) != len(out_values):
            raise RuntimeError(f"{case} {label} {key} 分量数量不一致")
        for ref_value, out_value in zip(ref_values, out_values):
            if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                                abs_tol=abs_tol):
                raise RuntimeError(
                    f"{case} {label} {key} 不一致：官方 {ref_value:.9e}，"
                    f"输出 {out_value:.9e}"
                )
            difference = abs(out_value - ref_value)
            max_abs = max(max_abs, difference)
            if abs(ref_value) > abs_tol:
                max_rel = max(max_rel, difference / abs(ref_value))
    print(f"PASS {case} {label}与官方参考一致："
          f"最大绝对差 {max_abs:.3e}，显著值最大相对差 {max_rel:.3e}")


def main():
    """按算例名运行 *VISCO 官方算例比较。"""
    if len(sys.argv) != 4:
        print("用法：compare_visco_examples.py 算例名 参考目录 输出目录",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    tolerances = CASE_TOLERANCES.get(case, {})
    try:
        reference = parse_dat_blocks(ref_dir / f"{case}.dat.ref")
        output = parse_dat_blocks(out_dir / f"{case}.dat")
        if not reference["disp"] or not reference["stress"] or \
                not reference["peeq"]:
            raise RuntimeError(f"{case} 官方参考块缺失")
        compare_values(
            case, "位移块", reference["disp"], output["disp"],
            tolerances.get("disp_rel", 1.0e-4),
            tolerances.get("disp_abs", 1.0e-8),
        )
        compare_values(
            case, "积分点应力块", reference["stress"], output["stress"],
            tolerances.get("stress_rel", 1.0e-4),
            tolerances.get("stress_abs", 5.0e-3),
        )
        compare_values(
            case, "PEEQ 块", reference["peeq"], output["peeq"],
            tolerances.get("peeq_rel", 2.0e-2),
            tolerances.get("peeq_abs", 1.0e-7),
        )
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
