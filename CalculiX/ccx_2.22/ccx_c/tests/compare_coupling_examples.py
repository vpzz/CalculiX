#!/usr/bin/env python3
"""比较分布耦合官方算例的 .dat SECTION PRINT 统计块。"""

import math
import sys
from pathlib import Path


REL_TOL = 1.0e-4
ABS_TOL = 1.0e-6
SCALE_FACTOR = 1.0e-5
SECTION_PRINT_CASES = (
    "coupling1", "coupling2", "coupling6", "coupling7", "coupling8",
    "coupling9", "coupling10", "coupling11", "coupling12",
    "coupling3", "cyl",
)


def parse_section_print_blocks(path):
    """读取 .dat 中 *SECTION PRINT 统计块的全部数值字段。"""
    blocks = []
    current = None
    field = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for line in handle:
            stripped = line.strip()
            lowered = line.lower()
            if "statistics for surface set" in lowered:
                if current is not None:
                    blocks.append(current)
                parts = stripped.split()
                surface = parts[4] if len(parts) >= 5 else ""
                time_value = None
                if " and time " in lowered:
                    tail = stripped.split(" and time ", 1)[1].strip()
                    try:
                        time_value = float(tail)
                    except ValueError:
                        time_value = None
                current = {"surface": surface, "time": time_value}
                field = None
                continue
            if current is None:
                continue
            if "total surface force" in lowered:
                field = "force"
                continue
            if "center of gravity and mean normal" in lowered:
                field = "center"
                continue
            if "moment about the center of gravity" in lowered:
                field = "moment_center"
                continue
            if "area, normal force" in lowered:
                field = "summary"
                continue
            if field is None or not stripped:
                continue
            try:
                values = [float(item) for item in stripped.split()]
            except ValueError:
                continue
            if field == "force" and len(values) == 6:
                current["force"] = values[:3]
                current["moment_origin"] = values[3:]
            elif field == "center" and len(values) == 6:
                current["center"] = values[:3]
                current["normal"] = values[3:]
            elif field == "moment_center" and len(values) == 3:
                current["moment_center"] = values
            elif field == "summary" and len(values) == 5:
                current["area"] = values[0]
                current["normal_force"] = values[1]
                current["shear_force"] = values[2]
                current["torque"] = values[3]
                current["bending_moment"] = values[4]
            else:
                continue
            field = None
    if current is not None:
        blocks.append(current)
    for block in blocks:
        for key in ("force", "moment_origin", "center", "normal",
                    "moment_center", "area", "normal_force", "shear_force",
                    "torque", "bending_moment", "time"):
            if key not in block:
                raise RuntimeError(f".dat SECTION PRINT 块缺少字段 {key}")
    return blocks


def block_scale(block):
    """取统计块中数值幅值作为近零分量的舍入噪声尺度。"""
    values = []
    for key in ("force", "moment_origin", "center", "normal",
                "moment_center"):
        values.extend(abs(float(item)) for item in block[key])
    for key in ("area", "normal_force", "shear_force", "torque",
                "bending_moment"):
        values.append(abs(float(block[key])))
    return max(values) if values else 1.0


def compare_coupling(case, ref_dir, out_dir):
    """比较一个分布耦合算例的 SECTION PRINT 统计块并输出 PASS 行。"""
    ref_path = ref_dir / f"{case}.dat.ref"
    out_path = out_dir / f"{case}.dat"
    if not ref_path.exists():
        raise RuntimeError(f"官方参考文件不存在：{ref_path}")
    if not out_path.exists():
        raise RuntimeError(f"输出文件不存在：{out_path}")
    ref_blocks = parse_section_print_blocks(ref_path)
    out_blocks = parse_section_print_blocks(out_path)
    if not ref_blocks:
        raise RuntimeError("官方参考缺少 SECTION PRINT 统计块")
    if len(ref_blocks) != len(out_blocks):
        raise RuntimeError(
            f"SECTION PRINT 块数量不一致：官方 {len(ref_blocks)}，"
            f"输出 {len(out_blocks)}")
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref_block, out_block) in enumerate(
            zip(ref_blocks, out_blocks)):
        if ref_block["surface"] != out_block["surface"]:
            raise RuntimeError(
                f"第 {index + 1} 块表面名不一致：官方 "
                f"{ref_block['surface']}，输出 {out_block['surface']}")
        rel = REL_TOL
        abs_floor = max(ABS_TOL, SCALE_FACTOR * block_scale(ref_block))
        pairs = [("时间", ref_block["time"], out_block["time"], True)]
        for label, key in (("总力", "force"), ("总力矩", "moment_origin"),
                           ("重心", "center"), ("平均法向", "normal"),
                           ("绕重心力矩", "moment_center")):
            for component, (ref_value, out_value) in enumerate(
                    zip(ref_block[key], out_block[key])):
                pairs.append((f"{label}分量 {component}", ref_value,
                              out_value, False))
        for key, label in (("area", "面积"),
                           ("normal_force", "法向力"),
                           ("shear_force", "剪力"),
                           ("torque", "扭矩"),
                           ("bending_moment", "弯矩")):
            pairs.append((label, ref_block[key], out_block[key], False))
        for label, ref_value, out_value, time_field in pairs:
            if not (math.isfinite(ref_value) and math.isfinite(out_value)):
                raise RuntimeError(f"统计块 {label} 含非有限值")
            abs_tol = ABS_TOL if time_field else abs_floor
            if not math.isclose(out_value, ref_value, rel_tol=rel,
                                abs_tol=abs_tol):
                raise RuntimeError(
                    f"表面 {ref_block['surface']} {label} 不一致："
                    f"官方 {ref_value:.9e}，输出 {out_value:.9e}，"
                    f"rel {rel:.1e}/abs {abs_tol:.3e}")
            diff = abs(out_value - ref_value)
            if diff > max_abs:
                max_abs = diff
            if abs(ref_value) > abs_floor:
                relative = diff / abs(ref_value)
                if relative > max_rel:
                    max_rel = relative
    print(f"PASS {case} .dat SECTION PRINT 统计块与官方参考一致："
          f"{len(ref_blocks)} 个表面，最大绝对差 {max_abs:.3e}，"
          f"显著值最大相对差 {max_rel:.3e}")


def main():
    """根据算例名称运行对应比较。"""
    if len(sys.argv) != 4:
        print("用法：compare_coupling_examples.py 算例名 参考目录 输出目录",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    try:
        if case not in SECTION_PRINT_CASES:
            raise RuntimeError(f"未知算例：{case}")
        compare_coupling(case, ref_dir, out_dir)
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
