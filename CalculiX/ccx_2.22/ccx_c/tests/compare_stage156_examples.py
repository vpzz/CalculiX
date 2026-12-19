#!/usr/bin/env python3
"""阶段156：比较静态+耦合稳态两步混合官方算例 beamt6 的 DAT 结果块。"""

import math
import re
import sys
from pathlib import Path

# 容差依据：
# - beamt6 参考 .dat 为 6 位小数科学计数（E14.7 时间、E14.6 结果），
#   位移约 1e-1 量级，参考舍入约 1e-8；本实现位移与参考最大绝对差约
#   6.7e-11（第一步 5.2e-14），取位移绝对容差 1e-8、相对容差 1e-4。
# - 温度为 0/500/1000 精确值，取绝对/相对容差 1e-6。
# - 第一/第二步物理应力为零；参考应力为数值噪声（第一步约 1e-10，
#   第二步第一增量约 9.6e-7、第二增量约 1.2e-7），本实现应力噪声更小，
#   按参考噪声量级取绝对容差 1e-5；仅对 |ref|>1e-3 的显著分量启用
#   相对容差 1e-3（本算例无此类分量）。
TOLERANCE = {
    "disp_abs": 1.0e-8,
    "disp_rel": 1.0e-4,
    "temp_abs": 1.0e-6,
    "temp_rel": 1.0e-6,
    "stress_abs": 1.0e-5,
    "stress_rel": 1.0e-3,
}


def parse_dat(path):
    """解析 STEP/INCREMENT 块中的位移、温度与积分点应力。"""
    snapshots = []
    current_step = 1
    snapshot = None
    block = None
    with Path(path).open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            line = raw.rstrip("\n")
            match = re.search(r"S T E P\s+(\d+)", line)
            if match:
                current_step = int(match.group(1))
                snapshot = None
                block = None
                continue
            match = re.search(r"INCREMENT\s+(\d+)", line)
            if match:
                snapshot = {
                    "step": current_step,
                    "increment": int(match.group(1)),
                    "blocks": [],
                }
                snapshots.append(snapshot)
                block = None
                continue
            lowered = line.lower()
            kind = None
            if "displacements (" in lowered:
                kind = "U"
            elif "temperatures for" in lowered:
                kind = "NT"
            elif "stresses (" in lowered:
                kind = "S"
            if kind is not None:
                match = re.search(
                    r"for set (\S+).*time\s+([0-9.Ee+-]+)", line)
                if snapshot is None:
                    raise RuntimeError("DAT 结果块位于 INCREMENT 之前")
                block = {
                    "kind": kind,
                    "set": match.group(1).lower() if match else "",
                    "time": float(match.group(2)) if match else None,
                    "rows": {},
                }
                snapshot["blocks"].append(block)
                continue
            if block is None or not line.strip():
                continue
            fields = line.split()
            try:
                if block["kind"] == "U" and len(fields) == 4:
                    block["rows"][int(fields[0])] = [
                        float(value) for value in fields[1:4]
                    ]
                elif block["kind"] == "NT" and len(fields) == 2:
                    block["rows"][int(fields[0])] = [
                        float(fields[1])
                    ]
                elif block["kind"] == "S" and len(fields) == 8:
                    block["rows"][(int(fields[0]), int(fields[1]))] = [
                        float(value) for value in fields[2:8]
                    ]
            except ValueError:
                continue
    return snapshots


def compare_values(case, label, ref_map, out_map, abs_tol, rel_tol,
                   significant):
    """比较节点或积分点结果映射并返回最大绝对/相对差。"""
    if set(ref_map) != set(out_map):
        raise RuntimeError(
            f"{case} {label} 键集合不一致：官方 {len(ref_map)}，输出 "
            f"{len(out_map)}")
    max_abs = 0.0
    max_rel = 0.0
    for key in sorted(ref_map):
        ref_values = ref_map[key]
        out_values = out_map[key]
        if len(ref_values) != len(out_values):
            raise RuntimeError(f"{case} {label} 键 {key} 分量数不一致")
        for index, (ref_value, out_value) in enumerate(
                zip(ref_values, out_values)):
            if not (math.isfinite(ref_value) and math.isfinite(out_value)):
                raise RuntimeError(
                    f"{case} {label} 键 {key} 分量 {index} 含非有限值")
            if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                                abs_tol=abs_tol):
                raise RuntimeError(
                    f"{case} {label} 键 {key} 分量 {index} 不一致："
                    f"官方 {ref_value:.9e}，输出 {out_value:.9e}")
            difference = abs(out_value - ref_value)
            max_abs = max(max_abs, difference)
            if abs(ref_value) > significant:
                max_rel = max(max_rel, difference / abs(ref_value))
    return max_abs, max_rel


def compare_case(case, ref_path, out_path):
    """按 STEP/INCREMENT/时间/块类型/结果集合比较全部 DAT 块。"""
    if case != "beamt6":
        raise RuntimeError(f"未配置算例：{case}")
    ref_snapshots = parse_dat(ref_path)
    out_snapshots = parse_dat(out_path)
    if not ref_snapshots:
        raise RuntimeError(f"{case} 官方 .dat.ref 缺少结果块")
    if len(ref_snapshots) != len(out_snapshots):
        raise RuntimeError(
            f"{case} 结果快照数量不一致：官方 {len(ref_snapshots)}，输出 "
            f"{len(out_snapshots)}")
    for ref_snap, out_snap in zip(ref_snapshots, out_snapshots):
        if (ref_snap["step"], ref_snap["increment"]) != (
                out_snap["step"], out_snap["increment"]):
            raise RuntimeError(
                f"{case} STEP/INCREMENT 不一致：官方 "
                f"{ref_snap['step']}/{ref_snap['increment']}，输出 "
                f"{out_snap['step']}/{out_snap['increment']}")
        if len(ref_snap["blocks"]) != len(out_snap["blocks"]):
            raise RuntimeError(
                f"{case} STEP {ref_snap['step']} INCREMENT "
                f"{ref_snap['increment']} 结果块数量不一致")
        summaries = []
        for ref_block, out_block in zip(
                ref_snap["blocks"], out_snap["blocks"]):
            if ref_block["kind"] != out_block["kind"]:
                raise RuntimeError(
                    f"{case} 结果块类型或顺序不一致："
                    f"{ref_block['kind']} 对 {out_block['kind']}")
            if (ref_block["set"] != out_block["set"]):
                raise RuntimeError(
                    f"{case} {ref_block['kind']} 集合名不一致："
                    f"{ref_block['set']} 对 {out_block['set']}")
            if ref_block["time"] is None or out_block["time"] is None or \
                    not math.isclose(ref_block["time"], out_block["time"],
                                     rel_tol=1.0e-6, abs_tol=1.0e-9):
                raise RuntimeError(
                    f"{case} {ref_block['kind']} 时间不一致："
                    f"{ref_block['time']} 对 {out_block['time']}")
            if ref_block["kind"] == "U":
                max_abs, max_rel = compare_values(
                    case, "位移", ref_block["rows"], out_block["rows"],
                    TOLERANCE["disp_abs"], TOLERANCE["disp_rel"], 1.0e-8)
                summaries.append(
                    f"U 最大绝对差 {max_abs:.3e}，显著分量最大相对差 "
                    f"{max_rel:.3e}")
            elif ref_block["kind"] == "NT":
                max_abs, max_rel = compare_values(
                    case, "温度", ref_block["rows"], out_block["rows"],
                    TOLERANCE["temp_abs"], TOLERANCE["temp_rel"], 1.0e-8)
                summaries.append(
                    f"NT 最大绝对差 {max_abs:.3e}，显著分量最大相对差 "
                    f"{max_rel:.3e}")
            else:
                max_abs, max_rel = compare_values(
                    case, "应力", ref_block["rows"], out_block["rows"],
                    TOLERANCE["stress_abs"],
                    TOLERANCE["stress_rel"], 1.0e-3)
                summaries.append(
                    f"S 最大绝对差 {max_abs:.3e}，显著分量最大相对差 "
                    f"{max_rel:.3e}")
        print(
            f"PASS {case} STEP {ref_snap['step']} INCREMENT "
            f"{ref_snap['increment']} time {ref_block['time']:.1f}："
            + "；".join(summaries))


def main():
    """命令行入口：case、官方参考目录、输出目录。"""
    if len(sys.argv) != 4:
        raise SystemExit(
            "用法：compare_stage156_examples.py CASE REF_DIR OUT_DIR")
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    compare_case(case, ref_dir / f"{case}.dat.ref", out_dir / f"{case}.dat")


if __name__ == "__main__":
    main()
