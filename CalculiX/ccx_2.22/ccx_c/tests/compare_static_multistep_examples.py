#!/usr/bin/env python3
"""比较两步线性静力官方算例的两步 FRD/DAT 结果块。"""

import math
import sys
from pathlib import Path


FRD_RESULT_COMPONENTS = {
    "DISP": 3, "FORC": 3, "STRESS": 6, "TOSTRAIN": 6,
    "MESTRAIN": 6, "THSTRAIN": 6, "PE": 1,
}


def parse_frd_steps(path):
    """按 1PSTEP 分块读取 FRD 各分析步的结果块。"""
    steps = []
    current = None
    mode = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            line = raw.rstrip("\n")
            if line.startswith("    1PSTEP"):
                fields = line.split()
                step_number = int(fields[1]) if len(fields) > 1 else 1
                current = {
                    "step": step_number,
                    "time": None,
                    "blocks": {},
                }
                steps.append(current)
                mode = None
                continue
            if line.startswith("  100CL"):
                if current is not None:
                    fields = line.split()
                    current["time"] = float(fields[2])
                continue
            if line.startswith(" -4"):
                fields = line.split()
                if (current is not None and len(fields) >= 2 and
                        fields[1] in FRD_RESULT_COMPONENTS):
                    mode = fields[1]
                    current["blocks"].setdefault(mode, {})
                else:
                    mode = None
                continue
            if line.startswith(" -3"):
                mode = None
                continue
            if current is None or mode is None or not line.startswith(" -1"):
                continue
            try:
                node_id = int(line[3:13])
                count = FRD_RESULT_COMPONENTS[mode]
                current["blocks"][mode][node_id] = [
                    float(line[13 + 12 * index:25 + 12 * index])
                    for index in range(count)
                ]
            except ValueError:
                continue
    return steps


def parse_dat_steps(path):
    """按 S T E P 标题分块读取 DAT 位移块，返回每步的节点位移表。"""
    steps = []
    current = None
    in_disp = False
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            line = raw.rstrip("\n")
            stripped = line.strip()
            if "S T E P" in line:
                try:
                    step_number = int(stripped.split()[-1])
                except ValueError:
                    continue
                current = {"step": step_number, "disp": {}}
                steps.append(current)
                in_disp = False
                continue
            if "displacements (" in line.lower():
                in_disp = current is not None
                continue
            if not stripped or current is None:
                continue
            if "for set" in stripped.lower() or "time" in stripped.lower():
                continue
            if "increment" in stripped.lower():
                in_disp = False
                continue
            if not in_disp:
                continue
            fields = stripped.split()
            if len(fields) != 4:
                continue
            try:
                current["disp"][int(fields[0])] = [
                    float(fields[1]), float(fields[2]), float(fields[3])
                ]
            except ValueError:
                continue
    return steps


def compare_frd_disp_two_step(case, ref_steps, out_steps):
    """比较两步 FRD DISP 块的步号、时间和节点位移。"""
    if len(ref_steps) != 2 or len(out_steps) != 2:
        raise RuntimeError(
            f"{case} FRD 步块数量不一致：官方 {len(ref_steps)}，"
            f"输出 {len(out_steps)}")
    for ref_step, out_step in zip(ref_steps, out_steps):
        if ref_step["step"] != out_step["step"]:
            raise RuntimeError(f"{case} FRD 步号不一致")
        if (ref_step["time"] is None or out_step["time"] is None or
                not math.isclose(ref_step["time"], out_step["time"],
                                 rel_tol=1.0e-6, abs_tol=1.0e-9)):
            raise RuntimeError(
                f"{case} 第 {ref_step['step']} 步时间不一致："
                f"官方 {ref_step['time']}，输出 {out_step['time']}")
        if "DISP" not in ref_step["blocks"] or \
                "DISP" not in out_step["blocks"]:
            raise RuntimeError(f"{case} FRD DISP 块缺失")
        ref_map = ref_step["blocks"]["DISP"]
        out_map = out_step["blocks"]["DISP"]
        if set(ref_map) != set(out_map):
            raise RuntimeError(
                f"{case} 第 {ref_step['step']} 步 DISP 节点集合不一致")
        max_abs = 0.0
        max_rel = 0.0
        for node_id in sorted(ref_map):
            for index, (ref_value, out_value) in enumerate(
                    zip(ref_map[node_id], out_map[node_id])):
                if not math.isclose(out_value, ref_value, rel_tol=1.0e-4,
                                    abs_tol=1.0e-8):
                    raise RuntimeError(
                        f"{case} 第 {ref_step['step']} 步节点 {node_id} "
                        f"分量 {index + 1} 不一致：官方 {ref_value:.9e}，"
                        f"输出 {out_value:.9e}")
                diff = abs(out_value - ref_value)
                max_abs = max(max_abs, diff)
                if abs(ref_value) > 1.0e-8:
                    max_rel = max(max_rel, diff / abs(ref_value))
        print(f"PASS {case} 第 {ref_step['step']} 步 .frd DISP 与官方参考"
              f"一致：最大绝对差 {max_abs:.3e}，显著值最大相对差 {max_rel:.3e}")


def compare_dat_disp_two_step(case, ref_steps, out_steps):
    """比较两步 DAT 位移块的步号与节点位移。"""
    if len(ref_steps) != 2 or len(out_steps) != 2:
        raise RuntimeError(
            f"{case} DAT 步块数量不一致：官方 {len(ref_steps)}，"
            f"输出 {len(out_steps)}")
    for ref_step, out_step in zip(ref_steps, out_steps):
        if ref_step["step"] != out_step["step"]:
            raise RuntimeError(f"{case} DAT 步号不一致")
        ref_map = ref_step["disp"]
        out_map = out_step["disp"]
        if not ref_map or set(ref_map) != set(out_map):
            raise RuntimeError(
                f"{case} 第 {ref_step['step']} 步位移节点集合不一致")
        max_abs = 0.0
        max_rel = 0.0
        for node_id in sorted(ref_map):
            for index, (ref_value, out_value) in enumerate(
                    zip(ref_map[node_id], out_map[node_id])):
                if not math.isclose(out_value, ref_value, rel_tol=1.0e-4,
                                    abs_tol=1.0e-8):
                    raise RuntimeError(
                        f"{case} 第 {ref_step['step']} 步节点 {node_id} "
                        f"分量 {index + 1} 不一致：官方 {ref_value:.9e}，"
                        f"输出 {out_value:.9e}")
                diff = abs(out_value - ref_value)
                max_abs = max(max_abs, diff)
                if abs(ref_value) > 1.0e-8:
                    max_rel = max(max_rel, diff / abs(ref_value))
        print(f"PASS {case} 第 {ref_step['step']} 步 .dat 位移与官方参考"
              f"一致：最大绝对差 {max_abs:.3e}，显著值最大相对差 {max_rel:.3e}")


def compare_changesolidsection(ref_dir, out_dir):
    """比较 changesolidsection 的空 DAT 与两步 FRD 位移块。"""
    ref_dat = ref_dir / "changesolidsection.dat.ref"
    out_dat = out_dir / "changesolidsection.dat"
    if ref_dat.read_text(encoding="ascii", errors="replace").strip() != "":
        raise RuntimeError("官方 changesolidsection.dat.ref 应为空")
    if out_dat.read_text(encoding="ascii", errors="replace").strip() != "":
        raise RuntimeError("输出 changesolidsection.dat 应为空")
    print("PASS changesolidsection .dat 为空与官方参考一致")
    ref_steps = parse_frd_steps(ref_dir / "changesolidsection.frd.ref")
    out_steps = parse_frd_steps(out_dir / "changesolidsection.frd")
    compare_frd_disp_two_step("changesolidsection", ref_steps, out_steps)


def main():
    """根据算例名称运行对应两步比较。"""
    if len(sys.argv) != 4:
        print("用法：compare_static_multistep_examples.py 算例名 参考目录 "
              "输出目录", file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    try:
        if case == "changesolidsection":
            compare_changesolidsection(ref_dir, out_dir)
        elif case in ("rot1", "rot2"):
            compare_dat_disp_two_step(
                case, parse_dat_steps(ref_dir / f"{case}.dat.ref"),
                parse_dat_steps(out_dir / f"{case}.dat"))
        else:
            print(f"未知多步算例：{case}", file=sys.stderr)
            return 2
    except (OSError, RuntimeError, ValueError, IndexError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
