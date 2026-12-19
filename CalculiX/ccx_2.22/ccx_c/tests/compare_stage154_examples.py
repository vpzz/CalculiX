#!/usr/bin/env python3
"""阶段154：比较多步接触静力算例 friction2/friction3 的 DAT 接触打印块。"""

import math
import re
import sys
from pathlib import Path


# 容差依据：参考 .dat.ref 仅输出 7 位有效数字（E13.6/E14.7），主要压力与
# 切向分量在 6～7 位数字内一致；小切向分量（如 step2 切向应力 tang1 约
# 1e-3 对 8.5e-4，绝对差 3.6e-4）由接触滑移迭代路径/线性求解器选择差异
# 产生，远小于压力/主滑移分量，按绝对容差 1e-3 比较；多步累计时间与步号
# 必须严格一致。接触位移相对容差 1e-5、绝对容差 1e-6；接触应力相对容差
# 1e-4、绝对容差 1e-3。增量号因直接求解器与旧迭代缩放求解器收敛路径不同
# 允许不同，但输出块必须位于分析步末（FREQUENCY=100 只打印最后增量）。
TOLERANCES = {
    "friction2": {
        "disp_rel": 1.0e-5,
        "disp_abs": 1.0e-6,
        "stress_rel": 1.0e-4,
        "stress_abs": 1.0e-3,
    },
    "friction3": {
        "disp_rel": 1.0e-5,
        "disp_abs": 1.0e-6,
        "stress_rel": 1.0e-4,
        "stress_abs": 1.0e-3,
    },
}
DISPLACEMENT_HEADER = (
    "relative contact displacement (slave node,normal,tang1,tang2) "
    "for all contact elements and time"
)
STRESS_HEADER = (
    "contact stress (slave node,press,tang1,tang2) "
    "for all contact elements and time"
)
SIGNIFICANT_DISP = 1.0e-3
SIGNIFICANT_STRESS = 1.0e-2


def parse_contact_dat(path):
    """解析步号、增量号、时间与 CDISP/CSTRESS 节点行。"""
    blocks = []
    step = None
    increment = None
    current = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            line = raw.rstrip("\n")
            match = re.search(r"S T E P\s+(\d+)", line)
            if match:
                step = int(match.group(1))
                increment = None
                current = None
                continue
            match = re.search(r"INCREMENT\s+(\d+)", line)
            if match:
                increment = int(match.group(1))
                current = None
                continue
            if DISPLACEMENT_HEADER in line:
                tail = line.split("time", 1)[1].strip()
                current = {
                    "step": step,
                    "increment": increment,
                    "kind": "CDISP",
                    "time": float(tail),
                    "rows": [],
                }
                blocks.append(current)
                continue
            if STRESS_HEADER in line:
                tail = line.split("time", 1)[1].strip()
                current = {
                    "step": step,
                    "increment": increment,
                    "kind": "CSTRESS",
                    "time": float(tail),
                    "rows": [],
                }
                blocks.append(current)
                continue
            if current is not None:
                fields = line.split()
                if len(fields) == 4:
                    try:
                        current["rows"].append((
                            int(fields[0]),
                            [float(fields[1]), float(fields[2]),
                             float(fields[3])],
                        ))
                    except ValueError:
                        current = None
                elif line.strip() and not line.startswith(" "):
                    current = None
    return blocks


def compare_values(label, ref_values, out_values, rel_tol, abs_tol,
                   significant):
    """逐分量比较并返回最大绝对差和显著分量最大相对差。"""
    if len(ref_values) != len(out_values):
        raise RuntimeError(f"{label} 分量数量不一致")
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref_value, out_value) in enumerate(
            zip(ref_values, out_values)):
        if not (math.isfinite(ref_value) and math.isfinite(out_value)):
            raise RuntimeError(
                f"{label} 分量 {index} 含非有限值：官方 {ref_value}，"
                f"输出 {out_value}")
        difference = abs(out_value - ref_value)
        if difference > max_abs:
            max_abs = difference
        if abs(ref_value) > significant:
            relative = difference / abs(ref_value)
            if relative > max_rel:
                max_rel = relative
        if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                            abs_tol=abs_tol):
            raise RuntimeError(
                f"{label} 分量 {index} 不一致：官方 {ref_value:.9e}，"
                f"输出 {out_value:.9e}")
    return max_abs, max_rel


def compare_case(case, ref_path, out_path):
    """比较 friction2/friction3 多步 CDISP/CSTRESS 块。"""
    tolerances = TOLERANCES[case]
    ref_blocks = parse_contact_dat(ref_path)
    out_blocks = parse_contact_dat(out_path)
    if not ref_blocks:
        raise RuntimeError(f"{case} 官方 .dat.ref 缺少接触打印块")
    ref_steps = sorted({block["step"] for block in ref_blocks})
    out_steps = sorted({block["step"] for block in out_blocks})
    if ref_steps != out_steps:
        raise RuntimeError(
            f"{case} 分析步集合不一致：官方 {ref_steps}，输出 {out_steps}")
    for step in ref_steps:
        ref_step = sorted(
            [block for block in ref_blocks if block["step"] == step],
            key=lambda block: block["kind"])
        out_step = sorted(
            [block for block in out_blocks if block["step"] == step],
            key=lambda block: block["kind"])
        if len(ref_step) != len(out_step):
            raise RuntimeError(
                f"{case} 第 {step} 步接触打印块数量不一致：官方 "
                f"{len(ref_step)}，输出 {len(out_step)}")
        for ref_block, out_block in zip(ref_step, out_step):
            kind = ref_block["kind"]
            if kind != out_block["kind"]:
                raise RuntimeError(
                    f"{case} 第 {step} 步块类型顺序不一致")
            if not math.isclose(out_block["time"], ref_block["time"],
                                rel_tol=1.0e-6, abs_tol=1.0e-9):
                raise RuntimeError(
                    f"{case} 第 {step} 步 {kind} 时间不一致：官方 "
                    f"{ref_block['time']:.9e}，输出 "
                    f"{out_block['time']:.9e}")
            if ref_block["increment"] != out_block["increment"]:
                print(
                    f"NOTE {case} 第 {step} 步 {kind} 增量号与参考不同"
                    f"（旧非线性收敛路径不同，按步末时间块比较）：官方 "
                    f"{ref_block['increment']}，输出 "
                    f"{out_block['increment']}")
            ref_rows = ref_block["rows"]
            out_rows = out_block["rows"]
            ref_nodes = [row[0] for row in ref_rows]
            out_nodes = [row[0] for row in out_rows]
            if ref_nodes != out_nodes:
                raise RuntimeError(
                    f"{case} 第 {step} 步 {kind} 节点顺序/集合不一致："
                    f"官方 {ref_nodes}，输出 {out_nodes}")
            if kind == "CDISP":
                rel_tol = tolerances["disp_rel"]
                abs_tol = tolerances["disp_abs"]
                significant = SIGNIFICANT_DISP
            else:
                rel_tol = tolerances["stress_rel"]
                abs_tol = tolerances["stress_abs"]
                significant = SIGNIFICANT_STRESS
            max_abs = 0.0
            max_rel = 0.0
            for ref_node, out_node in zip(ref_rows, out_rows):
                abs_diff, rel_diff = compare_values(
                    f"{case} 第 {step} 步 {kind} 节点 {ref_node[0]}",
                    ref_node[1], out_node[1], rel_tol, abs_tol,
                    significant)
                max_abs = max(max_abs, abs_diff)
                max_rel = max(max_rel, rel_diff)
            print(
                f"PASS {case} 第 {step} 步 .dat {kind} 与官方参考一致："
                f"{len(ref_rows)} 节点，最大绝对差 {max_abs:.3e}，"
                f"显著分量最大相对差 {max_rel:.3e}")


def main():
    """命令行入口：算例名、官方参考 .dat.ref、输出 .dat。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_stage154_examples.py 算例名 参考.dat.ref "
            "输出.dat", file=sys.stderr)
        return 2
    case = sys.argv[1]
    if case not in TOLERANCES:
        print(f"FAIL {case}: 未定义的比较算例", file=sys.stderr)
        return 2
    try:
        compare_case(case, Path(sys.argv[2]), Path(sys.argv[3]))
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
