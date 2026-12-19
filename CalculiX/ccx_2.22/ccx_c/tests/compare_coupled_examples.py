#!/usr/bin/env python3
"""阶段155：比较瞬态耦合温度-位移算例 contact8/contact9 的多增量 CDIS 块。"""

import math
import re
import sys
from pathlib import Path

# 容差依据：
# - contact8/contact9 参考 .dat.ref 每增量输出 7 位有效数字（E14.7），
#   增量时间、增量号和激活从节点集合必须与参考完全一致（本次实现 0 行集差异）。
# - contact8（K=1e-20）最大绝对差约 2.6e-7，取绝对容差 1e-5、相对容差 1e-5。
# - contact9（K=1e7）最大绝对差约 4.22e-5 出现在末增量节点 14 接近零的间隙
#   （-1.3e-4），由旧程序 0.5% 力残差/1% 修正量收敛准则与末增量三次迭代的停止
#   点差异造成，取绝对容差 1e-4（约为初始间隙 0.02 的 0.5%）并保留相对容差
#   1e-5 控制显著分量；不得继续放宽以掩盖接触导热/热膨胀误差。
TOLERANCES = {
    "contact8": {"abs": 1.0e-5, "rel": 1.0e-5},
    "contact9": {"abs": 1.0e-4, "rel": 1.0e-5},
}
HEADER = (
    "relative contact displacement (slave node,normal,tang1,tang2) "
    "for all contact elements and time"
)
SIGNIFICANT = 1.0e-3


def parse_cdis_dat(path):
    """按 INCREMENT 块解析 CDIS 时间与从节点法向/切向相对位移行。"""
    blocks = []
    current = None
    increment = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            line = raw.rstrip("\n")
            match = re.search(r"INCREMENT\s+(\d+)", line)
            if match:
                increment = int(match.group(1))
                current = None
                continue
            if HEADER in line:
                tail = line.split("time", 1)[1].strip()
                current = {
                    "increment": increment,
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


def compare_rows(case, ref_block, out_block, abs_tol, rel_tol):
    """比较单个增量块的行集合与三个相对位移分量，返回最大绝对/相对差。"""
    ref_nodes = [row[0] for row in ref_block["rows"]]
    out_nodes = [row[0] for row in out_block["rows"]]
    if ref_nodes != out_nodes:
        raise RuntimeError(
            f"{case} 增量 {ref_block['increment']} 从节点集合/顺序不一致："
            f"官方 {ref_nodes}，输出 {out_nodes}")
    max_abs = 0.0
    max_rel = 0.0
    for ref_row, out_row in zip(ref_block["rows"], out_block["rows"]):
        node = ref_row[0]
        for index, (ref_value, out_value) in enumerate(
                zip(ref_row[1], out_row[1])):
            if not (math.isfinite(ref_value) and math.isfinite(out_value)):
                raise RuntimeError(
                    f"{case} 增量 {ref_block['increment']} 节点 {node} "
                    f"分量 {index} 含非有限值")
            if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                                abs_tol=abs_tol):
                raise RuntimeError(
                    f"{case} 增量 {ref_block['increment']} 节点 {node} "
                    f"分量 {index} 不一致：官方 {ref_value:.9e}，"
                    f"输出 {out_value:.9e}")
            difference = abs(out_value - ref_value)
            if difference > max_abs:
                max_abs = difference
            if abs(ref_value) > SIGNIFICANT:
                relative = difference / abs(ref_value)
                if relative > max_rel:
                    max_rel = relative
    return max_abs, max_rel


def compare_case(case, ref_path, out_path):
    """按步/增量号/时间/从节点/分量比较全部 CDIS 块。"""
    tolerance = TOLERANCES[case]
    ref_blocks = parse_cdis_dat(ref_path)
    out_blocks = parse_cdis_dat(out_path)
    if not ref_blocks:
        raise RuntimeError(f"{case} 官方 .dat.ref 缺少 CDIS 块")
    if len(ref_blocks) != len(out_blocks):
        raise RuntimeError(
            f"{case} CDIS 增量块数量不一致：官方 {len(ref_blocks)}，"
            f"输出 {len(out_blocks)}")
    max_abs = 0.0
    max_rel = 0.0
    for ref_block, out_block in zip(ref_blocks, out_blocks):
        if ref_block["increment"] != out_block["increment"]:
            raise RuntimeError(
                f"{case} 增量号不一致：官方 {ref_block['increment']}，"
                f"输出 {out_block['increment']}")
        if not math.isclose(out_block["time"], ref_block["time"],
                            rel_tol=1.0e-6, abs_tol=1.0e-9):
            raise RuntimeError(
                f"{case} 增量 {ref_block['increment']} 时间不一致："
                f"官方 {ref_block['time']:.9e}，输出 "
                f"{out_block['time']:.9e}")
        abs_diff, rel_diff = compare_rows(
            case, ref_block, out_block, tolerance["abs"], tolerance["rel"])
        max_abs = max(max_abs, abs_diff)
        max_rel = max(max_rel, rel_diff)
    print(
        f"PASS {case} .dat CDIS 全部 {len(ref_blocks)} 个增量与官方参考一致："
        f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}")


def main():
    """命令行入口：case、官方 .dat.ref、输出 .dat。"""
    if len(sys.argv) != 4:
        raise SystemExit(
            "用法：compare_coupled_examples.py CASE REF_DAT OUT_DAT")
    case = sys.argv[1]
    if case not in TOLERANCES:
        raise SystemExit(f"未配置耦合算例容差：{case}")
    compare_case(case, Path(sys.argv[2]), Path(sys.argv[3]))


if __name__ == "__main__":
    main()
