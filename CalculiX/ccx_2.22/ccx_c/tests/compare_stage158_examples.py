#!/usr/bin/env python3
"""比较阶段158显式质量less接触官方算例的 DAT 位移与 FRD 结果块。"""

import math
import re
import sys
from pathlib import Path

NUMBER = r"[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[EeDd][+-]?\d+)?"
DAT_HDR = re.compile(
    r"^\s*displacements \(vx,vy,vz\) for set (\S+) and time\s+("
    + NUMBER + r")"
)
INC_RE = re.compile(r"^\s*INCREMENT\s+(\d+)")
STEP_RE = re.compile(r"S T E P\s+(\d+)")
CL_RE = re.compile(r"100CL\s+\d+\s+(" + NUMBER + r")")
ROW = re.compile(
    r"^\s*(\d+)\s+(" + NUMBER + r")\s+(" + NUMBER + r")\s+("
    + NUMBER + r")\s*$"
)


def parse_number(text):
    """把 Fortran D 指数或普通浮点文本转换为 float。"""
    return float(text.replace("D", "E").replace("d", "e"))


def parse_dat(path):
    """读取 DAT 位移块序列：步、增量、集合、时间与节点分量。"""
    blocks = []
    current = None
    step = 1
    increment = 0
    for raw in path.read_text(encoding="ascii", errors="replace").splitlines():
        match = STEP_RE.search(raw)
        if match:
            step = int(match.group(1))
            continue
        match = INC_RE.match(raw)
        if match:
            increment = int(match.group(1))
            continue
        header = DAT_HDR.match(raw)
        if header:
            current = {
                "step": step,
                "increment": increment,
                "set": header.group(1),
                "time": parse_number(header.group(2)),
                "rows": [],
            }
            blocks.append(current)
            continue
        if current is None:
            continue
        row = ROW.match(raw)
        if row:
            current["rows"].append(
                (int(row.group(1)), parse_number(row.group(2)),
                 parse_number(row.group(3)), parse_number(row.group(4)))
            )
    return blocks


def parse_frd_blocks(path, kind):
    """读取指定 FRD 块（ENER/DISP）序列：时间与节点数值。"""
    blocks = []
    current = None
    time = None
    for raw in path.read_text(encoding="ascii", errors="replace").splitlines():
        match = CL_RE.search(raw)
        if match:
            time = parse_number(match.group(1))
            continue
        if f" -4  {kind}" in raw:
            current = {"time": time, "values": []}
            blocks.append(current)
            continue
        if raw.startswith(" -3"):
            current = None
            continue
        if current is not None and raw.startswith(" -1"):
            try:
                node = int(raw[3:13])
                if kind == "ENER":
                    value = parse_number(raw[13:25].strip())
                    current["values"].append((node, value))
                else:
                    values = tuple(
                        parse_number(raw[13 + 12 * k:25 + 12 * k].strip())
                        for k in range(3)
                    )
                    current["values"].append((node,) + values)
            except (IndexError, ValueError):
                raise RuntimeError(f"FRD {kind} 行解析失败：{raw.rstrip()}")
    return blocks


def compare_values(case, label, ref_value, out_value, rel_tol, abs_tol):
    """按相对与绝对容差比较单个数值。"""
    if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                        abs_tol=abs_tol + rel_tol * abs(ref_value)):
        raise RuntimeError(
            f"{case} {label}：官方 {ref_value:.7e}，当前 {out_value:.7e}"
        )


def compare_dat(case, ref_path, out_path, rel_tol, abs_tol):
    """比较 DAT 位移块数量、增量、时间、集合与节点分量。"""
    ref_blocks = parse_dat(ref_path)
    out_blocks = parse_dat(out_path)
    if len(ref_blocks) != len(out_blocks):
        raise RuntimeError(
            f"{case} DAT 位移块数：官方 {len(ref_blocks)}，当前 {len(out_blocks)}"
        )
    if not ref_blocks and not out_blocks:
        print(f"PASS {case} DAT 位移：官方与当前均无位移块")
        return
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref, out) in enumerate(zip(ref_blocks, out_blocks)):
        if ref["increment"] != out["increment"]:
            raise RuntimeError(
                f"{case} DAT 第 {index + 1} 块增量号：官方 "
                f"{ref['increment']}，当前 {out['increment']}"
            )
        if ref["set"] != out["set"] or len(ref["rows"]) != len(out["rows"]):
            raise RuntimeError(
                f"{case} DAT 第 {index + 1} 块集合或节点数不一致"
            )
        compare_values(case, f"DAT 第 {index + 1} 块时间", ref["time"],
                       out["time"], 1.0e-5, 1.0e-9)
        for ref_row, out_row in zip(ref["rows"], out["rows"]):
            if ref_row[0] != out_row[0]:
                raise RuntimeError(
                    f"{case} DAT 第 {index + 1} 块节点号顺序不一致"
                )
            for label, ref_value, out_value in zip(
                    ("vx", "vy", "vz"), ref_row[1:], out_row[1:]):
                diff = abs(ref_value - out_value)
                if diff > max_abs:
                    max_abs = diff
                if abs(ref_value) > 1.0e-12:
                    rel = diff / abs(ref_value)
                    if rel > max_rel:
                        max_rel = rel
                compare_values(
                    case,
                    f"DAT 第 {index + 1} 块节点 {ref_row[0]} {label}",
                    ref_value, out_value, rel_tol, abs_tol)
    print(
        f"PASS {case} DAT 位移：{len(ref_blocks)} 块，"
        f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}"
    )


def compare_frd(case, kind, ref_path, out_path, rel_tol, abs_tol):
    """比较 FRD ENER 或 DISP 块数量、时间、节点与数值。"""
    ref_blocks = parse_frd_blocks(ref_path, kind)
    out_blocks = parse_frd_blocks(out_path, kind)
    if len(ref_blocks) != len(out_blocks):
        raise RuntimeError(
            f"{case} FRD {kind} 块数：官方 {len(ref_blocks)}，当前 "
            f"{len(out_blocks)}"
        )
    if not ref_blocks:
        raise RuntimeError(f"{case} 参考 FRD 没有 {kind} 块")
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref, out) in enumerate(zip(ref_blocks, out_blocks)):
        if [item[0] for item in ref["values"]] != [
                item[0] for item in out["values"]]:
            raise RuntimeError(
                f"{case} FRD {kind} 第 {index + 1} 块节点集合不一致"
            )
        if ref["time"] is not None and out["time"] is not None:
            compare_values(case, f"FRD {kind} 第 {index + 1} 块时间",
                           ref["time"], out["time"], 1.0e-5, 1.0e-9)
        for ref_item, out_item in zip(ref["values"], out["values"]):
            for component, (ref_value, out_value) in enumerate(
                    zip(ref_item[1:], out_item[1:])):
                diff = abs(ref_value - out_value)
                if diff > max_abs:
                    max_abs = diff
                if abs(ref_value) > 1.0e-12:
                    rel = diff / abs(ref_value)
                    if rel > max_rel:
                        max_rel = rel
                compare_values(
                    case,
                    f"FRD {kind} 第 {index + 1} 块节点 {ref_item[0]} "
                    f"分量 {component + 1}",
                    ref_value, out_value, rel_tol, abs_tol)
    print(
        f"PASS {case} FRD {kind}：{len(ref_blocks)} 块，"
        f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}"
    )


def main():
    """解析参数并比较指定算例的 DAT 与 FRD 参考结果。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_stage158_examples.py CASE 参考目录 输出目录",
            file=sys.stderr,
        )
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    if case == "contact15lin":
        dat_rel, dat_abs = 1.0e-5, 1.0e-12
        ener_rel, ener_abs = 1.0e-4, 1.0e-8
        disp_rel, disp_abs = 1.0e-5, 1.0e-12
    elif case in ("contact15", "contact16", "contact17"):
        dat_rel, dat_abs = 1.0e-5, 1.0e-12
        ener_rel, ener_abs = 2.0e-3, 1.0e-5
        disp_rel, disp_abs = 1.0e-5, 1.0e-12
    elif case == "contact19":
        dat_rel, dat_abs = 1.0e-5, 1.0e-12
        ener_rel, ener_abs = 2.0e-3, 1.0e-5
        disp_rel, disp_abs = 1.0e-5, 1.0e-12
    else:
        print(f"FAIL 未知算例：{case}", file=sys.stderr)
        return 1
    try:
        dat_ref = ref_dir / f"{case}.dat.ref"
        dat_out = out_dir / f"{case}.dat"
        if dat_ref.exists() and dat_out.exists():
            compare_dat(case, dat_ref, dat_out, dat_rel, dat_abs)
        elif dat_ref.exists() and dat_ref.stat().st_size > 0:
            raise RuntimeError(f"{case} 缺少输出 DAT 文件")
        frd_ref = ref_dir / f"{case}.frd.ref"
        frd_out = out_dir / f"{case}.frd"
        if frd_ref.exists():
            text = frd_ref.read_text(encoding="ascii", errors="replace")
            if " -4  ENER" in text:
                compare_frd(case, "ENER", frd_ref, frd_out, ener_rel,
                            ener_abs)
            if " -4  DISP" in text:
                compare_frd(case, "DISP", frd_ref, frd_out, disp_rel,
                            disp_abs)
    except (OSError, RuntimeError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
