#!/usr/bin/env python3
"""比较显式几何非线性官方梁算例的 DAT 位移与 FRD ENER 结果。"""

import math
import re
import sys
from pathlib import Path

NUMBER = r"[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[EeDd][+-]?\d+)?"
DAT_HDR = re.compile(
    r"^\s*displacements \(vx,vy,vz\) for set (\S+) and time\s+("
    + NUMBER + r")"
)
STEP_RE = re.compile(r"S T E P\s+(\d+)")
INC_RE = re.compile(r"^\s*INCREMENT\s+(\d+)")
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
                (int(row.group(1)),
                 parse_number(row.group(2)),
                 parse_number(row.group(3)),
                 parse_number(row.group(4)))
            )
    return blocks


def parse_frd_ener(path):
    """读取 FRD ENER 块序列：时间、块内节点值。"""
    blocks = []
    current = None
    time = None
    for raw in path.read_text(encoding="ascii", errors="replace").splitlines():
        match = CL_RE.search(raw)
        if match:
            time = parse_number(match.group(1))
            continue
        if " -4  ENER" in raw:
            current = {"time": time, "values": []}
            blocks.append(current)
            continue
        if raw.startswith(" -3"):
            current = None
            continue
        if current is not None and raw.startswith(" -1"):
            try:
                node = int(raw[3:13])
                value = parse_number(raw[13:25].strip())
                current["values"].append((node, value))
            except (IndexError, ValueError):
                raise RuntimeError(f"FRD ENER 行解析失败：{raw.rstrip()}")
    return blocks


def compare_dat(case, ref_path, out_path, rel_tol, abs_tol,
                strict_increment=True):
    """比较 DAT 位移块数量、步/增量、时间与节点分量。"""
    ref_blocks = parse_dat(ref_path)
    out_blocks = parse_dat(out_path)
    if len(ref_blocks) != len(out_blocks):
        raise RuntimeError(
            f"{case} DAT 位移块数：官方 {len(ref_blocks)}，当前 {len(out_blocks)}"
        )
    if not ref_blocks:
        raise RuntimeError(f"{case} 参考 DAT 没有位移块")
    scale = max(
        abs(value)
        for block in ref_blocks
        for row in block["rows"]
        for value in row[1:]
    )
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref, out) in enumerate(zip(ref_blocks, out_blocks)):
        if strict_increment and ref["increment"] != out["increment"]:
            raise RuntimeError(
                f"{case} DAT 第 {index + 1} 块增量号：官方 "
                f"{ref['increment']}，当前 {out['increment']}"
            )
        if ref["set"] != out["set"] or len(ref["rows"]) != len(out["rows"]):
            raise RuntimeError(
                f"{case} DAT 第 {index + 1} 块集合或节点数不一致"
            )
        time_diff = abs(ref["time"] - out["time"])
        if time_diff > max(abs_tol, 1.0e-5 * abs(ref["time"])):
            raise RuntimeError(
                f"{case} DAT 第 {index + 1} 块时间：官方 {ref['time']:.9g}，"
                f"当前 {out['time']:.9g}"
            )
        for ref_row, out_row in zip(ref["rows"], out["rows"]):
            if ref_row[0] != out_row[0]:
                raise RuntimeError(
                    f"{case} DAT 第 {index + 1} 块节点号顺序不一致"
                )
            for ref_value, out_value in zip(ref_row[1:], out_row[1:]):
                diff = abs(ref_value - out_value)
                if diff > max_abs:
                    max_abs = diff
                if abs(ref_value) > 1.0e-12 * max(scale, 1.0):
                    if diff / abs(ref_value) > max_rel:
                        max_rel = diff / abs(ref_value)
                if not math.isclose(out_value, ref_value,
                                    rel_tol=rel_tol,
                                    abs_tol=max(abs_tol,
                                                rel_tol * max(scale, 1.0))):
                    raise RuntimeError(
                        f"{case} DAT 第 {index + 1} 块节点 {ref_row[0]}："
                        f"官方 {ref_value:.7e}，当前 {out_value:.7e}"
                    )
    if strict_increment:
        print(
            f"PASS {case} DAT 位移：{len(ref_blocks)} 块，"
            f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}"
        )
    else:
        print(
            f"PASS {case} DAT 位移：{len(ref_blocks)} 块，"
            f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}"
            f"（增量号 {out_blocks[-1]['increment']} 对参考 "
            f"{ref_blocks[-1]['increment']}，按既有线性显式步长差异记录）"
        )


def compare_frd_ener(case, ref_path, out_path, rel_tol, abs_tol):
    """比较 FRD ENER 块数量、时间与节点能量值。"""
    ref_blocks = parse_frd_ener(ref_path)
    out_blocks = parse_frd_ener(out_path)
    if len(ref_blocks) != len(out_blocks):
        raise RuntimeError(
            f"{case} FRD ENER 块数：官方 {len(ref_blocks)}，"
            f"当前 {len(out_blocks)}"
        )
    if not ref_blocks:
        raise RuntimeError(f"{case} 参考 FRD 没有 ENER 块")
    scale = max(
        abs(value) for block in ref_blocks for _, value in block["values"]
    )
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref, out) in enumerate(zip(ref_blocks, out_blocks)):
        if [node for node, _ in ref["values"]] != [
            node for node, _ in out["values"]
        ]:
            raise RuntimeError(
                f"{case} FRD ENER 第 {index + 1} 块节点集合不一致"
            )
        if ref["time"] is not None and out["time"] is not None:
            if not math.isclose(ref["time"], out["time"], rel_tol=1.0e-5,
                                abs_tol=1.0e-9):
                raise RuntimeError(
                    f"{case} FRD ENER 第 {index + 1} 块时间不一致"
                )
        for (node, ref_value), (_, out_value) in zip(ref["values"],
                                                     out["values"]):
            diff = abs(ref_value - out_value)
            if diff > max_abs:
                max_abs = diff
            if abs(ref_value) > 1.0e-12 * max(scale, 1.0):
                if diff / abs(ref_value) > max_rel:
                    max_rel = diff / abs(ref_value)
            if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                                abs_tol=max(abs_tol,
                                            rel_tol * max(scale, 1.0))):
                raise RuntimeError(
                    f"{case} FRD ENER 第 {index + 1} 块节点 {node}："
                    f"官方 {ref_value:.7e}，当前 {out_value:.7e}"
                )
    print(
        f"PASS {case} FRD ENER：{len(ref_blocks)} 块，"
        f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}"
    )


def main():
    """解析参数并比较指定算例的 DAT 位移与 FRD ENER 参考。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_explicit_nlgeom_examples.py CASE 参考目录 输出目录",
            file=sys.stderr,
        )
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    if case == "beamexpdy1":
        dat_rel = 1.0e-3
        dat_abs = 1.0e-9
        ener_rel = 0.25
        ener_abs = 1.0e-9
    else:
        dat_rel = 1.0e-5
        dat_abs = 1.0e-12
        ener_rel = 2.0e-3
        ener_abs = 1.0e-9
    try:
        compare_dat(case, ref_dir / f"{case}.dat.ref",
                    out_dir / f"{case}.dat", dat_rel, dat_abs,
                    case != "beamexpdy1")
        frd_ref = ref_dir / f"{case}.frd.ref"
        if frd_ref.exists():
            compare_frd_ener(case, frd_ref, out_dir / f"{case}.frd",
                             ener_rel, ener_abs)
    except (OSError, RuntimeError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
