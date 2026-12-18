#!/usr/bin/env python3
"""比较阶段130官方接触阻尼算例的 DAT 位移与速度块。"""

import math
import re
import sys
from pathlib import Path

NUMBER = r"[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[EeDd][+-]?\d+)?"
NODE_HDR = re.compile(
    r"^\s*(displacements|velocities) \(.*?\) for set (\S+) and time\s+("
    + NUMBER + r")"
)
ROW3 = re.compile(
    r"^\s*(\d+)\s+(" + NUMBER + r")\s+(" + NUMBER + r")\s+(" + NUMBER + r")\s*$"
)


def parse_number(text):
    """把 Fortran D 指数或普通浮点文本转换为 float。"""
    return float(text.replace("D", "E").replace("d", "e"))


def parse_dat(path):
    """读取 DAT 位移/速度打印块序列：类型、集合、时间、节点数值。"""
    blocks = []
    current = None
    lines = path.read_text(encoding="ascii", errors="replace").splitlines()
    for raw in lines:
        header = NODE_HDR.search(raw)
        if header:
            if current is not None:
                blocks.append(current)
            current = {
                "kind": header.group(1),
                "set": header.group(2).upper(),
                "time": parse_number(header.group(3)),
                "nodes": [],
            }
            continue
        if current is not None:
            row = ROW3.match(raw)
            if row:
                current["nodes"].append(
                    (
                        int(row.group(1)),
                        parse_number(row.group(2)),
                        parse_number(row.group(3)),
                        parse_number(row.group(4)),
                    )
                )
    if current is not None:
        blocks.append(current)
    return blocks


def compare_dat(reference, output, case):
    """比较 DAT 位移/速度块的顺序、时间、集合和节点数值。"""
    ref_blocks = parse_dat(reference)
    out_blocks = parse_dat(output)
    if not ref_blocks or len(ref_blocks) != len(out_blocks):
        print(
            f"FAIL {case} DAT 位移/速度块数：官方 {len(ref_blocks)}，"
            f"当前 {len(out_blocks)}",
            file=sys.stderr,
        )
        return False
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref, out) in enumerate(zip(ref_blocks, out_blocks)):
        if (
            ref["kind"] != out["kind"]
            or ref["set"] != out["set"]
            or len(ref["nodes"]) != len(out["nodes"])
        ):
            print(
                f"FAIL {case} DAT 第 {index + 1} 块类型/集合/节点数不一致",
                file=sys.stderr,
            )
            return False
        if not math.isclose(
            ref["time"], out["time"], rel_tol=1e-6, abs_tol=1e-18
        ):
            print(
                f"FAIL {case} DAT 第 {index + 1} 块时间："
                f"官方 {ref['time']:.9g}，当前 {out['time']:.9g}",
                file=sys.stderr,
            )
            return False
        for (rn, rx, ry, rz), (on, ox, oy, oz) in zip(
            ref["nodes"], out["nodes"]
        ):
            if rn != on:
                print(
                    f"FAIL {case} DAT 第 {index + 1} 块节点顺序不一致",
                    file=sys.stderr,
                )
                return False
            for rv, ov in ((rx, ox), (ry, oy), (rz, oz)):
                diff = abs(ov - rv)
                max_abs = max(max_abs, diff)
                if abs(rv) > 1.0e-12:
                    max_rel = max(max_rel, diff / abs(rv))
                if not math.isclose(
                    ov, rv, rel_tol=1.0e-4, abs_tol=1.0e-8
                ):
                    print(
                        f"FAIL {case} DAT 第 {index + 1} 块节点 {rn}："
                        f"官方 {rv:.7e}，当前 {ov:.7e}",
                        file=sys.stderr,
                    )
                    return False
    print(
        f"PASS {case} DAT U/V：{len(ref_blocks)} 块，"
        f"最大绝对差 {max_abs:.3e}，最大相对差 {max_rel:.3e}"
    )
    return True


def main():
    """解析命令行并比较指定算例的 DAT 位移/速度参考。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_contact_damping_examples.py CASE 参考DAT 输出DAT",
            file=sys.stderr,
        )
        return 2
    case = sys.argv[1]
    try:
        ok = compare_dat(Path(sys.argv[2]), Path(sys.argv[3]), case)
    except OSError as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
