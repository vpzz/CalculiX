#!/usr/bin/env python3
"""比较阶段152新接入官方算例 cube2/boxprofile2/zerovel 的 DAT 与 FRD 结果。"""

import math
import re
import sys
from pathlib import Path

NUMBER = r"[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[EeDd][+-]?\d+)?"
STEP_RE = re.compile(r"S T E P\s+(\d+)")
INC_RE = re.compile(r"INCREMENT\s+(\d+)")
DAT_HDR_RE = re.compile(
    r"^\s*(displacements|stresses) \(.*?\) for set (\S+) and time\s+("
    + NUMBER + r")"
)
FRD_KIND_COUNTS = {"DISP": 3, "VELO": 3, "STRESS": 6, "ENER": 1}


def parse_number(text):
    """把 Fortran D 指数或普通浮点文本转换为 float。"""
    return float(text.replace("D", "E").replace("d", "e"))


def parse_mesh(path):
    """读取 FRD 网格节点号集合与单元号集合。"""
    nodes = set()
    elements = set()
    mode = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for line in handle:
            if line.startswith("    2C"):
                mode = "node"
                continue
            if line.startswith("    3C"):
                mode = "element"
                continue
            if line.startswith(" -3"):
                mode = None
                continue
            if not line.startswith(" -1"):
                continue
            try:
                identifier = int(line[3:13])
            except ValueError:
                continue
            if mode == "node":
                nodes.add(identifier)
            elif mode == "element":
                elements.add(identifier)
    return nodes, elements


def parse_dat_blocks(path):
    """读取带步号/增量/时间/集合的 DAT 位移与应力块。"""
    blocks = []
    step = None
    increment = None
    current = None
    lines = path.read_text(encoding="ascii", errors="replace").splitlines()
    for raw in lines:
        match = STEP_RE.search(raw)
        if match:
            step = int(match.group(1))
            continue
        match = INC_RE.search(raw)
        if match:
            increment = int(match.group(1))
            continue
        header = DAT_HDR_RE.match(raw)
        if header:
            current = {
                "step": step,
                "increment": increment,
                "kind": "D" if header.group(1) == "displacements" else "S",
                "set": header.group(2).upper(),
                "time": parse_number(header.group(3)),
                "rows": {},
            }
            blocks.append(current)
            continue
        if current is None:
            continue
        fields = raw.split()
        try:
            values = [parse_number(item) for item in fields]
        except ValueError:
            continue
        if current["kind"] == "D" and len(values) == 4:
            current["rows"][int(values[0])] = values[1:4]
        elif current["kind"] == "S" and len(values) == 8:
            current["rows"][(int(values[0]), int(values[1]))] = values[2:8]
    return blocks


def parse_frd_blocks(path):
    """按 FRD 固定宽度读取结果块序列，保留时间与节点顺序。"""
    blocks = []
    current = None
    time = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            if "100CL" in raw:
                tokens = raw.split()
                if len(tokens) > 2:
                    try:
                        time = parse_number(tokens[2])
                    except ValueError:
                        time = None
                continue
            if raw.startswith(" -4"):
                tokens = raw.split()
                kind = tokens[1] if len(tokens) > 1 else ""
                if kind not in FRD_KIND_COUNTS:
                    current = None
                    continue
                current = {
                    "kind": kind,
                    "time": time,
                    "nodes": [],
                    "rows": {},
                }
                blocks.append(current)
                continue
            if raw.startswith(" -3"):
                current = None
                continue
            if current is None or not raw.startswith(" -1"):
                continue
            count = FRD_KIND_COUNTS[current["kind"]]
            try:
                node = int(raw[3:13])
                values = [
                    parse_number(raw[13 + 12 * index:25 + 12 * index])
                    for index in range(count)
                ]
            except ValueError as error:
                raise RuntimeError(
                    f"FRD 数据行解析失败：{path} {raw.rstrip()}") from error
            current["nodes"].append(node)
            current["rows"][node] = values
    return blocks


def require(condition, message):
    """条件不成立时抛出带说明的比较失败异常。"""
    if not condition:
        raise RuntimeError(message)


def compare_values(ref_values, out_values, rel_tol, abs_tol, label,
                   significant=1.0e-12):
    """逐分量比较数值并返回最大绝对差与显著分量最大相对差。"""
    require(len(ref_values) == len(out_values),
            f"{label} 分量数量不一致")
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref_value, out_value) in enumerate(zip(ref_values,
                                                       out_values)):
        require(math.isfinite(ref_value) and math.isfinite(out_value),
                f"{label} 分量 {index} 含非有限值")
        difference = abs(out_value - ref_value)
        max_abs = max(max_abs, difference)
        if abs(ref_value) > significant:
            max_rel = max(max_rel, difference / abs(ref_value))
        require(math.isclose(out_value, ref_value, rel_tol=rel_tol,
                             abs_tol=abs_tol),
                f"{label} 分量 {index} 不一致：官方 {ref_value:.9e}，"
                f"输出 {out_value:.9e}")
    return max_abs, max_rel


def compare_cube2(ref_dir, out_dir):
    """比较 cube2 的 11 增量 DAT 位移/应力块与 FRD ENER 块。"""
    ref_dat = ref_dir / "cube2.dat.ref"
    out_dat = out_dir / "cube2.dat"
    ref_frd = ref_dir / "cube2.frd.ref"
    out_frd = out_dir / "cube2.frd"
    for path in (ref_dat, out_dat, ref_frd, out_frd):
        require(path.exists(), f"文件不存在：{path}")
    require(parse_mesh(ref_frd) == parse_mesh(out_frd),
            "cube2 FRD 网格节点或单元集合不一致")
    ref_blocks = parse_dat_blocks(ref_dat)
    out_blocks = parse_dat_blocks(out_dat)
    require(len(ref_blocks) == 22 and len(out_blocks) == 22,
            f"cube2 DAT 块数不一致：官方 {len(ref_blocks)}，"
            f"输出 {len(out_blocks)}")
    max_abs = {"D": 0.0, "S": 0.0}
    max_rel = {"D": 0.0, "S": 0.0}
    for index, (ref, out) in enumerate(zip(ref_blocks, out_blocks)):
        require(ref["step"] == out["step"] and
                ref["increment"] == out["increment"] and
                ref["kind"] == out["kind"] and
                ref["set"] == out["set"],
                f"cube2 DAT 第 {index + 1} 块步号/增量/类型/集合不一致")
        require(math.isclose(ref["time"], out["time"], rel_tol=1.0e-5,
                             abs_tol=1.0e-18),
                f"cube2 DAT 第 {index + 1} 块时间不一致：官方 "
                f"{ref['time']:.9e}，输出 {out['time']:.9e}")
        require(set(ref["rows"]) == set(out["rows"]),
                f"cube2 DAT 第 {index + 1} 块节点/积分点集合不一致")
        for key in sorted(ref["rows"]):
            if ref["kind"] == "D":
                abs_diff, rel_diff = compare_values(
                    ref["rows"][key], out["rows"][key], 1.0e-5, 1.0e-6,
                    f"cube2 增量 {ref['increment']} 节点 {key} 位移",
                    significant=1.0e-8)
            else:
                abs_diff, rel_diff = compare_values(
                    ref["rows"][key], out["rows"][key], 1.0e-4, 1.0e-8,
                    f"cube2 增量 {ref['increment']} 单元 {key[0]} 积分点 "
                    f"{key[1]} 应力", significant=1.0e-6)
            max_abs[ref["kind"]] = max(max_abs[ref["kind"]], abs_diff)
            max_rel[ref["kind"]] = max(max_rel[ref["kind"]], rel_diff)
    print(f"PASS cube2 DAT 多增量位移与应力：11 增量 22 块，位移最大绝对差 "
          f"{max_abs['D']:.3e}/最大相对差 {max_rel['D']:.3e}，应力最大绝对差 "
          f"{max_abs['S']:.3e}/最大相对差 {max_rel['S']:.3e}")

    ref_ener = [block for block in parse_frd_blocks(ref_frd)
                if block["kind"] == "ENER"]
    out_ener = [block for block in parse_frd_blocks(out_frd)
                if block["kind"] == "ENER"]
    require(len(ref_ener) == 11 and len(out_ener) == 11,
            f"cube2 FRD ENER 块数不一致：官方 {len(ref_ener)}，"
            f"输出 {len(out_ener)}")
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref, out) in enumerate(zip(ref_ener, out_ener)):
        require(ref["time"] is not None and out["time"] is not None and
                math.isclose(ref["time"], out["time"], rel_tol=1.0e-5,
                             abs_tol=1.0e-18),
                f"cube2 FRD ENER 第 {index + 1} 块时间不一致")
        require(ref["nodes"] == out["nodes"],
                f"cube2 FRD ENER 第 {index + 1} 块节点顺序不一致")
        for node in ref["nodes"]:
            abs_diff, rel_diff = compare_values(
                ref["rows"][node], out["rows"][node], 1.0e-4, 1.0e-18,
                f"cube2 FRD ENER 第 {index + 1} 块节点 {node}",
                significant=1.0e-18)
            max_abs = max(max_abs, abs_diff)
            max_rel = max(max_rel, rel_diff)
    print(f"PASS cube2 FRD ENER：11 块 40 节点，最大绝对差 "
          f"{max_abs:.3e}，最大相对差 {max_rel:.3e}")


def compare_empty_dat(case, ref_dat, out_dat):
    """校验官方空 DAT 参考与当前输出均为空（无任何非空白内容）。"""
    require(ref_dat.exists() and out_dat.exists(),
            f"{case} .dat 参考或输出文件不存在")
    require(ref_dat.read_bytes().strip() == b"",
            f"{case} 官方 .dat.ref 预期为空")
    require(out_dat.read_bytes().strip() == b"",
            f"{case} 输出 .dat 非空，与官方空参考不一致")
    print(f"PASS {case} .dat 空输出与官方参考一致")


def compare_boxprofile2(ref_dir, out_dir):
    """比较 boxprofile2 的空 DAT 与 FRD STRESS 块。"""
    ref_frd = ref_dir / "boxprofile2.frd.ref"
    out_frd = out_dir / "boxprofile2.frd"
    require(ref_frd.exists() and out_frd.exists(),
            "boxprofile2 FRD 参考或输出文件不存在")
    require(parse_mesh(ref_frd) == parse_mesh(out_frd),
            "boxprofile2 FRD 网格节点或单元集合不一致")
    ref_blocks = [block for block in parse_frd_blocks(ref_frd)
                  if block["kind"] == "STRESS"]
    out_blocks = [block for block in parse_frd_blocks(out_frd)
                  if block["kind"] == "STRESS"]
    require(len(ref_blocks) == 1 and len(out_blocks) == 1,
            "boxprofile2 FRD STRESS 块数量不一致")
    ref = ref_blocks[0]
    out = out_blocks[0]
    require(ref["time"] is not None and out["time"] is not None and
            math.isclose(ref["time"], out["time"], rel_tol=1.0e-6,
                         abs_tol=1.0e-12),
            "boxprofile2 FRD STRESS 块时间不一致")
    require(set(ref["rows"]) == set(out["rows"]),
            "boxprofile2 FRD STRESS 节点集合不一致")
    # 各分量容差依据旧 BOX 截面三维展开应力基线：SYY 剪切分量旧程序
    # 截面切向积分近似最大相对差约 2.5%；SYZ 弯矩分量最大绝对差约
    # 11.8（最大分量约 1.0e5，相对约 1.5e-4，近自由端小分量按分量
    # 尺度比较），其余近零分量按绝对容差比较。
    component_tolerances = (
        ("SXX", 0.0, 1.0e-6), ("SYY", 3.0e-2, 1.0e-4),
        ("SZZ", 0.0, 1.0e-6), ("SXY", 0.0, 1.0e-5),
        ("SYZ", 5.0e-4, 1.0e-3), ("SZX", 0.0, 1.0e-5),
    )
    max_abs = 0.0
    max_rel = 0.0
    for component, (name, rel_tol, abs_tol) in enumerate(
            component_tolerances):
        scale = max(abs(values[component])
                    for values in ref["rows"].values())
        for node in sorted(ref["rows"]):
            ref_value = ref["rows"][node][component]
            out_value = out["rows"][node][component]
            require(math.isfinite(out_value),
                    f"boxprofile2 节点 {node} {name} 非有限")
            difference = abs(out_value - ref_value)
            max_abs = max(max_abs, difference)
            if rel_tol > 0.0 and scale > 0.0 and \
                    abs(ref_value) > 1.0e-4 * scale:
                max_rel = max(max_rel, difference / abs(ref_value))
            allowed = abs_tol + rel_tol * max(scale, abs(ref_value))
            require(difference <= allowed,
                    f"boxprofile2 节点 {node} {name} 不一致：官方 "
                    f"{ref_value:.7e}，输出 {out_value:.7e}，允许 "
                    f"{allowed:.3e}")
    print(f"PASS boxprofile2 FRD STRESS：11 节点，最大绝对差 "
          f"{max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}")
    compare_empty_dat("boxprofile2", ref_dir / "boxprofile2.dat.ref",
                      out_dir / "boxprofile2.dat")


def compare_zerovel(ref_dir, out_dir):
    """比较 zerovel 的空 DAT 与 FRD DISP/VELO 块。"""
    ref_frd = ref_dir / "zerovel.frd.ref"
    out_frd = out_dir / "zerovel.frd"
    require(ref_frd.exists() and out_frd.exists(),
            "zerovel FRD 参考或输出文件不存在")
    require(parse_mesh(ref_frd) == parse_mesh(out_frd),
            "zerovel FRD 网格节点或单元集合不一致")
    ref_blocks = parse_frd_blocks(ref_frd)
    out_blocks = parse_frd_blocks(out_frd)
    require([block["kind"] for block in ref_blocks] == ["DISP", "VELO"] and
            [block["kind"] for block in out_blocks] == ["DISP", "VELO"],
            "zerovel FRD 结果块类型或顺序不一致")
    for ref, out in zip(ref_blocks, out_blocks):
        kind = ref["kind"]
        require(ref["time"] is not None and out["time"] is not None and
                math.isclose(ref["time"], out["time"], rel_tol=1.0e-6,
                             abs_tol=1.0e-12),
                f"zerovel FRD {kind} 块时间不一致")
        require(ref["nodes"] == out["nodes"] and
                set(ref["rows"]) == set(out["rows"]),
                f"zerovel FRD {kind} 块节点集合或顺序不一致")
        max_abs = 0.0
        max_rel = 0.0
        for node in ref["nodes"]:
            abs_diff, rel_diff = compare_values(
                ref["rows"][node], out["rows"][node], 1.0e-4, 1.0e-10,
                f"zerovel FRD {kind} 节点 {node}", significant=1.0e-6)
            max_abs = max(max_abs, abs_diff)
            max_rel = max(max_rel, rel_diff)
        print(f"PASS zerovel FRD {kind}：{len(ref['nodes'])} 节点，t="
              f"{out['time']:.7g}，最大绝对差 {max_abs:.3e}，最大相对差 "
              f"{max_rel:.3e}")
    compare_empty_dat("zerovel", ref_dir / "zerovel.dat.ref",
                      out_dir / "zerovel.dat")


def main():
    """按算例名称执行对应比较并返回进程退出码。"""
    if len(sys.argv) != 4:
        print("用法：compare_stage152_examples.py "
              "{cube2|boxprofile2|zerovel} 参考目录 输出目录",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    handlers = {
        "cube2": compare_cube2,
        "boxprofile2": compare_boxprofile2,
        "zerovel": compare_zerovel,
    }
    if case not in handlers:
        print(f"未知算例：{case}", file=sys.stderr)
        return 2
    try:
        handlers[case](ref_dir, out_dir)
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
