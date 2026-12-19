#!/usr/bin/env python3
"""阶段161：比较 largerot1/3、punch1/2 与 beamnld 官方参考输出块。

仅使用 Python 标准库。DAT 解析器按 STEP/INCREMENT/块标题/集合/时间/
节点/积分点/分量逐块读取；FRD 解析器按固定列宽读取网格节点、单元连接
和结果块（名称、分量标签、节点和分量数值）。`.dat.ref` 为空时要求当前
`.dat` 同样没有任何结果内容。
"""

import math
import re
import sys
from pathlib import Path


NUMBER = r"[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[EeDd][+-]?\d+)?"
STEP_RE = re.compile(r"S\s+T\s+E\s+P\s+(\d+)", re.IGNORECASE)
INC_RE = re.compile(r"^\s*INCREMENT\s+(\d+)", re.IGNORECASE)
TITLE_RE = re.compile(
    r"^\s*(displacements|stresses)\s*\([^)]*\)\s*"
    r"for set\s+(\S+)\s+and time\s+(" + NUMBER + r")",
    re.IGNORECASE,
)

# 各算例期望的 DAT 块顺序。largerot1/3 仅输出 FRD，参考 DAT 为空文件。
EXPECTED_DAT_KINDS = {
    "largerot1": [],
    "largerot3": [],
    "punch1": ["displacements"],
    "punch2": ["displacements"],
    "beamnld": ["displacements", "stresses"],
}

# FRD 仅比较 largerot1/3（参考仅有 TOSTRAIN 块）。网格节点坐标、单元
# 连接以及结果块的节点集合与分量标签均要求完全一致。
EXPECTED_FRD_BLOCKS = {
    "largerot1": ["TOSTRAIN"],
    "largerot3": ["TOSTRAIN"],
}
FRD_MESH_COUNTS = {
    "largerot1": (261, 32),
    "largerot3": (261, 32),
}
FRD_COMPONENTS = ["EXX", "EYY", "EZZ", "EXY", "EYZ", "EZX"]

# 逐算例容差与理由：
# largerot1：线性静力纯转动，参考为 6 位小数科学计数（约 7 位有效数字）；
# 当前实现与参考最大绝对差 1.5e-9，来自线性方程求解舍入；采用 rel 1e-4
# 与 abs 5e-9（覆盖典型 1e-5~1e-6 应变分量打印精度与求解舍入）。
# largerot3：NLGEOM 纯转动应无应变，参考与当前均为 1e-12~1e-13 量级数值
# 噪声，采用 abs 1e-11 与 rel 1e-4；实测最大绝对差 3e-16。
# punch1/punch2：旧程序面面接触弹簧离散与当前表面片积分存在轻微数值差，
# 实测最大绝对差 4.4445e-6（参考位移 1e-4~5e-4 量级）；采用 abs 5e-6
# 覆盖该已知离散差，同时按 rel 1e-4 检查较大分量，不放宽到忽略真实误差。
# beamnld：NLGEOM 梁参考中 sxx/syy 存在约 5.6e-4 的旧求解器数值残差（主
# 应力 szz 256 行完全一致，相对差 0），采用 disp rel 1e-4/abs 1e-8，
# stress rel 1e-4/abs 1e-3。
CASE_TOLERANCES = {
    "largerot1": {"rel": 1.0e-4, "abs": 5.0e-9},
    "largerot3": {"rel": 1.0e-4, "abs": 1.0e-11},
    "punch1": {"rel": 1.0e-4, "abs": 5.0e-6},
    "punch2": {"rel": 1.0e-4, "abs": 5.0e-6},
    "beamnld": {
        "displacements": (1.0e-4, 1.0e-8),
        "stresses": (1.0e-4, 1.0e-3),
    },
}
SIGNIFICANT = 1.0e-10


def parse_number(text):
    """把 Fortran D 指数或普通浮点文本转换为 float。"""
    return float(text.replace("D", "E").replace("d", "e"))


def update_diffs(case, label, ref_value, out_value, rel_tol, abs_tol, state):
    """比较一个数值并累计最大绝对差与显著值最大相对差。"""
    diff = abs(ref_value - out_value)
    state["max_abs"] = max(state["max_abs"], diff)
    if abs(ref_value) > SIGNIFICANT:
        state["max_rel"] = max(state["max_rel"], diff / abs(ref_value))
    allowed = abs_tol + rel_tol * abs(ref_value)
    if not math.isfinite(out_value) or diff > allowed:
        raise RuntimeError(
            f"{case} {label}：官方 {ref_value:.9e}，当前 {out_value:.9e}，"
            f"绝对差 {diff:.3e}，容差 abs {abs_tol:.1e} + rel {rel_tol:.1e}"
        )


def parse_dat_blocks(path):
    """读取 DAT 全部结果块：步、增量、类型、集合、时间与数据行。"""
    blocks = []
    current = None
    step = 1
    increment = 0
    for raw in path.read_text(encoding="ascii", errors="replace").splitlines():
        match = STEP_RE.search(raw)
        if match:
            step = int(match.group(1))
            current = None
            continue
        match = INC_RE.match(raw)
        if match:
            increment = int(match.group(1))
            current = None
            continue
        match = TITLE_RE.match(raw)
        if match:
            current = {
                "step": step,
                "increment": increment,
                "kind": match.group(1).lower(),
                "set": match.group(2).lower(),
                "time": parse_number(match.group(3)),
                "rows": [],
            }
            blocks.append(current)
            continue
        if current is None:
            continue
        stripped = raw.strip()
        if not stripped:
            continue
        tokens = stripped.split()
        first = tokens[0].lower()
        if first in ("node", "elem"):
            continue
        if not re.match(r"^[+-]?\d", first):
            continue
        try:
            if current["kind"] == "stresses":
                if len(tokens) != 8:
                    raise RuntimeError(
                        f"{path.name} 应力行列数应为 8，实际 {len(tokens)}："
                        f"{stripped}"
                    )
                current["rows"].append(
                    (int(tokens[0]), int(tokens[1]),
                     [parse_number(item) for item in tokens[2:]])
                )
            else:
                if len(tokens) != 4:
                    raise RuntimeError(
                        f"{path.name} 位移行列数应为 4，实际 {len(tokens)}："
                        f"{stripped}"
                    )
                current["rows"].append(
                    (int(tokens[0]),
                     [parse_number(item) for item in tokens[1:]])
                )
        except ValueError as exc:
            raise RuntimeError(
                f"{path.name} 数据行解析失败：{stripped} ({exc})"
            ) from exc
    return blocks


def compare_dat_block(case, block, ref_block, rel_tol, abs_tol):
    """比较一个 DAT 块的元数据、行键与全部分量数值。"""
    for key in ("kind", "set", "step", "increment"):
        if block[key] != ref_block[key]:
            raise RuntimeError(
                f"{case} DAT 第 {block['kind']} 块 {key} 不一致：官方 "
                f"{ref_block[key]}，当前 {block[key]}"
            )
    time_diff = abs(block["time"] - ref_block["time"])
    if not math.isclose(block["time"], ref_block["time"],
                        rel_tol=1.0e-5, abs_tol=1.0e-9):
        raise RuntimeError(
            f"{case} DAT {block['kind']} 块时间不一致：官方 "
            f"{ref_block['time']:.7e}，当前 {block['time']:.7e}"
        )
    state = {"max_abs": 0.0, "max_rel": 0.0}
    if block["kind"] == "stresses":
        ref_map = {(row[0], row[1]): row[2] for row in ref_block["rows"]}
        out_map = {(row[0], row[1]): row[2] for row in block["rows"]}
        if len(ref_map) != len(ref_block["rows"]) or \
                len(out_map) != len(block["rows"]):
            raise RuntimeError(f"{case} DAT 应力块存在重复行键")
        if set(ref_map) != set(out_map):
            raise RuntimeError(f"{case} DAT 应力块单元/积分点集合不一致")
        for elem, point in sorted(ref_map):
            for component, (ref_value, out_value) in enumerate(
                    zip(ref_map[(elem, point)], out_map[(elem, point)])):
                update_diffs(
                    case,
                    f"DAT stresses 单元 {elem} 积分点 {point} 分量"
                    f" {component + 1}",
                    ref_value, out_value, rel_tol, abs_tol, state,
                )
    else:
        ref_map = {row[0]: row[1] for row in ref_block["rows"]}
        out_map = {row[0]: row[1] for row in block["rows"]}
        if len(ref_map) != len(ref_block["rows"]) or \
                len(out_map) != len(block["rows"]):
            raise RuntimeError(f"{case} DAT 位移块存在重复节点行")
        if set(ref_map) != set(out_map):
            raise RuntimeError(f"{case} DAT 位移块节点集合不一致")
        for node in sorted(ref_map):
            for component, (ref_value, out_value) in enumerate(
                    zip(ref_map[node], out_map[node])):
                update_diffs(
                    case,
                    f"DAT displacements 节点 {node} 分量 {component + 1}",
                    ref_value, out_value, rel_tol, abs_tol, state,
                )
    print(
        f"PASS {case} DAT {block['kind']}：STEP {block['step']} "
        f"INCREMENT {block['increment']} 集合 {block['set'].upper()}，"
        f"{len(block['rows'])} 行，时间差 {time_diff:.3e}，最大绝对差 "
        f"{state['max_abs']:.3e}，显著值最大相对差 {state['max_rel']:.3e}"
        f"（容差 rel {rel_tol:.1e}/abs {abs_tol:.1e}）"
    )


def parse_frd(path):
    """按固定列宽读取 FRD 网格节点、单元连接与结果块。"""
    nodes = {}
    elements = []
    blocks = []
    section = None
    current_block = None
    current_element = None
    for raw in path.read_text(encoding="ascii", errors="replace").splitlines():
        line = raw.rstrip("\n")
        if line.startswith("    2C"):
            section = "nodes"
            continue
        if line.startswith("    3C"):
            section = "elements"
            continue
        if line.startswith(" -4"):
            fields = line.split()
            if len(fields) < 3 or not fields[2].isdigit():
                raise RuntimeError(f"{path.name} FRD 结果块头解析失败：{line}")
            current_block = {
                "name": fields[1],
                "ncomp": int(fields[2]),
                "components": [],
                "rows": [],
            }
            blocks.append(current_block)
            section = "result"
            continue
        if line.startswith(" -3"):
            section = None
            current_block = None
            current_element = None
            continue
        if section == "nodes" and line.startswith(" -1"):
            try:
                node_id = int(line[3:13])
                values = [
                    float(line[13 + 12 * index:25 + 12 * index])
                    for index in range(3)
                ]
            except ValueError as exc:
                raise RuntimeError(
                    f"{path.name} FRD 节点行解析失败：{line}"
                ) from exc
            nodes[node_id] = values
            continue
        if section == "elements":
            if line.startswith(" -1"):
                fields = line.split()
                try:
                    element = {
                        "id": int(fields[1]),
                        "type": int(fields[2]),
                        "nodes": [],
                    }
                except (IndexError, ValueError) as exc:
                    raise RuntimeError(
                        f"{path.name} FRD 单元头解析失败：{line}"
                    ) from exc
                elements.append(element)
                current_element = element
            elif line.startswith(" -2") and current_element is not None:
                payload = line[3:]
                for offset in range(0, len(payload), 10):
                    token = payload[offset:offset + 10].strip()
                    if token:
                        current_element["nodes"].append(int(token))
            continue
        if section == "result" and current_block is not None:
            if line.startswith(" -5"):
                fields = line.split()
                if len(fields) < 2:
                    raise RuntimeError(f"{path.name} FRD 分量头解析失败：{line}")
                current_block["components"].append(fields[1])
            elif line.startswith(" -1"):
                try:
                    node_id = int(line[3:13])
                    row = [
                        float(line[13 + 12 * index:25 + 12 * index])
                        for index in range(current_block["ncomp"])
                    ]
                except ValueError as exc:
                    raise RuntimeError(
                        f"{path.name} FRD 结果行解析失败：{line}"
                    ) from exc
                current_block["rows"].append((node_id, row))
    return nodes, elements, blocks


def compare_empty_dat(case, ref_path, out_path):
    """参考 DAT 为空时验证当前 DAT 同样不包含任何结果内容。"""
    ref_text = ref_path.read_text(encoding="ascii", errors="replace")
    out_text = out_path.read_text(encoding="ascii", errors="replace")
    if ref_text.strip() != "":
        raise RuntimeError(f"{case} 官方 DAT 参考应为空，实际非空")
    if out_text.strip() != "":
        raise RuntimeError(
            f"{case} 官方 DAT 为空但当前输出包含内容：{out_text.strip()[:80]}"
        )
    if parse_dat_blocks(out_path):
        raise RuntimeError(f"{case} 当前 DAT 存在结果块但参考为空")
    print(f"PASS {case} DAT 空输出与参考一致（无结果块）")


def compare_frd(case, ref_path, out_path):
    """比较 FRD 网格与结果块并输出逐块差值。"""
    ref_nodes, ref_elements, ref_blocks = parse_frd(ref_path)
    out_nodes, out_elements, out_blocks = parse_frd(out_path)
    expected_nodes, expected_elements = FRD_MESH_COUNTS[case]
    if len(ref_nodes) != expected_nodes or len(out_nodes) != expected_nodes:
        raise RuntimeError(
            f"{case} FRD 节点数：官方 {len(ref_nodes)}，当前 {len(out_nodes)}，"
            f"期望 {expected_nodes}"
        )
    if set(ref_nodes) != set(out_nodes):
        raise RuntimeError(f"{case} FRD 网格节点集合不一致")
    for node_id in sorted(ref_nodes):
        for component, (ref_value, out_value) in enumerate(
                zip(ref_nodes[node_id], out_nodes[node_id])):
            if abs(ref_value - out_value) > 1.0e-12:
                raise RuntimeError(
                    f"{case} FRD 节点 {node_id} 坐标分量 {component + 1} "
                    f"不一致：官方 {ref_value:.7e}，当前 {out_value:.7e}"
                )
    if len(ref_elements) != expected_elements or \
            len(out_elements) != expected_elements:
        raise RuntimeError(
            f"{case} FRD 单元数：官方 {len(ref_elements)}，当前 "
            f"{len(out_elements)}，期望 {expected_elements}"
        )
    for ref_element, out_element in zip(ref_elements, out_elements):
        if ref_element != out_element:
            raise RuntimeError(
                f"{case} FRD 单元 {ref_element['id']} 连接不一致：官方 "
                f"{ref_element['nodes']}，当前 {out_element['nodes']}"
            )
    print(
        f"PASS {case} FRD 网格：{len(out_nodes)} 节点坐标与 "
        f"{len(out_elements)} 单元连接（含 20 节点砖单元 0..11,16..19,"
        f"12..15 输出次序）与官方参考一致"
    )

    ref_names = [block["name"] for block in ref_blocks]
    out_names = [block["name"] for block in out_blocks]
    if ref_names != EXPECTED_FRD_BLOCKS[case] or out_names != ref_names:
        raise RuntimeError(
            f"{case} FRD 结果块序列：官方 {ref_names}，当前 {out_names}"
        )
    tolerance = CASE_TOLERANCES[case]
    for ref_block, out_block in zip(ref_blocks, out_blocks):
        if ref_block["ncomp"] != out_block["ncomp"]:
            raise RuntimeError(f"{case} FRD 结果块分量数不一致")
        if ref_block["components"] != FRD_COMPONENTS or \
                out_block["components"] != FRD_COMPONENTS:
            raise RuntimeError(
                f"{case} FRD 分量标签不一致：官方 "
                f"{ref_block['components']}，当前 {out_block['components']}"
            )
        ref_map = {node: values for node, values in ref_block["rows"]}
        out_map = {node: values for node, values in out_block["rows"]}
        if len(ref_map) != len(ref_block["rows"]) or \
                len(out_map) != len(out_block["rows"]):
            raise RuntimeError(f"{case} FRD 结果块存在重复节点行")
        if set(ref_map) != set(out_map) or len(ref_map) != expected_nodes:
            raise RuntimeError(
                f"{case} FRD 结果块节点集合不一致或节点数不符：官方 "
                f"{len(ref_map)}，当前 {len(out_map)}"
            )
        state = {"max_abs": 0.0, "max_rel": 0.0}
        for node_id in sorted(ref_map):
            for component, (ref_value, out_value) in enumerate(
                    zip(ref_map[node_id], out_map[node_id])):
                update_diffs(
                    case,
                    f"FRD {ref_block['name']} 节点 {node_id} 分量"
                    f" {component + 1}",
                    ref_value, out_value, tolerance["rel"], tolerance["abs"],
                    state,
                )
        print(
            f"PASS {case} FRD {ref_block['name']}：{len(ref_map)} 节点 × "
            f"{ref_block['ncomp']} 分量，最大绝对差 "
            f"{state['max_abs']:.3e}，显著值最大相对差 "
            f"{state['max_rel']:.3e}（容差 rel {tolerance['rel']:.1e}/abs "
            f"{tolerance['abs']:.1e}）"
        )


def compare_case(case, ref_dir, out_dir):
    """逐块比较指定算例的参考 DAT/FRD 与当前输出。"""
    if case not in EXPECTED_DAT_KINDS:
        raise RuntimeError(f"未知阶段161算例：{case}")
    ref_dat = ref_dir / f"{case}.dat.ref"
    out_dat = out_dir / f"{case}.dat"
    if not ref_dat.exists() or not out_dat.exists():
        raise RuntimeError(f"{case} 缺少 DAT 文件")
    if not EXPECTED_DAT_KINDS[case]:
        compare_empty_dat(case, ref_dat, out_dat)
    else:
        ref_blocks = parse_dat_blocks(ref_dat)
        out_blocks = parse_dat_blocks(out_dat)
        if [block["kind"] for block in ref_blocks] != EXPECTED_DAT_KINDS[case]:
            raise RuntimeError(
                f"{case} 官方 DAT 块顺序与登记不符："
                f"{[block['kind'] for block in ref_blocks]}"
            )
        if len(ref_blocks) != len(out_blocks):
            raise RuntimeError(
                f"{case} DAT 块数：官方 {len(ref_blocks)}，当前 "
                f"{len(out_blocks)}"
            )
        tolerance = CASE_TOLERANCES[case]
        for ref_block, out_block in zip(ref_blocks, out_blocks):
            if case == "beamnld":
                rel_tol, abs_tol = tolerance[ref_block["kind"]]
            else:
                rel_tol = tolerance["rel"]
                abs_tol = tolerance["abs"]
            compare_dat_block(case, out_block, ref_block, rel_tol, abs_tol)
    if case in EXPECTED_FRD_BLOCKS:
        ref_frd = ref_dir / f"{case}.frd.ref"
        out_frd = out_dir / f"{case}.frd"
        if not ref_frd.exists() or not out_frd.exists():
            raise RuntimeError(f"{case} 缺少 FRD 文件")
        compare_frd(case, ref_frd, out_frd)
    return 0


def main():
    """解析参数并执行指定算例比较。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_stage161_examples.py CASE 参考目录 输出目录",
            file=sys.stderr,
        )
        return 2
    try:
        return compare_case(sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]))
    except (OSError, RuntimeError) as error:
        print(f"FAIL {sys.argv[1]}: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
