#!/usr/bin/env python3
"""阶段163：比较 MORTAR 接触官方算例 DAT/FRD 输出块。

仅使用 Python 标准库。解析 DAT 步/增量/时间/标题/集合/节点/分量并逐块
比较；`.dat.ref` 为空时要求当前 `.dat` 无任何结果内容。解析 FRD 网格
节点/单元、步长头、结果块名称/分量标签/节点数值；参考 ERROR 全局误差
估计块不在当前输出范围时跳过并报告。当前网格允许包含未被任何单元引用
的输入空节点（旧参考不写出），其余节点/单元集合与坐标严格核对。

逐算例容差依据官方 6 位有效数字输出精度与实际离散差设置：
- testmortar：旧程序 7 点三角形重叠积分与当前 4x4 Gauss 对偶质量积分
  带来约 1e-9 位移与 4e-3 应力差；DISP rel 1e-4/abs 2e-9、STRESS
  rel 2e-4/abs 0.01。
- cubesmortar：C3D20 对偶基变换后压力/切向输出与参考 5 位有效数字一致，
  位移显示值逐项一致；DISP rel 1e-4/abs 2e-9、STRESS rel 2e-4/abs 0.01、
  CONTACT rel 1e-4/abs 1e-6。
- contact4_mortar：两增量 NLGEOM 结果与参考位移最大绝对差约 1.7e-8
  （小横向分量相对约 3e-3）；DISP rel 2e-4/abs 5e-8。
- hueeber1..4_mortar：大网格对偶接触位移最大绝对差约 3.5e-10，小分量
  相对约 1e-3；DISP rel 5e-4/abs 2e-9。
"""

import math
import re
import sys
from pathlib import Path


NUMBER = r"[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[EeDd][+-]?\d+)?"
STEP_RE = re.compile(r"S\s+T\s+E\s+P\s+(\d+)", re.IGNORECASE)
INC_RE = re.compile(r"^\s*INCREMENT\s+(\d+)", re.IGNORECASE)
DAT_TITLE_RE = re.compile(
    r"^\s*(displacements|stresses)\s*\([^)]*\)\s*"
    r"for set\s+(\S+)\s+and time\s+(" + NUMBER + r")",
    re.IGNORECASE,
)

CASES = {
    "testmortar": {
        "dat": None,
        "frd": ["DISP", "STRESS"],
        "frd_tol": {
            "DISP": (1.0e-4, 2.0e-9),
            "STRESS": (2.0e-4, 1.0e-2),
        },
        "mesh_extra_unused": True,
    },
    "cubesmortar": {
        "dat": None,
        "frd": ["DISP", "STRESS", "CONTACT"],
        "frd_tol": {
            "DISP": (1.0e-4, 2.0e-9),
            "STRESS": (2.0e-4, 1.0e-2),
            "CONTACT": (1.0e-4, 1.0e-6),
        },
        "mesh_extra_unused": False,
    },
    "contact4_mortar": {
        "dat": [("displacements", (2.0e-4, 5.0e-8))],
        "frd": None,
        "frd_tol": {},
        "mesh_extra_unused": False,
    },
    "hueeber1_mortar": {
        "dat": [("displacements", (5.0e-4, 2.0e-9))],
        "frd": None,
        "frd_tol": {},
        "mesh_extra_unused": False,
    },
    "hueeber2_mortar": {
        "dat": [("displacements", (5.0e-4, 2.0e-9))],
        "frd": None,
        "frd_tol": {},
        "mesh_extra_unused": False,
    },
    "hueeber3_mortar": {
        "dat": [("displacements", (5.0e-4, 2.0e-9))],
        "frd": None,
        "frd_tol": {},
        "mesh_extra_unused": False,
    },
    "hueeber4_mortar": {
        "dat": [("displacements", (5.0e-4, 2.0e-9))],
        "frd": None,
        "frd_tol": {},
        "mesh_extra_unused": False,
    },
}
SHORT_CASE = {
    "hueeber1_mortar": "hueeber1",
    "hueeber2_mortar": "hueeber2",
    "hueeber3_mortar": "hueeber3",
    "hueeber4_mortar": "hueeber4",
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
    """解析 DAT 结果块：步/增量/标题类型/集合/时间/节点或单元积分点/值。"""
    blocks = []
    current = None
    step = 1
    increment = 1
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
        match = DAT_TITLE_RE.match(raw)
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
        if first in ("node", "elem") or not re.match(r"^[+-]?\d", first):
            continue
        try:
            if current["kind"] == "stresses":
                if len(tokens) != 8:
                    raise RuntimeError(
                        f"{path.name} 应力行列数应为 8，实际 {len(tokens)}："
                        f"{stripped}"
                    )
                current["rows"].append(
                    (
                        int(tokens[0]),
                        int(tokens[1]),
                        [parse_number(item) for item in tokens[2:]],
                    )
                )
            else:
                if len(tokens) != 4:
                    raise RuntimeError(
                        f"{path.name} 位移行列数应为 4，实际 {len(tokens)}："
                        f"{stripped}"
                    )
                current["rows"].append(
                    (int(tokens[0]), [parse_number(item) for item in tokens[1:]])
                )
        except ValueError as exc:
            raise RuntimeError(
                f"{path.name} 数据行解析失败：{stripped} ({exc})"
            ) from exc
    return blocks


def compare_dat_block(case, ref_block, out_block, rel_tol, abs_tol):
    """比较一个 DAT 块元数据、行键顺序与全部数值。"""
    for key in ("kind", "set", "step", "increment"):
        if ref_block[key] != out_block[key]:
            raise RuntimeError(
                f"{case} DAT {ref_block['kind']} 块 {key} 不一致：官方 "
                f"{ref_block[key]}，当前 {out_block[key]}"
            )
    if not math.isclose(
        ref_block["time"], out_block["time"], rel_tol=1.0e-5, abs_tol=1.0e-9
    ):
        raise RuntimeError(
            f"{case} DAT {ref_block['kind']} 块时间不一致：官方 "
            f"{ref_block['time']:.7e}，当前 {out_block['time']:.7e}"
        )
    if len(ref_block["rows"]) != len(out_block["rows"]):
        raise RuntimeError(
            f"{case} DAT {ref_block['kind']} 行数不一致：官方 "
            f"{len(ref_block['rows'])}，当前 {len(out_block['rows'])}"
        )
    state = {"max_abs": 0.0, "max_rel": 0.0}
    if ref_block["rows"] and len(ref_block["rows"][0]) == 3:
        ref_map = {(row[0], row[1]): row[2] for row in ref_block["rows"]}
        out_map = {(row[0], row[1]): row[2] for row in out_block["rows"]}
        if len(ref_map) != len(ref_block["rows"]) or len(out_map) != len(
            out_block["rows"]
        ):
            raise RuntimeError(f"{case} DAT 应力块存在重复行键")
        if set(ref_map) != set(out_map):
            raise RuntimeError(f"{case} DAT 应力块单元/积分点集合不一致")
        for elem, point in sorted(ref_map):
            for c, (rv, ov) in enumerate(
                zip(ref_map[(elem, point)], out_map[(elem, point)])
            ):
                update_diffs(
                    case,
                    f"DAT 应力 单元 {elem} 积分点 {point} 分量 {c + 1}",
                    rv,
                    ov,
                    rel_tol,
                    abs_tol,
                    state,
                )
    else:
        ref_map = {row[0]: row[1] for row in ref_block["rows"]}
        out_map = {row[0]: row[1] for row in out_block["rows"]}
        if len(ref_map) != len(ref_block["rows"]) or len(out_map) != len(
            out_block["rows"]
        ):
            raise RuntimeError(f"{case} DAT 位移块存在重复节点行")
        if set(ref_map) != set(out_map):
            raise RuntimeError(
                f"{case} DAT 位移块节点集合不一致：官方 {len(ref_map)}，"
                f"当前 {len(out_map)}"
            )
        for node in sorted(ref_map):
            for c, (rv, ov) in enumerate(zip(ref_map[node], out_map[node])):
                update_diffs(
                    case,
                    f"DAT 位移 节点 {node} 分量 {c + 1}",
                    rv,
                    ov,
                    rel_tol,
                    abs_tol,
                    state,
                )
    return state


def parse_frd(path):
    """解析 FRD 网格节点/单元、步头与结果块（名称/标签/节点数值）。"""
    lines = path.read_text(encoding="ascii", errors="replace").splitlines()
    nodes = {}
    elements = {}
    mesh_header_node_count = None
    mesh_header_element_count = None
    blocks = []
    header_node_counts = []
    step = None
    time = None
    current = None
    current_element = None
    mode = None
    for line in lines:
        if line.startswith("    2C"):
            tokens = line.split()
            mesh_header_node_count = int(tokens[1])
            mode = "node"
            continue
        if line.startswith("    3C"):
            tokens = line.split()
            mesh_header_element_count = int(tokens[1])
            mode = "element"
            continue
        if line.startswith("    1PSTEP"):
            tokens = line.split()
            step = int(tokens[3]) if len(tokens) > 3 else None
            current = None
            mode = None
            continue
        if line.startswith("  100CL"):
            tokens = line.split()
            time = parse_number(tokens[2]) if len(tokens) > 2 else None
            header_node_count = int(tokens[3]) if len(tokens) > 3 else None
            current = None
            mode = None
            header_node_counts.append(header_node_count)
            continue
        if mode == "node":
            if line.startswith(" -3"):
                mode = None
                continue
            if line.startswith(" -1"):
                try:
                    node = int(line[3:13])
                    nodes[node] = (
                        parse_number(line[13:25]),
                        parse_number(line[25:37]),
                        parse_number(line[37:49]),
                    )
                except (ValueError, IndexError):
                    pass
                continue
        if mode == "element":
            if line.startswith(" -3"):
                mode = None
                current_element = None
                continue
            if line.startswith(" -1"):
                tokens = line.split()
                if len(tokens) >= 3:
                    element_id = int(tokens[1])
                    element_type = int(tokens[2])
                    current_element = {
                        "type": element_type,
                        "nodes": [],
                    }
                    elements[element_id] = current_element
                continue
            if line.startswith(" -2") and current_element is not None:
                tokens = line.split()
                current_element["nodes"].extend(
                    int(item) for item in tokens[1:]
                )
                continue
        if line.startswith(" -4"):
            tokens = line.split()
            kind = tokens[1] if len(tokens) > 1 else ""
            current = {
                "kind": kind,
                "step": step,
                "time": time,
                "labels": [],
                "rows": {},
            }
            blocks.append(current)
            continue
        if line.startswith(" -3"):
            current = None
            continue
        if line.startswith(" -5") and current is not None:
            tokens = line.split()
            if len(tokens) > 1:
                current["labels"].append(tokens[1])
            continue
        if current is not None and line.startswith(" -1"):
            try:
                node = int(line[3:13])
                values = []
                index = 13
                while index + 12 <= len(line):
                    values.append(parse_number(line[index:index + 12]))
                    index += 12
                current["rows"][node] = values
            except (ValueError, IndexError):
                continue
    return {
        "nodes": nodes,
        "elements": elements,
        "node_count": mesh_header_node_count,
        "element_count": mesh_header_element_count,
        "header_node_counts": header_node_counts,
        "blocks": blocks,
    }


def compare_frd_mesh(case, ref_frd, out_frd, allow_extra_unused):
    """比较 FRD 网格节点坐标、单元连接与未被引用的额外空节点。"""
    ref_nodes = ref_frd["nodes"]
    out_nodes = out_frd["nodes"]
    if ref_frd["node_count"] != len(ref_nodes):
        raise RuntimeError(
            f"{case} 参考 FRD 2C 节点数 {ref_frd['node_count']} 与节点行 "
            f"{len(ref_nodes)} 不一致"
        )
    if out_frd["node_count"] != len(out_nodes):
        raise RuntimeError(
            f"{case} 当前 FRD 2C 节点数 {out_frd['node_count']} 与节点行 "
            f"{len(out_nodes)} 不一致"
        )
    if ref_frd["element_count"] != len(ref_frd["elements"]):
        raise RuntimeError(f"{case} 参考 FRD 3C 单元计数不一致")
    if out_frd["element_count"] != len(out_frd["elements"]):
        raise RuntimeError(f"{case} 当前 FRD 3C 单元计数不一致")
    extra_nodes = set(out_nodes) - set(ref_nodes)
    missing = set(ref_nodes) - set(out_nodes)
    if missing:
        raise RuntimeError(
            f"{case} 当前 FRD 缺少参考节点：{sorted(missing)[:4]}"
        )
    if extra_nodes:
        if not allow_extra_unused:
            raise RuntimeError(
                f"{case} 当前 FRD 含参考不存在节点：{sorted(extra_nodes)[:4]}"
            )
        referenced = set()
        for element in out_frd["elements"].values():
            referenced.update(element["nodes"])
        used_extra = sorted(extra_nodes & referenced)
        if used_extra:
            raise RuntimeError(
                f"{case} 当前 FRD 额外节点被单元引用：{used_extra[:4]}"
            )
    for node, coords in ref_nodes.items():
        out_coords = out_nodes[node]
        for c in range(3):
            if abs(coords[c] - out_coords[c]) > 1.0e-4 + 1.0e-6 * abs(coords[c]):
                raise RuntimeError(
                    f"{case} 节点 {node} 坐标分量 {c + 1} 不一致：官方 "
                    f"{coords[c]:.6e}，当前 {out_coords[c]:.6e}"
                )
    if set(ref_frd["elements"]) != set(out_frd["elements"]):
        raise RuntimeError(f"{case} FRD 单元编号集合不一致")
    for element_id, ref_element in ref_frd["elements"].items():
        out_element = out_frd["elements"][element_id]
        if ref_element["type"] != out_element["type"]:
            raise RuntimeError(f"{case} 单元 {element_id} FRD 类型不一致")
        if ref_element["nodes"] != out_element["nodes"]:
            raise RuntimeError(f"{case} 单元 {element_id} 节点连接不一致")
    return len(extra_nodes)


def compare_frd(case, ref_path, out_path, expected_blocks, tolerances,
                allow_extra_unused):
    """比较 FRD 网格与指定结果块（跳过参考 ERROR 全局估计块）。"""
    ref_frd = parse_frd(ref_path)
    out_frd = parse_frd(out_path)
    extra_nodes = compare_frd_mesh(
        case, ref_frd, out_frd, allow_extra_unused
    )
    # 步头节点数与网格节点数内部一致（当前/参考均检查）。
    if ref_frd["header_node_counts"]:
        if ref_frd["header_node_counts"][0] != ref_frd["node_count"]:
            raise RuntimeError(
                f"{case} 参考 FRD 步头节点数与网格节点数不一致"
            )
    if out_frd["header_node_counts"]:
        if out_frd["header_node_counts"][0] != out_frd["node_count"]:
            raise RuntimeError(
                f"{case} 当前 FRD 步头节点数与网格节点数不一致"
            )
    ref_blocks = {
        block["kind"]: block
        for block in ref_frd["blocks"]
        if block["kind"] != "ERROR"
    }
    out_blocks = {block["kind"]: block for block in out_frd["blocks"]}
    if list(ref_blocks) != expected_blocks:
        raise RuntimeError(
            f"{case} 参考 FRD 块顺序与登记不符：{list(ref_blocks)}"
        )
    if list(out_blocks) != expected_blocks:
        raise RuntimeError(
            f"{case} 当前 FRD 块顺序与期望不符：{list(out_blocks)}"
        )
    extra_note = ""
    if extra_nodes:
        extra_note = f"，忽略 {extra_nodes} 个未引用空节点"
    print(
        f"PASS {case} FRD 网格：{len(ref_frd['nodes'])} 个参考节点与 "
        f"{len(ref_frd['elements'])} 个单元一致{extra_note}"
    )
    for kind in expected_blocks:
        ref_block = ref_blocks[kind]
        out_block = out_blocks[kind]
        if ref_block["step"] != out_block["step"]:
            raise RuntimeError(f"{case} FRD {kind} 步号不一致")
        if not math.isclose(
            ref_block["time"], out_block["time"], rel_tol=1.0e-6,
            abs_tol=1.0e-9
        ):
            raise RuntimeError(f"{case} FRD {kind} 时间不一致")
        if ref_block["labels"] != out_block["labels"]:
            raise RuntimeError(
                f"{case} FRD {kind} 分量标签不一致：官方 "
                f"{ref_block['labels']}，当前 {out_block['labels']}"
            )
        ref_rows = ref_block["rows"]
        out_rows = out_block["rows"]
        if kind == "CONTACT":
            if set(ref_rows) != set(out_rows):
                raise RuntimeError(
                    f"{case} FRD CONTACT 节点集合不一致：官方 "
                    f"{len(ref_rows)}，当前 {len(out_rows)}"
                )
            extra_result_nodes = set()
        else:
            extra_result_nodes = set(out_rows) - set(ref_rows)
            missing = set(ref_rows) - set(out_rows)
            if missing:
                raise RuntimeError(
                    f"{case} FRD {kind} 缺少参考节点：{sorted(missing)[:4]}"
                )
            allowed_extra = set(out_frd["nodes"]) - set(ref_frd["nodes"])
            if extra_result_nodes - allowed_extra:
                raise RuntimeError(
                    f"{case} FRD {kind} 含非空节点额外行："
                    f"{sorted(extra_result_nodes - allowed_extra)[:4]}"
                )
        rel_tol, abs_tol = tolerances[kind]
        state = {"max_abs": 0.0, "max_rel": 0.0}
        for node in sorted(ref_rows):
            rv = ref_rows[node]
            ov = out_rows[node]
            if len(rv) != len(ov):
                raise RuntimeError(f"{case} FRD {kind} 节点 {node} 分量数不一致")
            for c, (a, b) in enumerate(zip(rv, ov)):
                update_diffs(
                    case,
                    f"FRD {kind} 节点 {node} 分量 {c + 1}",
                    a,
                    b,
                    rel_tol,
                    abs_tol,
                    state,
                )
        print(
            f"PASS {case} FRD {kind}：{len(ref_rows)} 节点 × "
            f"{len(ref_rows[next(iter(ref_rows))]) if ref_rows else 0} 分量，"
            f"最大绝对差 {state['max_abs']:.3e}，显著值最大相对差 "
            f"{state['max_rel']:.3e}（容差 rel {rel_tol:.1e}/abs "
            f"{abs_tol:.1e}）"
        )


def compare_case(case, ref_dir, out_dir):
    """执行指定阶段163算例的 DAT 与 FRD 比较。"""
    if case not in CASES:
        raise RuntimeError(f"未知阶段163算例：{case}")
    config = CASES[case]
    ref_dat = ref_dir / f"{case}.dat.ref"
    out_dat = out_dir / f"{case}.dat"
    if not ref_dat.exists() or not out_dat.exists():
        raise RuntimeError(f"{case} 缺少 DAT 文件")
    ref_text = ref_dat.read_text(encoding="ascii", errors="replace")
    out_text = out_dat.read_text(encoding="ascii", errors="replace")
    if config["dat"] is None:
        if ref_text.strip() != "":
            raise RuntimeError(f"{case} 参考 DAT 预期为空但非空")
        if out_text.strip() != "":
            raise RuntimeError(
                f"{case} 参考 DAT 为空但当前输出含结果内容："
                f"{out_text.strip().splitlines()[:2]}"
            )
        print(f"PASS {case} DAT 空输出与参考一致（无结果块）")
    else:
        ref_blocks = parse_dat_blocks(ref_dat)
        out_blocks = parse_dat_blocks(out_dat)
        if [block["kind"] for block in ref_blocks] != [
            kind for kind, _ in config["dat"]
        ]:
            raise RuntimeError(
                f"{case} 官方 DAT 块顺序与登记不符："
                f"{[block['kind'] for block in ref_blocks]}"
            )
        if [block["kind"] for block in out_blocks] != [
            kind for kind, _ in config["dat"]
        ]:
            raise RuntimeError(
                f"{case} 当前 DAT 块顺序与登记不符："
                f"{[block['kind'] for block in out_blocks]}"
            )
        for ref_block, out_block, (_, (rel_tol, abs_tol)) in zip(
            ref_blocks, out_blocks, config["dat"]
        ):
            state = compare_dat_block(
                case, ref_block, out_block, rel_tol, abs_tol
            )
            print(
                f"PASS {case} DAT {ref_block['kind']}：STEP "
                f"{ref_block['step']} INCREMENT {ref_block['increment']} "
                f"时间 {ref_block['time']:.7e}，{len(ref_block['rows'])} 行，"
                f"最大绝对差 {state['max_abs']:.3e}，显著值最大相对差 "
                f"{state['max_rel']:.3e}（容差 rel {rel_tol:.1e}/abs "
                f"{abs_tol:.1e}）"
            )
    if config["frd"] is not None:
        ref_frd = ref_dir / f"{case}.frd.ref"
        out_frd_path = out_dir / f"{case}.frd"
        if not ref_frd.exists() or not out_frd_path.exists():
            raise RuntimeError(f"{case} 缺少 FRD 文件")
        compare_frd(
            case,
            ref_frd,
            out_frd_path,
            config["frd"],
            config["frd_tol"],
            config["mesh_extra_unused"],
        )
    else:
        print(
            f"SKIP {case} FRD：官方无 {case}.frd.ref，当前 FRD 输出"
            "不参与自动比较"
        )
    return 0


def main():
    """解析参数并执行指定算例比较。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_stage163_examples.py CASE 参考目录 输出目录",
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
