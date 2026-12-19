#!/usr/bin/env python3
"""阶段162：比较 beampic/beampis/beamnlmpc 静态块与 beamb 屈曲因子表。

仅使用 Python 标准库。DAT 解析器按 STEP/INCREMENT/块标题/集合/时间/
节点/积分点/分量逐块读取；C3D20R 积分点按既有阶段147固定映射
1->1,2->2,3->4,4->3,5->5,6->6,7->8,8->7 对齐参考点号，并核对原始
节点行顺序与单元/积分点行集合。`beamb` 只比较屈曲因子表的模态号与
全部因子数值。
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
BUCKLE_ROW_RE = re.compile(
    r"^\s*(\d+)\s+(" + NUMBER + r")\s*$"
)

EXPECTED_DAT_KINDS = {
    "beampic": ["displacements", "stresses"],
    "beampis": ["displacements", "stresses"],
    "beamnlmpc": ["displacements", "stresses"],
}

# 官方 C3D20R 静态算例均有 261 个输出节点与 32 个单元×8 积分点。
EXPECTED_DISPLACEMENT_ROWS = 261
EXPECTED_STRESS_ROWS = 256

# 当前输出积分点号到官方参考积分点号的固定映射（C3D20R 3/4、7/8 互换）。
POINT_MAP = {1: 1, 2: 2, 3: 4, 4: 3, 5: 5, 6: 6, 7: 8, 8: 7}

# 逐算例容差（rel, abs），依据实际最大差与差异物理来源记录：
# beampic：*STATIC,SOLVER=ITERATIVE CHOLESKY 参考为迭代截断解，当前直接
#   SPOOLES 解更接近精确解；位移最大绝对差 1.454e-4（近零 vx 分量），
#   取 rel 1e-4/abs 2e-4；应力最大相对差 8.1e-3（>10 分量）且最大绝对差
#   0.624，取 rel 1e-2/abs 0.12 覆盖参考迭代残差。
# beampis：*STATIC,SOLVER=ITERATIVE SCALING；位移主分量相对差 <5e-7，最大
#   绝对差 1.0e-5 出现在 23.92 量级分量，取 rel 1e-5/abs 1e-6；应力最大
#   相对差 1.70e-2（>1 分量）与最大绝对差 0.219，取 rel 1e-2/abs 0.04。
# beamnlmpc：NLGEOM+*EQUATION 参考迭代收敛残差使位移最大绝对差 2.92e-7、
#   应力最大绝对差 0.0282（显著分量相对差最大 2.59e-2 在近零分量），
#   取位移 rel 1e-4/abs 3e-7、应力 rel 1e-4/abs 0.035。
CASE_TOLERANCES = {
    "beampic": {
        "displacements": (1.0e-4, 2.0e-4),
        "stresses": (1.0e-2, 0.12),
    },
    "beampis": {
        "displacements": (1.0e-5, 1.0e-6),
        "stresses": (1.0e-2, 0.04),
    },
    "beamnlmpc": {
        "displacements": (1.0e-4, 3.0e-7),
        "stresses": (1.0e-4, 0.035),
    },
    "beamb": (1.0e-5, 1.0e-5),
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
    """读取 DAT 全部结果块：步、增量、类型、集合、时间与按行键的数据行。"""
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
                "keys": [],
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
                key = (int(tokens[0]), int(tokens[1]))
                values = [parse_number(item) for item in tokens[2:]]
            else:
                if len(tokens) != 4:
                    raise RuntimeError(
                        f"{path.name} 位移行列数应为 4，实际 {len(tokens)}："
                        f"{stripped}"
                    )
                key = int(tokens[0])
                values = [parse_number(item) for item in tokens[1:]]
        except ValueError as exc:
            raise RuntimeError(
                f"{path.name} 数据行解析失败：{stripped} ({exc})"
            ) from exc
        current["keys"].append(key)
        current["rows"].append((key, values))
    return blocks


def compare_dat_block(case, block, ref_block, rel_tol, abs_tol):
    """比较一个 DAT 块的元数据、行键顺序、集合与全部分量数值。"""
    for key in ("kind", "set", "step", "increment"):
        if block[key] != ref_block[key]:
            raise RuntimeError(
                f"{case} DAT 第 {block['kind']} 块 {key} 不一致：官方 "
                f"{ref_block[key]}，当前 {block[key]}"
            )
    if len(ref_block["rows"]) != len(block["rows"]):
        raise RuntimeError(
            f"{case} DAT {block['kind']} 行数不一致：官方 "
            f"{len(ref_block['rows'])}，当前 {len(block['rows'])}"
        )
    if ref_block["kind"] == "displacements":
        if len(ref_block["rows"]) != EXPECTED_DISPLACEMENT_ROWS:
            raise RuntimeError(
                f"{case} DAT 位移行数应为 {EXPECTED_DISPLACEMENT_ROWS}，"
                f"官方 {len(ref_block['rows'])}"
            )
    else:
        if len(ref_block["rows"]) != EXPECTED_STRESS_ROWS:
            raise RuntimeError(
                f"{case} DAT 应力行数应为 {EXPECTED_STRESS_ROWS}，"
                f"官方 {len(ref_block['rows'])}"
            )
    if block["keys"] != ref_block["keys"]:
        raise RuntimeError(
            f"{case} DAT {block['kind']} 行键顺序/集合与官方不一致"
        )
    if len(set(ref_block["keys"])) != len(ref_block["keys"]):
        raise RuntimeError(f"{case} DAT {block['kind']} 存在重复行键")
    time_diff = abs(block["time"] - ref_block["time"])
    if not math.isclose(block["time"], ref_block["time"],
                        rel_tol=1.0e-5, abs_tol=1.0e-9):
        raise RuntimeError(
            f"{case} DAT {block['kind']} 块时间不一致：官方 "
            f"{ref_block['time']:.7e}，当前 {block['time']:.7e}"
        )
    state = {"max_abs": 0.0, "max_rel": 0.0}
    if block["kind"] == "stresses":
        ref_map = {key: values for key, values in ref_block["rows"]}
        out_map = {}
        for key, values in block["rows"]:
            element, point = key
            if point not in POINT_MAP:
                raise RuntimeError(
                    f"{case} DAT 应力积分点号非法：单元 {element} 积分点 "
                    f"{point}"
                )
            mapped_key = (element, POINT_MAP[point])
            if mapped_key in out_map:
                raise RuntimeError(f"{case} DAT 应力积分点映射后重复")
            out_map[mapped_key] = values
        if set(ref_map) != set(out_map):
            raise RuntimeError(
                f"{case} DAT 应力块单元/积分点集合映射后不一致"
            )
        for element, point in sorted(ref_map):
            for component, (ref_value, out_value) in enumerate(
                    zip(ref_map[(element, point)],
                        out_map[(element, point)])):
                update_diffs(
                    case,
                    f"DAT stresses 单元 {element} 积分点 {point} 分量"
                    f" {component + 1}",
                    ref_value, out_value, rel_tol, abs_tol, state,
                )
    else:
        ref_map = {key: values for key, values in ref_block["rows"]}
        out_map = {key: values for key, values in block["rows"]}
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


def parse_buckling_table(path):
    """读取屈曲因子表，返回 (模态号, 因子) 列表并校验表头存在。"""
    text = path.read_text(encoding="ascii", errors="replace")
    marker = "B U C K L I N G   F A C T O R   O U T P U T"
    if text.count(marker) != 1:
        raise RuntimeError(f"{path.name} 屈曲因子表头数量异常")
    after = text.split(marker, 1)[1]
    rows = []
    for raw in after.splitlines():
        match = BUCKLE_ROW_RE.match(raw)
        if match:
            rows.append((int(match.group(1)), parse_number(match.group(2))))
    if not rows:
        raise RuntimeError(f"{path.name} 屈曲因子表为空")
    return rows


def compare_buckling(case, ref_path, out_path):
    """比较屈曲因子表的模态号顺序与全部因子数值。"""
    ref_rows = parse_buckling_table(ref_path)
    out_rows = parse_buckling_table(out_path)
    if len(ref_rows) != len(out_rows):
        raise RuntimeError(
            f"{case} 屈曲因子数量不一致：官方 {len(ref_rows)}，当前 "
            f"{len(out_rows)}"
        )
    ref_modes = [row[0] for row in ref_rows]
    out_modes = [row[0] for row in out_rows]
    if ref_modes != out_modes or ref_modes != list(range(1, len(ref_rows) + 1)):
        raise RuntimeError(
            f"{case} 屈曲因子模态号顺序不一致：官方 {ref_modes}，当前 "
            f"{out_modes}"
        )
    rel_tol, abs_tol = CASE_TOLERANCES[case]
    state = {"max_abs": 0.0, "max_rel": 0.0}
    for (mode, ref_value), (_out_mode, out_value) in zip(ref_rows, out_rows):
        update_diffs(
            case, f"屈曲因子模态 {mode}", ref_value, out_value,
            rel_tol, abs_tol, state,
        )
    print(
        f"PASS {case} DAT 屈曲因子表：{len(ref_rows)} 阶，最大绝对差 "
        f"{state['max_abs']:.3e}，显著值最大相对差 {state['max_rel']:.3e}"
        f"（容差 rel {rel_tol:.1e}/abs {abs_tol:.1e}）"
    )


def compare_case(case, ref_dir, out_dir):
    """逐块比较指定阶段162算例的官方参考与当前输出。"""
    if case not in CASE_TOLERANCES:
        raise RuntimeError(f"未知阶段162算例：{case}")
    ref_path = ref_dir / f"{case}.dat.ref"
    out_path = out_dir / f"{case}.dat"
    if not ref_path.exists() or not out_path.exists():
        raise RuntimeError(f"{case} 缺少 DAT 文件")
    if case == "beamb":
        compare_buckling(case, ref_path, out_path)
        return 0
    ref_blocks = parse_dat_blocks(ref_path)
    out_blocks = parse_dat_blocks(out_path)
    if [block["kind"] for block in ref_blocks] != EXPECTED_DAT_KINDS[case]:
        raise RuntimeError(
            f"{case} 官方 DAT 块顺序与登记不符："
            f"{[block['kind'] for block in ref_blocks]}"
        )
    if [block["kind"] for block in out_blocks] != EXPECTED_DAT_KINDS[case]:
        raise RuntimeError(
            f"{case} 当前 DAT 块顺序与登记不符："
            f"{[block['kind'] for block in out_blocks]}"
        )
    for ref_block, out_block in zip(ref_blocks, out_blocks):
        rel_tol, abs_tol = CASE_TOLERANCES[case][ref_block["kind"]]
        compare_dat_block(case, out_block, ref_block, rel_tol, abs_tol)
    return 0


def main():
    """解析参数并执行指定算例比较。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_stage162_examples.py CASE 参考目录 输出目录",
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
