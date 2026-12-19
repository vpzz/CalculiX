#!/usr/bin/env python3
"""比较阶段160柱坐标变换/级联 MPC 官方算例的 DAT 结果块。"""

import math
import re
import sys
from pathlib import Path


NUMBER = r"[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[EeDd][+-]?\d+)?"
STEP_RE = re.compile(r"S\s+T\s+E\s+P\s+(\d+)", re.IGNORECASE)
INC_RE = re.compile(r"^\s*INCREMENT\s+(\d+)", re.IGNORECASE)
TITLE_RE = re.compile(
    r"^\s*(displacements|forces|stresses)\s*\([^)]*\)\s*"
    r"for set\s+(\S+)\s+and time\s+(" + NUMBER + r")",
    re.IGNORECASE,
)

# 阶段160四个官方算例的 DAT 块顺序；逐块与参考比较，避免漏块。
EXPECTED_KINDS = {
    "segment1": ["displacements", "stresses"],
    "segment2": ["displacements", "stresses"],
    "segmentf": ["displacements", "forces", "stresses"],
    "segmentm": ["forces"],
}

# 参考 DAT 以 6 位小数科学计数（约 7 位有效数字）输出，舍入相对误差
# 约 1e-6 量级；沿用项目静态实体比较的 rel 1e-4 约定，位移/力近零
# 分量使用 abs 1e-10，应力近零分量使用 abs 1e-8。阶段160实例实测
# 位移最大绝对差 5.0e-20、力 1.9e-13、应力映射后为 0，不依赖松弛
# 容差掩盖数值差异。
TOLERANCES = {
    "displacements": (1.0e-4, 1.0e-10),
    "forces": (1.0e-4, 1.0e-10),
    "stresses": (1.0e-4, 1.0e-8),
}

# C3D20R 2x2x2 减缩积分点输出次序与旧程序参考的固定对应关系：
# 参考积分点序号（1 基）到当前实现积分点序号（1 基），每层第 3、4 点
# 与第 7、8 点互换，与阶段147 modelchel2 已记录的映射一致。
C3D20R_POINT_MAP = {1: 1, 2: 2, 3: 4, 4: 3,
                    5: 5, 6: 6, 7: 8, 8: 7}

SIGNIFICANT = 1.0e-10


def parse_number(text):
    """把 Fortran D 指数或普通浮点文本转换为 float。"""
    return float(text.replace("D", "E").replace("d", "e"))


def parse_dat(path):
    """读取 DAT 块：步、增量、块类型、集合、时间与节点/积分点数值。"""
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
        first = stripped.split()[0]
        if first.lower() in ("node", "elem"):
            continue
        if not re.match(r"^[+-]?\d+", first):
            continue
        tokens = stripped.split()
        kind = current["kind"]
        try:
            if kind == "stresses":
                if len(tokens) != 8:
                    raise RuntimeError(
                        f"{path.name} 应力行列数应为 8，实际 {len(tokens)}："
                        f"{stripped}"
                    )
                elem = int(tokens[0])
                point = int(tokens[1])
                values = [parse_number(item) for item in tokens[2:]]
                current["rows"].append((elem, point, values))
            else:
                # 旧程序对局部坐标系输出行在末尾追加 " L" 标记；
                # `*NODE PRINT` 默认局部、`GLOBAL=YES` 时无标记。
                local = False
                if tokens and tokens[-1].lower() == "l":
                    local = True
                    tokens = tokens[:-1]
                if len(tokens) != 4:
                    raise RuntimeError(
                        f"{path.name} {kind} 行列数应为 4，实际"
                        f" {len(tokens)}：{stripped}"
                    )
                node = int(tokens[0])
                values = [parse_number(item) for item in tokens[1:]]
                current["rows"].append((node, values, local))
        except ValueError as exc:
            raise RuntimeError(
                f"{path.name} 数据行解析失败：{stripped} ({exc})"
            ) from exc
    return blocks


def ensure_mapping(keys, label):
    """检查行键唯一且覆盖给定集合。"""
    if len(keys) != len(set(keys)):
        raise RuntimeError(f"{label} 存在重复行键")


def update_diffs(case, label, ref_value, out_value, rel_tol, abs_tol,
                 state):
    """比较一个数值并累计最大绝对差与显著值最大相对差。"""
    diff = abs(ref_value - out_value)
    state["max_abs"] = max(state["max_abs"], diff)
    if abs(ref_value) > SIGNIFICANT:
        state["max_rel"] = max(state["max_rel"], diff / abs(ref_value))
    allowed = abs_tol + rel_tol * abs(ref_value)
    if not math.isfinite(out_value) or diff > allowed:
        raise RuntimeError(
            f"{case} {label}：官方 {ref_value:.7e}，当前"
            f" {out_value:.7e}，绝对差 {diff:.3e}，容差"
            f" abs {abs_tol:.1e} + rel {rel_tol:.1e}"
        )


def compare_block(case, index, ref, out):
    """比较单个 DAT 块的元数据、行键与全部分量数值。"""
    if (ref["kind"] != out["kind"] or ref["set"] != out["set"] or
            ref["step"] != out["step"] or
            ref["increment"] != out["increment"]):
        raise RuntimeError(
            f"{case} DAT 第 {index + 1} 块类型/集合/步/增量不一致："
            f"官方 {ref['kind']}/{ref['set']}/{ref['step']}/"
            f"{ref['increment']}，当前 {out['kind']}/{out['set']}/"
            f"{out['step']}/{out['increment']}"
        )
    time_diff = abs(ref["time"] - out["time"])
    if not math.isclose(out["time"], ref["time"], rel_tol=1.0e-5,
                        abs_tol=1.0e-9):
        raise RuntimeError(
            f"{case} DAT 第 {index + 1} 块时间：官方"
            f" {ref['time']:.7e}，当前 {out['time']:.7e}"
        )
    kind = ref["kind"]
    rel_tol, abs_tol = TOLERANCES[kind]
    state = {"max_abs": 0.0, "max_rel": 0.0}
    if kind == "stresses":
        ref_map = {(row[0], row[1]): row[2] for row in ref["rows"]}
        out_map = {(row[0], row[1]): row[2] for row in out["rows"]}
        ensure_mapping(ref_map, f"{case} 参考应力行键")
        ensure_mapping(out_map, f"{case} 当前应力行键")
        elems = sorted({key[0] for key in ref_map})
        expected = {(elem, point) for elem in elems for point in range(1, 9)}
        if set(ref_map) != expected or set(out_map) != expected:
            raise RuntimeError(
                f"{case} DAT 第 {index + 1} 块应力积分点集合不一致"
            )
        for elem in elems:
            for point in range(1, 9):
                label = (
                    f"DAT stresses 第 {index + 1} 块单元 {elem} 参考"
                    f"积分点 {point}（当前点"
                    f" {C3D20R_POINT_MAP[point]}）"
                )
                ref_values = ref_map[(elem, point)]
                out_values = out_map[(elem, C3D20R_POINT_MAP[point])]
                for component, (ref_value, out_value) in enumerate(
                        zip(ref_values, out_values)):
                    update_diffs(
                        case, f"{label} 分量 {component + 1}",
                        ref_value, out_value, rel_tol, abs_tol, state,
                    )
        note = "（C3D20R 积分点映射 3↔4、7↔8）"
    else:
        ref_map = {row[0]: (row[1], row[2]) for row in ref["rows"]}
        out_map = {row[0]: (row[1], row[2]) for row in out["rows"]}
        ensure_mapping(ref_map, f"{case} 参考{kind}行键")
        ensure_mapping(out_map, f"{case} 当前{kind}行键")
        if set(ref_map) != set(out_map):
            raise RuntimeError(
                f"{case} DAT 第 {index + 1} 块 {kind} 节点集合不一致"
            )
        if len(ref_map) != len(ref["rows"]) or len(out_map) != len(out["rows"]):
            raise RuntimeError(
                f"{case} DAT 第 {index + 1} 块 {kind} 行数不一致"
            )
        local_count = 0
        for node in sorted(ref_map):
            ref_values, ref_local = ref_map[node]
            out_values, out_local = out_map[node]
            if ref_local != out_local:
                raise RuntimeError(
                    f"{case} DAT 第 {index + 1} 块 {kind} 节点 {node}"
                    f" 局部坐标系标记不一致：官方 {ref_local}，当前"
                    f" {out_local}"
                )
            if ref_local:
                local_count += 1
            for component, (ref_value, out_value) in enumerate(
                    zip(ref_values, out_values)):
                update_diffs(
                    case,
                    f"DAT {kind} 第 {index + 1} 块节点 {node} 分量"
                    f" {component + 1}",
                    ref_value, out_value, rel_tol, abs_tol, state,
                )
        note = (
            f"（局部坐标 L 标记行 {local_count}）" if local_count else ""
        )
    print(
        f"PASS {case} DAT {kind}：第 {index + 1} 块 STEP {ref['step']} "
        f"INCREMENT {ref['increment']} 集合 {ref['set'].upper()}，"
        f"{len(ref['rows'])} 行，时间差 {time_diff:.3e}，最大绝对差"
        f" {state['max_abs']:.3e}，显著值最大相对差"
        f" {state['max_rel']:.3e}，容差 rel {rel_tol:.1e}/abs"
        f" {abs_tol:.1e}{note}"
    )


def compare_case(case, ref_dir, out_dir):
    """逐块比较指定算例的官方 DAT 参考与当前输出。"""
    if case not in EXPECTED_KINDS:
        raise RuntimeError(f"未知阶段160算例：{case}")
    ref_path = ref_dir / f"{case}.dat.ref"
    out_path = out_dir / f"{case}.dat"
    if not ref_path.exists() or not out_path.exists():
        raise RuntimeError(f"{case} 缺少 DAT 文件")
    ref_blocks = parse_dat(ref_path)
    out_blocks = parse_dat(out_path)
    expected_kinds = EXPECTED_KINDS[case]
    if [block["kind"] for block in ref_blocks] != expected_kinds:
        raise RuntimeError(
            f"{case} 官方 DAT 块顺序与登记不符："
            f"{[block['kind'] for block in ref_blocks]}"
        )
    if len(ref_blocks) != len(out_blocks):
        raise RuntimeError(
            f"{case} DAT 块数：官方 {len(ref_blocks)}，当前"
            f" {len(out_blocks)}"
        )
    for index, (ref, out) in enumerate(zip(ref_blocks, out_blocks)):
        compare_block(case, index, ref, out)
    return 0


def main():
    """解析参数并执行指定算例比较。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_stage160_examples.py CASE 参考目录 输出目录",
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
