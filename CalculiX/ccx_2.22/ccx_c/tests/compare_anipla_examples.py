#!/usr/bin/env python3
"""比较 anipla2/anipla3/anipla4 的 FRD 位移、应力和 SDV 状态变量。"""

import math
import sys
from pathlib import Path


BLOCKS = {
    "DISP": (3, 1.0e-4, 1.0e-8),
    "STRESS": (6, 1.0e-3, 1.0e-4),
    "SDV": (20, 1.0e-3, 1.0e-8),
}


def read_values(line, start, limit):
    """从定宽 12 字符字段读取至多 limit 个浮点数。"""
    values = []
    end = min(len(line), start + 12 * limit)
    offset = start
    while offset < end:
        text = line[offset:min(offset + 12, len(line))].strip()
        offset += 12
        if not text:
            continue
        values.append(float(text))
    return values


def parse_frd(path):
    """解析 FRD 网格节点以及 DISP、STRESS 与 SDV（含 -2 续行）块。"""
    mesh_nodes = set()
    results = {}
    in_mesh = False
    mode = None
    current = None
    last_node = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            line = raw.rstrip("\n")
            if line.startswith("    2C"):
                in_mesh = True
                mode = None
                current = None
                continue
            if line.startswith("    3C"):
                in_mesh = False
                mode = None
                current = None
                continue
            if line.startswith(" -4"):
                in_mesh = False
                fields = line.split()
                if len(fields) >= 2 and fields[1] in BLOCKS:
                    mode = fields[1]
                    current = results.setdefault(mode, {})
                else:
                    mode = None
                    current = None
                continue
            if line.startswith(" -3"):
                in_mesh = False
                mode = None
                current = None
                continue
            if in_mesh and line.startswith(" -1"):
                try:
                    mesh_nodes.add(int(line[3:13]))
                except ValueError:
                    pass
                continue
            if mode is None:
                continue
            if line.startswith(" -1"):
                last_node = int(line[3:13])
                current[last_node] = read_values(
                    line, 13, BLOCKS[mode][0])
            elif line.startswith(" -2") and last_node is not None:
                current[last_node].extend(read_values(
                    line, 13, BLOCKS[mode][0]))
    return mesh_nodes, results


def compare_block(case, name, ref, out, component_count,
                  rel_tol, abs_tol):
    """比较一个节点结果块并输出最大差值。"""
    ref_nodes = ref.get(name)
    out_nodes = out.get(name)
    if not ref_nodes or not out_nodes:
        raise RuntimeError(f"{case} FRD 缺少 {name} 块")
    if set(ref_nodes) != set(out_nodes):
        raise RuntimeError(f"{case} FRD {name} 节点集合不一致")
    max_abs = 0.0
    max_rel = 0.0
    for node_id in sorted(ref_nodes):
        ref_values = ref_nodes[node_id]
        out_values = out_nodes[node_id]
        if len(ref_values) != component_count or \
                len(out_values) != component_count:
            raise RuntimeError(
                f"{case} FRD 节点 {node_id} {name} 分量数量不一致："
                f"官方 {len(ref_values)}，输出 {len(out_values)}")
        for ref_value, out_value in zip(ref_values, out_values):
            if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                                abs_tol=abs_tol):
                raise RuntimeError(
                    f"{case} FRD 节点 {node_id} {name} 不一致："
                    f"官方 {ref_value:.9e}，输出 {out_value:.9e}")
            diff = abs(out_value - ref_value)
            if diff > max_abs:
                max_abs = diff
            if abs(ref_value) > abs_tol:
                rel = diff / abs(ref_value)
                if rel > max_rel:
                    max_rel = rel
    print(f"PASS {case} .frd {name} 与官方参考一致："
          f"最大绝对差 {max_abs:.3e}，显著值最大相对差 {max_rel:.3e}")


def parse_dat_final_blocks(path):
    """解析 DAT 最终增量位移、反力、积分点应力和等效塑性应变块。"""
    blocks = {"disp": {}, "forces": {}, "stress": {}, "peeq": {}}
    kind = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for line in handle:
            lower = line.lower()
            if "displacements (" in lower:
                kind = "disp"
                continue
            if "forces (" in lower:
                kind = "forces"
                continue
            if "stresses (" in lower:
                kind = "stress"
                continue
            if "equivalent plastic strain" in lower:
                kind = "peeq"
                continue
            if any(text in lower for text in (
                    "strains (", "mechanical strains", "temperatures",
                    "rotations (", "step", "increment")):
                kind = None
                continue
            if kind is None:
                continue
            fields = line.split()
            if not fields or not fields[0].isdigit():
                continue
            try:
                numbers = [float(item) for item in fields]
            except ValueError:
                continue
            if kind in ("disp", "forces") and len(numbers) == 4:
                blocks[kind][int(numbers[0])] = numbers[1:4]
            elif kind == "stress" and len(numbers) == 8:
                blocks[kind][(int(numbers[0]), int(numbers[1]))] = \
                    numbers[2:8]
            elif kind == "peeq" and len(numbers) == 3:
                blocks[kind][(int(numbers[0]), int(numbers[1]))] = \
                    numbers[2]
    return blocks


def compare_dat_block(case, label, reference, output, rel_tol, abs_tol):
    """比较 DAT 一个结果块并输出最大差值。"""
    if not reference or not output:
        raise RuntimeError(f"{case} DAT 缺少{label}")
    if set(reference) != set(output):
        raise RuntimeError(f"{case} DAT {label}条目集合不一致")
    max_abs = 0.0
    max_rel = 0.0
    for key in sorted(reference):
        ref_values = reference[key]
        out_values = output[key]
        if not isinstance(ref_values, (list, tuple)):
            ref_values = [ref_values]
            out_values = [out_values]
        if len(ref_values) != len(out_values):
            raise RuntimeError(f"{case} DAT {label} {key} 分量数量不一致")
        for ref_value, out_value in zip(ref_values, out_values):
            if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                                abs_tol=abs_tol):
                raise RuntimeError(
                    f"{case} DAT {label} {key} 不一致："
                    f"官方 {ref_value:.9e}，输出 {out_value:.9e}")
            diff = abs(out_value - ref_value)
            if diff > max_abs:
                max_abs = diff
            if abs(ref_value) > abs_tol:
                rel = diff / abs(ref_value)
                if rel > max_rel:
                    max_rel = rel
    print(f"PASS {case} DAT {label}与官方参考一致："
          f"最大绝对差 {max_abs:.3e}，显著值最大相对差 {max_rel:.3e}")


def main():
    """根据算例名称比较 anipla DAT 或 anipla2/3/4 的 FRD 结果。"""
    if len(sys.argv) != 4:
        print("用法：compare_anipla_examples.py 算例名 参考目录 输出目录",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    try:
        frd_ref = ref_dir / f"{case}.frd.ref"
        if frd_ref.exists():
            ref_nodes, ref_results = parse_frd(frd_ref)
            out_nodes, out_results = parse_frd(out_dir / f"{case}.frd")
            if ref_nodes != out_nodes:
                raise RuntimeError(f"{case} FRD 网格节点集合不一致")
            for block in ("DISP", "STRESS", "SDV"):
                if block in ref_results:
                    _, rel_tol, abs_tol = BLOCKS[block]
                    compare_block(case, block, ref_results, out_results,
                                  BLOCKS[block][0], rel_tol, abs_tol)
        else:
            reference = parse_dat_final_blocks(ref_dir / f"{case}.dat.ref")
            output = parse_dat_final_blocks(out_dir / f"{case}.dat")
            compare_dat_block(case, "位移块", reference["disp"],
                              output["disp"], 1.0e-4, 1.0e-8)
            compare_dat_block(case, "反力块", reference["forces"],
                              output["forces"], 1.0e-4, 1.0e-5)
            compare_dat_block(case, "积分点应力块", reference["stress"],
                              output["stress"], 1.0e-4, 1.0e-5)
            compare_dat_block(case, "等效塑性应变块", reference["peeq"],
                              output["peeq"], 1.0e-4, 1.0e-8)
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
