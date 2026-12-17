#!/usr/bin/env python3
"""比较官方 *PRE-TENSION SECTION 算例结果。

pret1/pret2 比较 .dat 位移与积分点平均应力，pret4 比较 .dat forces 块；
pret5/pret6 只有 OUTPUT=3D 展开后的 .frd 参考，本脚本按单元局部节点号
与厚度层聚合旧程序参考值后与二维原生 FRD 结果比较。
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from compare_solid_examples import (compare_dat, compare_forces_block,
                                    compare_number_lists)


RESULT_COMPONENTS = {"DISP": 3, "FORC": 3, "STRESS": 6, "TOSTRAIN": 6}


def parse_frd_mesh_results(path):
    """读取 FRD 节点坐标、单元连接和指定结果块。"""
    nodes = {}
    elements = {}
    results = {}
    mode = None
    current = None
    element_id = None
    element_nodes = []
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            line = raw.rstrip("\n")
            if line.startswith("    2C"):
                mode = "mesh"
                current = None
                continue
            if line.startswith("    3C"):
                mode = "elements"
                current = None
                continue
            if line.startswith(" -4"):
                fields = line.split()
                mode = fields[1] if len(fields) > 1 else None
                if mode in RESULT_COMPONENTS:
                    current = results.setdefault(mode, {})
                else:
                    current = None
                continue
            if line.startswith(" -3"):
                if mode == "elements" and element_id is not None:
                    elements[element_id] = element_nodes
                mode = None
                current = None
                element_id = None
                element_nodes = []
                continue
            if mode == "elements":
                if line.startswith(" -1"):
                    if element_id is not None:
                        elements[element_id] = element_nodes
                    element_id = int(line[3:13])
                    element_nodes = []
                elif line.startswith(" -2"):
                    text = line[3:]
                    for start in range(0, len(text), 10):
                        chunk = text[start:start + 10].strip()
                        if chunk:
                            element_nodes.append(int(chunk))
                continue
            if not line.startswith(" -1"):
                continue
            try:
                node_id = int(line[3:13])
            except ValueError:
                continue
            if mode == "mesh":
                try:
                    nodes[node_id] = [
                        float(line[13 + 12 * index:25 + 12 * index])
                        for index in range(3)
                    ]
                except ValueError:
                    continue
            elif current is not None and mode in RESULT_COMPONENTS:
                count = RESULT_COMPONENTS[mode]
                try:
                    current[node_id] = [
                        float(line[13 + 12 * index:25 + 12 * index])
                        for index in range(count)
                    ]
                except ValueError:
                    continue
    if mode == "elements" and element_id is not None:
        elements[element_id] = element_nodes
    return nodes, elements, results


def expanded_layer_indices(old_node_count, new_node_count):
    """返回二维局部节点到旧程序三维展开节点位置的映射列表。"""
    if new_node_count == 4 and old_node_count == 8:
        return [[index, 4 + index] for index in range(4)]
    if new_node_count == 8 and old_node_count == 20:
        return ([[index, 4 + index, 12 + index] for index in range(4)] +
                [[8 + index, 16 + index] for index in range(4)])
    raise RuntimeError(
        f"无法映射二维 {new_node_count} 节点到展开 {old_node_count} 节点单元")


def compare_plane_pretension_frd(case, ref_path, out_path):
    """按单元局部节点和厚度层聚合比较二维预紧算例 FRD 位移与应力。"""
    _ref_nodes, ref_elements, ref_results = parse_frd_mesh_results(ref_path)
    _out_nodes, out_elements, out_results = parse_frd_mesh_results(out_path)
    if set(ref_elements) != set(out_elements):
        raise RuntimeError(f"{case} FRD 单元集合不一致")
    for block_name, rel_tol, abs_tol in (("DISP", 1.0e-4, 1.0e-8),
                                         ("STRESS", 2.0e-3, 5.0e-3)):
        if block_name not in ref_results or block_name not in out_results:
            raise RuntimeError(f"{case} FRD 缺少 {block_name} 块")
        max_abs = 0.0
        max_rel = 0.0
        for element_id in sorted(out_elements):
            out_nodes = out_elements[element_id]
            ref_nodes = ref_elements[element_id]
            layer_map = expanded_layer_indices(len(ref_nodes),
                                               len(out_nodes))
            for position, node_id in enumerate(out_nodes):
                if node_id not in out_results[block_name]:
                    raise RuntimeError(
                        f"{case} 输出 FRD 节点 {node_id} 缺少结果")
                out_values = out_results[block_name][node_id]
                layer_nodes = [ref_nodes[index]
                               for index in layer_map[position]]
                ref_values = [
                    sum(ref_results[block_name][layer][component]
                        for layer in layer_nodes) / len(layer_nodes)
                    for component in range(len(out_values))
                ]
                for component, (ref_value, out_value) in enumerate(
                        zip(ref_values, out_values)):
                    diff = abs(out_value - ref_value)
                    if not (diff <= abs_tol or
                            diff <= rel_tol * abs(ref_value)):
                        raise RuntimeError(
                            f"{case} 单元 {element_id} 节点 {node_id} "
                            f"{block_name} 分量 {component} 不一致："
                            f"官方聚合 {ref_value:.9e}，输出 {out_value:.9e}")
                    if diff > max_abs:
                        max_abs = diff
                    if abs(ref_value) > 1.0e-4:
                        rel = diff / abs(ref_value)
                        if rel > max_rel:
                            max_rel = rel
        print(f"PASS {case} .frd {block_name} 与官方厚度层聚合值一致："
              f"最大绝对差 {max_abs:.3e}，显著值最大相对差 {max_rel:.3e}")


def parse_dat_disp_and_forces(path):
    """读取 .dat 中的位移块以及按集合分类的 forces/total force 块。"""
    disp = {}
    forces = {}
    totals = {}
    mode = None
    current_set = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for raw in handle:
            line = raw.strip()
            if not line:
                continue
            lowered = line.lower()
            if "displacements (" in lowered:
                mode = "disp"
                current_set = None
                continue
            if line.startswith("forces ("):
                left = line.lower().split("for set ", 1)
                if len(left) != 2:
                    raise RuntimeError(f"无法解析 forces 块标题：{line}")
                current_set = left[1].split(" and time", 1)[0].strip().upper()
                forces.setdefault(current_set, {})
                mode = "forces"
                continue
            if line.lower().startswith("total force ("):
                left = line.lower().split("for set ", 1)
                if len(left) != 2:
                    raise RuntimeError(f"无法解析 total force 块标题：{line}")
                current_set = left[1].split(" and time", 1)[0].strip().upper()
                mode = "total"
                continue
            fields = line.split()
            try:
                numbers = [float(item) for item in fields]
            except ValueError:
                continue
            if mode == "disp" and len(numbers) == 4:
                disp[int(numbers[0])] = numbers[1:4]
            elif mode == "forces" and len(numbers) == 4 and current_set:
                forces[current_set][int(numbers[0])] = numbers[1:4]
            elif mode == "total" and len(numbers) == 3 and current_set:
                totals[current_set] = numbers
    return disp, forces, totals


def compare_beam_pretension_dat(case, ref_path, out_path):
    """比较梁预紧算例的位移块及两个耦合面 RF/TOTALS 块。"""
    ref_disp, ref_forces, ref_totals = parse_dat_disp_and_forces(ref_path)
    out_disp, out_forces, out_totals = parse_dat_disp_and_forces(out_path)
    if not ref_disp or set(ref_disp) != set(out_disp):
        raise RuntimeError(f"{case} .dat 位移节点集合不一致")
    for node in sorted(ref_disp):
        compare_number_lists(ref_disp[node], out_disp[node], 1.0e-8,
                             1.0e-4, f"{case} 节点 {node} 位移")
    print(f"PASS {case} .dat 位移块与官方参考一致")
    for set_name in ("NCOUP1", "NCOUP2"):
        if set_name not in ref_forces or set_name not in out_forces:
            raise RuntimeError(f"{case} .dat 缺少 {set_name} forces 块")
        if set_name not in ref_totals or set_name not in out_totals:
            raise RuntimeError(f"{case} .dat 缺少 {set_name} total force 块")
        ref_map = ref_forces[set_name]
        out_map = out_forces[set_name]
        if set(ref_map) != set(out_map):
            raise RuntimeError(
                f"{case} .dat {set_name} forces 节点集合不一致")
        max_abs = 0.0
        max_rel = 0.0
        for node in sorted(ref_map):
            compare_number_lists(ref_map[node], out_map[node], 1.0e-8,
                                 1.0e-6,
                                 f"{case} {set_name} 节点 {node} 反力")
            for ref_value, out_value in zip(ref_map[node], out_map[node]):
                diff = abs(out_value - ref_value)
                if diff > max_abs:
                    max_abs = diff
                if abs(ref_value) > 1.0e-8:
                    rel = diff / abs(ref_value)
                    if rel > max_rel:
                        max_rel = rel
        compare_number_lists(ref_totals[set_name], out_totals[set_name],
                             1.0e-8, 1.0e-6,
                             f"{case} {set_name} 总反力")
        for ref_value, out_value in zip(ref_totals[set_name],
                                        out_totals[set_name]):
            diff = abs(out_value - ref_value)
            if diff > max_abs:
                max_abs = diff
            if abs(ref_value) > 1.0e-8:
                rel = diff / abs(ref_value)
                if rel > max_rel:
                    max_rel = rel
        print(f"PASS {case} .dat {set_name} 反力与总计块与官方参考一致："
              f"最大绝对差 {max_abs:.3e}，显著值最大相对差 {max_rel:.3e}")


def main():
    """根据算例名称运行对应比较。"""
    if len(sys.argv) != 4:
        print("用法：compare_pretension_examples.py 算例名 参考目录 输出目录",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    try:
        if case in ("pret1", "pret2"):
            compare_dat(case, ref_dir / f"{case}.dat.ref",
                        out_dir / f"{case}.dat")
        elif case == "pret4":
            compare_forces_block(case, ref_dir / f"{case}.dat.ref",
                                 out_dir / f"{case}.dat")
        elif case == "pret3":
            compare_beam_pretension_dat(case, ref_dir / f"{case}.dat.ref",
                                        out_dir / f"{case}.dat")
        elif case in ("pret5", "pret6"):
            compare_plane_pretension_frd(
                case, ref_dir / f"{case}.frd.ref",
                out_dir / f"{case}.frd")
        else:
            raise RuntimeError(f"未知预紧算例：{case}")
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
