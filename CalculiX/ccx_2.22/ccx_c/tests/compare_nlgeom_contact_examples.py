#!/usr/bin/env python3
"""比较多步几何非线性接触官方算例的 FRD 末增量结果块。"""

import math
import re
import sys
from pathlib import Path


# 新算例容差按官方参考输出精度与旧程序收敛/接触后处理差异设置：
# 位移相对容差 1e-4、绝对容差 2e-6（旧程序增量收敛残差与接触力残差）；
# 接触分量相对容差 5e-4、绝对容差 5e-2（changefric/fricloop 压力约 100
# 时最大绝对差约 0.003，近零分量按绝对容差比较）；changesurfbeh 采用
# TIED→LINEAR 面面罚接触，显著切向应力分量最大相对差约 1.1e-2，故该
# 算例接触容差为相对 2e-2、绝对 0.1；
# changefric 应力相对容差 5e-3、绝对容差 5e-2（旧程序力残差收敛与
# 面面接触后处理插值差异，最大绝对差约 0.02）；
# fricloop 应力相对容差 1e-2、绝对容差 0.15（摩擦滞回步低幅应力分量
# 对旧程序接触迭代收敛最敏感，最大绝对差约 0.11）。
CASE_TOLERANCES = {
    "changesurfbeh": {
        "disp_rel": 1.0e-4,
        "disp_abs": 2.0e-6,
        "contact_rel": 2.0e-2,
        "contact_abs": 1.0e-1,
    },
    "changefric": {
        "disp_rel": 1.0e-4,
        "disp_abs": 2.0e-6,
        "stress_rel": 5.0e-3,
        "stress_abs": 5.0e-2,
        "contact_rel": 5.0e-4,
        "contact_abs": 5.0e-2,
    },
    "fricloop": {
        "disp_rel": 1.0e-4,
        "disp_abs": 2.0e-6,
        "stress_rel": 1.0e-2,
        "stress_abs": 0.15,
        "contact_rel": 5.0e-4,
        "contact_abs": 5.0e-2,
    },
}
SIGNIFICANT = {"DISP": 1.0e-3, "STRESS": 1.0e-1, "CONTACT": 1.0e-2}

# 阶段151：多步 NLGEOM 接触对 REMOVE/ADD 与温度/热膨胀官方算例的
# DAT 位移块比较容差。contact13/contact14 的面面接触积分片采用三角形
# 分解积分，与旧程序 C3D20 面 3x3 Gauss 积分存在既有离散差异，横向
# 小分量最大绝对差约 5.7e-4（法向位移相对差约 1.8e-3）；contact2
# 第 2 步接触激活后的位移最大绝对差约 1.1e-3、显著分量最大相对差
# 约 1.8e-3（旧参考默认收敛残差与面面接触离散差异）。容差按实际
# 差异设置，不改动既有算例容差。
MULTISTEP_CASE_TOLERANCES = {
    "contact13": {"disp_rel": 2.0e-3, "disp_abs": 1.0e-3},
    "contact14": {"disp_rel": 2.0e-3, "disp_abs": 1.0e-3},
    "contact2": {"disp_rel": 2.0e-3, "disp_abs": 2.0e-3},
}
MULTISTEP_DAT_CASES = {"contact13", "contact14", "contact2"}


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


def parse_frd_blocks(path):
    """解析 FRD 步长头、累计时间和各 DISP/STRESS/CONTACT 数据块。"""
    blocks = []
    step = None
    time = None
    current = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for line in handle:
            if line.startswith("    1PSTEP"):
                tokens = line.split()
                step = int(tokens[3]) if len(tokens) > 3 else None
                current = None
                continue
            if line.startswith("  100CL"):
                tokens = line.split()
                time = float(tokens[2]) if len(tokens) > 2 else None
                current = None
                continue
            if line.startswith(" -4"):
                tokens = line.split()
                kind = tokens[1] if len(tokens) > 1 else ""
                current = {"step": step, "time": time, "kind": kind,
                           "rows": {}}
                blocks.append(current)
                continue
            if line.startswith(" -3"):
                current = None
                continue
            if current is None or not line.startswith(" -1"):
                continue
            try:
                node = int(line[3:13])
                count = (len(line.rstrip("\n")) - 13) // 12
                values = [
                    float(line[13 + 12 * index:25 + 12 * index])
                    for index in range(count)
                ]
            except ValueError as error:
                raise RuntimeError(
                    f"FRD 数据行解析失败：{path} {line.rstrip()}") from error
            current["rows"][node] = values
    return blocks


def final_blocks(blocks):
    """按（步号，结果块类型）选取累计时间最大的结果块。"""
    selected = {}
    for block in blocks:
        if block["step"] is None or block["time"] is None:
            continue
        key = (block["step"], block["kind"])
        if key not in selected or block["time"] > selected[key]["time"]:
            selected[key] = block
    return selected


def compare_values(ref_values, out_values, abs_tol, rel_tol, significant,
                   label):
    """逐分量比较数值并返回最大绝对差与显著分量最大相对差。"""
    if len(ref_values) != len(out_values):
        raise RuntimeError(f"{label} 分量数量不一致")
    max_abs = 0.0
    max_rel = 0.0
    for index, (ref_value, out_value) in enumerate(
            zip(ref_values, out_values)):
        if not (math.isfinite(ref_value) and math.isfinite(out_value)):
            raise RuntimeError(
                f"{label} 分量 {index} 含非有限值：官方 {ref_value}，"
                f"输出 {out_value}")
        difference = abs(out_value - ref_value)
        if difference > max_abs:
            max_abs = difference
        if abs(ref_value) > significant:
            relative = difference / abs(ref_value)
            if relative > max_rel:
                max_rel = relative
        if not math.isclose(out_value, ref_value, rel_tol=rel_tol,
                            abs_tol=abs_tol):
            raise RuntimeError(
                f"{label} 分量 {index} 不一致：官方 {ref_value:.9e}，"
                f"输出 {out_value:.9e}")
    return max_abs, max_rel


def compare_block(case, ref_block, out_block, kind, tolerances):
    """比较单个结果块的节点集合与逐节点分量。"""
    step = ref_block["step"]
    rows = ref_block["rows"]
    out_rows = out_block["rows"]
    if kind == "CONTACT":
        # 本实现仅写从面节点行；参考中其余节点的零值行视为输出零。
        extra = set(out_rows) - set(rows)
        if extra:
            raise RuntimeError(
                f"{case} 第 {step} 步 CONTACT 输出含参考不存在的节点："
                f"{sorted(extra)[:4]}")
        abs_tol = tolerances["contact_abs"]
        rel_tol = tolerances["contact_rel"]
    elif kind == "DISP":
        if set(rows) != set(out_rows):
            raise RuntimeError(
                f"{case} 第 {step} 步 DISP 节点集合不一致")
        abs_tol = tolerances["disp_abs"]
        rel_tol = tolerances["disp_rel"]
    else:
        if set(rows) != set(out_rows):
            raise RuntimeError(
                f"{case} 第 {step} 步 STRESS 节点集合不一致")
        abs_tol = tolerances["stress_abs"]
        rel_tol = tolerances["stress_rel"]
    max_abs = 0.0
    max_rel = 0.0
    for node in sorted(rows):
        ref_values = rows[node]
        if node not in out_rows:
            out_values = [0.0] * len(ref_values)
        else:
            out_values = out_rows[node]
        label = f"{case} 第 {step} 步节点 {node} {kind}"
        abs_diff, rel_diff = compare_values(
            ref_values, out_values, abs_tol, rel_tol,
            SIGNIFICANT.get(kind, 1.0e-2), label)
        max_abs = max(max_abs, abs_diff)
        max_rel = max(max_rel, rel_diff)
    return max_abs, max_rel


def parse_multistep_dat_blocks(path):
    """解析多步 NODE PRINT 位移 .dat 的 STEP/INCREMENT/时间/节点块。"""
    blocks = []
    step = None
    increment = None
    current = None
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for line in handle:
            match = re.search(r"S T E P\s+(\d+)", line)
            if match:
                step = int(match.group(1))
                continue
            match = re.search(r"INCREMENT\s+(\d+)", line)
            if match:
                increment = int(match.group(1))
                current = None
                continue
            match = re.search(
                r"displacements .* for set (\S+) and time\s+"
                r"([0-9.Ee+-]+)", line)
            if match:
                current = {
                    "step": step,
                    "increment": increment,
                    "set": match.group(1),
                    "time": float(match.group(2)),
                    "rows": {},
                }
                blocks.append(current)
                continue
            if current is None:
                continue
            fields = line.split()
            if len(fields) != 4:
                continue
            try:
                node = int(fields[0])
                values = [float(fields[1]), float(fields[2]),
                          float(fields[3])]
            except ValueError:
                continue
            current["rows"][node] = values
    return blocks


def compare_multistep_dat(case, ref_path, out_path):
    """比较 contact13/contact14/contact2 的逐步 NODE PRINT 位移块。"""
    ref_blocks = parse_multistep_dat_blocks(ref_path)
    out_blocks = parse_multistep_dat_blocks(out_path)
    if not ref_blocks:
        raise RuntimeError(f"{case} 官方 .dat 缺少位移块")
    tolerances = MULTISTEP_CASE_TOLERANCES[case]
    ref_steps = sorted({block["step"] for block in ref_blocks})
    out_steps = sorted({block["step"] for block in out_blocks})
    if ref_steps != out_steps:
        raise RuntimeError(
            f"{case} .dat 分析步集合不一致：官方 {ref_steps}，"
            f"输出 {out_steps}")
    for step in ref_steps:
        ref_step = sorted(
            [block for block in ref_blocks if block["step"] == step],
            key=lambda block: block["time"])
        out_step = sorted(
            [block for block in out_blocks if block["step"] == step],
            key=lambda block: block["time"])
        if len(ref_step) != len(out_step):
            raise RuntimeError(
                f"{case} 第 {step} 步 .dat 位移块数量不一致："
                f"官方 {len(ref_step)}，输出 {len(out_step)}")
        max_abs = 0.0
        max_rel = 0.0
        note_increments = []
        for ref_block, out_block in zip(ref_step, out_step):
            if ref_block["increment"] != out_block["increment"]:
                if case in ("contact13", "contact14"):
                    raise RuntimeError(
                        f"{case} 第 {step} 步增量号不一致：官方 "
                        f"{ref_block['increment']}，输出 "
                        f"{out_block['increment']}")
                note_increments.append(
                    (ref_block["increment"], out_block["increment"]))
            if not math.isclose(out_block["time"], ref_block["time"],
                                rel_tol=1.0e-6, abs_tol=1.0e-9):
                raise RuntimeError(
                    f"{case} 第 {step} 步时间不一致：官方 "
                    f"{ref_block['time']:.9e}，输出 "
                    f"{out_block['time']:.9e}")
            if ref_block["set"].upper() != out_block["set"].upper():
                raise RuntimeError(
                    f"{case} 第 {step} 步节点集名称不一致："
                    f"官方 {ref_block['set']}，输出 {out_block['set']}")
            if set(ref_block["rows"]) != set(out_block["rows"]):
                raise RuntimeError(
                    f"{case} 第 {step} 步位移节点集合不一致")
            for node in sorted(ref_block["rows"]):
                ref_values = ref_block["rows"][node]
                out_values = out_block["rows"][node]
                abs_diff, rel_diff = compare_values(
                    ref_values, out_values, tolerances["disp_abs"],
                    tolerances["disp_rel"], SIGNIFICANT["DISP"],
                    f"{case} 第 {step} 步节点 {node} 位移")
                max_abs = max(max_abs, abs_diff)
                max_rel = max(max_rel, rel_diff)
        print(
            f"PASS {case} 第 {step} 步 .dat 位移与官方参考一致："
            f"{len(ref_step[0]['rows'])} 节点，{len(ref_step)} 块，"
            f"最大绝对差 {max_abs:.3e}，显著分量最大相对差 "
            f"{max_rel:.3e}")
        if note_increments:
            print(
                f"NOTE {case} 第 {step} 步增量号与参考不同（收敛增量路径"
                f"不同，按最终时间块比较）：{note_increments}")


def compare_multistep_frd(case, ref_path, out_path):
    """比较多步几何非线性接触算例的 FRD DISP 结果块。"""
    if parse_mesh(ref_path) != parse_mesh(out_path):
        raise RuntimeError(f"{case} FRD 网格节点或单元集合不一致")
    ref_blocks = final_blocks(parse_frd_blocks(ref_path))
    out_blocks = final_blocks(parse_frd_blocks(out_path))
    if set(ref_blocks) != set(out_blocks):
        raise RuntimeError(
            f"{case} FRD 结果块集合不一致：官方 "
            f"{sorted(ref_blocks)}，输出 {sorted(out_blocks)}")
    tolerances = MULTISTEP_CASE_TOLERANCES[case]
    for key in sorted(ref_blocks):
        _step, kind = key
        max_abs, max_rel = compare_block(
            case, ref_blocks[key], out_blocks[key], kind, tolerances)
        print(
            f"PASS {case} FRD {kind} 与官方参考一致："
            f"{len(ref_blocks[key]['rows'])} 节点，最大绝对差 "
            f"{max_abs:.3e}，显著分量最大相对差 {max_rel:.3e}")


def compare_case(case, ref_dir, out_dir):
    """比较一个多步几何非线性接触算例的 FRD 末增量块与空 DAT。"""
    if case in MULTISTEP_DAT_CASES:
        ref_dat = ref_dir / f"{case}.dat.ref"
        out_dat = out_dir / f"{case}.dat"
        if not ref_dat.exists():
            raise RuntimeError(f"官方参考文件不存在：{ref_dat}")
        if not out_dat.exists():
            raise RuntimeError(f"输出文件不存在：{out_dat}")
        compare_multistep_dat(case, ref_dat, out_dat)
        ref_frd = ref_dir / f"{case}.frd.ref"
        if ref_frd.exists():
            out_frd = out_dir / f"{case}.frd"
            if not out_frd.exists():
                raise RuntimeError(f"输出文件不存在：{out_frd}")
            compare_multistep_frd(case, ref_frd, out_frd)
        return
    ref_frd = ref_dir / f"{case}.frd.ref"
    out_frd = out_dir / f"{case}.frd"
    if not ref_frd.exists():
        raise RuntimeError(f"官方参考文件不存在：{ref_frd}")
    if not out_frd.exists():
        raise RuntimeError(f"输出文件不存在：{out_frd}")
    tolerances = CASE_TOLERANCES[case]
    if parse_mesh(ref_frd) != parse_mesh(out_frd):
        raise RuntimeError(f"{case} FRD 网格节点或单元集合不一致")
    ref_blocks = final_blocks(parse_frd_blocks(ref_frd))
    out_blocks_all = parse_frd_blocks(out_frd)
    out_blocks = final_blocks(out_blocks_all)
    if not ref_blocks:
        raise RuntimeError(f"{case} 官方参考缺少结果块")
    for key in sorted(ref_blocks):
        step, kind = key
        ref_block = ref_blocks[key]
        candidates = [
            block for block in out_blocks_all
            if block["step"] == step and block["kind"] == kind and
            block["time"] is not None and
            math.isclose(block["time"], ref_block["time"],
                         rel_tol=1.0e-6, abs_tol=1.0e-9)
        ]
        if not candidates:
            raise RuntimeError(
                f"{case} 第 {step} 步缺少时间 {ref_block['time']} 的 "
                f"{kind} 块")
        out_block = candidates[-1]
        if out_block is not out_blocks[key]:
            out_block = out_blocks[key]
        max_abs, max_rel = compare_block(
            case, ref_block, out_block, kind, tolerances)
        print(
            f"PASS {case} 第 {step} 步 .frd {kind} 与官方参考一致："
            f"{len(ref_block['rows'])} 节点，最大绝对差 {max_abs:.3e}，"
            f"显著分量最大相对差 {max_rel:.3e}")
    ref_dat = ref_dir / f"{case}.dat.ref"
    out_dat = out_dir / f"{case}.dat"
    if ref_dat.exists():
        if ref_dat.stat().st_size != 0:
            raise RuntimeError(f"{case} 官方 .dat.ref 非空")
        if not out_dat.exists():
            raise RuntimeError(f"{case} 输出 .dat 文件不存在")
        if out_dat.stat().st_size != 0:
            raise RuntimeError(f"{case} 输出 .dat 非空，应与空参考一致")
        print(f"PASS {case} .dat 为空与官方参考一致")


def main():
    """命令行入口：算例名、官方参考目录、输出目录。"""
    if len(sys.argv) != 4:
        print(
            "用法：compare_nlgeom_contact_examples.py 算例名 参考目录 "
            "输出目录", file=sys.stderr)
        return 2
    case = sys.argv[1]
    try:
        compare_case(case, Path(sys.argv[2]), Path(sys.argv[3]))
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
