#!/usr/bin/env python3
"""比较独立 *DISTRIBUTING COUPLING 官方算例的 .dat 节点打印块。"""

import math
import sys
from pathlib import Path


REL_TOL = 1.0e-4
ABS_TOL = 1.0e-6


def read_numeric_block(path, title_key, expected_tokens):
    """读取标题行之后、下一个非数值文本行之前的数值行。"""
    rows = []
    started = False
    with path.open("r", encoding="ascii", errors="replace") as handle:
        for line in handle:
            stripped = line.strip()
            if not started:
                if title_key in line:
                    started = True
                continue
            if not stripped:
                continue
            parts = stripped.split()
            if len(parts) != expected_tokens:
                if rows:
                    break
                continue
            try:
                values = [float(item) for item in parts]
            except ValueError:
                if rows:
                    break
                continue
            if not all(math.isfinite(value) for value in values):
                raise RuntimeError(f"{path.name} 数值块含非有限值")
            rows.append(values)
    if not started:
        raise RuntimeError(f"{path.name} 缺少标题：{title_key}")
    if not rows:
        raise RuntimeError(f"{path.name} 标题 {title_key} 后没有数值行")
    return rows


def compare_values(label, pairs, max_state):
    """逐值比较并更新最大绝对/相对差异状态。"""
    for name, ref_value, out_value in pairs:
        if not (math.isfinite(ref_value) and math.isfinite(out_value)):
            raise RuntimeError(f"{label} {name} 含非有限值")
        if not math.isclose(out_value, ref_value, rel_tol=REL_TOL,
                            abs_tol=ABS_TOL):
            raise RuntimeError(
                f"{label} {name} 不一致：官方 {ref_value:.9e}，输出 "
                f"{out_value:.9e}，rel {REL_TOL:.1e}/abs {ABS_TOL:.1e}")
        diff = abs(out_value - ref_value)
        if diff > max_state[0]:
            max_state[0] = diff
        if abs(ref_value) > ABS_TOL:
            relative = diff / abs(ref_value)
            if relative > max_state[1]:
                max_state[1] = relative


def compare_nodes(case, ref_path, out_path, title_key, label):
    """比较节点行号与三个分量。"""
    ref_rows = read_numeric_block(ref_path, title_key, 4)
    out_rows = read_numeric_block(out_path, title_key, 4)
    if len(ref_rows) != len(out_rows):
        raise RuntimeError(
            f"{label} 节点数量不一致：官方 {len(ref_rows)}，"
            f"输出 {len(out_rows)}")
    max_state = [0.0, 0.0]
    for index, (ref_row, out_row) in enumerate(zip(ref_rows, out_rows)):
        ref_id = int(round(ref_row[0]))
        out_id = int(round(out_row[0]))
        if ref_id != out_id:
            raise RuntimeError(
                f"{label} 第 {index + 1} 行节点号不一致：官方 {ref_id}，"
                f"输出 {out_id}")
        pairs = [(f"分量 {c + 1}", ref_row[c + 1], out_row[c + 1])
                 for c in range(3)]
        compare_values(f"{label} 节点 {ref_id}", pairs, max_state)
    print(f"PASS {case} {label} 与官方参考一致：{len(ref_rows)} 个节点，"
          f"最大绝对差 {max_state[0]:.3e}，显著值最大相对差 "
          f"{max_state[1]:.3e}")


def compare_total(case, ref_path, out_path, title_key, label):
    """比较三分量总计行。"""
    ref_rows = read_numeric_block(ref_path, title_key, 3)
    out_rows = read_numeric_block(out_path, title_key, 3)
    if len(ref_rows) != 1 or len(out_rows) != 1:
        raise RuntimeError(
            f"{label} 行数不一致：官方 {len(ref_rows)}，输出 {len(out_rows)}")
    max_state = [0.0, 0.0]
    pairs = [(f"分量 {c + 1}", ref_rows[0][c], out_rows[0][c])
             for c in range(3)]
    compare_values(label, pairs, max_state)
    print(f"PASS {case} {label} 与官方参考一致：最大绝对差 "
          f"{max_state[0]:.3e}，显著值最大相对差 {max_state[1]:.3e}")


def main():
    """根据算例名称运行对应比较。"""
    if len(sys.argv) != 4:
        print("用法：compare_dcoup_examples.py 算例名 参考目录 输出目录",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    ref_dir = Path(sys.argv[2])
    out_dir = Path(sys.argv[3])
    ref_path = ref_dir / f"{case}.dat.ref"
    out_path = out_dir / f"{case}.dat"
    try:
        if not ref_path.exists():
            raise RuntimeError(f"官方参考文件不存在：{ref_path}")
        if not out_path.exists():
            raise RuntimeError(f"输出文件不存在：{out_path}")
        if case == "distcoup":
            compare_nodes(case, ref_path, out_path,
                          "forces (fx,fy,fz) for set FIX", "RF 逐节点块")
            compare_total(case, ref_path, out_path,
                          "total force (fx,fy,fz) for set FIX", "RF 总计块")
        elif case == "distcoup2":
            compare_total(case, ref_path, out_path,
                          "total force (fx,fy,fz) for set FIX", "RF 总计块")
        elif case == "distcoupspring":
            compare_nodes(case, ref_path, out_path,
                          "displacements (vx,vy,vz) for set N1", "N1 位移块")
        else:
            raise RuntimeError(f"未知算例：{case}")
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
