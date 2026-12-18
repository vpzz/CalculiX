#!/usr/bin/env python3
"""比较接触/绑定预载频率官方算例的特征值或频率表。"""

import math
import re
import sys
from pathlib import Path


REL_TOL = 1.0e-4
ABS_TOL = 1.0e-10


def parse_tables(path):
    """读取 .dat 中按分析步分组的模态表，返回步号、列类型和数值行。"""
    tables = []
    current = None
    for raw in path.open("r", encoding="ascii", errors="replace"):
        if "S T E P" in raw:
            fields = raw.split()
            step = int(fields[-1])
            current = {"step": step, "eigenvalue_column": True, "rows": []}
            tables.append(current)
            continue
        if current is None:
            continue
        if "MODE NO" in raw:
            current["eigenvalue_column"] = "EIGENVALUE" in raw
            continue
        if ("P A R T I C I P A T I O N" in raw or
                "E F F E C T I V E" in raw or
                "T O T A L   E F F E C T I V E" in raw):
            current = None
            continue
        match = re.match(
            r"^\s*(\d+)\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)"
            r"\s+([+-]?(?:\d+\.\d*|\.\d+)(?:[EeDd][+-]?\d+)?)",
            raw,
        )
        if match:
            current["rows"].append((
                int(match.group(1)),
                float(match.group(2).replace("D", "E").replace("d", "e")),
                float(match.group(3).replace("D", "E").replace("d", "e")),
            ))
    return tables


def find_table(tables, step):
    """按分析步号选取模态表。"""
    for table in tables:
        if table["step"] == step and len(table["rows"]) >= 10:
            return table
    raise RuntimeError(f"缺少分析步 {step} 的十阶模态表")


def compare_columns(case, ref_values, out_values, label):
    """逐值比较两列已排序的十阶谱数据并输出 PASS 行。"""
    ref_values = sorted(ref_values)
    out_values = sorted(out_values)
    if len(ref_values) < 10 or len(out_values) < 10:
        raise RuntimeError(f"{case} {label} 模态数量不足 10")
    max_abs = 0.0
    max_rel = 0.0
    for index in range(10):
        ref_value = ref_values[index]
        out_value = out_values[index]
        difference = abs(out_value - ref_value)
        max_abs = max(max_abs, difference)
        if abs(ref_value) > 0.0:
            max_rel = max(max_rel, difference / abs(ref_value))
        if not math.isclose(out_value, ref_value, rel_tol=REL_TOL,
                            abs_tol=ABS_TOL):
            raise RuntimeError(
                f"{case} {label} 第 {index + 1} 阶不一致："
                f"官方 {ref_value:.7e}，当前 {out_value:.7e}"
            )
    print(f"PASS {case} {label}十阶与官方参考一致："
          f"最大绝对差 {max_abs:.3e}，最大相对差 {max_rel:.3e}")


def main():
    """命令行入口：算例名、参考 DAT、输出 DAT。"""
    if len(sys.argv) != 4:
        print("用法：compare_contact_eigen_examples.py 算例名 参考DAT 输出DAT",
              file=sys.stderr)
        return 2
    case = sys.argv[1]
    try:
        ref_tables = parse_tables(Path(sys.argv[2]))
        out_tables = parse_tables(Path(sys.argv[3]))
        if case == "potied":
            ref_table = find_table(ref_tables, 1)
            out_table = find_table(out_tables, 1)
            compare_columns(
                case, [item[1] for item in ref_table["rows"]],
                [item[1] for item in out_table["rows"]], "特征值")
        elif case in ("beamptied3", "beamptied4"):
            ref_table = find_table(ref_tables, 3)
            out_table = find_table(out_tables, 3)
            compare_columns(
                case, [item[1] for item in ref_table["rows"]],
                [item[1] for item in out_table["rows"]],
                "预载扰动特征值")
        elif case in ("beamptied5", "beamptied6"):
            ref_table = find_table(ref_tables, 2)
            out_table = find_table(out_tables, 2)
            if ref_table["eigenvalue_column"]:
                raise RuntimeError(f"{case} 参考表应只输出频率实部")
            ref_omega = [item[1] for item in ref_table["rows"]]
            out_omega = [item[2] for item in out_table["rows"]]
            compare_columns(case, ref_omega, out_omega, "角频率")
        elif case == "beamptied7":
            ref_table = find_table(ref_tables, 2)
            out_table = find_table(out_tables, 2)
            compare_columns(
                case, [item[1] for item in ref_table["rows"]],
                [item[1] for item in out_table["rows"]],
                "预载绑定特征值")
        else:
            print(f"未知算例：{case}", file=sys.stderr)
            return 2
    except (OSError, RuntimeError, ValueError) as error:
        print(f"FAIL {case}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
