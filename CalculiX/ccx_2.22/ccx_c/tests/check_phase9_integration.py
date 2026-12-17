#!/usr/bin/env python3
"""阶段9集成检查：命令行错误输入、跨结果文件一致性和重复运行稳定性。"""

import filecmp
import math
import shutil
import subprocess
import sys
from pathlib import Path


STATIC_INPUT = """*NODE,NSET=ALL
1,0,0,0
2,2,0,0
*ELEMENT,TYPE=T3D2,ELSET=ROD
1,1,2
*MATERIAL,NAME=STEEL
*ELASTIC
1000,0.3
*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL
2
*BOUNDARY
1,1,3
2,2,3
*STEP
*STATIC
*CLOAD
2,1,1
*NODE FILE
U
*NODE PRINT
U,RF
*END STEP
"""

DYNAMIC_INPUT = """*NODE
1,0,0,0
2,1,0,0
*ELEMENT,TYPE=T3D2,ELSET=E1
1,1,2
*MATERIAL,NAME=M1
*ELASTIC
1000,0.
*DENSITY
3.
*SOLID SECTION,ELSET=E1,MATERIAL=M1
1.
*BOUNDARY
1,1,3
2,2,3
*STEP
*DYNAMIC,DIRECT,ALPHA=0.
0.001,0.05
*CLOAD
2,1,1.
*NODE FILE
U,V
*NODE PRINT
U,V
*END STEP
"""

ERROR_STATIC = STATIC_INPUT.replace("*STATIC\n", "*STATIC,UNSUPPORTED=1\n", 1)
ERROR_INC = STATIC_INPUT.replace("*STEP\n", "*STEP,INC=0\n", 1)
ERROR_FREQUENCY = STATIC_INPUT.replace(
    "*NODE FILE\n", "*NODE FILE,FREQUENCY=2147483648\n", 1
)


def require(condition, message):
    """检查条件，失败时输出原因并终止集成检查。"""
    if not condition:
        print(f"FAIL phase9 集成检查：{message}", file=sys.stderr)
        raise SystemExit(1)


def run_ccx(binary, output_dir, input_path):
    """运行一次 ccx_c 命令，返回 CompletedProcess。"""
    return subprocess.run(
        [
            str(binary),
            "--output-dir",
            str(output_dir),
            str(input_path),
        ],
        capture_output=True,
        text=True,
        check=False,
    )


def result_base(output_dir, input_path):
    """返回输出结果文件的基础路径，不含扩展名。"""
    return output_dir / input_path.stem


def require_success(proc, input_path):
    """检查命令成功，失败时给出命令输出。"""
    require(
        proc.returncode == 0,
        f"{input_path.name} 返回码 {proc.returncode}：{proc.stderr.strip()}",
    )


def require_result_files(output_dir, input_path):
    """检查成功运行生成四个非空结果文件。"""
    base = result_base(output_dir, input_path)
    for suffix in (".dat", ".frd", ".sta", ".cvg"):
        path = Path(f"{base}{suffix}")
        require(path.is_file() and path.stat().st_size > 0,
                f"缺少非空结果文件 {path.name}")


def require_failure_without_results(binary, output_dir, input_path, needle):
    """检查错误输入返回非零、给出指定信息并且不留下结果文件。"""
    proc = run_ccx(binary, output_dir, input_path)
    require(proc.returncode != 0, f"{input_path.name} 应返回非零错误码")
    require(needle in proc.stderr,
            f"{input_path.name} 错误信息缺少“{needle}”：{proc.stderr.strip()}")
    base = result_base(output_dir, input_path)
    for suffix in (".dat", ".frd", ".sta", ".cvg"):
        path = Path(f"{base}{suffix}")
        require(not path.exists(), f"错误输入不应生成结果文件 {path.name}")


def parse_dat_row(line):
    """按固定宽度解析 .dat 节点结果行，返回节点号和三个分量。"""
    if len(line) < 54:
        return None
    try:
        node = int(line[:12].strip())
        values = tuple(
            float(line[12 + 14 * index : 26 + 14 * index])
            for index in range(3)
        )
    except ValueError:
        return None
    return node, values


def read_dat_last_vectors(path):
    """读取 .dat 中最后出现的位移和速度块，返回类型到节点向量的映射。"""
    latest = {}
    current = None
    rows = {}

    def store():
        nonlocal current, rows
        if current is not None:
            latest[current] = dict(rows)
        current = None
        rows = {}

    for line in path.read_text(encoding="ascii", errors="replace").splitlines():
        stripped = line.strip()
        if stripped.startswith("displacements (vx,vy,vz)"):
            store()
            current = "U"
            rows = {}
        elif stripped.startswith("velocities (vx,vy,vz)"):
            store()
            current = "V"
            rows = {}
        elif stripped.startswith("forces (") or stripped.startswith("stresses ("):
            store()
        elif current is not None:
            row = parse_dat_row(line)
            if row is not None:
                rows[row[0]] = row[1]
    store()
    return latest


def read_frd_last_results(path):
    """读取 FRD 中最后出现的 DISP 和 VELO 块。"""
    latest = {}
    current = None
    rows = {}

    def store():
        nonlocal current, rows
        if current is not None:
            latest[current] = dict(rows)
        current = None
        rows = {}

    for raw in path.open("r", encoding="ascii", errors="replace"):
        line = raw.rstrip("\n")
        if line.startswith(" -4  DISP"):
            store()
            current = "DISP"
            rows = {}
        elif line.startswith(" -4  VELO"):
            store()
            current = "VELO"
            rows = {}
        elif line.startswith(" -4"):
            store()
        elif line.startswith(" -3"):
            store()
        elif current is not None and line.startswith(" -1") and len(line) >= 49:
            try:
                node = int(line[3:13])
                values = tuple(
                    float(line[13 + 12 * index : 25 + 12 * index])
                    for index in range(3)
                )
            except ValueError:
                continue
            rows[node] = values
    store()
    return latest


def close(left, right, rel_tol=1.0e-4, abs_tol=1.0e-10):
    """按给定相对和绝对容差比较两个浮点数。"""
    return math.isclose(left, right, rel_tol=rel_tol, abs_tol=abs_tol)


def check_cli_errors(binary, workdir):
    """检查命令行错误输入的返回码、错误信息和结果文件遗留。"""
    cases = [
        ("err_static_option.inp", ERROR_STATIC, "不支持"),
        ("err_static_inc.inp", ERROR_INC, "INC"),
        ("err_frequency.inp", ERROR_FREQUENCY, "INT_MAX"),
    ]
    for name, text, needle in cases:
        input_path = workdir / name
        input_path.write_text(text, encoding="ascii")
        output_dir = workdir / name.replace(".inp", "_out")
        output_dir.mkdir()
        require_failure_without_results(binary, output_dir, input_path, needle)

    missing_input = workdir / "missing.inp"
    missing_output = workdir / "missing_out"
    missing_output.mkdir()
    require_failure_without_results(binary, missing_output, missing_input,
                                    "打开输入文件失败")
    print("PASS phase9 命令行错误输入与失败无结果文件")


def check_static_consistency(workdir, static_input):
    """检查静态 .dat/.frd 位移一致性、解析值和四文件输出。"""
    output_dir = workdir / "static_run1"
    output_dir.mkdir()
    proc = run_ccx(BINARY, output_dir, static_input)
    require_success(proc, static_input)
    require_result_files(output_dir, static_input)

    dat = read_dat_last_vectors(Path(f"{result_base(output_dir, static_input)}.dat"))
    frd = read_frd_last_results(Path(f"{result_base(output_dir, static_input)}.frd"))
    require("U" in dat and "DISP" in frd, "静态结果缺少位移块")
    require(set(dat["U"]) == set(frd["DISP"]) == {1, 2},
            "静态 .dat 与 .frd 节点集合不一致")
    for node in (1, 2):
        for component in range(3):
            require(close(dat["U"][node][component],
                          frd["DISP"][node][component]),
                    f"静态节点 {node} 分量 {component + 1} 的 DAT/FRD 不一致")
    expected = 1.0 * 2.0 / (1000.0 * 2.0)
    require(close(dat["U"][2][0], expected, rel_tol=1.0e-6),
            "静态节点 2 x 位移与解析解不一致")
    print("PASS phase9 静态结果文件一致性")


def check_dynamic_consistency(workdir, dynamic_input):
    """检查动力末态 .dat/.sta/.frd 位移和速度一致性。"""
    output_dir = workdir / "dynamic_run1"
    output_dir.mkdir()
    proc = run_ccx(BINARY, output_dir, dynamic_input)
    require_success(proc, dynamic_input)
    require_result_files(output_dir, dynamic_input)

    base = result_base(output_dir, dynamic_input)
    dat = read_dat_last_vectors(Path(f"{base}.dat"))
    frd = read_frd_last_results(Path(f"{base}.frd"))
    require("U" in dat and "V" in dat and "DISP" in frd and "VELO" in frd,
            "动力结果缺少末态位移或速度块")
    require(set(dat["U"]) == set(dat["V"]) == set(frd["DISP"]) ==
            set(frd["VELO"]) == {1, 2},
            "动力 .dat 与 .frd 节点集合不一致")
    for node in (1, 2):
        for component in range(3):
            require(close(dat["U"][node][component],
                          frd["DISP"][node][component]),
                    f"动力节点 {node} 位移分量 {component + 1} 跨文件不一致")
            require(close(dat["V"][node][component],
                          frd["VELO"][node][component]),
                    f"动力节点 {node} 速度分量 {component + 1} 跨文件不一致")
    require(close(dat["U"][2][0], 1.010211e-3, rel_tol=5.0e-4),
            "动力末态位移与解析解不一致")
    require(close(dat["V"][2][0], 3.162113e-2, rel_tol=5.0e-4),
            "动力末态速度与解析解不一致")
    last_line = Path(f"{base}.sta").read_text(
        encoding="ascii", errors="replace"
    ).strip().splitlines()[-1]
    require("5.000000E-02" in last_line, "动力 .sta 末态时间不一致")
    print("PASS phase9 动力结果文件一致性")


def check_repeatability(workdir, static_input, dynamic_input):
    """检查静态和动力重复运行的四个结果文件逐字节一致。"""
    for label, input_path in (("static", static_input), ("dynamic", dynamic_input)):
        first_dir = workdir / f"{label}_run1"
        second_dir = workdir / f"{label}_repeat"
        second_dir.mkdir()
        proc = run_ccx(BINARY, second_dir, input_path)
        require_success(proc, input_path)
        base1 = result_base(first_dir, input_path)
        base2 = result_base(second_dir, input_path)
        for suffix in (".dat", ".frd", ".sta", ".cvg"):
            require(
                filecmp.cmp(f"{base1}{suffix}", f"{base2}{suffix}", shallow=False),
                f"{label} 重复运行的 {suffix} 结果不一致",
            )
    print("PASS phase9 重复运行结果一致")


def main():
    """执行阶段9集成检查。"""
    global BINARY
    if len(sys.argv) != 3:
        print("用法：check_phase9_integration.py CCX_C PROJECT_DIR", file=sys.stderr)
        return 2
    BINARY = Path(sys.argv[1]).resolve()
    project_dir = Path(sys.argv[2]).resolve()
    workdir = project_dir / "tests" / "output" / "phase9"
    if workdir.exists():
        shutil.rmtree(workdir)
    workdir.mkdir(parents=True)

    static_input = workdir / "static.inp"
    dynamic_input = workdir / "dynamic.inp"
    static_input.write_text(STATIC_INPUT, encoding="ascii")
    dynamic_input.write_text(DYNAMIC_INPUT, encoding="ascii")

    check_cli_errors(BINARY, workdir)
    check_static_consistency(workdir, static_input)
    check_dynamic_consistency(workdir, dynamic_input)
    check_repeatability(workdir, static_input, dynamic_input)
    return 0


BINARY = None


if __name__ == "__main__":
    sys.exit(main())
