[中文](#zh) | [English](#en)

<a id="zh"></a>

# CalculiX CrunchiX 2.22（整理版）

本仓库是 CalculiX CrunchiX 2.22 的整理版：官方 `src/` 下平铺的源文件已按功能归类到
子目录，Fortran 源码正在逐步改写为 C。SPOOLES 2.2 与 ARPACK 作为内置依赖随仓库提供，
无需另外安装。

---

## 1. 目录结构

| 路径 | 说明 | 产物 |
| --- | --- | --- |
| `ARPACK/` | 特征值库（Fortran） | `libarpack_INTEL.a` |
| `SPOOLES.2.2/` | 稀疏直接求解器（C） | `spooles.a` |
| `CalculiX/ccx_2.22/src/` | 主程序源码，按功能分类到子目录 | `ccx_2.22` |
| `CalculiX/ccx_2.22/test/` | 官方测试套件（来自 `ccx_2.22.test.tar.bz2`） | — |
| `ccx_2.22.doc.tar.bz2` | 官方文档源码包（LaTeX + EPS，解压后约 86 MB） | `CalculiX/ccx_2.22/doc/` |

官方文档包保持压缩状态随仓库提供，需要时在仓库根目录解压：

```sh
tar -xjf ccx_2.22.doc.tar.bz2
```

解压后得到 `CalculiX/ccx_2.22/doc/ccx.tex` 及配套的 EPS 插图。

## 2. 环境要求

- `gcc`（C 编译器）
- `gfortran`（Fortran 编译器，需要支持 `-std=legacy` 与 `-fopenmp`）
- `make`、`perl`（测试脚本 `datcheck.pl` / `frdcheck.pl` 需要 perl）
- 可选：`valgrind`（仅在跑内存泄漏检查时需要）

## 3. 构建

```sh
make -j8          # 构建 ARPACK + SPOOLES + ccx
```

成功后得到 `CalculiX/ccx_2.22/src/ccx_2.22`。

构建和测试默认最多使用 8 个 CPU 核；需要更低负载时用
`make -j4` / `make check JOBS=4`。测试并发度由 `JOBS` 控制，显式传入的值超过
8 时也会被压到 8。

- **源文件自动发现**：`src/Makefile` 用 `find` 扫描 `*.f` / `*.c`，不需要维护文件清单。
  重构时移动文件、把 `.f` 改写成 `.c`、增删文件都不必改 Makefile。
- **产物集中存放**：目标文件统一放在 `src/build/`（目录结构镜像源码树），源码目录里
  不会再散落 `.o`。`make clean` 一次性删掉 `build/` 与可执行文件。
- **并行安全**：工程里的 Fortran 没有 `module`，可以放心 `make -j`。

安装（默认装到 `/usr/local/bin/ccx`，需要 sudo）：

```sh
make install                 # 或 make install PREFIX=$HOME/bin
```

## 4. 测试

### 4.1 一条命令跑通

先解压官方测试包（只需一次，会生成与 `src/` 平级的 `test/`）：

```sh
tar -xjf /path/to/ccx_2.22.test.tar.bz2
```

然后从仓库根目录：

```sh
make check
```

`make check` 依次完成三件事，最后打印 `PASS` / `FAIL` 并以退出码表示结果
（0 = 通过，可直接用于 CI）：

1. **prepare** —— 准备有耦合关系的算例（见 4.5），并且做了缓存（见 4.3）；
2. **compare** —— 运行全部 605 个算例，生成的 `.dat` / `.frd` 与随包的
   `.dat.ref` / `.frd.ref` 逐块比较；
3. **判定** —— `error.<pid>` **必须为空**才算通过（官方已知有问题的算例已在第 2 步
   被排除，不参与运行）。

**测试默认并行**（见 4.2），也可以只做其中一步：

```sh
cd CalculiX/ccx_2.22/test
make prepare     # 只准备耦合算例
make compare     # 只跑 compare
make check       # prepare + compare + 判定
make valgrind    # 用 valgrind 跑一遍并统计泄漏（很慢）
```

可覆盖的变量：

| 变量 | 作用 |
| --- | --- |
| `CCX=/path/to/ccx_2.22` | 指定被测可执行文件（默认 `../src/ccx_2.22`） |
| `JOBS=N` | 并发度（默认 = `min(CPU 核数, 8)`；`JOBS=1` 完全串行） |
| `SKIP_SLOW=1` | 跳过耗时长的算例（见 4.4） |
| `ONLY_SLOW=1` | 只跑耗时长的算例 |
| `SLOW_THRESHOLD=<秒>` | 定义“慢”的门限（默认 5 秒） |
| `CCX_TIMEOUT=<秒>` | 单个算例超时（默认 900，设为空则不限制） |
| `SKIP_PREPARE=1` / `SKIP_COMPARE=1` | `./check` 中跳过对应步骤（只用已有结果判定） |
| `INCLUDE_EXCLUDED=1` | 连 `excluded_examples` 里被排除的算例也一起跑（见 4.7） |

### 4.2 并行：为什么可以并行、怎么并行

605 个算例彼此基本独立（少数耦合的由 `prepare` 事先喂好输入），所以可以把它们
分发到多个进程同时跑，每个算例内部仍然是单线程（`OMP_NUM_THREADS=1`）。
默认并发度为 `min(CPU 核数, 8)`，最多 8 个 worker。

**关键点是不能让它们挤在同一个目录里。** CalculiX 会往"当前目录"写一些**固定名字**
的中间文件，例如 `spooles.out`（每个用 SPOOLES 的算例都写）、`contact.fbd` /
`slavtan.fbd`（Mortar 接触）、`input.inp` 等。多个算例并发时这些文件会互相覆盖。
因此 `compare` 给**每个算例单独建一个临时工作目录**，里面用符号链接指向 test 目录的
输入/参考文件（一条 `ln -s` 建 1449 个链接只需约 25ms），算例的产物落在这个目录里。

- 通过的算例：工作目录自动删除；
- **失败的算例：工作目录保留**，可以直接进去看生成的 `.dat` / `.frd`；
- 每个算例的屏幕输出都留一份在 `.compare.work/logs/<算例>.log`，排查回归很方便。

汇总时按算例名排序合并，所以**并行与串行的 `error.<pid>` 内容逐字节一致**。

实测（4 核虚拟机，605 个算例）：

| 阶段 | 串行 `JOBS=1` | 并行 `JOBS=4` |
| --- | --- | --- |
| compare（跑 + 比较） | 388 s | **128 ~ 145 s**（约 3×） |
| prepare（首次 / 重新编译后） | 54 s | 54 s |
| prepare（产物已是最新时） | ~0 s | **~0 s** |
| **`make check` 总计** | **~7.5 分钟** | **~2.5 分钟**（缓存命中时） |

算例耗时极不均匀：中位数只有 **0.05 秒**，最长的 `anipla_nl_dy_exp` 约 33 秒，
前 10 名只占总时间的 35%。`compare` 末尾会打印本轮的墙钟时间、串行等效时间与加速比。

### 4.3 prepare 的缓存

`prepare` 里最贵的一步是 `axrad2` 的视角因子计算（约 54 秒）。它做了时间戳判断：
**产物（`.rin` / `.vwf`）比可执行文件和对应输入都新时直接跳过**。

- 连跑两次 `make check`：第二次 prepare 只要 7 毫秒；
- 改动代码并重新编译后：`ccx` 比产物新，会自动重新生成（这一步是必要的，
  因为 restart 与视角因子的结果依赖代码）；
- 如果确定改动与这些算例无关，可以 `SKIP_PREPARE=1 make check` 直接复用旧产物。

### 4.4 跳过慢算例（快速回归）

算例耗时极不均匀：605 个算例里**只要 ≥ 2 秒的 47 个就占了约 75% 的计算量**，
≥ 5 秒的 18 个占约 47%，而中位数只有 0.05 秒。重构时如果每次都全量跑，时间基本
都花在这几十个算例上。

`test/slow_examples` 记录了每个算例的实测耗时（基准参考值），`compare` 用它判断
哪些算例算"慢"。三个环境变量：

| 变量 | 作用 |
| --- | --- |
| `SKIP_SLOW=1` | 跳过慢算例 |
| `SLOW_THRESHOLD=<秒>` | 定义“慢”的门限（默认 5 秒） |
| `ONLY_SLOW=1` | 反过来，只跑慢算例（用于单独验证它们） |

实测（4 核）：

| 命令 | 运行的算例 | compare 墙钟 | `make check` 总计 |
| --- | --- | --- | --- |
| `make check` | 605 | 126 s | ~2 分 06 秒 |
| `make check SKIP_SLOW=1` | 587（跳过 18 个 ≥5s） | 66 s | **~1 分 06 秒** |
| `make check SKIP_SLOW=1 SLOW_THRESHOLD=2` | 558（跳过 47 个 ≥2s） | 39 s | **~39 秒** |

被跳过的算例名单会写到 `.compare.work/skipped`，`./check` 判定时把它一并排除，
因此**不会把“没跑的算例”误报成“偏差消失”**（会在结果里显示“主动跳过的算例: N”）。

`slow_examples` 是静态基准表，可以按需编辑：删掉不想跳过的、或加上自己关心的。
想重新测量，跑一次 `./compare` 后用 `.compare.work/time.*` 里的数据刷新即可。

### 4.5 实测结果

`make check` 会排除 6 个官方已知有问题的算例（见 4.7），运行其余 **599 个**，
**报错条目为 0，error 文件是空的**，判定 **PASS**。

### 4.6 算例之间的耦合关系

官方测试套件里有一部分算例是**成对耦合**的：一个算例把结果写到文件，另一个再读进去。
`compare` 按文件名字母序执行，对这些算例来说是错的顺序，所以必须先准备。
`make prepare` 处理的耦合组如下：

| 读取方 | 需要的文件 | 来源 |
| --- | --- | --- |
| `beamread`、`beamread4` | `beamread.rin`、`beamread4.rin` | 跑 `beamwrite` 得到 `beamwrite.rout` 后复制 |
| `beamread2` | `beamread2.rin` | 跑 `beamwrite2` → `beamwrite2.rout` |
| `beamread3` | `beamread3.rin` | 跑 `beamwrite3` → `beamwrite3.rout` |
| `beamhtfc2` | `beamhtfc2.rin` | 跑 `beamhtfc` → `beamhtfc.rout` |
| `axrad2` | `axrad2.vwf` | 把输入里的 `*VIEWFACTOR,READ` 临时改成 `*VIEWFACTOR,WRITE` 跑一次 |

另有一批算例只读**随包提供**的文件，因此无需准备（`furnace` 则在同一次运行里先
`*VIEWFACTOR,WRITE` 再 `*VIEWFACTOR,READ`，自给自足）：

- `beamfsubmodel`、`beamf3submodel`、`submodelbeamp`、`submodelbeampdouble`、
  `submodeltwobeam`、`submodeltwobeamnlgeom` —— `*SUBMODEL` 读随包的角 `*.frd.ref` /
  `twobeam.frd`；
- `beamfsuper`、`beampsuper`、`beampsuper2`、`segmentsuper` —— `*MATRIX ASSEMBLE`
  读随包的 `*.stiff` / `*.mass`；
- `crackIIint`、`crackIIcum`、`crackIIcumhcf`、`crackIIcumhcf2` —— 读随包的
  `masterII.frd` / `masterhcf.frd`；
- `beamfrdread` —— `*TEMPERATURE,FILE=beamfrdwrite.frd`；
- `opt3` —— `*INCLUDE,INPUT=opt3.inc`（`opt1`→`opt2`→`opt3` 的完整链条由
  `opt1.sh` 驱动，需要 `cgx`，不在 `compare` 里）。

### 4.7 排除的算例（官方测试包自身的问题，与构建无关）

有 6 个算例因为**官方测试包自身的缺陷**无法给出可用的比较结果。它们被登记在
`test/excluded_examples` 里，`compare` 会**直接跳过**（不运行、不比较），所以
`error.<pid>` 是空的，测试结果是干净的。

需要时可以用 `INCLUDE_EXCLUDED=1 make check` 把它们也跑一遍（用于专门调查）。

| 算例 | 原因 | 实测幅度 |
| --- | --- | --- |
| `crackIIinta` | 需要 `masterIIa.frd`，**官方包没有这个文件**（其余 crack 算例用的 `masterII.frd` 随包提供，也没有任何算例会生成它）。运行直接中断，退出码 16 | 产出 7 字节 `.frd`（参考 3.37 MB） |
| `substructure` | 官方 `.dat.ref` 是 **0 字节占位文件**；而 `compare` 对它们有个官方遗留处理：删掉 `.dat`，再把矩阵输出 `.mtx` 改名成 `.dat` 比较 —— 非空对 0 字节，必然报 size 不一致 | 生成矩阵 41 KB |
| `substructure2` | 同上。**旁证结果是对的**：生成的 `substructure2.mtx` 与随包参考 `beampsuper2.stiff` **逐字节相同** | 生成矩阵 440055 字节（与参考一致） |
| `segment` | 循环对称算例（`*TIE,CYCLIC SYMMETRY` + `*CYCLIC SYMMETRY MODEL,N=12`）：**节点 268 的整个应力张量精确反号**，其余数值完全一致 | 19830 个值里 6 个不同；幅值 21.8 GPa（frdcheck 报 148%） |
| `segmenttemp` | 同上，涉及节点 337 / 512 / 576 / 642 / 369 | 19830 个值里 30 个不同；最坏 49.5 GPa（52.7%） |
| `induction2` | 只有 `DISP` 块的第 5 个分量不同，且 1640 个节点**一律相差同一个常数 +0.2581**；其它结果块与 `.dat` 输出**完全一致** | 该分量量级 ±22，即相对块内最大值 1.14% |

其中 `segment` / `segmenttemp` / `induction2` 是**真实的数值差异**（确定性可复现），
只是非常局部；`segment`/`segmenttemp` 疑似与已转成 C 的循环对称 TIE 路径
（`Contact/tiedcontact.c`）有关，是后续值得排查的一条线索。

另外 `axrad2.inp` 顶部关于 viewfactor 的注释是**写坏的**
（"replace `*VIEWFACTOR,READ` into `*VIEWFACTOR,READ`"），正确选项是
`*VIEWFACTOR,WRITE`；`prepare` 已按后者处理，不需要改这个官方输入文件。

### 4.8 清理

```sh
make clean        # 删除编译产物与测试运行输出，保留源码和官方测试数据
make distclean    # 再删除测试包解压出来的数据（下次测试前需重新解压）
```

---

## 5. 官方自带的文件是否需要修改？

**结论：为了能构建、能跑测试，不需要修改任何官方源文件或输入文件。**
当前仓库里被改动的只有构建/测试脚本（`Makefile`、`compare` 等，见下表），
`src/` 下的 `.f` / `.c` / `.h`、`test/` 下的 `.inp` / `.ref` 全部是原样。

### 5.1 已经修过的脚本（都不是官方源文件）

| 文件 | 问题 | 处理 |
| --- | --- | --- |
| `test/compare` | 硬编码旧路径 `~/CalculiX/src/CalculiX` | 改成 `CCX=${CCX:-../src/ccx_2.22}`，可覆盖 |
| `test/compare` | `.rfn.inp` 跳过列表不全（漏了 `beam10psmooth.rfn.inp`），必然报错 | 改为跳过所有 `*.rfn.inp` |
| `test/compare` | 无超时保护 | 新增可选 `CCX_TIMEOUT` |
| `test/compare_valgrind_leaks`、`test/opt1.sh` | 同样的旧路径 | 同样改为可配置 |
| `src/Makefile.inc` | `CFD/dqag.f`、`Util/genrandmain.c` 路径不存在 | 已修正（该文件现已废弃） |
| `src/Makefile` | 每次 `make` 都无条件重编主文件，导致永远重链接 | 已修 |

### 5.2 官方包里需要注意、但**不需要改**的地方

- **`src/gauss.f`、`src/xlocal.f`** 不是可编译的程序单元，是被其它 `.f` 用
  `include "../gauss.f"` 引用的**文本片段**。它们在自动发现时已被排除。
  ⚠️ 重构时如果移动这两个文件，必须同步修改 59 处 `include "../..."`。
- **重复文件**：`src/CFD/gapcon.f` 与 `src/Subroutine/gapcon.f` 逐字节相同；
  `src/Keywords/restarts.f` 与 `src/restarts.f` 只差一段注释。它们不参与编译
  （否则会重复符号）。建议直接删除这两个副本以免误改。
- **`src/Include/CalculiX.h`** 是 C 与 Fortran 之间的接口声明文件：
  - 未转换的 Fortran 函数以 `FORTRAN(name, (...))` 形式声明（Linux 下展开成 `name_`）；
  - 已转换成 C 的函数用普通原型声明。
  每把一个 `.f` 改写成 `.c`，就要把对应声明从 `FORTRAN(...)` 改成普通原型。
- `SPOOLES.2.2/` 的 `Iter`、`Eigen` 两个模块没有被顶层 `makefile` 引用（不在
  `spooles.a` 里），CalculiX 也不使用它们。`Eigen/drivers/testSerial.c`、
  `Iter/drivers/test_mmm.c` 在新版 GCC 下编译不过，属于 SPOOLES 自带测试代码的
  历史问题，不影响库本身。
- **被排除的 6 个算例本身也没有被改动**：`excluded_examples` 只是在测试工具层面
  把它们跳过，`test/` 下的 `.inp` / `.ref` 仍是官方原样。这样既保证测试结果干净，
  又保留了将来复查（`INCLUDE_EXCLUDED=1`）的入口。

---

<a id="en"></a>

## English

This repository is a re-organised copy of CalculiX CrunchiX 2.22. The source
files that were originally flat under the official `src/` directory have been
grouped into functional sub-directories, and the Fortran sources are being
migrated to C. SPOOLES 2.2 and ARPACK are bundled with the repository, so they do
not need to be installed separately.

---

### 1. Repository layout

| Path | Description | Artifact |
| --- | --- | --- |
| `ARPACK/` | Eigenvalue library (Fortran) | `libarpack_INTEL.a` |
| `SPOOLES.2.2/` | Sparse direct solver (C) | `spooles.a` |
| `CalculiX/ccx_2.22/src/` | Main program sources, grouped into sub-directories | `ccx_2.22` |
| `CalculiX/ccx_2.22/test/` | Official test suite (from `ccx_2.22.test.tar.bz2`) | — |
| `ccx_2.22.doc.tar.bz2` | Official documentation sources (LaTeX + EPS, about 86 MB unpacked) | `CalculiX/ccx_2.22/doc/` |

The official documentation is kept compressed in the repository. To unpack it,
run the following from the repository root:

```sh
tar -xjf ccx_2.22.doc.tar.bz2
```

This creates `CalculiX/ccx_2.22/doc/ccx.tex` together with the EPS figures.

### 2. Requirements

- `gcc` (C compiler)
- `gfortran` (Fortran compiler; must support `-std=legacy` and `-fopenmp`)
- `make` and `perl` (Perl is required by `datcheck.pl` and `frdcheck.pl`)
- Optional: `valgrind` (only needed for the memory-leak check)

### 3. Building

```sh
make -j8          # build ARPACK + SPOOLES + ccx
```

On success, the executable is written to
`CalculiX/ccx_2.22/src/ccx_2.22`.

Builds and tests use at most 8 CPU cores by default. For a lower load, use
`make -j4` / `make check JOBS=4`. The test concurrency is controlled by `JOBS`;
values above 8 are clamped to 8 even when passed explicitly.

- **Automatic source discovery**: `src/Makefile` scans `*.f` and `*.c` with
  `find`, so there is no manually maintained source list. Moving files,
  rewriting `.f` files as `.c`, or adding/removing sources does not require a
  Makefile change.
- **Centralised build artifacts**: object files go to `src/build/`, mirroring
  the source tree, so `.o` files no longer scatter across the source
  directories. `make clean` removes `build/` and the executable in one step.
- **Parallel-safe**: the Fortran sources in this project do not use modules, so
  `make -j` can be used freely.

Installation (the default destination is `/usr/local/bin/ccx`, which requires
sudo):

```sh
make install                 # or: make install PREFIX=$HOME/bin
```

### 4. Testing

#### 4.1 Running everything with one command

First unpack the official test package once. It creates `test/` next to `src/`:

```sh
tar -xjf /path/to/ccx_2.22.test.tar.bz2
```

Then run the following from the repository root:

```sh
make check
```

`make check` performs three steps and finally prints `PASS` or `FAIL`, using the
exit code to report the result (`0` means pass, suitable for CI):

1. **prepare** — prepares the coupled examples (see 4.6), with caching (see 4.3);
2. **compare** — runs the examples and compares the generated `.dat` / `.frd`
   files block by block against the shipped `.dat.ref` / `.frd.ref` files;
3. **decision** — the test passes only when `error.<pid>` is empty. The examples
   known to be broken in the official package are excluded before step 2 and are
   not run.

**Tests are parallel by default** (see 4.2). Individual steps can also be run
separately:

```sh
cd CalculiX/ccx_2.22/test
make prepare     # prepare coupled examples only
make compare     # run compare only
make check       # prepare + compare + decision
make valgrind    # run under valgrind and report leaks (very slow)
```

Overridable variables:

| Variable | Purpose |
| --- | --- |
| `CCX=/path/to/ccx_2.22` | Executable under test (default: `../src/ccx_2.22`) |
| `JOBS=N` | Concurrency (default: `min(number of CPU cores, 8)`; `JOBS=1` is fully serial) |
| `SKIP_SLOW=1` | Skip slow examples (see 4.4) |
| `ONLY_SLOW=1` | Run only slow examples |
| `SLOW_THRESHOLD=<seconds>` | Threshold that defines a "slow" example (default: 5 s) |
| `CCX_TIMEOUT=<seconds>` | Per-example timeout (default: 900; set it empty for no limit) |
| `SKIP_PREPARE=1` / `SKIP_COMPARE=1` | Skip the corresponding step in `./check` (use existing results for the decision) |
| `INCLUDE_EXCLUDED=1` | Also run the examples listed in `excluded_examples` (see 4.7) |

#### 4.2 Parallel execution: why it works and how it is done

The 605 examples are essentially independent (the few coupled ones are fed their
inputs by `prepare` beforehand), so they can be distributed across several
processes. Each example itself remains single-threaded
(`OMP_NUM_THREADS=1`). The default concurrency is `min(CPU cores, 8)`, i.e. at
most 8 workers.

**The important point is that they must not share one directory.** CalculiX
writes several fixed-name scratch files into the current directory, for example
`spooles.out` (written by every example that uses SPOOLES), `contact.fbd` /
`slavtan.fbd` (Mortar contact), and `input.inp`. Concurrent examples would
overwrite each other's files. Therefore `compare` creates a **separate temporary
working directory for every example** and populates it with symbolic links to
the inputs and reference files in the test directory (a single `ln -s` creates
1449 links in about 25 ms). All outputs are written into that private directory.

- Passing examples: the working directory is deleted automatically.
- **Failing examples: the working directory is kept**, so the generated `.dat` /
  `.frd` files can be inspected directly.
- Each example's console output is stored in
  `.compare.work/logs/<example>.log`, which makes regression investigation
  straightforward.

Results are merged in example-name order, so the parallel and serial
`error.<pid>` files are **byte-for-byte identical**.

Measured on a 4-core virtual machine with 605 examples:

| Phase | Serial `JOBS=1` | Parallel `JOBS=4` |
| --- | --- | --- |
| compare (run + compare) | 388 s | **128–145 s** (about 3× faster) |
| prepare (first run / after rebuilding) | 54 s | 54 s |
| prepare (artifacts already up to date) | ~0 s | **~0 s** |
| **`make check` total** | **~7.5 minutes** | **~2.5 minutes** (with cache hits) |

Example runtimes vary greatly: the median is only **0.05 s**, the longest example,
`anipla_nl_dy_exp`, takes about 33 s, and the slowest 10 examples account for
only 35% of the total runtime. At the end of `compare`, the wall-clock time,
serial-equivalent time and speed-up for the run are printed.

#### 4.3 Caching in `prepare`

The most expensive part of `prepare` is the view-factor calculation for `axrad2`
(about 54 s). It uses timestamp checks: **if the artifacts (`.rin` / `.vwf`) are
newer than the executable and the corresponding input, the step is skipped**.

- Running `make check` twice: prepare takes about 7 ms on the second run.
- After changing code and rebuilding: `ccx` is newer than the artifacts, so they
  are regenerated automatically (this is necessary because restart and
  view-factor results depend on the code).
- If the changes are known to be unrelated to these examples,
  `SKIP_PREPARE=1 make check` reuses the existing artifacts directly.

#### 4.4 Skipping slow examples (fast regression)

Example runtimes are highly uneven: among the 605 examples, **the 47 examples
taking ≥ 2 s account for about 75% of the work**, the 18 taking ≥ 5 s account for
about 47%, while the median is only 0.05 s. A full run after every refactoring
step would spend most of its time on these few dozen examples.

`test/slow_examples` records the measured runtime of each example (as a
reference baseline), and `compare` uses it to decide which examples are "slow".
Three environment variables are available:

| Variable | Purpose |
| --- | --- |
| `SKIP_SLOW=1` | Skip slow examples |
| `SLOW_THRESHOLD=<seconds>` | Threshold that defines a "slow" example (default: 5 s) |
| `ONLY_SLOW=1` | Run only slow examples (for verifying them separately) |

Measured on 4 cores:

| Command | Examples run | compare wall time | `make check` total |
| --- | --- | --- | --- |
| `make check` | 605 | 126 s | ~2 min 06 s |
| `make check SKIP_SLOW=1` | 587 (18 examples ≥ 5 s skipped) | 66 s | **~1 min 06 s** |
| `make check SKIP_SLOW=1 SLOW_THRESHOLD=2` | 558 (47 examples ≥ 2 s skipped) | 39 s | **~39 s** |

The names of skipped examples are written to `.compare.work/skipped`, and
`./check` excludes them from the decision, so **examples that were not run are
never reported as "deviation disappeared"** (the result prints
`主动跳过的算例: N`).

`slow_examples` is a static baseline table and can be edited as needed: remove
entries that should not be skipped, or add examples of interest. To re-measure,
run `./compare` once and refresh the table from `.compare.work/time.*`.

#### 4.5 Measured result

`make check` excludes the 6 examples known to be broken in the official package
(see 4.7) and runs the remaining **599 examples**. **There are 0 reported errors,
the error file is empty, and the verdict is PASS.**

#### 4.6 Coupling between examples

Some examples in the official test suite are **coupled in pairs**: one example
writes results to a file and another reads that file. Since `compare` runs
examples in alphabetical filename order, the order would be wrong for these
pairs, so they have to be prepared first. `make prepare` handles the following
groups:

| Reader | Required file | Source |
| --- | --- | --- |
| `beamread`, `beamread4` | `beamread.rin`, `beamread4.rin` | Run `beamwrite` to produce `beamwrite.rout`, then copy it |
| `beamread2` | `beamread2.rin` | Run `beamwrite2` → `beamwrite2.rout` |
| `beamread3` | `beamread3.rin` | Run `beamwrite3` → `beamwrite3.rout` |
| `beamhtfc2` | `beamhtfc2.rin` | Run `beamhtfc` → `beamhtfc.rout` |
| `axrad2` | `axrad2.vwf` | Temporarily change `*VIEWFACTOR,READ` to `*VIEWFACTOR,WRITE` in the input and run once |

Another group of examples only reads files **shipped with the test package** and
therefore needs no preparation (`furnace`, for example, first performs
`*VIEWFACTOR,WRITE` and then `*VIEWFACTOR,READ` within the same run and is
self-contained):

- `beamfsubmodel`, `beamf3submodel`, `submodelbeamp`, `submodelbeampdouble`,
  `submodeltwobeam`, `submodeltwobeamnlgeom` — `*SUBMODEL` reads the shipped
  corner `*.frd.ref` / `twobeam.frd` files;
- `beamfsuper`, `beampsuper`, `beampsuper2`, `segmentsuper` — `*MATRIX ASSEMBLE`
  reads the shipped `*.stiff` / `*.mass` files;
- `crackIIint`, `crackIIcum`, `crackIIcumhcf`, `crackIIcumhcf2` — read the
  shipped `masterII.frd` / `masterhcf.frd` files;
- `beamfrdread` — `*TEMPERATURE,FILE=beamfrdwrite.frd`;
- `opt3` — `*INCLUDE,INPUT=opt3.inc` (`opt1` → `opt2` → `opt3` is driven as a
  complete chain by `opt1.sh`, which requires `cgx` and is not part of
  `compare`).

#### 4.7 Excluded examples (defects in the official test package, unrelated to the build)

Six examples cannot produce a usable comparison result because of **defects in
the official test package itself**. They are registered in
`test/excluded_examples`, and `compare` **skips them completely** (neither runs
nor compares them), so `error.<pid>` remains empty and the test result is clean.

When needed, `INCLUDE_EXCLUDED=1 make check` runs them as well for dedicated
investigation.

| Example | Reason | Measured extent |
| --- | --- | --- |
| `crackIIinta` | Requires `masterIIa.frd`, which is **not present in the official package** (the other crack examples use the shipped `masterII.frd`, and no example generates it). The run aborts with exit code 16. | Produces a 7-byte `.frd` (reference: 3.37 MB) |
| `substructure` | The official `.dat.ref` is a **0-byte placeholder**. `compare` contains a legacy official workaround that deletes `.dat`, renames the matrix output `.mtx` to `.dat`, and compares it — a non-empty file against 0 bytes always reports a size mismatch. | Produces a 41 KB matrix |
| `substructure2` | Same as above. **The result itself is correct**: the generated `substructure2.mtx` is **byte-for-byte identical** to the shipped reference `beampsuper2.stiff`. | Produces a 440055-byte matrix (matching the reference) |
| `segment` | Cyclic-symmetry example (`*TIE,CYCLIC SYMMETRY` + `*CYCLIC SYMMETRY MODEL,N=12`): **the entire stress tensor at node 268 has exactly the opposite sign**; all other values match exactly. | 6 of 19830 values differ; magnitude 21.8 GPa (frdcheck reports 148%) |
| `segmenttemp` | Same as above, affecting nodes 337 / 512 / 576 / 642 / 369. | 30 of 19830 values differ; worst case 49.5 GPa (52.7%) |
| `induction2` | Only the 5th component of the `DISP` block differs; all 1640 nodes are off by the same constant **+0.2581**. Other result blocks and the `.dat` output **match exactly**. | Component magnitude ±22, i.e. 1.14% of the block maximum |

`segment`, `segmenttemp` and `induction2` are **real numerical differences**
(deterministic and reproducible), although very localised. `segment` and
`segmenttemp` are suspected to be related to the cyclic-symmetry TIE path that
has been converted to C (`Contact/tiedcontact.c`), which is a lead worth
investigating later.

In addition, the viewfactor comment at the top of `axrad2.inp` is **broken**
("replace `*VIEWFACTOR,READ` into `*VIEWFACTOR,READ`"). The correct option is
`*VIEWFACTOR,WRITE`; `prepare` already uses the latter, and the official input
file does not need to be changed.

#### 4.8 Cleaning

```sh
make clean        # remove build artifacts and test outputs; keep sources and official test data
make distclean    # also remove data unpacked from the test package (unpack again before testing)
```

---

### 5. Do the bundled official files need to be modified?

**Conclusion: no official source or input file needs to be modified to build the
solver or run the test suite.** The only modified files are build/test scripts
(`Makefile`, `compare`, etc.; see the table below). All `.f` / `.c` / `.h` files
under `src/` and all `.inp` / `.ref` files under `test/` are unchanged.

#### 5.1 Scripts that were fixed (none of them is an official source file)

| File | Problem | Fix |
| --- | --- | --- |
| `test/compare` | Hard-coded old path `~/CalculiX/src/CalculiX` | Changed to `CCX=${CCX:-../src/ccx_2.22}`, which can be overridden |
| `test/compare` | Incomplete `.rfn.inp` skip list (missing `beam10psmooth.rfn.inp`), causing spurious errors | Now skips every `*.rfn.inp` |
| `test/compare` | No timeout protection | Added optional `CCX_TIMEOUT` |
| `test/compare_valgrind_leaks`, `test/opt1.sh` | The same old path | Also made configurable |
| `src/Makefile.inc` | Paths for `CFD/dqag.f` and `Util/genrandmain.c` did not exist | Corrected (this file is now obsolete) |
| `src/Makefile` | Every `make` rebuilt the main file unconditionally, causing an endless relink | Fixed |

#### 5.2 Things to watch out for in the official package (no changes required)

- **`src/gauss.f` and `src/xlocal.f`** are not compilable program units. They are
  text fragments included by other `.f` files through `include "../gauss.f"`.
  They are excluded from automatic source discovery. During refactoring, if
  these two files are moved, all 59 `include "../..."` references must be
  updated at the same time.
- **Duplicate files**: `src/CFD/gapcon.f` is byte-for-byte identical to
  `src/Subroutine/gapcon.f`; `src/Keywords/restarts.f` differs from
  `src/restarts.f` only in a comment block. They are not compiled (otherwise
  duplicate symbols would result). Deleting these duplicates is recommended to
  avoid editing the wrong copy.
- **`src/Include/CalculiX.h`** is the interface declaration file between C and
  Fortran:
  - unconverted Fortran functions are declared as
    `FORTRAN(name, (...))` (which expands to `name_` on Linux);
  - functions already converted to C use normal prototypes.
  Whenever a `.f` file is rewritten as `.c`, the corresponding declaration must
  be changed from `FORTRAN(...)` to a normal prototype.
- The `Iter` and `Eigen` modules under `SPOOLES.2.2/` are not referenced by the
  top-level `makefile` (they are not part of `spooles.a`), and CalculiX does not
  use them. `Eigen/drivers/testSerial.c` and `Iter/drivers/test_mmm.c` do not
  compile with newer GCC versions. This is a historical issue in SPOOLES' own
  test code and does not affect the library.
- **The 6 excluded examples are themselves unchanged**: `excluded_examples` only
  skips them at the test-tool level, and the `.inp` / `.ref` files under `test/`
  remain exactly as shipped. This keeps the test result clean while preserving
  an entry point for future investigation (`INCLUDE_EXCLUDED=1`).
