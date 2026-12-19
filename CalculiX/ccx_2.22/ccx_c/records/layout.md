# 阶段26源码目录结构与模块映射

## 重构性质

- 阶段26为纯结构重构：把原 `src/*.c` 按职责拆分为子目录和较小的源文件，并新增模块内部头文件。
- 不改变任何数值算法、输入解析行为、输出格式、错误消息语义、公开接口函数签名和测试结果；自建断言保持 21817 项、官方算例保持 20 个/46 项比较、阶段9集成检查保持 4 组。
- 原 `static` 函数若被拆分后的不同源文件调用，改为模块内部可见并在 `src/<模块>/<模块>_internal.h` 中声明；仅在单个源文件内使用的辅助函数仍保持 `static`。
- 原 `src/solid.c`、`src/shell.c` 的积分常量表移至模块数据源文件并通过内部头声明为 `extern const`；标量浮点常量仍以 `static const` 定义在内部头中，保证函数内静态局部初始化仍是常量表达式。
- 拆分后每个源文件只包含必要的模块内部头，不使用 `#include "xxx.c"` 拼接源文件，不复制函数实现。

## 目录结构

```text
src/
  core/       main.c、common.c
  input/      输入解析器核心、网格、材料、截面、载荷、接触、分析步和输出关键字解析
  model/      模型核心、材料参数、截面、载荷/振幅/约束、表面/接触/绑定
  elements/   单元类型表、桁架、实体、梁、壳、连接单元和梁截面几何
  materials/  线弹性材料、非线性材料（J2/蠕变）和超弹性
  contact/    接触几何投影、工作区构建、接触律/绑定装配和结果填充
  analysis/   线性静力、模态/屈曲、几何非线性、结构动力学
  output/     DAT/FRD/静态/动力/特征值结果输出
  solver/     SPOOLES 和 ARPACK 适配层
```

## 目录与源文件职责

### src/core（2 个源文件）

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `src/core/main.c` | 256 | 命令行入口、输入读取、分析调度和结果输出入口 |
| `src/core/common.c` | 124 | 数值字符串解析、通用辅助和错误处理 |

### src/input（9 个源文件、1 个内部头）

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `src/input/input.c` | 1171 | 解析器核心：关键字行解析、数据块调度、输入文件入口和最终状态校验 |
| `src/input/input_mesh.c` | 463 | 节点、单元、集合和标题数据块解析 |
| `src/input/input_material.c` | 840 | 材料及弹性、塑性、循环硬化、蠕变、超弹性、密度、膨胀数据块解析 |
| `src/input/input_section.c` | 690 | 实体/梁/壳截面、节点厚度、弹簧和阻尼器解析 |
| `src/input/input_load.c` | 1119 | 边界、振幅、集中力、温度、分布载荷、初始条件和约束解析 |
| `src/input/input_contact.c` | 714 | 表面、表面行为、摩擦、接触对、间隙、绑定和耦合解析 |
| `src/input/input_rigid.c` | 276 | `*RIGID BODY` 关键字解析、选项校验、节点集/单元集展开（三维实体/梁/壳）和刚性体模型接口调用 |
| `src/input/input_step.c` | 725 | 分析步及静力/动力/频率/屈曲/阻尼/预载控制解析 |
| `src/input/input_output.c` | 401 | 打印和文件输出请求解析 |
| `src/input/input_internal.h` | 253 | 输入解析器内部类型、宏和跨源文件解析函数声明 |

### src/model（7 个源文件、1 个内部头）

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `src/model/model.c` | 497 | 模型初始化/释放、节点/单元/材料查找、节点/单元/集合添加和动态数组扩展 |
| `src/model/model_material.c` | 1249 | 弹性（各向同性/温度相关）、塑性、循环硬化、蠕变、超弹性、密度和膨胀材料参数设置 |
| `src/model/model_elastic.c` | 331 | 阶段49新增：各向异性/正交各向异性弹性矩阵常数展开、对称正定校验、常值与温度相关数据点设置 |
| `src/model/model_section.c` | 888 | 实体/梁/壳截面、材料方向定义与截面方向引用、梁壳偏移、节点厚度、弹簧和阻尼器模型接口 |
| `src/model/model_load.c` | 770 | 振幅、约束、集中载荷、压力、重力、离心力和初始温度 |
| `src/model/model_contact.c` | 751 | 方程、表面、相互作用、表面行为、摩擦、接触对、间隙和绑定 |
| `src/model/model_rigid.c` | 436 | 刚性体记录保存、从节点自由度分类（平移/转动）校验、线性刚性体平移与转动多点约束方程生成 |
| `src/model/model_internal.h` | 23 | 模型模块内部跨源文件辅助函数声明 |

### src/elements（17 个源文件、3 个内部头）

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `src/elements/element.c` | 362 | T3D2 桁架几何、刚度、质量、几何刚度和轴向结果 |
| `src/elements/element_types.c` | 100 | 单元类型表和名称解析 |
| `src/elements/solid_geometry.c` | 1175 | 实体积分规则、沙漏模态、形状函数、几何初始化和位移-应变矩阵 |
| `src/elements/solid_stiffness.c` | 323 | 实体刚度、质量、几何刚度 |
| `src/elements/solid_loads.c` | 594 | 实体压力、体力、离心和热载荷 |
| `src/elements/solid_results.c` | 537 | 实体积分点结果和节点外推 |
| `src/elements/solid_data.c` | 278 | 实体积分规则和节点自然坐标常量表 |
| `src/elements/solid_internal.h` | 67 | 实体模块内部共享常量声明和函数声明 |
| `src/elements/beam.c` | 956 | 梁几何、局部/整体变换、刚度、质量、几何刚度和轴向结果 |
| `src/elements/beam_loads.c` | 386 | 梁分布载荷、重力、离心和热载荷 |
| `src/elements/beam_section.c` | 190 | RECT/CIRC/PIPE/BOX 梁截面几何性质 |
| `src/elements/beam_internal.h` | 24 | 梁模块内部函数声明 |
| `src/elements/shell.c` | 1209 | 壳积分规则、几何、偏移变换、刚度、质量、几何刚度和结果 |
| `src/elements/shell_loads.c` | 341 | 壳压力、重力、离心和热载荷 |
| `src/elements/shell_data.c` | 48 | 壳积分点常量表 |
| `src/elements/shell_internal.h` | 35 | 壳模块内部共享常量声明和函数声明 |
| `src/elements/connection.c` | 200 | 线性弹簧和阻尼器单元 |
| `src/elements/mass.c` | 160 | 点质量单元局部质量矩阵、重力载荷和离心载荷 |

### src/materials（4 个源文件）

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `src/materials/material.c` | 539 | 线弹性、温度相关材料解析和热应变 |
| `src/materials/material_nl.c` | 1234 | J2 塑性、循环硬化、Norton 蠕变、材料状态更新和 Neo-Hooke 切线 |
| `src/materials/material_plane_stress.c` | 315 | 平面应力面外应变标量求解、面内缩聚切线和公开平面应力材料更新接口 |
| `src/materials/hyperelastic.c` | 1037 | 超弹性参数校验、能量、应力、切线及 Ogden 特征分解 |

### src/contact（2 个源文件、1 个内部头）

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `src/contact/contact_geometry.c` | 939 | 接触面形函数、投影、候选点、参考几何、从节点面积和绑定缓存 |
| `src/contact/contact.c` | 829 | 接触工作区、压力-过盈律、接触/绑定装配、提交和结果填充 |
| `src/contact/contact_internal.h` | 22 | 接触模块内部函数声明 |

### src/analysis（14 个源文件、3 个内部头）

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `src/analysis/analysis.c` | 758 | 分析请求/结果生命周期、模型校验、活动自由度掩码、几何构造和单元材料解析 |
| `src/analysis/analysis_results.c` | 668 | 线性静力结果收集、求值和结果结构释放 |
| `src/analysis/analysis_static.c` | 1105 | 线性静力装配、约束消元、求解和预载路径 |
| `src/analysis/analysis_eigen.c` | 637 | 模态和屈曲特征值求解 |
| `src/analysis/analysis_internal.h` | 61 | 线性分析模块内部函数声明 |
| `src/analysis/nlgeom.c` | 1093 | 几何/材料/接触非线性静力工作区、增量循环、线搜索和收敛控制 |
| `src/analysis/nlgeom_assembly.c` | 785 | 非线性自由度展开、外载/残差/切线装配和稠密非对称求解 |
| `src/analysis/nlgeom_kinematics.c` | 706 | 旋转/坐标变换、单元缓存、温度材料解析和数值切线 |
| `src/analysis/nlgeom_solid.c` | 605 | 实体、桁架和连接单元非线性内力和切线 |
| `src/analysis/nlgeom_beam_shell.c` | 487 | 梁/壳共旋局部变形、内力和切线，单元非线性分派 |
| `src/analysis/nlgeom_results.c` | 442 | 非线性静力结果准备和单元结果收集 |
| `src/analysis/nlgeom_internal.h` | 163 | 非线性静力内部类型、宏和跨源文件函数声明 |
| `src/analysis/dynamics.c` | 770 | 动力分析入口、隐式 HHT-α 和显式中心差分时间循环 |
| `src/analysis/dynamics_system.c` | 1199 | 动力系统自由度映射、刚度/质量/阻尼装配和载荷分组 |
| `src/analysis/dynamics_state.c` | 764 | 动力初始状态、稳定步长、全局残差、快照和显式质量 |
| `src/analysis/dynamics_internal.h` | 100 | 动力分析内部类型和跨源文件函数声明 |

### src/output（4 个源文件、1 个内部头）

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `src/output/output.c` | 446 | 输出文件打开/关闭、`.sta`/`.cvg`、结果输出总入口和特征值输出入口 |
| `src/output/output_frd.c` | 708 | FRD 网格、静力/动力节点和单元结果块及特征值振型输出 |
| `src/output/output_dat.c` | 650 | DAT 位移、转角、温度、反力、应力、应变、PEEQ、接触和离心力块输出 |
| `src/output/output_dynamic.c` | 191 | 动力输出时间判断和 DAT 动力快照块输出 |
| `src/output/output_internal.h` | 30 | 输出模块内部函数声明 |

### src/solver（2 个源文件）

| 文件 | 行数 | 职责 |
| --- | --- | --- |
| `src/solver/solver_spooles.c` | 296 | SPOOLES 稀疏对称方程组适配 |
| `src/solver/solver_arpack.c` | 277 | ARPACK 对称广义特征值适配 |

## 内部头文件约定

- 每个内部头文件均有包含保护（如 `SOLID_INTERNAL_H`）和中文模块说明；内部头只被同一模块的源文件包含，不加入公共 `include/`。
- 拆分前为 `static`、拆分后被不同源文件调用的函数去掉 `static`，在内部头中给出与定义一致的声明；调用点不改变参数和语义。
- 公开接口仍在 `include/*.h` 中声明且签名不变；公开头文件未改动。
- 内部头声明的常量表在数据源文件中定义一次（`extern const`）；标量常量在内部头中保持 `static const` 定义。
- 模块内同名 `model_has_beam_offset` 在动力学模块改名为 `ccx_dynamics_model_has_beam_offset` 以避免与非线性模块外部可见符号冲突；其他跨文件辅助函数保留原名且经检查无全局冲突。

## 构建规则

- `Makefile` 的 `COMMON_SOURCES` 列出全部子目录源文件，主程序源为 `src/core/main.c`；对象文件按 `build/obj/<子目录>/<源文件名>.o` 生成。
- 编译规则为 `$(OBJ_DIR)/%.o: src/%.c`，配方内 `mkdir -p $(dir $@)` 自动创建子目录对象目录，并使用 `-MMD -MP` 生成依赖文件；`-include $(DEPENDENCIES)` 读取子目录 `.d` 文件和内部头依赖。
- `make clean` 删除 `build`、`ccx_c` 和 `tests/output`，不保留子目录对象残留。
- 测试程序源文件和 `tests/` 入口脚本未改动，仍通过 `make test` 构建并链接同一组库对象。

## 与阶段25及以前记录中的旧路径对应

| 旧路径（阶段25及以前） | 新路径 |
| --- | --- |
| `src/main.c`、`src/common.c` | `src/core/main.c`、`src/core/common.c` |
| `src/input.c` | `src/input/input*.c`（核心、网格、材料、截面、载荷、接触、分析步、输出） |
| `src/model.c` | `src/model/model.c`、`model_material.c`、`model_section.c`、`model_load.c`、`model_contact.c` |
| `src/solid.c` | `src/elements/solid_geometry.c`、`solid_stiffness.c`、`solid_loads.c`、`solid_results.c`、`solid_data.c` |
| `src/beam.c` | `src/elements/beam.c`、`beam_loads.c` |
| `src/shell.c` | `src/elements/shell.c`、`shell_loads.c`、`shell_data.c` |
| `src/element.c`、`src/element_types.c`、`src/connection.c`、`src/beam_section.c` | 原文件移入 `src/elements/` |
| `src/material.c`、`src/material_nl.c`、`src/hyperelastic.c` | 原文件移入 `src/materials/` |
| `src/contact.c` | `src/contact/contact.c`、`contact_geometry.c` |
| `src/analysis.c` | `src/analysis/analysis.c`、`analysis_results.c`、`analysis_static.c`、`analysis_eigen.c` |
| `src/nlgeom.c` | `src/analysis/nlgeom.c`、`nlgeom_assembly.c`、`nlgeom_kinematics.c`、`nlgeom_solid.c`、`nlgeom_beam_shell.c`、`nlgeom_results.c` |
| `src/dynamics.c` | `src/analysis/dynamics.c`、`dynamics_system.c`、`dynamics_state.c` |
| `src/output.c` | `src/output/output.c`、`output_frd.c`、`output_dat.c`、`output_dynamic.c` |
| `src/solver_spooles.c`、`src/solver_arpack.c` | `src/solver/solver_spooles.c`、`src/solver/solver_arpack.c` |

阶段1至阶段25的 `records/features.md`、`records/numeric_libraries.md` 等历史条目保留旧路径概念名，按上表对应到当前拆分文件；功能归属不变。

## 拆分前后规模对比

- 拆分前：`src/` 根目录 21 个源文件，最大 `input.c` 6209 行、`nlgeom.c` 4215 行、`model.c` 3744 行、`analysis.c` 3180 行。
- 拆分后：`src/` 下 9 个子目录，共 53 个 `.c` 文件、10 个内部 `.h` 文件；最大 `src/materials/material_nl.c` 1234 行，其次 `src/elements/shell.c` 1209 行、`src/analysis/dynamics_system.c` 1199 行、`src/elements/solid_geometry.c` 1175 行、`src/input/input.c` 1147 行、`src/input/input_load.c` 1119 行、`src/model/model_material.c` 1107 行、`src/analysis/analysis_static.c` 1105 行、`src/analysis/nlgeom.c` 1093 行、`src/materials/hyperelastic.c` 1037 行。
- 所有源文件均不超过 1500 行；单文件平均行数明显下降，模块边界按职责划分。

## 阶段27新增文件

- 阶段27在线性静力路径实现 `*RIGID BODY`，在阶段26目录结构中新增 `src/input/input_rigid.c` 和 `src/model/model_rigid.c`，并把二者加入 `Makefile` 的 `COMMON_SOURCES`；未改变模块边界、公开头文件位置或构建规则。
- 修改的已有源文件行数：`src/input/input.c` 1171 行、`src/model/model.c` 497 行、`src/analysis/analysis.c` 770 行、`src/analysis/analysis_static.c` 1112 行、`src/analysis/analysis_eigen.c` 642 行、`src/analysis/dynamics.c` 775 行、`src/analysis/nlgeom.c` 1098 行；其余模块保持不变。
- 阶段27后 `src/` 下共 55 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件仍不超过 1500 行，最大源文件仍为 `src/materials/material_nl.c` 1234 行。
- 新增测试比较脚本 `tests/compare_rigidbody_examples.py`（79 行），并在 `tests/run_official_solids.sh` 中接入官方 `beamprb` 逐节点位移比较；`tests/test_structures.c` 增加刚性体解析、方程、整体解析、温度/重力、链式方程和组合拒绝测试。

## 阶段26验证

```sh
make -C CalculiX/ccx_2.22/ccx_c clean
make -C CalculiX/ccx_2.22/ccx_c test
CC="cc -fsanitize=address,undefined -fno-omit-frame-pointer" CFLAGS="-O1 -g" make -C CalculiX/ccx_2.22/ccx_c clean test
make -C CalculiX/ccx_2.22/ccx_c clean
make -C CalculiX/ccx_2.22/ccx_c test
```

- 自建测试断言：`test_core` 389、`test_solids` 5796、`test_structures` 9888、`test_eigen` 1358、`test_nlgeom` 692、`test_material` 1476、`test_contact` 241、`test_dynamics` 295、`test_beam_section` 78、`test_hyperelastic` 1604，合计 21817 项，全部通过。
- 官方算例 20 个、46 项比较全部通过；阶段9集成检查 4 组全部通过。
- ASan/UBSan 完整 `make test` 通过；随后恢复普通干净构建并再次完整 `make test` 通过。
- 逐函数比对确认原函数实现文本除必要 `static` 去留和一处内部重命名外逐字一致，未改变数值算法或公开接口。

## 阶段30新增源文件

- 阶段30在 `src/materials/` 新增 `material_plane_stress.c`（315 行），实现平面应力条件下机械面外应变的标量 Newton+二分求解、`σzz=0` 处理、3x3 面内缩聚一致切线（含 `D_22` 过小时中心差分回退）和公开接口 `ccx_material_plane_stress_update`，并把该源文件加入 `Makefile` 的 `COMMON_SOURCES`；`src/materials/material_nl.c` 保持 1234 行（仅将随动/混合硬化回映二分容差由 `1e-14` 收紧到 `1e-16`），其他模块源文件位置不变。
- 阶段30后 `src/` 下共 56 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件仍不超过 1500 行，最大源文件仍为 `src/materials/material_nl.c` 1234 行。

## 阶段33源文件与模块变化

- 阶段33未新增源文件、内部头文件或测试程序；在 `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 中实现二维完全积分 StVK 几何非线性（新增 `nl_solid_2d_nlgeom_supported`、二维大变形运动学/B 矩阵/几何切线与积分点 Cauchy/Green-Lagrange 输出），在 `src/analysis/nlgeom.c` 的 `nl_validate_geometry` 中开放完全积分平面应变/轴对称二维实体的 `*STEP,NLGEOM` 线弹性并拒绝平面应力、二维减缩单元及与塑性/蠕变/超弹性/温度/接触/绑定的组合；`tests/test_nlgeom.c` 增加二维几何非线性测试。目录结构、Makefile 和公开头文件不变，仍为 56 个 `.c` 文件和 10 个内部 `.h` 文件。

## 阶段34源文件与模块变化

- 阶段34未新增源文件、内部头文件或测试程序，仍在阶段26目录结构下工作：`src/analysis/nlgeom_solid.c` 在 `nl_solid_internal` 中新增平面应力 StVK 局部辅助函数 `nl_solid_plane_stress_stvk`（由 `Szz=0` 求 Ezz 与 λz）和 `nl_solid_plane_stress_tangent`（面内切线缩聚），并把 `CPS3/CPS4/CPS6/CPS8` 加入 `nl_solid_2d_nlgeom_supported`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 错误消息同步列出平面应力完全积分类型。
- `tests/test_nlgeom.c` 新增平面应力 CPS 网格/块体辅助表和 4 个测试函数（`test_2d_nlgeom_plane_stress_types`、`test_2d_nlgeom_plane_stress_analytical`、`test_2d_nlgeom_plane_stress_loads_and_increments`、`test_2d_nlgeom_plane_stress_results_output`）并扩展拒绝、客观性、切线能量和几何错误测试；`tests/run_official_solids.sh` 在既有实体算例循环中加入 `ax6`；`tests/compare_solid_examples.py` 仅新增 `ax6` 按算例容差条目，既有算例容差与比较逻辑未改动。
- 目录结构、`Makefile` 和公开头文件不变，仍为 56 个 `.c` 文件和 10 个内部 `.h` 文件；未新增外部依赖或线程。

## 阶段37源文件与模块变化

- 阶段37未新增源文件、内部头文件或测试程序；仍在阶段26目录结构下工作，`src/` 下保持 56 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件不超过 1500 行。
- 修改 `include/material_nl.h`、`src/materials/material_nl.c`：新增超弹性应力只求值公开接口 `ccx_material_hyperelastic_stress`，供二维平面应力厚度伸长标量求根重复调用。
- 修改 `src/analysis/nlgeom_solid.c`：新增 `nl_solid_2d_hyperelastic_supported`、局部 `nl_solid_hyperelastic_szz`、`nl_solid_plane_stress_hyperelastic_solve`，在 `nl_solid_internal` 二维大变形分支中接入平面应变/轴对称/平面应力超弹性路径、平面应力切线缩聚和类型/材料组合校验；复用既有 `nl_solid_plane_stress_tangent`、B 矩阵、积分测度和结果输出。
- 修改 `src/analysis/nlgeom.c`：新增 `model_has_plastic_or_creep` 辅助，`nl_validate_geometry` 对二维 NLGEOM 超弹性开放完全积分类型，仍拒绝二维减缩超弹性、二维超弹性与塑性/蠕变材料共存、温度、接触/绑定组合；`src/analysis/nlgeom_internal.h` 增加 `nl_solid_2d_hyperelastic_supported` 声明。
- 修改 `tests/test_nlgeom.c`：新增阶段37超弹性解析参考、单单元缓存/等效模量/切线能量辅助和 12 个测试函数，更新 `test_2d_nlgeom_rejections` 中减缩与材料/温度组合消息；`test_nlgeom` 增至 4250 项检查。
- 阶段37未改动 `Makefile`、公开头文件位置、旧 `src/`、旧 `test/` 或其他模块源文件；三维/非实体原有超弹性路径和既有拆分布局不变。

## 阶段39源文件与模块变化

- 阶段39未新增源文件、内部头文件或测试程序，仍在阶段26目录结构下工作，`src/` 下保持 56 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件不超过 1500 行。
- 修改 `src/input/input_rigid.c`：新增文件内静态函数 `rigid_body_expand_elset`（带中文函数注释），`handle_rigid_body` 支持 `NSET`/`ELSET` 二选一、三维实体单元类型校验、节点去重与 REF/ROT 跳过。
- 修改 `include/model.h` 与 `src/model/model_rigid.c` 的注释说明（不改变公开接口签名或结构布局）；修改 `src/input/input.c`、`src/analysis/analysis.c`、`src/analysis/analysis_static.c`、`src/analysis/analysis_eigen.c`、`src/analysis/dynamics.c` 的刚性体路径校验/入口，其中 `analysis_eigen.c` 新增屈曲零对角几何刚度正则化逻辑（无新函数）。
- 修改 `tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_dynamics.c` 增加阶段39测试；`Makefile` 与构建规则不变。

## 阶段41源文件与模块变化

- 阶段41未新增源文件、内部头文件或测试程序，仍在阶段26目录结构下工作，`src/` 下保持 56 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件不超过 1500 行。
- 修改 `include/contact.h`、`include/analysis.h`：新增接触投影/状态局部切向基与局部分量字段，以及 `CcxAnalysisSpec` 接触文件/打印请求字段。
- 修改 `src/contact/contact_geometry.c`：新增局部 `contact_tangent_basis`，`contact_project_surface` 填充投影点局部切向基。
- 修改 `src/contact/contact.c`：`contact_evaluate_node_law` 保存局部切向基并计算 `local_traction`/`local_relative`，`ccx_contact_fill_result` 复制到结果状态。
- 修改 `src/input/input_output.c`、`src/input/input_internal.h`、`src/input/input.c`、`src/input/input_step.c` 与 `src/analysis/analysis.c`：解析、校验、步复位和默认值 `*CONTACT FILE`/`*CONTACT PRINT`。
- 修改 `src/output/output_frd.c` 与 `src/output/output_dat.c`：新增 `write_frd_contact`、`contact_print_selected`/`write_dat_contact_print`，接入既有最终静力结果输出路径。
- 修改 `tests/test_contact.c`：新增接触输出解析/查找辅助和 4 个测试函数并扩展投影/摩擦测试；`Makefile` 与构建规则不变。

## 阶段44源文件与模块变化

- 阶段44未新增源文件、内部头文件或测试程序，仍在阶段26目录结构下工作，`src/` 下保持 56 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件不超过 1500 行。
- 修改 `src/input/input_rigid.c`（`rigid_body_expand_elset` 允许三维实体、梁、壳混合 ELSET，276 行）、`src/model/model_rigid.c`（新增局部 `rigid_body_node_dof_mask`，梁/壳转动方程生成与校验，436 行）、`include/model.h`（仅更新刚性体记录注释）和 `tests/test_core.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_dynamics.c`；未改动分析求解源文件、`Makefile` 或公开接口签名。

## 阶段45源文件与模块变化

- 阶段45未新增源文件、内部头文件或测试程序，仍在阶段26目录结构下工作，`src/` 下保持 56 个 `.c` 文件和 10 个内部 `.h` 文件，`Makefile` 与构建规则不变；当前最长源文件为 `src/materials/material_nl.c` 1292 行，全部 `.c` 文件仍不超过 1500 行。
- 修改 `include/hyperelastic.h` 与 `include/model.h`：新增泡沫超弹性模型枚举、参数数组和材料记录字段，声明 `ccx_model_set_hyperfoam`；修改 `src/materials/hyperelastic.c`（1287 行，新增泡沫校验、β/体积项极限、主伸长特征分解、能量与应力）、`src/materials/material_nl.c`（1292 行，模型 8 参数分派和非线性判据）、`src/elements/solid_geometry.c`（1183 行，沙漏剪切模量模型 8 回退）、`src/model/model_material.c`（1217 行，`ccx_model_set_hyperfoam` 参数存储/校验）。
- 修改 `src/input/input_internal.h`（`BLOCK_HYPERFOAM` 与跨行状态/声明）、`src/input/input_material.c`（1006 行，`handle_hyperfoam`/`parse_hyperfoam_data`）、`src/input/input.c`（1246 行，关键字/数据行分派、块结束、材料上下文和 `*STEP` 前校验）及 `src/analysis/analysis.c`、`src/analysis/nlgeom.c`、`src/analysis/dynamics.c`、`src/materials/material_plane_stress.c`、`src/model/model_section.c` 的相关错误消息补充 `*HYPERFOAM`。
- 修改 `tests/test_hyperelastic.c`（1217 行）、`tests/test_material.c`（9902 行）、`tests/test_nlgeom.c`（11212 行）和 `tests/run_official_solids.sh`；新增官方 `beamhf` 自动比较，未新增比较脚本或外部依赖。


## 阶段46源文件与模块变化

- 阶段46未新增源文件、内部头文件或测试程序，仍在阶段26目录结构下工作，`src/` 下保持 56 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件仍不超过 1500 行；当前最长源文件为 `src/input/input.c` 1322 行，其次 `src/analysis/nlgeom_solid.c` 1315 行、`src/materials/material_nl.c` 1292 行、`src/materials/hyperelastic.c` 1287 行。
- 修改 `src/input/input_internal.h`（`kinematic_dofs[6]` 注释与数组宽度，269 行）、`src/input/input_load.c`（`parse_kinematic_data` 自由度 1～6 和重复范围检查、`handle_kinematic` 清零 6 项，1124 行）、`src/input/input.c`（新增局部 `kinematic_node_has_rotation`，在 `BLOCK_KINEMATIC` 结束校验梁/壳转动自由度支持并生成转动方程 `θ_j(node)-θ_j(ref)=0`，平移方程保持既有形式，1322 行）。
- 修改 `tests/test_core.c`（新增 `test_kinematic_rotational_parser`，2449 行）、`tests/test_structures.c`（新增 `kinematic_result_max_difference`、`test_kinematic_rotational_input_and_equations`、`test_kinematic_rotational_overall`，8117 行）、`tests/test_eigen.c`（新增 `test_kinematic_rotational_eigen`，3603 行）、`tests/test_dynamics.c`（新增 `kinematic_dynamic_result_difference`、`kinematic_dynamic_result_scale`、`test_kinematic_rotational_dynamics`，4171 行）和 `tests/test_nlgeom.c`（新增 `nl_kinematic_result_difference`、`nl_kinematic_result_scale`、`test_kinematic_rotational_nonlinear`，11426 行）；未改动 `Makefile`、公开头文件位置、旧 `src/`/`test/` 或其他模块。
- 全部新增局部辅助/测试函数均有中文注释；未引入新依赖、线程或外部数值库。


## 阶段47源文件与模块变化

- 阶段47在阶段26目录结构中新增点质量模块：`include/mass.h`（公开头文件，声明 3 个点质量接口）和 `src/elements/mass.c`（160 行，加入 `Makefile` 的 `COMMON_SOURCES`）。`src/` 下现有 57 个 `.c` 文件和 10 个内部 `.h` 文件，全部 `.c` 文件仍不超过 1500 行；当前最长源文件为 `src/input/input.c` 1351 行，其次 `src/analysis/dynamics_system.c` 1301 行、`src/analysis/nlgeom_solid.c` 1315 行、`src/materials/material_nl.c` 1292 行、`src/materials/hyperelastic.c` 1287 行。
- 修改 `include/element_types.h`（新增 `CCX_ELEMENT_MASS`、`CCX_CATEGORY_MASS`）、`src/elements/element_types.c`（`MASS` 类型表项：单节点、3 平移自由度、0 积分点、0 载荷面）、`include/model.h`（`CcxElement` 新增 `mass_defined`/`mass_value` 与 `ccx_model_set_mass` 声明）、`src/model/model.c`（字段初始化）、`src/model/model_section.c`（690 行，新增 `ccx_model_set_mass` 先校验后写入）。
- 修改 `src/input/input_internal.h`（`BLOCK_MASS`、`mass_completed` 状态、`parse_mass_data`/`handle_mass` 声明）、`src/input/input_section.c`（747 行，新增 `parse_mass_data`/`handle_mass`；`*SOLID SECTION` 对 MASS 集合报错）、`src/input/input.c`（1351 行，关键字/数据行分派、块结束校验、MASS 缺少 *MASS 校验）。
- 修改 `src/model/model_load.c`（GRAV/CENTRIF 允许 MASS 且不要求截面/密度，离心轴限制由分析校验按节点几何类别施加）、`src/model/model_rigid.c`（MASS 节点按平移自由度处理）、`src/analysis/analysis.c`（894 行，新增 `mass_node_geometry_class`，模型校验、GRAV/CENTRIF 合法性、MASS 活动自由度掩码）、`src/analysis/analysis_static.c`（1135 行，MASS 零刚度、GRAV/CENTRIF 载荷装配、非活跃分量清零、温度跳过、结果跳过）、`src/analysis/analysis_eigen.c`（MASS 质量装配并跳过刚度/几何刚度）、`src/analysis/analysis_results.c`（跳过 MASS 结果）、`src/analysis/dynamics_system.c`（1301 行，MASS 局部矩阵/载荷与动力载荷装配）、`src/analysis/nlgeom.c`（非线性静力明确拒绝 MASS）、`src/output/output_frd.c`（MASS 不写 FRD 几何单元）、`src/analysis/analysis_internal.h`/`dynamics_internal.h`（包含 `mass.h`）。
- 修改 `tests/test_core.c`（新增 `test_mass_parser`，2644 行）、`tests/test_solids.c`（新增 `test_mass_solid_input`，4062 行）、`tests/test_structures.c`（新增 `test_mass_static_overall`，8382 行）、`tests/test_eigen.c`（新增 `test_mass_eigen`，3728 行）、`tests/test_dynamics.c`（新增 `test_mass_dynamics`，4342 行）；修改 `tests/run_official_solids.sh`（加入 mass1/mass3）、`tests/run_official_eigen.sh`（加入 mass2）、`tests/compare_solid_examples.py`（新增 mass3 容差条目）、`tests/compare_stage4_examples.py`（新增 mass2 分支）。未修改旧 `src/`、旧 `test/` 或 `.keys/`。


## 阶段48源文件与模块变化

- 阶段48未新增源文件、内部头文件或测试程序，仍在阶段26目录结构下工作，`src/` 下保持 57 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件仍不超过 1500 行；当前最长源文件为 `src/input/input.c` 1419 行，其次 `src/model/model_material.c` 1394 行、`src/analysis/nlgeom_solid.c` 1315 行、`src/analysis/dynamics_system.c` 1301 行、`src/materials/material_nl.c` 1292 行。
- 修改 `include/model.h`（新增 `CcxElasticType`、`CcxMaterial.elastic_type/elastic_matrix[36]` 和两个各向异性材料设置声明，731 行）、`include/material.h`（新增 `ccx_elastic_matrix_validate` 与 `ccx_material_is_anisotropic_elastic` 声明，64 行）。
- 修改 `src/model/model_material.c`（1394 行，新增共享 `model_set_elastic_matrix`、`ccx_model_set_elastic_anisotropic`、`ccx_model_set_elastic_orthotropic`，并在塑性/蠕变/热膨胀设置接口加入各向异性组合拒绝）、`src/materials/material.c`（666 行，新增各向异性判别/矩阵校验，各向异性矩阵查询、各向同性参数接口、轴向和热应变路径拒绝）、`src/elements/solid_geometry.c`（1205 行，`solid_material_matrix` 各向异性三维限制，`solid_hourglass_shear_modulus` 各向异性等效剪切均值）。
- 修改 `src/input/input_internal.h`（277 行，新增各向异性解析累计状态）、`src/input/input_material.c`（1112 行，`*ELASTIC` 各向异性/正交各向异性解析与组合拒绝）、`src/input/input.c`（1419 行，`BLOCK_ELASTIC` 数据完整性、解析末材料/温度/初始温度/接触绑定/非三维实体校验）。
- 修改 `src/analysis/analysis.c`（932 行，模型校验中各向异性温度/初始温度/接触绑定/非三维实体拒绝，后续校验/装配调用不变）和 `src/analysis/nlgeom.c`（1186 行，`nl_validate_geometry` 拒绝各向异性与几何/材料非线性/接触绑定静力组合）。
- 修改 `tests/test_core.c`（2912 行，新增 `test_anisotropic_elastic_parser`）、`tests/test_solids.c`（4637 行，新增楔形坐标表、`create_anisotropic_test_geometry` 及四个测试函数）、`tests/test_material.c`（10158 行，新增 `test_anisotropic_elastic_materials`）、`tests/test_eigen.c`（3886 行，新增 `test_anisotropic_eigen`）、`tests/test_dynamics.c`（4531 行，新增 `dynamic_disp_difference`、`test_anisotropic_dynamics`）；修改 `tests/run_official_solids.sh`（实体循环加入 `aniso`），未修改 `tests/compare_solid_examples.py`、`Makefile`、旧 `src/`、旧 `test/` 或其他文件。
- 全部新增函数均有中文注释；未引入新依赖、线程或外部数值库。


## 阶段49新增源文件与模块变化

- 阶段49在阶段26目录结构中新增 `src/model/model_elastic.c`（331 行），用于保存各向异性/正交各向异性 6x6 弹性矩阵组装、对称正定校验、常值设置以及温度相关数据点追加接口；该文件加入 `Makefile` 的 `COMMON_SOURCES`。`src/model/model_material.c` 相应移除该部分实现（1394→1249 行），保持 `*ELASTIC` 各向同性/温度相关、塑性、蠕变、超弹性、密度和膨胀设置。`src/` 下现有 58 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件仍不超过 1500 行；当前最长源文件为 `src/input/input.c` 1450 行，其次 `src/analysis/dynamics_system.c` 1316 行、`src/analysis/nlgeom_solid.c` 1315 行、`src/materials/material_nl.c` 1292 行、`src/materials/hyperelastic.c` 1287 行。
- 阶段49未新增内部头文件或测试程序。修改 `include/model.h`（新增 `CcxOrientation`、`CcxElasticMatrixPoint`、模型方向数组、材料温度矩阵数据点、截面方向索引及相关接口，781 行）、`include/material.h`（85 行，新增方向矩阵旋转与温度矩阵查询声明）、`include/element.h`（152 行，几何方向字段和设置接口）。
- 修改 `src/model/model.c`（521 行，释放方向数组和温度矩阵数据点、新增方向查找）、`src/model/model_section.c`（888 行，新增矩形方向构造/校验和带方向截面创建）、`src/model/model_elastic.c`（新增）。
- 修改 `src/materials/material.c`（861 行，新增四阶张量方向旋转、温度相关矩阵插值，修正各向异性温度解析副本和温度矩阵查询）、`src/elements/solid_geometry.c`（1266 行，几何方向设置、各向异性矩阵旋转应用、沙漏旋转矩阵）、`src/input/input_internal.h`（290 行，方向块与状态、温度数据解析状态和声明）、`src/input/input_section.c`（879 行，`*ORIENTATION` 解析、`*SOLID SECTION,ORIENTATION` 引用）、`src/input/input_material.c`（1184 行，各向异性/正交弹性温度列与多温度点解析）、`src/input/input.c`（1450 行，方向块/关键字分派、块结束、方向截面路径、各向异性初始温度校验解除）。
- 修改 `src/analysis/analysis.c`（937 行，实体几何应用截面方向并解除各向异性非零初始温度拒绝）、`src/analysis/dynamics_system.c`（1316 行，动力实体几何应用截面方向）。
- 修改 `tests/test_core.c`、`tests/test_solids.c`、`tests/test_material.c`、`tests/test_eigen.c`、`tests/test_dynamics.c` 增加阶段49解析、方向变换、温度数据、静力/模态/动力测试；修改 `tests/run_official_solids.sh` 加入 `beampo1/2/3`，`tests/compare_solid_examples.py` 增加局部应力行尾方向标签解析和局部参考应力到整体坐标旋转比较；未修改旧 `src/`、旧 `test/` 或其他仓库文件。
- 全部新增函数均有中文注释；未引入新依赖、线程或外部数值库（仅既有 SPOOLES/ARPACK）。


## 阶段50分布方向与 `beampo4/5/6` 比较的源文件与模块变化

- 阶段50未新增源文件、内部头文件或测试程序，仍在阶段26目录结构下工作，`src/` 下保持 58 个 `.c` 文件和 10 个内部 `.h` 文件，全部 `.c` 文件仍不超过 1500 行；当前最长源文件为 `src/input/input.c` 1494 行，其次 `src/analysis/dynamics_system.c` 1315 行、`src/model/model_section.c` 1277 行、`src/input/input_section.c` 1143 行、`src/output/output_dat.c` 1109 行。
- 修改 `include/model.h`（835 行）：新增 `CcxDistributionEntry`、`CcxDistribution`（含 `referenced` 标记）、`CcxModel.distributions/count/capacity`、`CcxOrientation.distribution_index`，以及分布创建/默认/覆盖/校验/分布方向引用/逐单元方向查询接口声明。
- 修改 `src/model/model.c`（542 行）：新增 `ccx_model_find_distribution`，模型释放时释放分布覆盖数组和分布数组。
- 修改 `src/model/model_section.c`（1277 行）：抽取共享静态辅助 `orientation_build_axes` 并让 `ccx_model_add_orientation` 复用；新增 `ccx_model_add_distribution`、`ccx_model_add_distribution_default`、`ccx_model_add_distribution_override`、`ccx_model_validate_distributions`、`ccx_model_add_orientation_distribution`、`ccx_model_orientation_axes_for_element`；`ccx_model_add_orientation` 设置 `distribution_index=-1`。
- 修改 `src/input/input_internal.h`（315 行）：新增 `BLOCK_DISTRIBUTION`、`CcxPendingSection`、分布/方向引用/延迟截面解析状态字段与 `parse_distribution_data`/`handle_distribution`/`resolve_pending_sections` 声明。
- 修改 `src/input/input_section.c`（1143 行）：新增 `parse_distribution_data`、`handle_distribution`、`append_pending_section`、`resolve_pending_sections`；`parse_orientation_data` 支持单分布名称引用；`handle_orientation` 复位分布引用状态；`handle_solid_section` 对尚未定义的单元集记录延迟截面。
- 修改 `src/input/input.c`（1494 行）：新增分布块结束校验、`*DISTRIBUTION` 关键字/数据行分派、方向块分布引用创建、解析末分布校验，在读完全部输入后解析延迟截面；解析入口初始化 `active_distribution` 并释放延迟截面数组。
- 修改 `include/analysis.h`（269 行）新增 `el_print_coord`；`src/input/input_output.c`（623 行）的 `parse_el_print_data` 支持 `COORD`；`src/output/output_dat.c`（1109 行）新增 `write_dat_coordinates` 并接入静态/非线性最终 `.dat` 写出与步长头条件；`src/output/output_dynamic.c`（200 行）在每个动力快照写出 `COORD`；`src/output/output_internal.h`（38 行）新增声明；`src/analysis/dynamics_state.c`（785 行）的 `dyn_output_stride` 纳入 `el_print_coord`；`src/analysis/analysis_eigen.c`（769 行）的模态/屈曲输出拒绝列表加入 `COORD`。
- 修改 `src/analysis/analysis.c`（936 行）的 `build_solid_geometry` 与 `src/analysis/dynamics_system.c`（1315 行）的 `dyn_build_solid_geometry`：由直接读取 `model->orientations[].axes` 改为按单元调用 `ccx_model_orientation_axes_for_element` 取得有效方向。
- 修改 `tests/test_core.c`（3590 行，新增 `test_distribution_parser`、`test_coord_output`）、`tests/test_solids.c`（5564 行，新增 `distribution_result_difference`、`test_distribution_static_inputs`、`test_distribution_all_solid_types`）、`tests/test_eigen.c`（4070 行，新增 `test_distribution_eigen`）、`tests/test_dynamics.c`（4729 行，新增 `test_distribution_dynamics`）；修改 `tests/run_official_solids.sh` 实体循环加入 `beampo4`/`beampo5`/`beampo6`，未修改 `tests/compare_solid_examples.py`、`Makefile`、旧 `src/`、旧 `test/` 或其他文件。
- 全部新增函数均有中文注释；未引入新依赖、线程或外部数值库（仅既有 SPOOLES/ARPACK）。

## 阶段51源文件与模块变化

- 阶段51未新增源文件、内部头文件或测试程序，仍在阶段26目录结构下工作；`src/` 下保持 58 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件仍不超过 1500 行；当前最长源文件为 `src/input/input.c` 1492 行，其次 `src/model/model_section.c` 1277 行、`src/elements/solid_geometry.c` 1266 行、`src/model/model_material.c` 1249 行、`src/input/input_material.c` 1248 行。
- 修改 `include/model.h`（846 行）：`CcxElasticType` 新增 `CCX_ELASTIC_ENGINEERING`，材料弹性矩阵/温度点注释补充工程常数，声明 `ccx_model_set_elastic_engineering`/`ccx_model_add_elastic_engineering_point`。
- 修改 `src/model/model_elastic.c`（490 行）：新增 `model_engineering_matrix`（工程常数校验、柔度求逆等价转换、正定校验）以及 `ccx_model_set_elastic_engineering`/`ccx_model_add_elastic_engineering_point`；错误信息补充工程常数。
- 修改 `src/input/input_internal.h`（316 行）：`elastic_type`/`elastic_required`/`elastic_pending` 注释补充工程常数，声明 `input_elastic_type_name`。修改 `src/input/input_material.c`（1248 行）：新增 `input_elastic_type_name`、`elastic_store_constants`、`elastic_store_point`；`handle_elastic` 接受 `ENGINEERING CONSTANTS`/`ENGINEERINGCONSTANTS` 并设 9 常数需求；`parse_elastic_data` 使用统一分派，错误信息补充工程常数。修改 `src/input/input.c`（1492 行）：`BLOCK_ELASTIC` 结束校验使用 `input_elastic_type_name`。
- 修改 `src/materials/material.c`（861 行）、`src/analysis/analysis.c`（936 行）、`src/analysis/nlgeom.c`（1186 行）、`src/elements/solid_geometry.c`（1266 行）、`src/model/model_material.c`（1249 行）、`include/material.h`（85 行）：仅统一各向异性/正交各向异性/工程常数错误信息与注释，未改变数值路径。
- 修改 `tests/test_core.c`（3937 行，新增 `test_engineering_constants_parser` 并移除旧未支持断言）、`tests/test_solids.c`（5971 行，新增 `build_engineering_probe_material`、`test_engineering_static_inputs`、`test_engineering_all_solid_types`）、`tests/test_material.c`（10743 行，新增 `test_engineering_constants_materials`）、`tests/test_eigen.c`（4235 行，新增 `test_engineering_eigen`）、`tests/test_dynamics.c`（4892 行，新增 `test_engineering_dynamics`）；未修改 `Makefile`、官方脚本/比较脚本、旧 `src/`、旧 `test/` 或其他仓库文件。
- 全部新增/修改函数均有中文注释；未引入新依赖、线程或外部数值库（仅既有 SPOOLES/ARPACK）。

## 阶段52测试源目录拆分

### 重构性质

- 阶段52为纯结构重构：把 `tests/test_<name>.c` 按测试主题拆到 `tests/<name>/` 子目录，不改变任何测试逻辑、输入/预期值、断言检查项和数量、失败消息语义、测试程序命令行参数、输出字符串、临时文件路径或 `make test` 执行顺序。
- 自建断言保持 37079 项，各测试程序计数不变（`test_core` 851、`test_solids` 6341、`test_structures` 11693、`test_eigen` 1761、`test_nlgeom` 6351、`test_material` 6166、`test_contact` 493、`test_dynamics` 834、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 33 个、脚本实际 PASS 比较 64 项（`make test` 总 PASS 行 68，含阶段9集成检查 4 行）不变。
- 拆分前逐函数比对确认每个原函数的函数体文本仍逐字一致；仅去除跨源文件函数的 `static`、为新增入口补充中文函数注释、把共享字符串常量改为头文件宏，并集中声明/定义共享数据。未复制测试函数实现，未使用 `#include "xxx.c"`。
- `test_beam_section.c` 与 `test_hyperelastic.c` 移入对应子目录并保持单文件；其余 8 个测试程序拆分。

### 目录结构

```text
tests/
  core/          test_core 源码（内部共享头、支持源、4 个主题测试源、入口源）
  solids/        test_solids 源码（1 个共享头、支持源、6 个主题测试源、入口源）
  structures/    test_structures 源码（1 个共享头、支持源、9 个主题测试源、入口源）
  eigen/         test_eigen 源码（1 个共享头、支持源、4 个主题测试源、入口源）
  nlgeom/        test_nlgeom 源码（1 个共享头、支持源、辅助源、10 个主题测试源、入口源）
  material/      test_material 源码（1 个共享头、支持源、辅助源、10 个主题测试源、入口源）
  contact/       test_contact 源码（1 个共享头、支持源、3 个主题测试源、入口源）
  dynamics/      test_dynamics 源码（1 个共享头、支持源、5 个主题测试源、入口源）
  beam_section/  test_beam_section 单文件源码
  hyperelastic/  test_hyperelastic 单文件源码
```

### 目录与文件职责

| 目录 | 文件 | 职责 |
| --- | --- | --- |
| `tests/core/` | `test_core_common.h` | 包含头文件、`CHECK`/`REQUIRE` 宏、共享计数/工作目录/数据声明和全部函数原型 |
| | `test_core_support.c` | 全局计数与工作目录定义、共享常量定义、输入写入/文件查找/解析求解辅助函数 |
| | `test_core_truss_input.c` | 桁架模块与基础输入解析测试（桁架、单杆、两杆、节点厚度、壳偏移、DSLOAD、输入错误） |
| | `test_core_centrifugal_output.c` | 离心/输出及基础系统测试（离心解析与 DAT、悬空自由度、奇异系统、输出分量、ROT/NT 输出） |
| | `test_core_parsers.c` | 梁偏移、刚性体转动、运动耦合转动、点质量、各向异性解析测试 |
| | `test_core_advanced_parsers.c` | 工程常数、方向/各向异性温度、分布方向解析和元件坐标输出测试 |
| | `test_core_spring_nonlinear.c` | 非线性弹簧解析/曲线/错误边界测试 |
| | `test_core_empty_print_zero_free.c` | 模态/屈曲空打印块解析边界与弹簧活动自由度掩码测试 |
| | `test_core_main.c` | 原 `main` 入口，测试调用顺序与输出不变 |
| `tests/solids/` | `test_solids_common.h` | 共享头（宏、计数、实体类型/坐标常量 extern 声明、支持函数和测试函数原型） |
| | `test_solids_support.c` | 全局计数/工作目录、单元类型与节点坐标常量定义、几何/载荷/解析辅助函数 |
| | `test_solids_axisym.c` | 轴对称实体类型、块体刚度、热/压力输入、离心和错误测试 |
| | `test_solids_elements.c` | 形状函数、刚体、常应变、压力/体力合力、离心、热膨胀、外推和 C3D20R 测试 |
| | `test_solids_inputs.c` | C3D8 压力/重力/温度、DLOAD、减缩沙漏与静力输入、温度相关材料测试 |
| | `test_solids_axisym_reduced.c` | 轴对称减缩沙漏/外推、截面/指定位移、积分点载荷、点质量输入测试 |
| | `test_solids_anisotropic_orientation.c` | 各向异性单元/结果/载荷/静力输入和方向测试 |
| | `test_solids_distribution_engineering.c` | 分布方向静力测试与工程常数静力测试 |
| | `test_solids_main.c` | 原 `main` 入口 |
| `tests/structures/` | `test_structures_common.h` | 共享头（宏、计数、共享坐标常量声明、辅助函数和测试函数原型） |
| | `test_structures_support.c` | 计数/工作目录/坐标常量定义、输入解析、壳/梁偏移和刚性体/运动耦合辅助函数 |
| | `test_structures_modules.c` | 楔形/梁/壳模块、梁/连接/约束/壳求解、楔形错误和梁截面测试 |
| | `test_structures_thermal.c` | 热/温度相关结构、离心结构测试 |
| | `test_structures_nodal_thickness.c` | 节点厚度壳模块/解析/整体与 DSLOAD 结构测试 |
| | `test_structures_shell_offset_modules.c` | 壳偏移模块与可变壳偏移模块测试 |
| | `test_structures_shell_offset_overall.c` | 壳偏移整体与可变壳偏移整体测试 |
| | `test_structures_beam_offset.c` | 梁偏移模块/整体及 PIPE/BOX 偏移整体测试 |
| | `test_structures_rigid_input.c` | 刚性体输入/方程、ELSET 和梁壳转动输入测试 |
| | `test_structures_rigid_overall.c` | 刚性体整体与梁壳转动整体测试 |
| | `test_structures_kinematic_mass.c` | 运动耦合转动输入/整体与点质量静力整体测试 |
| | `test_structures_spring_nonlinear.c` | 非线性弹簧路径拒绝测试 |
| | `test_structures_zero_free.c` | 全固定零自由方程线性静力弹簧/实体解析测试 |
| | `test_structures_main.c` | 原 `main` 入口 |
| `tests/eigen/` | `test_eigen_common.h` | 共享头（宏、计数、辅助函数/测试函数原型） |
| | `test_eigen_support.c` | 计数/工作目录、解析/运行和输出文本辅助函数 |
| | `test_eigen_basic.c` | 单元矩阵、桁架/梁/DSLOAD 模态、温度相关、错误和刚性体模态测试 |
| | `test_eigen_output.c` | 模态文本解析、数值输出和输出块测试 |
| | `test_eigen_geometry.c` | 轴对称减缩、节点厚度、壳/梁偏移、点质量、分布方向和工程常数特征值测试 |
| | `test_eigen_rotational_anisotropic.c` | 刚性体转动、运动耦合转动、各向异性和方向各向异性特征值测试 |
| | `test_eigen_spring_nonlinear.c` | 非线性弹簧模态/屈曲拒绝测试 |
| | `test_eigen_stage56.c` | 模态/屈曲空打印输出、零自由方程拒绝与预载 DAT 输出测试 |
| | `test_eigen_main.c` | 原 `main` 入口 |
| `tests/nlgeom/` | `test_nlgeom_common.h` | 共享头（宏、计数、共享常量/数组 extern 声明、函数原型） |
| | `test_nlgeom_support.c` | 计数/工作目录、共享数据与文本/解析/构造辅助函数 |
| | `test_nlgeom_helpers.c` | 非线性解析、截面/沙漏/切线/超弹性参考与输入构造辅助函数 |
| | `test_nlgeom_basic.c` | 非线性解析、桁架/梁/实体/壳/弹簧、拒绝、错误和指定位移测试 |
| | `test_nlgeom_temperature.c` | 温度载荷/温度相关、MPC、离心、DSLOAD 和温度/转角输出测试 |
| | `test_nlgeom_nonsolid_temperature.c` | 非实体温度载荷/直接步/一致性/刚度/错误测试 |
| | `test_nlgeom_2d.c` | 二维完全积分类型、平面应力类型、拒绝、解析解和客观性测试 |
| | `test_nlgeom_2d_loads.c` | 二维切线能量、载荷/增量、结果输出、厚壁圆柱、MPC 和几何错误测试 |
| | `test_nlgeom_2d_reduced.c` | 二维减缩积分非线性类型、沙漏、解析、载荷、圆柱和输出测试 |
| | `test_nlgeom_2d_hyperelastic.c` | 二维超弹性类型、模型、三维一致性、解析解、客观性和切线测试 |
| | `test_nlgeom_2d_hyperelastic_cases.c` | 二维超弹性大变形、载荷、输出、拒绝，以及泡沫实体和运动耦合非线性测试 |
| | `test_nlgeom_2d_reduced_hyperelastic.c` | 二维减缩超弹性类型、模型、均匀一致性和沙漏测试 |
| | `test_nlgeom_2d_reduced_hyperelastic_analytical.c` | 二维减缩超弹性解析、载荷、输出、拒绝和圆柱测试 |
| | `test_nlgeom_spring_nonlinear.c` | 非线性弹簧内部力/整体求解/增量/路径测试 |
| | `test_nlgeom_zero_free.c` | 全固定零自由方程弹簧/实体/材料/接触非线性静力测试 |
| | `test_nlgeom_main.c` | 原 `main` 入口 |
| `tests/material/` | `test_material_common.h` | 共享头（宏、计数、共享网格/材料字符串宏和常量 extern 声明、函数原型） |
| | `test_material_support.c` | 计数/工作目录/共享常量和网格文本辅助函数 |
| | `test_material_helpers.c` | 材料点、二维/平面应力/蠕变辅助求解和比较函数 |
| | `test_material_points.c` | J2/超弹性材料点、塑性立方体、硬化、PEEQ 和减缩材料测试 |
| | `test_material_parser.c` | 材料解析、泡沫解析、硬化扩展解析和蠕变解析测试 |
| | `test_material_temperature_creep.c` | 温度相关曲线/材料点和立方体、蠕变材料点和立方体测试 |
| | `test_material_2d_plastic.c` | 二维塑性单元类型、平面应变循环/与三维对比、轴对称、温度和拒绝测试 |
| | `test_material_plane_stress.c` | 平面应力类型、材料点、循环输出和温度测试 |
| | `test_material_2d_reduced.c` | 二维减缩塑性类型、沙漏和循环输出测试 |
| | `test_material_2d_reduced_axisym.c` | 二维减缩轴对称/圆柱和温度测试 |
| | `test_material_2d_creep.c` | 二维蠕变类型、常载、拒绝和材料点测试 |
| | `test_material_2d_creep_output.c` | 二维蠕变时间增量、温度、轴对称、减缩沙漏和平面应变测试 |
| | `test_material_anisotropic.c` | 各向异性材料、各向异性温度/方向和工程常数材料测试 |
| | `test_material_main.c` | 原 `main` 入口 |
| `tests/contact/` | `test_contact_common.h` | 共享头（宏、计数、共享字符串宏和常量 extern 声明、回调类型、函数原型） |
| | `test_contact_support.c` | 计数/工作目录/共享文本定义、FRD/DAT 解析、接触工作区和错误期望辅助函数 |
| | `test_contact_parser.c` | 接触解析、投影/摩擦、间隙/绑定解析和行为字段解析测试 |
| | `test_contact_blocks_laws.c` | 各类接触/绑定块、表格/线性场接触律和卸载测试 |
| | `test_contact_output.c` | 接触输出解析、输出块、非激活/过滤和摩擦滑移测试 |
| | `test_contact_main.c` | 原 `main` 入口 |
| `tests/dynamics/` | `test_dynamics_common.h` | 共享头（宏、计数和辅助/测试函数原型） |
| | `test_dynamics_support.c` | 计数/工作目录、文本解析、结果读取、输入构造和比较辅助函数 |
| | `test_dynamics_basic.c` | 动力解析、隐式、阻尼器/预载、显式和温度相关动力测试 |
| | `test_dynamics_output.c` | 动力输出解析错误、单自由度输出、打印过滤、输出一致性、温度和 PEEQ 输出测试 |
| | `test_dynamics_centrifugal.c` | 动力离心解析、桁架响应、单元载荷、输出和 DSLOAD 压力测试 |
| | `test_dynamics_geometry.c` | 轴对称减缩、节点厚度、壳/梁偏移、刚性体及转动动力测试 |
| | `test_dynamics_advanced.c` | 运动耦合转动、点质量、各向异性、方向各向异性、分布方向和工程常数动力测试 |
| | `test_dynamics_main.c` | 原 `main` 入口 |
| `tests/beam_section/` | `test_beam_section.c` | 梁截面几何测试单文件（385 行，未拆分） |
| `tests/hyperelastic/` | `test_hyperelastic.c` | 超弹性参数/能量/应力/切线测试单文件（1217 行，未拆分） |

### 共享头、支持源和入口约定

- 每个拆分测试程序的内部共享头 `test_<name>_common.h` 通过包含保护避免重复包含，集中放置项目/系统头文件包含、测试断言宏、共享计数与工作目录的外部声明、共享常量和数据的外部声明、辅助函数和测试函数原型；不加入公共 `include/`。
- 全局计数变量和工作目录在支持源中定义一次，测试源仅通过共享头访问；断言宏保留原失败消息格式（`FAIL %s:%d: %s`）和检查计数语义。
- 原 `static` 辅助函数和测试函数在跨源文件使用时去掉 `static` 并在共享头声明；未跨文件使用的内部函数仍可在支持源中保持 `static`。每个测试二进制单独链接，符号不与其他测试程序合并；拆分后统一构建和链接检查确认无重复定义或与库对象的外部符号冲突。
- 共享字符串常量（`static const char *const` 标量）改为共享头中的 `#define`，保证在函数内静态局部数组初值中仍是 C11 常量表达式；其余共享常量数组/标量在支持源中定义并在共享头中 `extern` 声明。其字符串值和运行时行为与原定义一致。
- 所有函数定义前的中文注释随函数移动到对应源文件；缺少入口注释的 `main` 和原 `run_static_text_case` 补充了中文功能/参数/返回值说明，未改变函数体。
- `tests/<name>/test_<name>_main.c` 只包含共享头和原 `main` 函数（含原注释），测试函数调用顺序、参数解析、计数输出与返回值语义逐字保持不变。

### 构建规则

- `Makefile` 为每个测试程序定义独立源文件列表（`CORE_TEST_SOURCES`、`SOLID_TEST_SOURCES` 等）和内部共享头变量；测试源直接编译并链接到原二进制路径 `build/tests/test_<name>`，不生成测试对象文件，原库对象链接和 `LDLIBS` 不变。
- 每个测试二进制规则以对应源文件列表、内部共享头、库对象、SPOOLES 和 ARPACK 库为依赖，共享头变化会触发二进制重建；`make clean` 仍删除 `build`、`ccx_c` 和 `tests/output`，子目录源文件不会留下构建产物。
- `make test` 构建的 10 个二进制路径、运行顺序、工作目录参数、官方脚本和阶段9集成检查调用不变；`tests/` 下的 `run_official_*.sh`、`compare_*.py`、`check_phase9_integration.py` 未修改。

### 拆分前后规模对比

| 项目 | 拆分前 | 拆分后 |
| --- | --- | --- |
| 测试源码文件 | `tests/` 根目录 10 个 `.c` 文件 | 10 个子目录共 71 个 `.c` 文件和 8 个内部 `.h` 文件 |
| 最大测试源文件 | `tests/test_nlgeom.c` 11426 行 | `tests/nlgeom/test_nlgeom_support.c` 1348 行（所有拆分源文件均不超过 1500 行） |
| 次大文件示例 | `test_material.c` 10743 行、`test_structures.c` 8382 行、`test_solids.c` 5971 行 | `tests/contact/test_contact_blocks_laws.c` 1306 行、`tests/material/test_material_support.c` 1252 行、`test_hyperelastic.c` 1217 行、`tests/solids/test_solids_inputs.c` 1151 行 |
| 单文件测试程序 | `test_beam_section.c` 385 行、`test_hyperelastic.c` 1217 行 | 分别移入 `tests/beam_section/` 和 `tests/hyperelastic/`，行数不变 |
| 构建入口 | `Makefile` 中 10 个单源文件规则 | `Makefile` 中 8 个多源列表规则 + 2 个单源规则，二进制路径不变 |

### 阶段52验证

```sh
make -C CalculiX/ccx_2.22/ccx_c clean
make -C CalculiX/ccx_2.22/ccx_c test
CC="cc -fsanitize=address,undefined -fno-omit-frame-pointer" CFLAGS="-O1 -g" make -C CalculiX/ccx_2.22/ccx_c clean test
make -C CalculiX/ccx_2.22/ccx_c clean
make -C CalculiX/ccx_2.22/ccx_c test
```

- 自建断言：`test_core` 851、`test_solids` 6341、`test_structures` 11693、`test_eigen` 1761、`test_nlgeom` 6351、`test_material` 6166、`test_contact` 493、`test_dynamics` 834、`test_beam_section` 78、`test_hyperelastic` 2511，合计 37079 项，全部通过。
- 官方算例 33 个、脚本实际 PASS 比较 64 项、`make test` 总 PASS 行 68（含阶段9集成检查 4 行），全部通过。
- 普通干净构建 `make test` 无警告通过；ASan/UBSan 完整 `make test` 通过；恢复普通干净构建后再次完整 `make test` 通过；未创建提交或推送。

## 阶段53新增测试源文件

- 阶段53新增 `tests/solids/test_solids_cylindrical.c`（1068 行），实现圆柱材料方向测试 `test_cylindrical_orientation_axes`、`test_cylindrical_orientation_elements`、`test_cylindrical_orientation_static_inputs`、`test_cylindrical_orientation_loads_and_rejections`，以及测试内独立的圆柱方向基/整体应力旋转/形函数坐标/B 矩阵/逐积分点参考刚度辅助函数；文件已加入 `Makefile` 的 `SOLID_TEST_SOURCES`，并在 `tests/solids/test_solids_common.h` 声明、`tests/solids/test_solids_main.c` 调用。
- 现有测试源文件扩展：`tests/core/test_core_advanced_parsers.c`（圆柱解析正例与错误边界）、`tests/material/test_material_anisotropic.c`（圆柱方向旋转与温度插值一致性）、`tests/eigen/test_eigen_rotational_anisotropic.c`（圆柱模态/预载/屈曲）、`tests/dynamics/test_dynamics_advanced.c`（圆柱隐式/显式动力）；对应 `common.h` 与 `main.c` 仅新增原型/调用，未改变原有测试顺序。
- 目录规模：阶段52的 71 个测试 `.c` 文件与 8 个内部 `.h` 文件（79 个文件）在阶段53后为 72 个测试 `.c` 文件与 8 个内部 `.h` 文件（80 个文件）；最大测试源文件仍为 `tests/nlgeom/test_nlgeom_support.c` 1348 行，新文件 1068 行，所有测试源文件仍不超过 1500 行。源码文件规模：`src/model/model_section.c` 1417 行、`src/elements/solid_geometry.c` 1464 行，仍不超过 1500 行。
- 阶段53验证：自建断言合计 37464 项（`test_core` 860、`test_solids` 6640、`test_structures` 11693、`test_eigen` 1780、`test_nlgeom` 6351、`test_material` 6218、`test_contact` 493、`test_dynamics` 840、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 33 个、脚本实际 PASS 比较 64 项、`make test` 总 PASS 行 68（含阶段9集成检查 4 行）全部通过；普通和 ASan/UBSan 干净构建完整测试均通过。

## 阶段54新增测试源文件

- `tests/material/test_material_2d_anisotropic.c`：二维各向异性材料矩阵、平面应力缩聚、面外应变、温度数据、正交/工程常数和各向同性退化测试；加入 `MATERIAL_TEST_SOURCES`。
- `tests/solids/test_solids_2d_anisotropic.c`：全部二维实体类型各向异性刚度/结果/静力类型/质量载荷/方向与组合拒绝测试；加入 `SOLID_TEST_SOURCES`。
- `tests/core/test_core_2d_anisotropic.c`：二维各向异性输入解析接受与组合拒绝测试；加入 `CORE_TEST_SOURCES`。
- `tests/eigen/test_eigen_2d_anisotropic.c`：二维各向异性模态/预载/屈曲测试；加入 `EIGEN_TEST_SOURCES`。
- `tests/dynamics/test_dynamics_2d_anisotropic.c`：二维各向异性隐式/显式动力测试；加入 `DYNAMICS_TEST_SOURCES`。
- 更新 `Makefile` 中五个测试程序的源文件列表；未新增生产源文件或头文件（修改 `include/material.h`、`src/materials/material.c`、`src/elements/solid_geometry.c`、`src/elements/solid_results.c`、`src/elements/shell.c`、`src/input/input.c`、`src/analysis/analysis.c`）。

## 阶段55新增源文件与模块变化

- 新增生产源文件 `src/model/model_spring.c`（334 行），加入 `Makefile` 的 `COMMON_SOURCES`：实现非线性弹簧曲线数据点校验、`ccx_model_set_spring_nonlinear`（曲线数组扩容/复制、ELSET 类型与自由度/重复校验、曲线关联）、`ccx_model_validate_spring_curves`、`ccx_model_has_nonlinear_spring` 和 `ccx_model_spring_curve_eval`（分段线性插值、内部断点右侧斜率、端点常值零切线外推）。`src/` 下现有 59 个 `.c` 文件和 10 个内部 `.h` 文件；最大源文件仍为 `src/elements/solid_geometry.c` 1507 行，`src/input/input.c` 1498 行、`src/input/input_section.c` 1283 行、`src/elements/connection.c` 367 行均不超过 1500 行。
- 修改 `include/model.h`（新增曲线点/曲线结构、单元非线性标志/曲线索引、模型曲线数组和曲线接口声明）、`include/connection.h`（新增非线性弹簧内力/切线接口声明）、`src/model/model.c`（释放曲线、单元初始化）、`src/elements/connection.c`（非线性弹簧内力和切线，线性刚度函数拒绝非线性弹簧）、`src/input/input_internal.h`（解析暂存曲线状态和块结束接口）、`src/input/input_section.c`（`*SPRING,NONLINEAR` 解析、曲线暂存、`finish_spring_block`、`NONLINEAR` 无值校验）、`src/input/input.c`（块结束调用、解析末曲线校验、清理暂存数组）、`src/analysis/analysis.c`（曲线校验）、`src/analysis/analysis_static.c`/`analysis_eigen.c`/`dynamics.c`/`input_step.c`（线性静力/模态/屈曲/动力/第二分析步拒绝）、`src/analysis/nlgeom_internal.h`/`nlgeom_kinematics.c`/`nlgeom_solid.c`（缓存模型指针和非线性弹簧分派）。未修改旧 `src/`、旧 `test/` 或其他仓库文件。
- 新增测试源文件：`tests/core/test_core_spring_nonlinear.c`（325 行）、`tests/nlgeom/test_nlgeom_spring_nonlinear.c`（522 行）、`tests/structures/test_structures_spring_nonlinear.c`（51 行）、`tests/eigen/test_eigen_spring_nonlinear.c`（28 行）、`tests/dynamics/test_dynamics_spring_nonlinear.c`（42 行），分别加入 `CORE_TEST_SOURCES`、`NLGEOM_TEST_SOURCES`、`STRUCT_TEST_SOURCES`、`EIGEN_TEST_SOURCES`、`DYNAMICS_TEST_SOURCES`，并在各 `test_<name>_common.h`/`test_<name>_main.c` 新增原型/调用；测试源文件总数由 77 个 `.c` + 8 个 `.h` 增至 82 个 `.c` + 8 个 `.h`（90 个文件）。修改 `tests/run_official_nlgeom.sh`（加入 `spring2`）、`tests/compare_stage5_examples.py`（新增 `spring2` 标签）和 `Makefile`（新增曲线源与五个测试源）。
- 阶段55验证：自建断言合计 41464 项（`test_core` 977、`test_solids` 10168、`test_structures` 11696、`test_eigen` 1857、`test_nlgeom` 6407、`test_material` 6313、`test_contact` 493、`test_dynamics` 964、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 34 个、脚本实际 PASS 比较 65 项、`make test` 总 PASS 行 69（含阶段9集成检查 4 行）全部通过；普通和 ASan/UBSan 干净构建完整测试均通过。

## 阶段56新增测试源文件

- 新增 `tests/core/test_core_empty_print_zero_free.c`、`tests/structures/test_structures_zero_free.c`、`tests/nlgeom/test_nlgeom_zero_free.c`、`tests/eigen/test_eigen_stage56.c`，分别实现 `test_empty_print_block_parser`/`test_spring_active_mask_translations`、`test_zero_free_linear_static`、`test_nlgeom_zero_free_spring`/`test_nlgeom_zero_free_solid_and_material`/`test_nlgeom_zero_free_contact`、`test_eigen_empty_print_and_zero_free`/`test_eigen_preload_print_output`；已加入 `Makefile` 对应测试源列表，并在各 `test_<name>_common.h` 与 `test_<name>_main.c` 增加原型与调用。
- 修改生产文件：`src/analysis/analysis.c`（SPRING1/2 平移活动自由度）、`src/analysis/nlgeom.c`（零自由方程接受）、`src/input/input.c`（模态/屈曲空打印块）、`src/input/input_step.c`（预载打印快照）、`include/analysis.h`（`CcxPreloadPrintSpec`/预载结果字段）、`src/analysis/analysis_eigen.c`（预载结果移交）、`src/analysis/analysis_results.c`（释放预载结果）、`src/output/output.c`（预载 DAT 输出与步骤号）、`src/output/output_dat.c`（模态块步骤号）。未新增生产源文件或内部头文件；`src/` 仍为 59 个 `.c` 文件和 10 个内部 `.h` 文件。
- 修改比较脚本：`tests/run_official_nlgeom.sh`、`tests/run_official_eigen.sh`、`tests/compare_stage5_examples.py`、`tests/compare_stage4_examples.py`。
- 目录规模：测试源文件由阶段55的 82 个 `.c` + 8 个 `.h`（90 个文件）增至 86 个 `.c` + 8 个 `.h`（94 个文件）；新增测试源文件均不超过 1500 行；阶段56验证自建断言合计 41589 项（`test_core` 1008、`test_solids` 10168、`test_structures` 11721、`test_eigen` 1885、`test_nlgeom` 6448、`test_material` 6313、`test_contact` 493、`test_dynamics` 964、`test_beam_section` 78、`test_hyperelastic` 2511），官方算例 36 个、脚本实际 PASS 比较 68 项、`make test` 总 PASS 行 72（含阶段9集成检查 4 行）全部通过。

## 阶段57新增源文件与模块变化

- 新增生产源文件 `src/analysis/analysis_modal.c`（780 行），加入 `Makefile` 的 `COMMON_SOURCES`：实现模态动力验证、最小动力系统构造、初始质量投影、外力模态投影、精确模态步进（刚体/无阻尼/欠阻尼）、整体状态合成、快照存储和 `ccx_analyze_modal_dynamic`。`src/` 下现有 60 个 `.c` 文件和 10 个内部 `.h` 文件；所有 `.c` 文件仍不超过 1500 行。
- 修改生产文件：`include/analysis.h`（模态动力请求/结果字段与接口）、`include/model.h`（振幅总时间标记与按分析步/总时间求值接口）、`include/output.h`（模态动力组合输出接口）、`src/model/model_load.c`（振幅时间求值）、`src/input/input_internal.h`/`input_step.c`/`input.c`/`input_load.c`/`input_output.c`（`STORAGE`、`*MODAL DYNAMIC` 解析/块/步控制/输出与载荷放行）、`src/analysis/analysis_eigen.c`（质量归一化与频率存储振幅规则）、`src/analysis/dynamics.c`/`dynamics_system.c`/`dynamics_internal.h`（载荷组总时间偏移）、`src/solver/solver_arpack.c`（小规模全模态稠密求解）、`src/output/output.c`/`output_dynamic.c`（模态动力 `.dat`/`.frd`/`.sta`/`.cvg` 组合输出与步骤号）、`src/core/main.c`（模态动力分支）。
- 新增测试源文件：`tests/core/test_core_modal_dynamic.c`、`tests/eigen/test_eigen_modal_storage.c`、`tests/dynamics/test_dynamics_modal.c`，分别加入 `CORE_TEST_SOURCES`、`EIGEN_TEST_SOURCES`、`DYNAMICS_TEST_SOURCES`，并在 `tests/core/test_core_common.h`、`tests/eigen/test_eigen_common.h`、`tests/dynamics/test_dynamics_common.h` 与对应 `main` 新增原型/调用；新增 `tests/compare_modal_dynamic_examples.py`，修改 `tests/run_official_dynamics.sh` 接入 `spring5`；测试源总数由阶段56的 86 个 `.c` + 8 个 `.h` 增至 89 个 `.c` + 8 个 `.h`（97 个文件），新增测试源文件均不超过 1500 行
- 阶段57验证：自建断言 42254 项（`test_core` 1087、`test_solids` 10168、`test_structures` 11721、`test_eigen` 1908、`test_nlgeom` 6448、`test_material` 6313、`test_contact` 493、`test_dynamics` 1527、`test_beam_section` 78、`test_hyperelastic` 2511），官方算例 37 个、脚本实际 PASS 比较 70 项、`make test` 总 PASS 行 74；普通与 ASan/UBSan 干净构建完整测试均通过。

## 阶段58稳态谐响应与模态阻尼新增源文件与模块变化

- 新增生产源文件（3 个，均加入 `Makefile` 的 `COMMON_SOURCES`）：`src/input/input_steady.c`（342 行，解析 `*STEADY STATE DYNAMICS`、`*MODAL DAMPING,RAYLEIGH` 原始逗号字段与直接模态阻尼数据行及选项/步控制）、`src/analysis/analysis_steady.c`（800 行，稳态频响验证、动力系统/载荷复用、旧程序频率采样、无量纲阻尼构造、复模态坐标求解、复位移叠加与复反力计算、`ccx_steady_state_result_init/free`、`ccx_analyze_steady_state`）、`src/output/output_steady.c`（273 行，`.dat` 特征值表/参与坐标/实部虚部 U/ROT/RF/S/E 输出、网格 FRD、STA/CVG 摘要）。`src/` 下现有 63 个 `.c` 文件和 10 个内部 `.h` 文件；`src/input/input_steady.c`、`src/analysis/analysis_steady.c`、`src/output/output_steady.c` 均不超过 1500 行（现有 `src/input/input.c` 为 1564 行，阶段58修改所在文件行数记录以实际为准）。
- 修改生产文件：`include/analysis.h`（`has_steady_state`/频率与模态阻尼字段/`CcxModalDampingRange`/`CcxSteadyStateResult` 与接口声明）、`include/output.h`（稳态输出接口）、`src/analysis/analysis.c`（模态阻尼区间添加校验与释放）、`src/input/input_internal.h`/`input.c`/`input_step.c`（新块类型/关键字、块结束、两分析步与频率存储全零占位载荷、`*END STEP`、验证）、`src/input/input_load.c`/`input_output.c`（稳态 *CLOAD/*DLOAD/*DSLOAD 与 U/ROT/RF/S/E 放行、NT/V/PEEQ/CENT/COORD 与文件输出/频率选项拒绝）、`src/output/output.c`/`output_internal.h`（开放输出文件/STA/CVG/特征值表写出函数供稳态模块复用）、`src/core/main.c`（稳态分支与结果释放）。未修改旧 `src/`、旧 `test/` 或范围外文件。
- 新增测试源文件：`tests/core/test_core_steady_state.c`（460 行）、`tests/dynamics/test_dynamics_steady.c`（1105 行），加入 `CORE_TEST_SOURCES`、`DYNAMICS_TEST_SOURCES`，并在 `tests/core/test_core_common.h`、`tests/dynamics/test_dynamics_common.h` 与对应入口新增原型/调用；`tests/eigen/test_eigen_modal_storage.c` 增加 `test_eigen_steady_state_storage` 并在 `tests/eigen/test_eigen_common.h`/`test_eigen_main.c` 增加原型/调用。测试源文件总数由阶段57的 89 个 `.c` + 8 个 `.h`（97 个文件）增至 91 个 `.c` + 8 个 `.h`（99 个文件）；新增测试源文件均不超过 1500 行。
- 阶段58验证：自建断言 42545 项（`test_core` 1276、`test_solids` 10168、`test_structures` 11721、`test_eigen` 1915、`test_nlgeom` 6448、`test_material` 6313、`test_contact` 493、`test_dynamics` 1622、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 37 个、脚本实际 PASS 比较 70 项、`make test` 总 PASS 行 74；普通和 ASan/UBSan 干净构建完整测试均通过。

## 阶段59模态动力模态阻尼与模态质量表模块变化

- 阶段59未新增源文件、内部头文件或测试程序，仍在阶段26目录结构下工作：`src/` 下保持 63 个 `.c` 文件和 10 个内部 `.h` 文件，所有 `.c` 文件不超过 1500 行；`Makefile` 未改变源文件列表或构建规则。
- 修改生产文件：`include/analysis.h`（`CcxEigenResult` 新增 `participation_factors/effective_modal_mass/effective_modal_mass_total/total_effective_mass` 四个质量表指针字段）、`src/analysis/analysis_eigen.c`（新增静态辅助 `eigen_add_influence_term`/`eigen_build_influence_vectors`/`eigen_compute_modal_mass_tables`，在质量归一化后计算频率模态质量表并保存到结果）、`src/analysis/analysis_results.c`（释放四个质量表数组）、`src/analysis/analysis_modal.c`（新增 `modal_build_damping` 处理 `*MODAL DAMPING`/全局 Rayleigh 覆盖与越界校验，`modal_integrate_step` 增加临界与过阻尼精确步进并更新函数注释）、`src/input/input_steady.c`（`handle_modal_damping` 允许 `*MODAL DAMPING` 位于 `*MODAL DYNAMIC` 步并更新错误信息）、`src/output/output_dat.c`（新增 `format_fortran_e14_7`/`write_fortran_e14_7_row`/`write_dat_eigen_modal_mass` 输出三块质量表）、`src/output/output.c`（`write_dat_eigen_file` 在非屈曲特征值表后调用质量表写出）、`src/output/output_internal.h`（新增 `write_dat_eigen_modal_mass` 声明）。
- 修改测试文件：`tests/core/test_core_modal_dynamic.c`（模态动力步 `*MODAL DAMPING` 正反例）、`tests/core/test_core_steady_state.c`（移除原模态动力步拒绝模态阻尼负例）、`tests/dynamics/test_dynamics_modal.c`（新增 `test_modal_dynamic_modal_damping` 和临界/过阻尼/覆盖/直接区间解析验证）、`tests/dynamics/test_dynamics_common.h`（新增测试函数原型）、`tests/dynamics/test_dynamics_steady.c`（稳态输出参与系数表行数 3→4）、`tests/eigen/test_eigen_modal_storage.c`（新增 `test_eigen_modal_mass_tables`）、`tests/eigen/test_eigen_common.h`/`test_eigen_main.c`（新增原型/调用）。测试源文件总数保持 91 个 `.c` + 8 个 `.h`（99 个文件）；新增/修改源文件均不超过 1500 行。
- 阶段59验证：自建断言 42609 项（`test_core` 1285、`test_solids` 10168、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6448、`test_material` 6313、`test_contact` 493、`test_dynamics` 1634、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 37 个、脚本实际 PASS 比较 70 项、`make test` 总 PASS 行 74；普通和 ASan/UBSan 干净构建完整测试均通过。

## 阶段60目录和接口变化

- 源文件修改：`include/model.h`、`include/material.h`、`src/input/input_internal.h`、`src/input/input_material.c`（`*EXPANSION` 解析与各向异性规则校验 `input_validate_anisotropic_rules`）、`src/input/input.c`、`src/model/model_material.c`、`src/model/model_elastic.c`、`src/materials/material.c`、`src/elements/solid_internal.h`、`src/elements/solid_geometry.c`、`src/elements/solid_loads.c`（含 `solid_point_thermal_strain`）、`src/elements/solid_results.c`、`src/elements/element.c`、`src/elements/beam_loads.c`、`src/elements/shell_loads.c`、`src/analysis/analysis.c`、`src/analysis/nlgeom.c`。
- 新增测试源文件：`tests/core/test_core_anisotropic_expansion.c`、`tests/material/test_material_anisotropic_expansion.c`、`tests/solids/test_solids_anisotropic_expansion.c`、`tests/solids/test_solids_anisotropic_expansion_2d.c`、`tests/nlgeom/test_nlgeom_anisotropic_expansion.c`；加入 Makefile 对应测试源列表、共享头原型和入口调用。
- `src/input/input.c` 移出各向异性校验到 `input_material.c` 后为 1533 行；`src/elements/solid_geometry.c` 热应变辅助移入 `solid_loads.c` 后恢复 1507 行；新增/修改测试文件均不超过约 1500 行。

## 阶段61目录和接口变化

- 未新增生产源文件或内部头文件；`src/` 保持 63 个 `.c` 文件和 10 个内部 `.h` 文件。修改生产文件：`include/analysis.h`（`CcxAnalysisSpec` 新增 `structural_damping_defined` 与 `structural_damping`，376 行）、`src/input/input_step.c`（`handle_damping` 解析 `STRUCTURAL` 并保留 ALPHA/BETA 与重复调用语义，1033 行）、`src/input/input.c`（`validate_final_state` 新增 STRUCTURAL 仅允许频率存储步后稳态频响的校验，1544 行，较阶段60基线 1533 行 +11）、`src/analysis/analysis_steady.c`（`steady_build_damping` 输出结构阻尼虚部数组、模态分母包含 `lambda*(1+i*eta)`、共振奇异判定与分母/坐标有限性检查，825 行）。
- 测试与官方比较文件：新建 `tests/dynamics/test_dynamics_steady_structural.c`（421 行），加入 `Makefile` 的 `DYNAMICS_TEST_SOURCES`、`tests/dynamics/test_dynamics_common.h` 原型由 `test_dynamics_steady.c` 的 `test_steady_state_dynamics` 调用；修改 `tests/core/test_core_steady_state.c`（619 行，新增 `test_structural_damping_parser`）、`tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_steady.c`（1184 行，导出共享测试辅助、增强 `steady_read_nodal_block` 块结束判断、梁测试增加结构阻尼+Rayleigh 直接复方程校验）、`tests/dynamics/test_dynamics_basic.c`（`dyn_err_structural` 断言更新）。测试 `.c` 源文件由 91 个增至 92 个，内部共享头保持 8 个。新增 `tests/compare_steady_examples.py`（Python 标准库比较脚本），修改 `tests/run_official_dynamics.sh` 追加 `beamfstrucdamp` 运行与比较。未修改旧 `src/`、旧 `test/` 或范围外文件。
- 阶段61验证：自建断言 43378 项（`test_core` 1449、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6472、`test_material` 6405、`test_contact` 493、`test_dynamics` 1698、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 38 个、脚本实际 PASS 比较 72 项、`make test` 总 PASS 行 76；普通和 ASan/UBSan 干净构建完整测试均通过。

## 阶段62温度相关非线性弹簧曲线目录和接口变化

- 未新增生产源文件、内部头文件或测试源文件；`src/` 保持 63 个 `.c` 文件和 10 个内部 `.h` 文件，测试源文件数量与阶段61一致；所有修改的 `.c`/`.h` 文件均不超过 1500 行（`src/input/input_section.c` 1451 行、`src/input/input.c` 1544 行为既有基线、`src/analysis/nlgeom.c` 1221 行、`src/model/model_spring.c` 720 行、`src/elements/connection.c` 371 行、`tests/core/test_core_spring_nonlinear.c` 731 行、`tests/nlgeom/test_nlgeom_spring_nonlinear.c` 1123 行）。
- 修改生产文件：`include/model.h`（新增 `CcxSpringCurveGroup`，扩展 `CcxSpringCurve` 温度相关字段，新增 `ccx_model_set_spring_nonlinear_temperature`、`ccx_model_has_temperature_dependent_spring`、`ccx_model_spring_curve_is_temperature_dependent`、`ccx_model_spring_curve_eval_temperature` 声明，952 行）、`include/connection.h`（`ccx_connection_nonlinear_internal` 新增温度参数，20 行）、`src/model/model.c`（释放温度组数组及各组点数组，554 行）、`src/model/model_spring.c`（温度组校验/深拷贝保存/模型校验/温度求值/兼容包装，720 行）、`src/elements/connection.c`（非线性弹簧按局部温度调用温度求值接口，371 行）、`src/input/input_internal.h`（解析器暂存温度组/列模式字段与 `spring_parser_reset` 声明，340 行）、`src/input/input_section.c`（两列/三列曲线解析、温度组追加、块结束提交、暂存释放，1451 行）、`src/input/input.c`（清理调用 `spring_parser_reset`，1544 行）、`src/analysis/nlgeom.c`（温度场下 SPRING 温度曲线校验、线性/常值曲线弹簧温度载荷和绑定组合拒绝，1221 行）、`src/analysis/nlgeom_internal.h`（`nl_connection_internal` 温度参数，167 行）、`src/analysis/nlgeom_solid.c`（连接单元温度转发，1330 行）、`src/analysis/nlgeom_beam_shell.c`（连接单元局部总温度计算与传入，522 行）、`src/analysis/analysis_static.c`（线性静力拒绝线性弹簧/阻尼器等连接单元与温度载荷组合，1156 行）。
- 修改测试文件：`tests/core/test_core_spring_nonlinear.c`（新增温度解析/求值测试函数，731 行）、`tests/core/test_core_common.h`/`test_core_main.c`（原型/调用）、`tests/nlgeom/test_nlgeom_spring_nonlinear.c`（新增温度内部/求解/混用/拒绝测试函数并更新既有 `nl_connection_internal` 调用，1123 行）、`tests/nlgeom/test_nlgeom_common.h`/`test_nlgeom_main.c`（原型/调用）。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或范围外文件。
- 阶段62验证：自建断言 43507 项（`test_core` 1522、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 493、`test_dynamics` 1698、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 38 个、脚本实际 PASS 比较 72 项、`make test` 总 PASS 行 76；普通和 ASan/UBSan 干净构建完整测试均通过。


## 阶段63目录和接口变化

- 新增生产源文件（2 个，加入 `Makefile` 的 `COMMON_SOURCES`）：`src/model/model_dashpot.c`（430 行，阻尼器表数据校验/目标校验/常值与频率表原子写入/模型校验/查询与元素求值）、`src/input/input_dashpot.c`（276 行，`*DASHPOT` 关键字处理、自由度行与常值/频率表行解析、暂存追加、块结束校验提交与暂存复位）。`src/` 下现有 65 个 `.c` 文件和 10 个内部 `.h` 文件；新增源文件均不超过 1500 行。
- 修改生产文件：`include/model.h`（新增 `CcxDashpotPoint`/`CcxDashpotTable`、`CcxElement.dashpot_table_index`、`CcxModel.dashpot_tables` 与阻尼器表 API，992 行）、`include/analysis.h`（新增 `CcxSteadyNodePrint`、`CcxAnalysisSpec.steady_node_prints/count/capacity` 与 `ccx_analysis_spec_add_steady_node_print`，394 行）、`include/connection.h`（新增 `ccx_connection_damping_coefficient`，24 行）、`src/model/model.c`（单元初始化 `dashpot_table_index=-1` 与模型释放阻尼器表，559 行）、`src/model/model_section.c`（移出旧常值阻尼器定义至 `model_dashpot.c`，1351 行）、`src/input/input_internal.h`（阻尼器表暂存字段、`property_element_info` 暴露与 `finish_dashpot_block`/`dashpot_parser_reset` 声明，348 行）、`src/input/input_section.c`（移出旧 dashpot 函数并暴露 `property_element_info`，1351 行）、`src/input/input.c`（块结束调用 `finish_dashpot_block`、暂存清理、最终校验阻尼器表与频率表仅稳态限制，1570 行，较阶段62基线 1544 行 +26）、`src/input/input_output.c`（稳态允许多个 `*NODE PRINT` 块并写入每块请求，非稳态重复拒绝，707 行）、`src/input/input_step.c`（第二分析步复位稳态节点打印块计数，1034 行）、`src/elements/connection.c`（带系数阻尼矩阵接口与常值/频率表接口约定，410 行）、`src/analysis/analysis.c`（`ccx_analysis_spec_free` 释放稳态打印块、`ccx_analysis_spec_add_steady_node_print`、`ccx_analysis_validate_model` 校验阻尼器表并拒绝非稳态使用，1128 行）、`src/analysis/analysis_steady.c`（移除阻尼器拒绝、新增 `steady_dashpot_modal_matrix`/`steady_complex_solve`、模态复矩阵求解分支与清理，1223 行）、`src/output/output_steady.c`（按稳态节点打印请求列表输出多块，回退旧单块路径，326 行）。
- 新增测试源文件：`tests/core/test_core_dashpot.c`（480 行）、`tests/dynamics/test_dynamics_steady_dashpot.c`（752 行），加入 `Makefile` 测试源列表并在共享头/入口登记；修改 `tests/dynamics/test_dynamics_steady.c` 移除旧阻尼器拒绝用例。当前测试 `.c` 源文件 99 个、内部共享头 8 个。
- 修改脚本：`tests/compare_steady_examples.py`（新增 dashpot2/dashpot3 解析与比较函数，保持 beamfstrucdamp 逻辑不变，562 行）、`tests/run_official_dynamics.sh`（追加 dashpot2/dashpot3 运行与比较）。
- 阶段63验证：自建断言 43675 项（`test_core` 1616、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 493、`test_dynamics` 1772、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 40 个、脚本实际 PASS 比较 79 项、`make test` 总 PASS 行 83；普通和 ASan/UBSan 干净构建完整测试均通过。


## 阶段64目录和接口变化

- 未新增生产源文件、内部头文件或测试程序；`src/` 保持 65 个 `.c` 文件和 10 个内部 `.h` 文件，测试 `.c` 源文件由 99 个增至 101 个、内部共享头保持 8 个；所有修改的 `.c`/`.h` 文件均不超过 1500 行（`src/input/input_load.c` 1211 行、`src/model/model_load.c` 967 行、`src/analysis/analysis.c` 1151 行、`src/analysis/dynamics_system.c` 1380 行、`src/analysis/analysis_steady.c` 1288 行、`include/model.h` 1020 行、`src/input/input_internal.h` 349 行、`src/analysis/dynamics_internal.h` 105 行）。
- 修改生产文件：`include/model.h`（`CcxLoad`/`CcxDistributedLoad` 新增 `load_case` 字段；新增 `ccx_model_add_load_case`、`ccx_model_add_pressure_case`、`ccx_model_add_gravity_case`、`ccx_model_add_centrifugal_case`、`ccx_model_add_shell_pressure_case`、`ccx_model_add_surface_pressure_case`、`ccx_model_add_beam_pressure_case` 声明）、`src/model/model_load.c`（新增 `validate_load_case`，各载荷设置接口扩展为携带载荷工况的 `_case` 实现并保留旧缺省实部包装）、`src/input/input_internal.h`（解析器状态新增 `load_case` 字段）、`src/input/input_load.c`（新增 `parse_load_case_options`，`*CLOAD`/`*DLOAD`/`*DSLOAD` 允许 `LOAD CASE`/`LOADCASE` 选项并将工况传给点载荷、实体/壳/梁压力、重力、离心和表面压力记录）、`src/analysis/analysis.c`（`ccx_analysis_validate_model` 校验载荷工况编号并在非稳态分析入口拒绝 `load_case=2`）、`src/analysis/dynamics_internal.h`（新增 `dyn_build_load_set_case`/`dyn_load_set_free` 声明）、`src/analysis/dynamics_system.c`（载荷组装配按工况过滤，`dyn_build_load_set` 改为实部工况 1 包装）、`src/analysis/analysis_steady.c`（新增 `steady_model_has_imaginary_load`，分别装配实部/虚部载荷组并按频率振幅求值与模态投影，标量复除法与复数矩阵右端支持 `f_re+i f_im`，复反力减去 `F_re`/`F_im`，无虚部载荷保持原路径与清理）。
- 新增测试源文件与修改测试文件：新增 `tests/core/test_core_load_case.c`（494 行）、`tests/dynamics/test_dynamics_steady_complex_loads.c`（1239 行），修改 `Makefile`（加入两份测试源列表）、`tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c`（原型/调用）。
- 修改脚本：`tests/compare_steady_examples.py`（保持 `beamfstrucdamp`/`dashpot2`/`dashpot3` 逻辑与容差不变，新增 `beamdy8`/`beamdy9` 解析、按每阶模态符号统一翻转的参与坐标比较和位移块比较，717 行）、`tests/run_official_dynamics.sh`（追加 `beamdy8`/`beamdy9` 运行与比较，69 行）。
- 阶段64验证：自建断言 43912 项（`test_core` 1748、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 493、`test_dynamics` 1877、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 42 个、脚本实际 PASS 比较 85 项、`make test` 总 PASS 行 89；普通和 ASan/UBSan 干净构建完整测试均通过。


## 阶段65目录和接口变化

- 新增 `src/analysis/analysis_steady_boundary.c`（751 行）与 `src/analysis/analysis_steady_boundary.h`：实现稳态步指定位移覆盖校验与 `u_b` 构造、含多点约束偏移的零阶静态边界场 `u_0`、自由方程空间静力特解 `u_p`（SPOOLES 求解）、质量投影 `phi_i^T M u_p` 与阻尼器静态位移投影 `phi_i^T C_dashpot(f)(u_p+u_0)`；`src/analysis/analysis_steady.c` 保持稳态求解主流程（1457 行），新增调用修正右端、总位移与复反力处理并保持无指定位移路径不变。
- 修改 `include/analysis.h`（新增 `CcxSteadyBoundaryOverride`、`CcxAnalysisSpec` 覆盖数组/计数/容量、`ccx_analysis_spec_add_steady_boundary_override`、`ccx_analysis_spec_clear_steady_boundaries` 声明）、`src/analysis/analysis.c`（覆盖记录追加/幂等/冲突/清空与释放）、`src/input/input_load.c`（`apply_steady_boundary` 与稳态步路由、`handle_boundary` 稳态振幅拒绝、未约束自由度补零固定、覆盖记录调用）、`src/input/input_step.c`（新 `*STEP` 清空覆盖）；`Makefile` 加入 `src/analysis/analysis_steady_boundary.c` 及测试源。
- 新增 `tests/core/test_core_steady_boundary.c`（432 行）与 `tests/dynamics/test_dynamics_steady_boundary.c`（878 行），修改 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c`；`tests/compare_steady_examples.py` 增加 `beamdy10`/`beamdy10dd` 分支（保持既有算例逻辑与容差不变），`tests/run_official_dynamics.sh` 追加两算例运行比较。
- 阶段65验证：自建断言 44061 项（`test_core` 1826、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 493、`test_dynamics` 1948、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 44 个、脚本实际 PASS 比较 91 项、`make test` 总 PASS 行 95；普通和 ASan/UBSan 干净构建完整测试均通过。

## 阶段66目录和接口变化

- 新增生产源文件 `src/output/output_frd_steady.c`（534 行，加入 `Makefile` 的 `COMMON_SOURCES`）：实现稳态频响 FRD 网格之后的逐频率点结果块写出 `write_frd_steady_file`，包含旧格式 `1PSTEP`/`100CL` 头、`DISP/DISPI`、`ROT/ROTI`、`STRESS/STRESSI`、`TOSTRAIN/TOSTRAII`、`FORC/FORCI` 与 `PDISP` 块以及行格式化辅助。`src/` 下现有 67 个 `.c` 文件和 11 个内部 `.h` 文件（阶段65为 66 个 `.c` 和 11 个内部 `.h`）；所有源文件均不超过 1500 行（`src/output/output_frd_steady.c` 534 行，`src/input/input.c` 保持 1570 行既有基线，`src/input/input_output.c` 739 行，`src/output/output_steady.c` 322 行，`src/analysis/analysis_steady.c` 1457 行，`include/analysis.h` 414 行）。
- 修改生产文件：`include/analysis.h`（`CcxAnalysisSpec` 新增 `node_file_pu`）、`src/input/input_output.c`（`*NODE FILE`/`*EL FILE` 稳态分量解析与 `FREQUENCY=` 选项拒绝、非稳态 `PU`/稳态 `NT`/`PEEQ`/`ENER` 明确拒绝）、`src/input/input.c`（`*NODE FILE` 分量完整性检查加入 `PU`）、`src/input/input_step.c`（第二分析步复位 `node_file_pu`）、`src/analysis/analysis_steady.c`（清除 `node_file_pu`、入口文件输出校验由整类拒绝改为按支持分量放行）、`src/analysis/analysis.c`（模型校验拒绝非稳态 `node_file_pu`）、`src/analysis/analysis_eigen.c`（模态/屈曲输出拒绝表加入 `node_file_pu`）、`src/analysis/analysis_modal.c`（清除 `node_file_pu`）、`src/output/output_internal.h`（声明 `write_frd_steady_file`）、`src/output/output_steady.c`（FRD 写出改调 `write_frd_steady_file`）。
- 新增测试源文件：`tests/core/test_core_steady_file.c`（202 行，加入 `CORE_TEST_SOURCES`）、`tests/dynamics/test_dynamics_steady_frd.c`（879 行，加入 `DYNAMICS_TEST_SOURCES`），并在 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c` 增加原型/调用；修改 `tests/core/test_core_steady_state.c`、`tests/dynamics/test_dynamics_steady.c` 移除/改写旧稳态文件输出整类拒绝断言。测试 `.c` 源文件由 103 个增至 105 个、内部共享头保持 8 个；所有测试源文件均不超过 1500 行。
- 修改脚本：`tests/compare_steady_examples.py` 新增 `beamdy20` 分支与 FRD 块解析/比较函数（保持既有算例逻辑与容差不变，945 行）、`tests/run_official_dynamics.sh` 追加 `beamdy20` 运行与 DAT/FRD 比较。
- 阶段66验证：自建断言 45481 项（`test_core` 1881、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 493、`test_dynamics` 3313、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 45 个、脚本实际 PASS 比较 96 项、`make test` 总 PASS 行 100（含阶段9集成检查 4 行）；普通和 ASan/UBSan 干净构建完整测试均通过。

## 阶段67目录和接口变化

- 未新增生产源文件或内部头文件；`src/` 保持 67 个 `.c` 文件和 11 个模块/内部 `.h` 文件（含 `analysis_steady_boundary.h`），所有源文件均不超过 1500 行（`src/input/input.c` 1575 行为既有 1570 行基线附近的 5 行分派增长，`src/input/input_steady.c` 439 行，`src/input/input_internal.h` 351 行，`src/input/input_step.c` 1037 行，`include/analysis.h` 436 行，`src/analysis/analysis.c` 1342 行，`src/analysis/analysis_steady.c` 1428 行，`src/analysis/analysis_steady_boundary.c` 1230 行，`src/analysis/analysis_steady_boundary.h` 87 行）。
- 修改生产文件：`include/analysis.h`（新增 `CcxSteadyBaseMotion`、`CcxAnalysisSpec.steady_base_motions/count/capacity` 与 `ccx_analysis_spec_add_steady_base_motion`/`ccx_analysis_spec_clear_steady_base_motions` 声明）、`src/analysis/analysis.c`（请求追加/同 DOF 覆盖/清空/释放接口与 `ccx_analysis_validate_model` 非稳态拒绝及条目/振幅索引校验）、`src/analysis/analysis_steady_boundary.h/.c`（新增 `CcxSteadyBoundaryBasis`/`CcxSteadyBoundaryBases` 及基向量构建/系数求值/线性组合函数，静力特解零力回退增加方向匹配条件）、`src/analysis/analysis_steady.c`（用边界基向量组合替换阶段65单一预计算，每频率组合静态位移/质量投影/阻尼器投影并接入右端/输出/反力，前导频率求解副本清空基础运动请求）、`src/input/input_steady.c`（新增 `handle_base_motion`）、`src/input/input_internal.h`（新增 `BLOCK_BASE_MOTION` 与原型）、`src/input/input.c`（`*BASE MOTION`/`*BASEMOTION` 分派、数据行拒绝与块结束空操作）、`src/input/input_step.c`（新 `*STEP` 清空基础运动请求）。
- 新增测试源文件：`tests/core/test_core_base_motion.c`（340 行，加入 `CORE_TEST_SOURCES`）、`tests/dynamics/test_dynamics_steady_base_motion.c`（1052 行，加入 `DYNAMICS_TEST_SOURCES`），并在 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c` 登记原型与调用；测试 `.c` 源文件由 105 个增至 107 个、内部共享头保持 8 个，所有测试源文件不超过 1500 行。
- 修改脚本：`tests/compare_steady_examples.py` 将 `beamdy10bm` 纳入既有 `run_beamdy_case` 分支（用法文本更新，946 行；保持既有算例逻辑与容差不变）、`tests/run_official_dynamics.sh` 在 `beamdy8 beamdy9 beamdy10 beamdy10dd` 循环加入 `beamdy10bm`（79 行）。
- 阶段67验证：自建断言 45673 项（`test_core` 1966、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 493、`test_dynamics` 3420、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 46 个、脚本实际 PASS 比较 99 项、`make test` 总 PASS 行 103（含阶段9集成检查 4 行）；普通和 ASan/UBSan 干净构建完整测试均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或范围外文件。

## 阶段68目录和接口变化

- 新增生产模块 `src/analysis/analysis_modal_base.c`（577 行，加入 `Makefile` 的 `COMMON_SOURCES`）与内部头 `src/analysis/analysis_modal_base.h`（62 行）：声明并实现 `CcxModalBaseBasis`（`dof`、`amplitude_index`、`static_total`、`mass_projection`、`stiffness_projection`）、`CcxModalBaseBases` 及 `ccx_modal_base_bases_init`/`ccx_modal_base_bases_free`、`ccx_modal_build_base_bases`、`ccx_modal_base_force`、`ccx_modal_base_state`；内部使用阶段65/67 `analysis_steady_boundary.h` 静态场/静力特解/质量投影接口和既有单元局部刚度接口，不复制实现、不用 `#include "*.c"`；`src/` 下现有 68 个 `.c` 文件和 12 个模块/内部 `.h` 文件（阶段67为 67 个 `.c` 和 11 个内部 `.h`）。
- 修改生产文件：`include/analysis.h`（`CcxSteadyBaseMotion` 注释扩展为稳态/模态动力共用语义，结构体字段不变）、`src/input/input_steady.c`（`handle_base_motion` 允许模态动力步并实施显式 `TYPE=DISPLACEMENT` 规则，稳态规则保持）、`src/analysis/analysis.c`（模态动力请求校验与 `ccx_analysis_validate_model` 入口放行/拒绝规则）、`src/analysis/analysis_modal.c`（构造基础运动基向量、初始/每步等效模态力、前导频率副本清空基础请求、整体绝对状态快照组合与清理，1005 行）、`src/analysis/dynamics_internal.h`（声明 `dyn_store_snapshot_global`）、`src/analysis/dynamics_state.c`（新增整体状态快照/残差/能量写入函数，843 行）。所有源文件均不超过 1500 行（`src/input/input.c` 保持 1575 行为既有基线附近、`src/input/input_steady.c` 471 行、`src/analysis/analysis.c` 1350 行、`src/analysis/analysis_modal.c` 1005 行、`src/analysis/analysis_modal_base.c` 577 行、`src/analysis/dynamics_state.c` 843 行、`include/analysis.h` 436 行）。
- 新增测试源文件：`tests/core/test_core_modal_base_motion.c`（259 行，加入 `CORE_TEST_SOURCES`）、`tests/dynamics/test_dynamics_modal_base_motion.c`（975 行，加入 `DYNAMICS_TEST_SOURCES`），并在 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c` 登记原型与调用；修改 `tests/core/test_core_base_motion.c` 旧模态动力拒绝用例为缺省 ACCELERATION 拒绝。测试 `.c` 源文件由 107 个增至 109 个、内部共享头保持 8 个，所有测试源文件均不超过 1500 行。
- 修改脚本：`tests/compare_modal_dynamic_examples.py`（446 行；保持 `spring5` 逻辑与容差不变，新增 `beamdy7bm` 分支解析 STEP 1 特征值/参与系数/有效模态质量表与 STEP 2 N1 位移块，参与系数按每阶模态统一符号翻转比较）、`tests/run_official_dynamics.sh`（88 行；在 `spring5` 后接入 `beamdy7bm` 运行与比较）。
- 阶段68验证：自建断言 45887 项（`test_core` 2037、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 493、`test_dynamics` 3563、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 47 个、脚本实际 PASS 比较 103 项、`make test` 总 PASS 行 107（含阶段9集成检查 4 行）；普通和 ASan/UBSan 干净构建完整测试均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或范围外文件。

## 阶段69目录和接口变化

- 新增生产源文件 `src/output/output_contact.c`（419 行，加入 `Makefile` 的 `COMMON_SOURCES`）：实现接触打印过滤判断 `contact_print_selected`、`CELS`/`CNUM`/`CF`/`CFN`/`CFS` DAT 块写出与 `write_dat_contact_extended` 固定顺序调度；`src/` 下现有 69 个 `.c` 文件和 12 个模块/内部 `.h` 文件（阶段68为 68 个 `.c` 和 12 个内部 `.h`）。
- 修改生产文件：`include/contact.h`（`CcxContactNodeState` 新增 `slave_area`/`contact_energy`）、`include/analysis.h`（`CcxPreloadPrintSpec`/`CcxAnalysisSpec` 新增 5 个接触打印标志，`CcxContactStatus` 新增 `normal[3]`/`slave_area`/`contact_energy`）、`src/contact/contact.c`（接触能量辅助函数、试验状态与结果填充；1102 行）、`src/input/input_output.c`（`parse_contact_print_data` 支持新分量及 `CELST` 别名，`parse_contact_file_data` 新分量明确未实现；746 行）、`src/input/input.c`（输出分量完整性/接触对校验扩展；1586 行，较既有 1575 行基线增加 11 行校验）、`src/input/input_step.c`（预载快照复制与第二分析步复位）、`src/analysis/analysis_modal.c`/`analysis_steady.c`（输出标志清除与稳态拒绝扩展）、`src/output/output.c`（预载打印快照恢复）、`src/output/output_internal.h`（声明接触选择与扩展写出接口）、`src/output/output_dat.c`（移除本地选择函数改为共享调用并在 `write_dat_contact_print` 追加扩展块调用；1237 行）。所有新增/修改文件保持不超过约 1500 行（`src/input/input.c` 1586 行为既有超限基线附近）。
- 新增测试源文件：`tests/core/test_core_contact_print.c`（276 行，加入 `CORE_TEST_SOURCES`）与 `tests/contact/test_contact_energy_force.c`（1051 行，加入 `CONTACT_TEST_SOURCES`），并在 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/contact/test_contact_common.h`/`test_contact_main.c` 登记原型与调用；修改 `tests/contact/test_contact_output.c`（解析/复位正例扩展与新错误断言）。测试 `.c` 源文件由 109 个增至 111 个、内部共享头保持 8 个，所有测试源文件不超过 1500 行。
- 阶段69验证：自建断言 46058 项（`test_core` 2106、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 595、`test_dynamics` 3563、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 47 个、脚本实际 PASS 比较 103 项、`make test` 总 PASS 行 107（含阶段9集成检查 4 行）；普通和 ASan/UBSan 干净构建完整测试均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或范围外文件。


## 阶段70目录和接口变化

- 未新增生产源文件、内部头文件或测试程序目录；`src/` 保持 69 个 `.c` 文件和 12 个模块/内部 `.h` 文件，测试 `.c` 源文件由 111 个增至 113 个、内部共享头保持 8 个；新增测试文件 `tests/core/test_core_steady_phs.c`（322 行）与 `tests/dynamics/test_dynamics_steady_phs.c`（855 行），所有新增/修改文件均不超过 1500 行（`src/output/output_frd_steady.c` 621 行、`src/input/input_output.c` 759 行、`src/input/input.c` 1587 行为既有超限基线附近、`src/input/input_step.c` 1048 行、`src/analysis/analysis.c` 1356 行、`src/analysis/analysis_eigen.c` 1013 行、`src/analysis/analysis_modal.c` 1011 行、`src/analysis/analysis_steady.c` 1436 行、`include/analysis.h` 450 行）。
- 修改生产文件：`include/analysis.h`（`CcxAnalysisSpec` 新增 `el_file_phs`）、`src/input/input_output.c`（`parse_el_file_data` 接受稳态 `PHS` 并拒绝非稳态、`parse_el_print_data` 明确拒绝 `PHS`、更新注释）、`src/input/input.c`（`*EL FILE` 块结束完整性检查纳入 `el_file_phs`）、`src/input/input_step.c`（第二分析步复位 `el_file_phs`）、`src/analysis/analysis.c`（模型校验拒绝非稳态 `el_file_phs`）、`src/analysis/analysis_eigen.c`（模态/屈曲输出拒绝表加入 `el_file_phs`）、`src/analysis/analysis_modal.c`（`modal_clear_frequency_outputs` 清除 `el_file_phs`）、`src/analysis/analysis_steady.c`（`steady_clear_frequency_outputs` 清除 `el_file_phs`、入口支持项消息更新为 `E/S/PHS`）、`src/output/output_frd_steady.c`（新增 `steady_frd_write_pstress_block`，`has_el_file` 纳入 `el_file_phs` 并在每频率点 `PDISP` 后调用写出 `PSTRESS`；621 行，原 534 行）。
- 修改测试与构建文件：`tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c`（新增测试函数原型/调用），`Makefile`（`CORE_TEST_SOURCES` 加入 `tests/core/test_core_steady_phs.c`、`DYNAMICS_TEST_SOURCES` 加入 `tests/dynamics/test_dynamics_steady_phs.c`）；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、官方比较脚本或范围外文件。
- 阶段70验证：自建断言 48394 项（`test_core` 2175、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 595、`test_dynamics` 5830、`test_beam_section` 78、`test_hyperelastic` 2511），相对阶段69新增 `test_core` 69 项、`test_dynamics` 2267 项共 2336 项；官方算例 47 个、脚本实际 PASS 比较 103 项、`make test` 总 PASS 行 107（含阶段9集成检查 4 行）；普通和 ASan/UBSan 干净构建完整测试均通过。

## 阶段71目录和接口变化

- 未新增生产源文件、内部头文件或测试程序目录；`src/` 保持 69 个 `.c` 文件和 12 个模块/内部 `.h` 文件，测试 `.c` 源文件由 113 个增至 115 个、内部共享头保持 8 个；所有新增/修改文件不超过 1500 行（`src/input/input.c` 1589 行为既有超限基线附近、`src/input/input_output.c` 777 行、`src/output/output_contact.c` 497 行、`src/output/output_frd.c` 1131 行、`src/output/output_dat.c` 1239 行、`src/input/input_step.c` 1051 行、`src/analysis/analysis_steady.c` 1439 行、`include/analysis.h` 453 行、`tests/contact/test_contact_output_totals_cels.c` 1067 行、`tests/core/test_core_contact_totals_cels.c` 308 行）。
- 修改生产文件：`include/analysis.h`（`CcxPreloadPrintSpec`/`CcxAnalysisSpec` 新增 `contact_print_totals`，`CcxAnalysisSpec` 新增 `contact_file_cels`）、`src/input/input_output.c`（`parse_contact_file_data` 接受 `CELS`、`handle_contact_print` 允许/校验 `TOTALS=YES/ONLY` 并保存模式、更新注释）、`src/input/input.c`（`*CONTACT FILE` 完整性检查与接触对校验纳入 `contact_file_cels`）、`src/input/input_step.c`（预载打印快照复制 `contact_print_totals`，第二分析步复位 `contact_print_totals`/`contact_file_cels`）、`src/output/output.c`（预载打印快照恢复 `contact_print_totals`）、`src/analysis/analysis_modal.c`/`analysis_steady.c`（频率副本清除 `contact_print_totals`/`contact_file_cels`，稳态入口拒绝 `contact_file_cels`）、`src/output/output_contact.c`（新增 `contact_print_total_energy`/`write_dat_contact_total_energy`，`write_dat_contact_cels` 在 `TOTALS=ONLY` 时跳过逐节点块，`write_dat_contact_extended` 追加总能量块）、`src/output/output_dat.c`（`write_dat_contact_print` 在 `TOTALS=ONLY` 时抑制 `CDIS`/`CSTR`）、`src/output/output_frd.c`（新增 `frd_contact_node_selected`/`write_frd_contact_cels`，`write_frd_file` 将 `contact_file_cels` 纳入接触文件/步长头条件并在 `CONTACT` 块后写出 `CELS` 块）。
- 新增测试源文件：`tests/core/test_core_contact_totals_cels.c`（308 行，加入 `CORE_TEST_SOURCES`）与 `tests/contact/test_contact_output_totals_cels.c`（1067 行，加入 `CONTACT_TEST_SOURCES`），并在 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/contact/test_contact_common.h`/`test_contact_main.c` 登记原型与调用；修改 `tests/core/test_core_contact_print.c`、`tests/contact/test_contact_output.c` 旧断言；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、官方比较脚本或范围外文件。
- 阶段71验证：自建断言 48603 项（`test_core` 2286、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 5830、`test_beam_section` 78、`test_hyperelastic` 2511），相对阶段70新增 209 项；官方算例 47 个、脚本实际 PASS 比较 103 项、`make test` 总 PASS 行 107（含阶段9集成检查 4 行）；普通和 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。


## 阶段72目录和接口变化

- 新增生产源文件（2 个，加入 `Makefile` 的 `COMMON_SOURCES`）：`src/input/input_section_print.c`（161 行，`*SECTION PRINT` 关键字处理、`SOF`/`SOM`/`SOAREA` 标签解析、数据块结束校验和输入末静力校验）、`src/output/output_section_print.c`（697 行，面形函数与各实体高斯规则、截面统计量积分、DAT 统计块写出与格式对齐）。`src/` 下现有 71 个 `.c` 文件和 12 个模块/内部 `.h` 文件（阶段71为 69 个 `.c` 文件和 12 个内部 `.h`）。
- 修改生产文件：`include/analysis.h`（新增 `CcxSectionPrintRequest`、`CcxAnalysisSpec.section_prints/count/capacity`、`ccx_analysis_spec_add_section_print`/`ccx_analysis_spec_clear_section_prints`，478 行）、`include/model.h`（新增 `ccx_model_validate_section_print_surface` 声明，1023 行）、`src/model/model_contact.c`（新增 `section_print_solid_type_supported`/`ccx_model_validate_section_print_surface`，1019 行）、`src/analysis/analysis.c`（请求数组释放/追加/清空接口与模型校验，1475 行）、`src/analysis/analysis_modal.c`/`analysis_steady.c`（频率求解副本清空截面打印字段）、`src/input/input_internal.h`（`BLOCK_SECTION_PRINT` 与 4 个解析函数声明，356 行）、`src/input/input.c`（块结束/数据行/关键字分派与解析末校验调用，1601 行，较阶段71基线 1589 行 +12 行）、`src/input/input_step.c`（含 `*SECTION PRINT` 的静力预载步接续第二分析步拒绝、第二分析步复位调用清空接口，1058 行）、`src/output/output_internal.h`（声明 `format_fortran_e14_7` 与 `write_dat_section_prints`，66 行）、`src/output/output_dat.c`（`format_fortran_e14_7` 改为模块内可见、`write_dat_file` 纳入截面块并置于节点/单元打印之后/接触输出之前，1254 行）、`Makefile`（加入生产源与测试源）。
- 新增测试源文件：`tests/core/test_core_section_print.c`（426 行，加入 `CORE_TEST_SOURCES`）、`tests/solids/test_solids_section_print.c`（1032 行，加入 `SOLID_TEST_SOURCES`），并在 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/solids/test_solids_common.h`/`test_solids_main.c` 登记原型与调用；测试 `.c` 源文件由 115 个增至 117 个、内部共享头保持 8 个，全部新增/修改源文件不超过 1500 行（既有 `src/input/input.c` 为超 1500 行既有基线附近）。
- 修改脚本：`tests/compare_solid_examples.py`（550 行，新增 `parse_section_print_blocks`/`compare_beamp` 与 `beamp` 分支，保持其他算例逻辑与容差不变）、`tests/run_official_solids.sh`（31 行，实体循环加入 `beamp`）。
- 阶段72验证：自建断言 49010 项（`test_core` 2416、`test_solids` 10870、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 5830、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 48 个、脚本实际 PASS 比较 105 项、`make test` 总 PASS 行 109（含阶段9集成检查 4 行）；普通和 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或范围外文件。

## 阶段73目录和接口变化

- 未新增生产源文件、内部头文件或测试程序目录；`src/` 保持 71 个 `.c` 文件和 12 个模块/内部 `.h` 文件，测试 `.c` 源文件由 117 个增至 118 个、内部共享头保持 8 个。新增测试源文件 `tests/structures/test_structures_shell_anisotropic.c`（712 行，加入 `STRUCT_TEST_SOURCES`），并更新 `tests/core/test_core_parsers.c`（旧 `aniso_shell.inp` 拒绝改为接受）、`tests/structures/test_structures_common.h`/`test_structures_main.c`（原型/调用）与 `Makefile`（+1 行）；所有新增/修改文件均不超过 1500 行（`src/elements/shell.c` 1261 行、`src/materials/material.c` 1253 行、`src/input/input_material.c` 1404 行、`src/analysis/analysis.c` 1476 行）。
- 修改生产文件：`src/elements/shell.c`（`shell_plane_stress_matrix` 支持各向异性缩聚矩阵并修正面内索引；新增静态 `shell_shear_modulus` 并在 `ccx_shell_stiffness` 使用）、`src/materials/material.c`（`ccx_elastic_axial` 各向异性拒绝消息更新）、`src/input/input_material.c`（`input_validate_anisotropic_rules` 允许 `CCX_CATEGORY_SHELL`，错误消息更新为实体和壳单元）、`src/analysis/analysis.c`（`ccx_analysis_validate_model` 允许壳各向异性弹性，错误消息更新）。
- 阶段73验证：自建断言 49091 项（`test_core` 2416、`test_solids` 10870、`test_structures` 11802、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 5830、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 48 个、脚本实际 PASS 比较 105 项、`make test` 总 PASS 行 109（含阶段9集成检查 4 行）；普通和 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、官方比较脚本/容差或范围外文件。


## 阶段74目录和接口变化

- 新增生产源文件（1 个，加入 `Makefile` 的 `COMMON_SOURCES`）：`src/analysis/analysis_steady_nonharmonic.c`（920 行，HARMONIC=NO 时间采样/DFT/逐谐波求解/时间重构与结果输出数据准备）与内部头文件 `src/analysis/analysis_steady_internal.h`（46 行，声明 `analysis_steady.c` 暴露给非简谐路径的共享辅助接口）；`src/` 下现有 72 个 `.c` 文件和 13 个模块/内部 `.h` 文件（阶段73为 71 个 `.c` 和 12 个内部 `.h`）。
- 修改生产文件：`include/analysis.h`（`CcxSteadyBoundaryOverride` 新增 `amplitude_index`；`CcxAnalysisSpec` 新增 `steady_state_harmonic`/`steady_state_time_points`/`steady_state_tmin`/`steady_state_tmax`；`CcxSteadyStateResult` 新增 `is_nonharmonic`；声明 `ccx_analysis_spec_add_steady_boundary_override_amplitude`，487 行）、`src/analysis/analysis.c`（默认字段与覆盖振幅接口/冲突检查，清空/释放保持）、`src/analysis/analysis_steady.c`（共享辅助函数去 static 暴露、频率列表 bias 校验允许 >0、校验后分派非简谐求解，1447 行）、`src/analysis/analysis_steady_boundary.c`/`.h`（新增 `ccx_steady_build_nonharmonic_boundary_bases` 按振幅索引分组构造时间边界基，1446/93 行）、`src/input/input_steady.c`（HARMONIC=NO 7 字段解析/`handle_steady_state` 标记与字段复位/`*BASE MOTION` 拒绝，545 行）、`src/input/input_load.c`（`*BOUNDARY,AMPLITUDE` 仅 HARMONIC=NO 放行与覆盖记录带振幅索引，1298 行）、`src/input/input_output.c`（HARMONIC=NO 拒绝 `*NODE FILE`/`*EL FILE`/`*EL PRINT`，795 行）、`src/input/input_step.c`（新步复位 `steady_state_harmonic` 与时间字段，1062 行）、`src/output/output_steady.c`（`is_nonharmonic` 分支：跳过参与坐标表，按时间点写无列标题 Fortran E14.7 时间头 U/ROT/RF 块，436 行）、`Makefile`（加入新源文件与两个测试文件）。
- 新增测试源文件：`tests/core/test_core_steady_harmonic_no.c`（256 行，加入 `CORE_TEST_SOURCES`）与 `tests/dynamics/test_dynamics_steady_harmonic_no.c`（170 行，加入 `DYNAMICS_TEST_SOURCES`），并在 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c` 登记原型与调用；测试 `.c` 源文件由 118 个增至 120 个、内部共享头保持 8 个；所有新增/修改文件不超过 1500 行（`analysis_steady.c` 1447 行、`analysis_steady_boundary.c` 1446 行、`input_steady.c` 545 行、`output_steady.c` 436 行、`include/analysis.h` 487 行、`analysis_steady_nonharmonic.c` 920 行）。
- 修改脚本：`tests/compare_steady_examples.py`（1060 行，新增 `run_beamdy_nonharmonic_case`/`compare_nonharmonic_blocks` 与 `beamdy11/12/13` 分支，保持既有算例逻辑/容差不变）、`tests/run_official_dynamics.sh`（88 行，循环加入 `beamdy11`/`beamdy12`/`beamdy13`）。
- 阶段74验证：自建断言 49159 项（`test_core` 2472、`test_solids` 10870、`test_structures` 11802、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 5842、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 51 个、脚本实际 PASS 比较 111 项、`make test` 总 PASS 行 115（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或范围外文件。


## 阶段75目录和接口变化

- 未新增生产源文件、内部头文件或测试源文件；`src/` 保持 72 个 `.c` 文件和 13 个模块/内部 `.h` 文件，测试 `.c` 源文件保持 120 个、内部共享头保持 8 个；`Makefile` 未修改。修改生产文件：`src/elements/shell_loads.c`（354→358 行，`ccx_shell_thermal_load` 解除壳各向异性膨胀拒绝、未解析温度相关膨胀报错、`thermal_membrane[2]=thermal_strain[3]`、注释更新）、`src/elements/shell.c`（1261→1264 行，`ccx_shell_integration_results` 解除各向同性限制、未解析温度相关膨胀报错、扣除热应变含 `strain[3]`）、`src/analysis/analysis.c`（1499→1495 行，`analysis_resolve_element_material` 改用 `ccx_elastic_thermal_strain_temperature` 写入逐分量 secant `expansion_vector`，`ccx_analysis_validate_model` 允许壳各向异性膨胀并更新错误消息）、`src/input/input_material.c`（1404→1405 行，`input_validate_anisotropic_rules` 允许 `CCX_CATEGORY_SHELL` 并更新消息）。
- 修改测试文件：`tests/structures/test_structures_shell_anisotropic.c`（712→910 行，旧壳 ORTHO 膨胀拒绝改为接受解析，新增 `test_shell_anisotropic_expansion`）、`tests/structures/test_structures_common.h`（114→115 行，新增测试函数原型）、`tests/structures/test_structures_main.c`（55→56 行，新增调用）、`tests/core/test_core_anisotropic_expansion.c`（旧壳 ANISO 膨胀拒绝断言改为接受解析，断言数不变）；所有文件不超过 1500 行（`analysis.c` 1495、`input_material.c` 1405、`shell.c` 1264、`shell_loads.c` 358）。
- 阶段75验证：自建断言 49208 项（`test_core` 2472、`test_solids` 10870、`test_structures` 11851、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 5842、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 51 个、脚本实际 PASS 比较 111 项、`make test` 总 PASS 行 115（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、官方比较脚本/容差或范围外文件。


## 阶段76目录和接口变化

- 新增生产源文件（1 个，加入 `Makefile` 的 `COMMON_SOURCES`）：`src/elements/shell_orientation.c`（213 行，壳材料方向局部基设置/构造/查询与 `shell_thermal_strain` 热应变旋转包装）；`src/` 下现有 73 个 `.c` 文件和 13 个模块/内部 `.h` 文件（阶段75为 72 个 `.c` 和 13 个内部 `.h`）。
- 修改生产文件：`include/model.h`（+8 行，新增 `ccx_model_add_shell_section_oriented` 声明，1031 行）、`include/shell.h`（+18 行，`CcxShellGeometry` 新增 `has_material_axes`/`material_axes[3][3]`，声明 4 个壳方向辅助函数，106 行）、`src/model/model_section.c`（+41 行，拆分并新增带方向壳截面接口、圆柱/无效方向校验，1390 行）、`src/input/input_section.c`（+37 行，`handle_shell_section` 接受 ORIENTATION 并校验、`parse_shell_section_data` 传递方向索引，1378 行）、`src/elements/shell.c`（+149/-35 行，几何默认材料基、`shell_plane_stress_matrix`/`shell_shear_modulus` 方向旋转与缩聚、调用点更新，1378 行）、`src/elements/shell_internal.h`（签名与 `shell_thermal_strain` 声明，3 行变化）、`src/elements/shell_loads.c`（6 行变化，热载荷调用旋转壳平面应力矩阵与热应变，358 行）、`src/analysis/analysis.c`（`build_shell_geometry` 接入截面方向，16 行变化）、`src/analysis/dynamics_system.c`（`dyn_build_shell_geometry` 接入方向，16 行变化）、`src/analysis/nlgeom_kinematics.c`（壳几何方向接入，+5 行）；`Makefile`（+2 行，加入新源文件与测试文件）。
- 新增测试源文件 `tests/structures/test_structures_shell_orientation.c`（439 行，加入 `STRUCT_TEST_SOURCES`）；更新 `tests/structures/test_structures_shell_anisotropic.c`（910→918 行，旧壳 ORIENTATION 拒绝断言改为接受并检查方向索引）、`tests/structures/test_structures_common.h`（+3 行原型）与 `tests/structures/test_structures_main.c`（+3 行调用）；测试 `.c` 源文件由 120 个增至 121 个、内部共享头保持 8 个。所有新增/修改源文件不超过 1500 行（`shell.c` 1378、`model_section.c` 1390、`input_section.c` 1378、`shell_orientation.c` 213、测试 439）。
- 阶段76验证：自建断言 49238 项（`test_core` 2472、`test_solids` 10870、`test_structures` 11881、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 5842、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 51 个、脚本实际 PASS 比较 111 项、`make test` 总 PASS 行 115（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、官方比较脚本/容差或范围外文件。


## 阶段77目录和接口变化

- 未新增生产源文件或内部头文件；`src/` 保持 73 个 `.c` 文件和 13 个模块/内部 `.h` 文件，测试 `.c` 源文件保持 121 个、内部共享头保持 8 个；`Makefile` 未修改。
- 修改生产文件：`include/shell.h`（106→119 行，`CcxShellGeometry` 新增 `material_cylindrical_defined`/`material_axis_origin[3]`/`material_axis_direction[3]`，声明 `ccx_shell_geometry_set_cylindrical_orientation` 与 `ccx_shell_geometry_material_rotation_at`）、`src/elements/shell_internal.h`（声明 `shell_shape_global_point`，`shell_plane_stress_matrix`/`shell_thermal_strain` 增加可选积分点整体坐标参数，35 行）、`src/elements/shell_orientation.c`（213→374 行，新增 `ccx_shell_geometry_set_cylindrical_orientation`、`ccx_shell_geometry_material_rotation_at`，`apply_section_orientation` 接入圆柱方向，`shell_thermal_strain` 按点旋转）、`src/elements/shell.c`（1378→1435 行，新增 `shell_shape_global_point`，`shell_plane_stress_matrix`/`shell_shear_modulus`/`ccx_shell_stiffness`/`ccx_shell_integration_results` 逐积分点方向，热应变调用更新）、`src/elements/shell_loads.c`（358→363 行，`ccx_shell_thermal_load` 逐积分点平面应力矩阵与热应变）、`src/input/input_section.c`（1378→1372 行，移除壳截面圆柱方向拒绝并更新注释）、`src/model/model_section.c`（1390→1384 行，移除 `ccx_model_add_shell_section_oriented` 圆柱方向拒绝并更新注释）。
- 修改测试文件：`tests/structures/test_structures_shell_orientation.c`（439→698 行，解析测试圆柱接受/退化轴负例更新，新增 `test_shell_orientation_cylindrical`）、`tests/structures/test_structures_common.h`（118→119 行，新增函数原型）、`tests/structures/test_structures_main.c`（59→60 行，新增调用）；所有新增/修改源文件不超过 1500 行（`shell.c` 1435、`input_section.c` 1372、`model_section.c` 1384、测试 698）。
- 阶段77验证：自建断言 49264 项（`test_core` 2472、`test_solids` 10870、`test_structures` 11907、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 5842、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 51 个、脚本实际 PASS 比较 111 项、`make test` 总 PASS 行 115（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、官方比较脚本/容差或范围外文件。
## 阶段78目录和接口变化

- 未新增生产源文件、内部头文件或测试源文件；`src/` 保持 73 个 `.c` 文件和 13 个模块/内部 `.h` 文件，测试 `.c` 源文件保持 121 个、内部共享头保持 8 个；`Makefile` 未修改。
- 修改生产文件：`src/input/input_load.c`（1298→1377 行，新增 `apply_modal_dynamic_boundary`，`parse_boundary_data` 识别模态动力步带 `AMPLITUDE` 的 `*BOUNDARY` 并复用覆盖接口）、`src/analysis/analysis_modal_base.h`（62→67 行，`CcxModalBaseBasis` 新增 `kind` 字段与覆盖基说明）、`src/analysis/analysis_modal_base.c`（577→771 行，抽取 `modal_base_build_basis`、新增 `modal_base_validate_override`，`ccx_modal_build_base_bases` 支持 `*BASE MOTION` 与按振幅分组的步内指定位移覆盖基向量）、`src/analysis/analysis_modal.c`（1016→1019 行，`has_base_motion` 纳入覆盖记录计数，超阻尼线性载荷特解 `particular_a` 分母修正为 `omega2*omega2`）。
- 修改测试与脚本文件：`tests/core/test_core_modal_base_motion.c`（259→373 行，新增 `test_modal_boundary_override_parser`）、`tests/dynamics/test_dynamics_modal_base_motion.c`（975→1100 行，新增 `test_modal_boundary_override_sdof`），并在 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c` 各登记原型与调用；`tests/compare_modal_dynamic_examples.py`（446→486 行，`compare_participation_tables`/`compare_effective_mass_tables` 增加 `quiet` 选项，新增 `compare_modal_mass_tables`，算例列表扩展 `beamdy7`/`beamdy2`–`beamdy6`，保持 `spring5`/`beamdy7bm` 逻辑与容差不变）、`tests/run_official_dynamics.sh`（88→99 行，接入 `beamdy7`、`beamdy2`–`beamdy6` 循环）。所有新增/修改文件不超过 1500 行（`input_load.c` 1377、`analysis_modal_base.c` 771、`analysis_modal.c` 1019、测试 1100）。
- 阶段78验证：自建断言 49396 项（`test_core` 2499、`test_solids` 10870、`test_structures` 11907、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 5947、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 57 个、脚本实际 PASS 比较 129 项、`make test` 总 PASS 行 133（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或范围外文件。

## 阶段79目录和接口变化

- 未新增生产源文件、内部头文件或 C 测试源文件；`src/` 保持 73 个 `.c` 文件和 13 个模块/内部 `.h` 文件，测试 `.c` 源文件保持 121 个、内部共享头保持 8 个；`Makefile` 未修改。
- 新增比较脚本 `tests/compare_contact_examples.py`（174 行：`parse_dat_blocks` 兼容位移块标题行、`average_by_element` 单元积分点应力平均、`compare_values` 容差/最大差统计、`compare_case` 位移与单元平均应力比较、`main` 命令行入口）；修改 `tests/run_official_structures.sh`（30→42 行，在 `b31`/`shell1lin` 后增加 `beamptied1`/`beamptied1noadjust`/`beamptied2` 只读运行与比较循环）。
- 阶段79验证：自建断言保持 49396 项（`test_core` 2499、`test_solids` 10870、`test_structures` 11907、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 5947、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 57→60 个、脚本实际 PASS 比较 129→135 项、`make test` 总 PASS 行 133→139（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、生产 C 代码或 `Makefile`。

## 阶段80目录和接口变化

- 未新增生产源文件、内部头文件或 C 测试源文件；`src/` 保持 73 个 `.c` 文件和 13 个模块/内部 `.h` 文件，测试 `.c` 源文件保持 121 个、内部共享头保持 8 个；`Makefile` 未修改。
- 修改生产文件：`include/analysis.h`（487→489 行，`CcxAnalysisSpec` 新增 `node_file_nset[CCX_NAME_MAX]`/`el_file_elset[CCX_NAME_MAX]` 并更新节点/单元文件频率注释）、`src/input/input_output.c`（795→906 行，新增 `option_occurrence_count`，`handle_node_file`/`handle_el_file` 支持稳态 NSET/ELSET/FREQUENCY 及集合/重复/非法值校验）、`src/input/input.c`（1601→1645 行，新增 `validate_steady_file_filters` 并在 `validate_final_state` 调用）、`src/input/input_step.c`（1062→1064 行，第二分析步复位清空集合名与频率）、`src/analysis/analysis_steady.c`（1447→1449 行，`steady_clear_frequency_outputs` 清空集合名与频率）、`src/analysis/analysis_modal.c`（1019→1021 行，`modal_clear_frequency_outputs` 同步清空）、`src/output/output_frd_steady.c`（621→882 行，新增 `SteadyFrdSelection`、节点/单元选择构造/释放、频率间隔判定、块头节点数参数与所有块写出过滤）。
- 修改测试文件：`tests/core/test_core_steady_file.c`（202→250 行，过滤解析正例/复位/错误用例）、`tests/core/test_core_steady_phs.c`（322 行，旧 FREQUENCY 拒绝改为非法负值）、`tests/dynamics/test_dynamics_steady_frd.c`（879→1119 行，旧 FREQUENCY 拒绝更新并新增 `steady_frd_find_block`/`steady_frd_check_filtered_rows`/`test_steady_frd_filters`）、`tests/dynamics/test_dynamics_common.h`（+1 行原型）、`tests/dynamics/test_dynamics_main.c`（+1 行调用）；所有新增/修改生产与测试源文件均未超过既有最大规模（`input.c` 为既有超长文件 1645 行，`analysis.c` 保持 1495 行）。
- 阶段80验证：自建断言 49551 项（`test_core` 2512、`test_solids` 10870、`test_structures` 11907、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 6089、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 60 个、脚本实际 PASS 比较 135 项、`make test` 总 PASS 行 139（含阶段9集成检查 4 行）；普通干净构建完整 `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建再次完整 `make test` 均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、官方比较脚本/容差或范围外文件。

## 阶段81目录和接口变化

- 新增生产源文件 `src/elements/shell_composite.c`（1219 行）与 `src/model/model_composite.c`（257 行），`src/` 由 73 个 `.c` 增至 75 个、内部头保持 13 个；新增测试源文件 `tests/structures/test_structures_shell_composite.c`（299 行），测试 `.c` 由 121 个增至 122 个、内部共享头保持 8 个；`Makefile` 加入两个生产源文件与一个测试源文件。
- 修改生产文件：`include/model.h`（1031→1059 行，新增 `CCX_SHELL_MAX_LAYERS`、`CcxShellLayer`、`CcxSection.composite/layer_count/layers` 与复合截面接口声明）、`include/shell.h`（119→171 行，新增 `CcxShellCompositeLayer`、复合几何字段与公共接口）、`src/model/model.c`（释放层数组）、`src/model/model_section.c`（1384 行，复合函数移出至新文件）、`src/input/input_internal.h`（+5 行复合解析暂存字段与声明）、`src/input/input_section.c`（1372→1531 行，`COMPOSITE` 选项与逐层解析、`parse_shell_composite_data`）、`src/input/input.c`（1645→1678 行，复合数据行分派/块结束提交/解析末校验）、`src/elements/shell_internal.h`（35→43 行，暴露内部 `shell_shear_modulus`/`shell_transform_matrix`/`shell_transform_result` 与复合内部接口）、`src/elements/shell.c`（1435→1458 行，复合刚度/质量/结果分派），`src/elements/shell_loads.c`（363→390 行，复合热载荷分派与重力/离心等效面密度）、`src/analysis/analysis.c`（1495→1510 行，`build_shell_geometry_temperature` 包装、复合截面校验及屈曲/模态动力/稳态/接触拒绝）、`src/analysis/analysis_internal.h`（+1 行温度接口）、`src/analysis/analysis_static.c`（1156→1158 行，壳刚度/热载荷传温度）、`src/analysis/analysis_results.c`（699→700 行，壳结果传总温度）、`src/analysis/dynamics_system.c`（1386→1362 行，统一调用 `ccx_shell_geometry_build`）、`src/analysis/dynamics.c`（+1 行显式复合壳走一致质量块）、`src/analysis/dynamics_state.c`（+1 行复合壳保留一致质量块）、`src/analysis/nlgeom.c`（1221→1226 行，复合壳非线性入口拒绝）、`src/analysis/nlgeom_kinematics.c`（712→690 行，壳构造统一调用 `ccx_shell_geometry_build`）。
- 修改测试文件：`tests/structures/test_structures_shell_composite.c` 新增并登记于 `test_structures_common.h`（119→120 行）/`test_structures_main.c`（59→61 行）；更新 `tests/structures/test_structures_shell_anisotropic.c` 与 `tests/structures/test_structures_shell_orientation.c` 旧 COMPOSITE 拒绝断言为 MATERIAL 互斥错误。所有新增源文件不超过 1500 行（`shell_composite.c` 1219、`model_composite.c` 257、测试 299）；`input.c` 为既有超长文件 1678 行、`input_section.c` 1531 行、`analysis.c` 1510 行。
- 阶段81验证：自建断言 49599 项（`test_core` 2512、`test_solids` 10870、`test_structures` 11955、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 6089、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 60 个、脚本实际 PASS 比较 135 项、`make test` 总 PASS 行 139（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、官方比较脚本/容差或范围外文件。

## 阶段82目录和接口变化

- 未新增生产源文件、内部头文件或测试源文件；`src/` 保持 75 个 `.c` 文件和 13 个模块/内部 `.h` 文件，测试 `.c` 源文件保持 122 个、内部共享头保持 8 个；`Makefile` 未修改。
- 修改生产文件：`include/analysis.h`（489→496 行，`CcxAnalysisSpec` 新增 `el_print_else`/`el_print_elke`/`el_print_evol`/`el_print_totals`，`CcxStaticResult` 新增 `dynamic_total_internal_energy`/`dynamic_total_kinetic_energy`/`dynamic_total_volume`）、`src/input/input_output.c`（906→958 行，`parse_el_print_data` 接受 `ELSE/ELKE/EVOL` 并校验模态动力与 `TOTALS=ONLY`，`handle_el_print` 解析并校验 `TOTALS`、拒绝 `YES` 与非模态动力）、`src/input/input_step.c`（1064→1085 行，第二分析步复位新增字段，`handle_modal_dynamic` 接受 `SOLVER=ITERATIVE SCALING/CHOLESKY`）、`src/analysis/analysis_modal.c`（1021→1298 行，新增 `modal_energy_element_selected`/`modal_snapshot_energy_totals`/`modal_fill_energy_totals`，模态动力结束计算总量快照数组，频率副本清除新增字段）、`src/analysis/analysis_results.c`（700→703 行，释放三个总量数组）、`src/analysis/analysis_steady.c`（1449→1455 行，清除/拒绝总量字段）、`src/analysis/analysis_eigen.c`（1012→1015 行，拒绝总量字段）、`src/analysis/dynamics_state.c`（844→845 行，`dyn_output_stride` 纳入总量请求）、`src/output/output_dynamic.c`（261→296 行，新增 `write_dat_energy_totals`，仅按需评估线性结果并在快照块后写总量块，`el_print` 检测纳入总量标签）。
- 修改脚本/测试文件：`tests/compare_modal_dynamic_examples.py`（486→585 行，新增总量块解析/比较、`beamdy1` 分支，保持既有算例逻辑容差不变）、`tests/run_official_dynamics.sh`（99 行，循环加入 `beamdy1`）、`tests/core/test_core_modal_dynamic.c`（401→494 行，解析正反例）、`tests/dynamics/test_dynamics_modal.c`（980→1112 行，新增 `test_modal_dynamic_energy_totals` 与 `test_modal_dynamic` 调用）。所有新增/修改源文件不超过 1500 行（`analysis_modal.c` 1298、`input_output.c` 958、`input_step.c` 1085、测试 1112）。
- 阶段82验证：自建断言 49737 项（`test_core` 2535、`test_solids` 10870、`test_structures` 11955、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 6204、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 61 个、脚本实际 PASS 比较 139 项、`make test` 总 PASS 行 143（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或范围外文件。

## 阶段83目录和接口变化

- 未新增生产源文件、内部头文件或测试源文件；`src/` 保持 75 个 `.c` 文件和 13 个模块/内部 `.h` 文件，测试 `.c` 源文件保持 122 个、内部共享头保持 8 个；`Makefile` 未修改。
- 修改生产文件：`include/analysis.h`（496→499 行，`CcxStaticResult` 新增 `dynamic_element_internal_energy`/`dynamic_element_kinetic_energy`/`dynamic_element_volume` 三个按快照连续的逐单元数组指针与注释）、`src/input/input_output.c`（958→972 行，`parse_el_print_data` 允许 `TOTALS=YES` 配合能量标签并拒绝其与 `S/E/PEEQ/CENT/COORD` 混用，`handle_el_print` 接受模态动力 `TOTALS=YES` 并拒绝非模态动力）、`src/analysis/analysis_modal.c`（1298→1366 行，`modal_snapshot_energy_totals` 增加逐单元数组输出参数与写值/未选中清零，`modal_fill_energy_totals` 在 `TOTALS=YES` 时分配逐单元数组并按快照偏移传入）、`src/analysis/analysis_results.c`（703→706 行，释放三个逐单元数组）、`src/output/output_dynamic.c`（296→467 行，新增 `dynamic_energy_set_name`/`dynamic_energy_element_selected`/`write_dat_energy_element_block`/`write_dat_energy_elements`，`write_dat_energy_totals` 复用集合名解析，`write_dat_dynamic_file` 在总量块前调用逐单元块写出）。
- 修改测试文件：`tests/core/test_core_modal_dynamic.c`（494→516 行，更新 `TOTALS=YES` 正例与无 `TOTALS` 错误文本，新增静力 `TOTALS=YES` 与模态动力 `TOTALS=YES`+`S` 混用负例）、`tests/dynamics/test_dynamics_modal.c`（1112→1222 行，扩展 `test_modal_dynamic_energy_totals` 增加 `TOTALS=YES` 双 C3D8 逐单元/总量/输出格式/未选单元/仅 ELSE 分配用例）。所有新增/修改文件不超过 1500 行（`analysis_modal.c` 1366、`input_output.c` 972、`output_dynamic.c` 467、测试 1222）。
- 阶段83验证：自建断言 49758 项（`test_core` 2539、`test_solids` 10870、`test_structures` 11955、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 6221、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 61 个、脚本实际 PASS 比较 139 项、`make test` 总 PASS 行 143（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、比较脚本、`Makefile` 或范围外文件。


## 阶段84目录和接口变化

- 新增生产源文件（3 个 `.c` 和 1 个内部 `.h`，加入 `Makefile` 的 `COMMON_SOURCES`）：`src/elements/solid_face.c`（251 行）与 `src/elements/solid_face.h`（29 行，共享实体面形函数/高斯积分规则与实体面类型判定）、`src/model/model_coupling.c`（888 行，耦合登记、分布耦合权重/主惯量轴/系数、载荷转换与模型校验）、`src/input/input_coupling.c`（199 行，`*DISTRIBUTING` 解析与输入启用的分析请求校验）、`src/analysis/analysis_coupling.c`（80 行，分析请求温度/初始条件/预载/指定位移覆盖参考节点校验）；`src/` 下现有 79 个 `.c` 文件和 14 个模块/内部 `.h` 文件（阶段83为 75 个 `.c` 与 13 个内部 `.h`）。
- 修改生产文件：`include/model.h`（1059→1122 行，新增 `CcxCouplingDefinition`/`CcxDistributingCoupling`、模型字段与 API 声明）、`src/model/model.c`（释放分布耦合节点/权重/系数数组与耦合登记）、`src/model/model_contact.c`（新增通用 `ccx_model_validate_solid_face_surface` 并包装 `ccx_model_validate_section_print_surface`，改用共享 `ccx_solid_face_element_supported`，1014 行）、`src/output/output_section_print.c`（697→468 行，删除本地面形函数/高斯规则副本并复用 `solid_face` 共享辅助）、`src/input/input_internal.h`（`BLOCK_DISTRIBUTING`、`distributing_rotational_mask` 与函数声明，366 行）、`src/input/input.c`（块结束/数据行/关键字分派、KINEMATIC 耦合登记、解析末分布耦合与请求校验，1710 行，既有超长文件）、`src/input/input_load.c`（新增 `apply_cload_node` 并用于直接节点与节点集合 `*CLOAD`，1394 行）、`src/analysis/analysis.c`（模型校验调用分布耦合模型/请求校验，1516 行）、`src/analysis/analysis_internal.h`（新增 `analysis_validate_distributing_spec` 声明）、`Makefile`（加入 4 个新生产源文件与 1 个新测试源文件，329 行）。
- 新增测试/脚本：`tests/core/test_core_distributing.c`（275 行，加入 `CORE_TEST_SOURCES`）与 `tests/compare_coupling_examples.py`（178 行，Python 标准库），修改 `tests/core/test_core_common.h`（125 行）/`tests/core/test_core_main.c`（94 行）登记两个测试函数、`tests/run_official_structures.sh`（55 行，追加耦合算例循环）。所有新增生产/测试/脚本文件均不超过 1500 行；`src/input/input.c`（1710 行）、`src/analysis/analysis.c`（1516 行）为既有规模基线附近。
- 阶段84验证：自建断言 49849 项（`test_core` 2630、`test_solids` 10870、`test_structures` 11955、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 693、`test_dynamics` 6221、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 66 个、脚本实际 PASS 比较 144 项、`make test` 总 PASS 行 148（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、既有比较脚本/容差或范围外文件。

## 阶段85目录和接口变化

- 新增生产源文件 `src/materials/material_johnson_cook.c`（474 行）并加入 `Makefile` 的 `COMMON_SOURCES`；`src/` 下现有 80 个 `.c` 文件，内部头保持 14 个；新增测试源文件 `tests/material/test_material_johnson_cook.c`（567 行）并加入 `MATERIAL_TEST_SOURCES`，测试 `.c` 源文件增至 123 个，内部共享头保持 8 个。
- 修改生产文件：`include/model.h`（1122→1140 行，`CCX_PLASTIC_HARDENING_JOHNSON_COOK=3`、JC 参数字段与 `ccx_model_set_johnson_cook`/`ccx_model_set_rate_dependent` 声明）、`include/material_nl.h`（66→79 行，历史字段 `plastic_strain_rate`、JC 相判定/更新/恢复接口）、`src/model/model_material.c`（1467→1618 行，允许 JC 硬化类型并新增参数校验保存函数）、`src/input/input_internal.h`（`BLOCK_RATE_DEPENDENT` 与解析/处理声明）、`src/input/input_material.c`（1405→1599 行，忽略空白名称比较、JC `*PLASTIC` 数据解析、`*RATE DEPENDENT` 解析/处理、组合限制消息）、`src/input/input.c`（1710→1742 行，关键字/数据块分派、材料上下文、解析末 JC/rate 配对校验）、`src/materials/material_nl.c`（1292→1322 行，JC 分派、无时间增量拒绝，原有 J2/蠕变路径不变）、`src/materials/material_plane_stress.c`（317 行，平面应力入口拒绝 JC）、`src/analysis/nlgeom.c`（1226→1264 行，JC 模型识别与 `NLGEOM`/接触绑定/非三维实体拒绝）、`src/analysis/nlgeom_solid.c`（1330→1347 行，JC 二维/大变形拒绝及零时间增量状态恢复分派）、`src/analysis/analysis.c`（1516→1535 行，模型校验 JC/rate 配对）、`Makefile`（新增生产/测试源）。
- 修改测试文件：`tests/material/test_material_common.h`（290→294 行，新增 3 个测试函数声明）、`tests/material/test_material_main.c`（75→78 行，调用新测试）、`tests/material/test_material_parser.c`（982→983 行，更新旧 JC 不支持断言）。所有新增/修改文件均不超过 1500 行（`material_johnson_cook.c` 474、测试 567；`src/input/input.c` 1742 与 `src/analysis/analysis.c` 1535 为既有规模基线附近）。
- 阶段85验证：自建断言 49947 项（`test_core` 2630、`test_solids` 10870、`test_structures` 11955、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6503、`test_contact` 693、`test_dynamics` 6221、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 66 个、脚本实际 PASS 比较 144 项、`make test` 总 PASS 行 148（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、既有比较脚本/容差或范围外文件。

## 阶段86目录和接口变化

- 新增生产源文件（3 个 `.c` 和 1 个内部 `.h`，加入 `Makefile` 的 `COMMON_SOURCES`）：`src/analysis/analysis_modal_adaptive.c`（445 行，自适应时间步/`DELTMX`/TIME POINTS 落点/`STEADY STATE` 循环与时间点辅助）、`src/analysis/analysis_modal_internal.h`（64 行，模态动力循环共享上下文与辅助接口）、`src/analysis/analysis_timepoints.c`（139 行，`*TIME POINTS` 集合查找/追加/校验）、`src/input/input_time_points.c`（229 行，`*TIME POINTS` 解析与块结束）；`src/` 下现有 83 个 `.c` 文件和 15 个内部 `.h` 文件（阶段85为 80 个 `.c` 与 14 个内部 `.h`）。
- 修改生产文件：`include/analysis.h`（`CcxTimePointSet`、`modal_dynamic_deltmx`/`modal_dynamic_steady`/`modal_dynamic_precision`/`node_print_timepoints`/`time_point_sets` 字段与集合 API，525 行）、`src/analysis/analysis.c`（初始化 `modal_dynamic_deltmx=1e30`、释放时间点集合并调用集合管理，1535→1544 行）、`src/analysis/analysis_modal.c`（导出 `ccx_modal_project_forces`/`ccx_modal_integrate_step`/`ccx_modal_assemble_global`/`ccx_modal_extract_free`、新增稳态/DELTMX/基础运动组合校验与自适应/稳态分支，1366→1430 行）、`src/input/input_step.c`（`*MODAL DYNAMIC` 选项重写支持 `DIRECT=NO`/`DELTMX`/`STEADY STATE`/别名及数据行精度语义、步复位字段，1085→1193 行）、`src/input/input_output.c`（`*NODE PRINT,TIMEPOINTS` 解析与冲突/步类型校验、`*EL PRINT`/`*CONTACT PRINT` TIMEPOINTS 明确未实现，972→1024 行）、`src/input/input_section_print.c`（`*SECTION PRINT,TIMEPOINTS` 明确未实现，161→166 行）、`src/input/input_internal.h`（`BLOCK_TIME_POINTS`、解析状态字段与函数声明，369→375 行）、`src/input/input.c`（`*TIME POINTS` 数据块结束/分派/关键字处理、解析末校验、步复位与集合上下文重置，1742→1766 行）、`Makefile`（加入新生产/测试源文件，336 行）。
- 修改测试与脚本：新增 `tests/core/test_core_modal_adaptive.c`（395 行）与 `tests/dynamics/test_dynamics_modal_adaptive.c`（283 行），登记于 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c` 与 `Makefile`；更新 `tests/core/test_core_modal_dynamic.c` 旧 `DIRECT=NO` 拒绝断言；扩展 `tests/compare_modal_dynamic_examples.py`（585→708 行）新增 `beamdy14`–`beamdy17` 增量/时间/位移比较分支并接入 `tests/run_official_dynamics.sh`（99→110 行）。测试 `.c` 源文件增至 125 个，内部共享头保持 8 个。所有新增/修改源和测试文件均不超过 1500 行（`src/input/input.c` 1766 与 `src/analysis/analysis.c` 1544 为既有规模基线附近）。
- 阶段86验证：自建断言 50074 项（`test_core` 2723、`test_solids` 10870、`test_structures` 11955、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6503、`test_contact` 693、`test_dynamics` 6255、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 70 个、脚本实际 PASS 比较 156 项、`make test` 总 PASS 行 160（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、既有比较脚本容差或范围外文件。

## 阶段87目录和接口变化

- 新增生产源文件 `src/elements/solid_orientation.c`（296 行，加入 `Makefile` 的 `COMMON_SOURCES`）：迁出 `ccx_solid_geometry_set_orientation`/`ccx_solid_geometry_set_cylindrical_orientation`/`ccx_solid_orientation_axes_at`，新增方向兼容检查、`solid_material_full_matrix`；`src/` 下现有 84 个 `.c` 文件，内部头保持 15 个（`solid_internal.h` 增加 `solid_material_full_matrix` 声明、移除容差宏到 `include/model.h`）。
- 修改生产文件：`include/model.h`（1140→1144 行，新增 `CCX_SOLID_ORIENTATION_TOL` 与 `ccx_model_validate_solid_orientations` 声明）、`include/material.h`（新增 `ccx_elastic_matrix_plane_stress_condense`/`ccx_elastic_matrix_plane_stress_ezz` 声明，151 行）、`src/model/model_section.c`（1384→1523 行，新增 `orientation_check_solid_type`/`ccx_model_validate_solid_orientations` 并把截面方向拒绝条件放开到二维实体）、`src/materials/material.c`（1253→1276 行，公开缩聚函数并新增矩阵 εzz 辅助与包装）、`src/elements/solid_geometry.c`（1507→1351 行，迁出方向函数、重写 `solid_material_matrix` 支持二维旋转/缩聚、二维各向异性沙漏按中心点坐标旋转）、`src/elements/solid_internal.h`（74→79 行，新增辅助声明）、`src/elements/solid_loads.c`（665→699 行，二维热应变方向旋转与面外剪切检查）、`src/elements/solid_results.c`（555→562 行，平面应力 εzz 使用旋转后完整矩阵）、`src/input/input.c`（1766→1771 行，解析末调用实体方向兼容校验）、`src/analysis/analysis.c`（1544→1547 行，模型校验调用实体方向兼容校验）、`Makefile`（加入新生产/测试源文件）。`input.c`/`analysis.c`/`model_section.c` 为既有接近 1500 行基线后的规模，新增代码均为常量规模逻辑。
- 新增测试文件：`tests/core/test_core_2d_orientation.c`（119 行，登记 `tests/core/test_core_common.h`/`test_core_main.c`/`Makefile` 的 `CORE_TEST_SOURCES`）与 `tests/solids/test_solids_2d_orientation.c`（232 行，登记 `tests/solids/test_solids_common.h`/`test_solids_main.c`/`Makefile` 的 `SOLID_TEST_SOURCES`）；测试 `.c` 源文件增至 127 个，内部共享头保持 8 个；修改 `tests/core/test_core_advanced_parsers.c`、`tests/core/test_core_2d_anisotropic.c`、`tests/solids/test_solids_2d_anisotropic.c` 的旧二维方向拒绝断言。所有新增/修改测试文件均不超过 1500 行。
- 阶段87验证：自建断言 50173 项（`test_core` 2751、`test_solids` 10941、`test_structures` 11955、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6503、`test_contact` 693、`test_dynamics` 6255、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 70 个、脚本实际 PASS 比较 156 项、`make test` 总 PASS 行 160（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、既有比较脚本容差或范围外文件。

## 阶段88目录和接口变化

- 未新增生产源文件或内部头文件；`src/` 下仍为 84 个 `.c` 文件与 15 个内部 `.h` 文件。新增测试源文件 `tests/material/test_material_stage88.c`（344 行，2 个测试函数）并加入 `Makefile` 的 `MATERIAL_TEST_SOURCES`，测试 `.c` 源文件增至 128 个，内部共享头保持 8 个。
- 修改生产文件：`src/materials/material_nl.c`（1322→1532 行，新增 `material_j2_isotropic_evaluate` 并在 `material_j2_update_isotropic`/`material_j2_hardening_residual`/`material_j2_evaluate_hardening` 中支持负硬化斜率区间二分、无根报错、切线中心差分回退与曲线正屈服检查）、`src/materials/material_plane_stress.c`（317→321 行，解除 JC 拒绝、零时间增量走弹性恢复、JC 外层容差适配与注释）、`src/analysis/nlgeom.c`（1264→1277 行，放开二维实体 JC 校验并新增二维 JC+材料方向拒绝）、`src/analysis/nlgeom_solid.c`（1347→1342 行，移除二维 JC 专用拒绝并调整零时间增量分支使平面应力 JC 也走平面应力恢复/更新）、`src/model/model_material.c`（1618→1607 行，允许 `*PLASTIC`/`*CYCLIC HARDENING` 软化曲线并更新注释）、`Makefile`（加入新测试源文件）。`material_nl.c` 1532 行与既有 `model_material.c` 1607 行为存量规模基线附近，其余修改文件均低于 1500 行。
- 修改测试文件：`tests/material/test_material_common.h`（+2 行声明）、`tests/material/test_material_main.c`（+2 行调用）、`tests/material/test_material_johnson_cook.c`（565 行，旧 CPE4 二维 JC 拒绝改为二维 `NLGEOM` 拒绝）、`tests/material/test_material_parser.c`（983→964 行，移除旧软化曲线报错用例）；所有新增/修改测试文件均不超过 1500 行。
- 阶段88验证：自建断言 50250 项（`test_core` 2751、`test_solids` 10941、`test_structures` 11955、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6580、`test_contact` 693、`test_dynamics` 6255、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 70 个、脚本实际 PASS 比较 156 项、`make test` 总 PASS 行 160（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、既有比较脚本容差或范围外文件。

## 阶段89目录和接口变化

- 未新增生产源文件或内部头文件；`src/` 下仍为 84 个 `.c` 文件与 15 个内部 `.h` 文件。修改生产文件：`include/analysis.h`（525→526 行，`CcxAnalysisSpec` 新增 `perturbation`）、`include/element.h`（新增 `ccx_solid_initial_displacement_stiffness` 声明，164 行）、`src/elements/solid_stiffness.c`（325→499 行，新增单位置三维实体预载位移初始位移切线增量函数）、`src/input/input_step.c`（1193→1243 行，`*STEP` 选项/第二分析步/步复位与类型限制）、`src/input/input_steady.c`（545→550 行，稳态步拒绝 PERTURBATION）、`src/input/input.c`（1771→1776 行，解析末扰动步类型校验）、`src/analysis/analysis_eigen.c`（1015→1040 行，预载三维实体 PERTURBATION 调用新切线）、`Makefile`（加入 3 个新测试源文件，343 行）。新增源文件均无版权/许可证/作者/来源声明，所有函数定义前有中文功能/参数/返回值注释。
- 新增测试文件（共 266 行）：`tests/core/test_core_perturbation.c`（101 行）、`tests/eigen/test_eigen_perturbation.c`（91 行）、`tests/structures/test_structures_perturbation.c`（74 行），并登记于 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/eigen/test_eigen_common.h`/`test_eigen_main.c`、`tests/structures/test_structures_common.h`/`test_structures_main.c` 与 `Makefile` 的 `CORE_TEST_SOURCES`/`EIGEN_TEST_SOURCES`/`STRUCT_TEST_SOURCES`；测试 `.c` 源文件数相应增加 3 个。修改比较脚本 `tests/compare_stage4_examples.py`（148→157 行）、`tests/compare_modal_dynamic_examples.py`（708→709 行）与 `tests/run_official_eigen.sh`（21 行）、`tests/run_official_dynamics.sh`（110 行）仅追加新算例分支/循环项。
- 阶段89验证：自建断言 50289 项（`test_core` 2774、`test_solids` 10941、`test_structures` 11962、`test_eigen` 1967、`test_nlgeom` 6528、`test_material` 6580、`test_contact` 693、`test_dynamics` 6255、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 73 个、脚本实际 PASS 比较 161 项、`make test` 总 PASS 行 165（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、既有脚本容差或范围外文件。

## 阶段90目录和接口变化

- 未新增生产源文件或内部头文件；`src/` 下仍为 84 个 `.c` 文件与 15 个内部 `.h` 文件。新增测试源文件 `tests/core/test_core_stage90.c`（288 行，3 个测试函数）与 `tests/structures/test_structures_stage90.c`（243 行，2 个测试函数），登记于 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/structures/test_structures_common.h`/`test_structures_main.c` 与 `Makefile` 的 `CORE_TEST_SOURCES`/`STRUCT_TEST_SOURCES`；新增比较脚本 `tests/compare_dcoup_examples.py`（141 行）；测试 `.c` 源文件增至 130 个，内部共享头保持 8 个。
- 修改生产文件：`include/element_types.h`（新增 `CCX_ELEMENT_DCOUP3D` 与 `CCX_CATEGORY_DCOUP`，114 行）、`src/elements/element_types.c`（DCOUP3D 表项，102 行）、`include/model.h`（`CcxDistributingCoupling.orientation_index` 与 `ccx_model_add_distributing_coupling_oriented` 声明，1149 行）、`include/analysis.h`（`CcxAnalysisSpec.node_print_totals`/`CcxPreloadPrintSpec.node_print_totals`，528 行）、`src/model/model_coupling.c`（1053 行，方向局部基与载荷投影、方向索引保存、oriented 接口包装）、`src/model/model_section.c`（DCOUP3D 截面接受与方向拒绝，+23 行）、`src/input/input_internal.h`（+52 行：`BLOCK_DISTRIBUTING_COUPLING`、延迟单元/延迟耦合结构、`coupling_orientation_index`、声明）、`src/input/input_contact.c`（`*COUPLING,ORIENTATION` 解析与分布方向/未知/空值校验）、`src/input/input_load.c`（`*KINEMATIC`+ORIENTATION 拒绝）、`src/input/input_coupling.c`（701 行，独立 `*DISTRIBUTING COUPLING` 解析/延迟/方程生成，+506 行）、`src/input/input_mesh.c`（578 行，DCOUP3D 前向节点延迟与解析结束建立，+115 行）、`src/input/input_section.c`（1549 行，DCOUP3D 集合截面与前向单元延迟截面）、`src/input/input.c`（1565 行，块分派/结束、解析顺序、清理、TOTALS 与最终校验）、`src/input/input_output.c`（1050 行，`*NODE PRINT,TOTALS` 解析）、`src/input/input_step.c`（预载快照复制与第二分析步复位）、`src/input/input_material.c`（DCOUP3D 方向规则跳过）、`src/output/output.c`（预载快照恢复总计字段）、`src/output/output_dat.c`（1332 行，总计块写出与 `TOTALS=ONLY` 抑制逐节点 RF 块）、`src/analysis/analysis.c`（1565 行，验证跳过 DCOUP3D 与激活参考节点 3 平移自由度）、`src/analysis/analysis_static.c`（1175 行，DCOUP3D 零贡献跳过与非线性组合拒绝）、`src/analysis/analysis_results.c`、`src/analysis/analysis_eigen.c`、`src/analysis/analysis_modal.c`、`src/analysis/analysis_modal_base.c`、`src/analysis/analysis_steady.c`、`src/analysis/dynamics.c`、`src/analysis/dynamics_system.c`、`src/analysis/dynamics_state.c`、`src/analysis/nlgeom.c`（DCOUP3D 跳过或组合拒绝）；`Makefile`（加入两个新测试源文件，+2 行）。
- 修改测试与脚本：更新 `tests/core/test_core_parsers.c`/`test_core_distributing.c` 两条旧未实现/未知方向断言，`tests/core/test_core_common.h`/`test_core_main.c`/`tests/structures/test_structures_common.h`/`test_structures_main.c` 登记新测试，`tests/run_official_structures.sh`（68 行）追加 `coupling7`/`coupling10` 与 `distcoup*` 循环；`tests/compare_coupling_examples.py` 既有逻辑/容差不变；所有新增/修改测试文件均不超过 1500 行。
- 阶段90验证：自建断言 50390 项（`test_core` 2835、`test_solids` 10941、`test_structures` 12002、`test_eigen` 1967、`test_nlgeom` 6528、`test_material` 6580、`test_contact` 693、`test_dynamics` 6255、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 78 个、脚本实际 PASS 比较 167 项、`make test` 总 PASS 行 171（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、既有脚本容差或范围外文件。

## 阶段91目录和接口变化

- 未新增生产源文件或内部头文件；`src/` 下仍为 84 个 `.c` 文件与 15 个内部 `.h` 文件。修改生产文件：`include/analysis.h`（`CcxAnalysisSpec.el_file_the`、`CcxStaticResult.element_mechanical_strain`/`nodal_mechanical_strain`）、`include/element.h`（`CcxSolidPointResult.mechanical_strain`）、`src/input/input_output.c`（`THE` 解析与 `*EL PRINT,THE` 拒绝）、`src/input/input.c`（`*EL FILE` 空块校验、梁截面材料前向引用延迟）、`src/input/input_step.c`/`src/analysis/analysis_modal.c`/`src/analysis/analysis_steady.c`（第二分析步/频率输出复位）、`src/analysis/analysis_eigen.c`（模态结果请求与输出拒绝表纳入 THE）、`src/elements/solid_results.c`（积分点机械应变）、`src/elements/shell.c`/`src/elements/shell_composite.c`（壳/复合壳积分点机械应变）、`src/analysis/analysis_results.c`（线性结果机械应变累计/外推/平均与结果释放）、`src/analysis/analysis_static.c`（线性静力分配及非线性 THE 拒绝）、`src/output/output_frd.c`（MESTRAIN/THSTRAIN 写出与静态步头条件）、`src/input/input_mesh.c`（嵌套 ELSET 引用）、`src/input/input_internal.h`（`CcxPendingSection` 类型/梁字段与延迟梁接口声明）、`src/input/input_section.c`（延迟梁截面记录/解析创建）、`src/input/input_mesh.c`/`src/input/input_section.c` 相关函数注释。`Makefile` 增加测试源。
- 新增测试源 `tests/core/test_core_stage91.c`（272 行，3 个测试函数），登记于 `tests/core/test_core_common.h`/`test_core_main.c` 与 `Makefile` 的 `CORE_TEST_SOURCES`；测试 `.c` 源文件由 134 个（git 已跟踪）增至 135 个，内部共享头保持 8 个。修改测试/脚本：`tests/compare_solid_examples.py`（`MESTRAIN`/`THSTRAIN` 解析、`compare_thermal_frd`、`beamlin` 位移容差与跳过应力标记）、`tests/run_official_solids.sh`（加入 `beamt`/`beamt2`/`beamt3`/`beam8t`）、`tests/run_official_structures.sh`（加入 `beamlin`）。所有新增/修改测试文件均不超过 1500 行。
- 阶段91验证：自建断言 50431 项（`test_core` 2876、`test_solids` 10941、`test_structures` 12002、`test_eigen` 1967、`test_nlgeom` 6528、`test_material` 6580、`test_contact` 693、`test_dynamics` 6255、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 83 个、脚本实际 PASS 比较 177 项、`make test` 总 PASS 行 181（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、既有脚本容差或范围外文件。
## 阶段92目录和接口变化

- 新增生产源文件 `src/input/input_equation.c`（287 行，加入 `Makefile` 的 `COMMON_SOURCES`）：承载 `*EQUATION` 普通方程解析（从 `src/input/input_load.c` 迁出 101 行，`input_load.c` 1400→1299 行）及 `*EQUATION,REMOVE`/`REMOVE ALL` 选项和数据行解析、节点/节点集/自由度范围移除；`src/` 下现有 85 个 `.c` 文件和 15 个模块/内部 `.h` 文件（阶段91为 84 个 `.c` 与 15 个内部 `.h`）。
- 修改生产文件：`include/model.h`（新增 `ccx_model_remove_equation_dof`/`ccx_model_remove_all_equations`/`ccx_model_copy_equations`/`ccx_model_free_equation_snapshot` 声明，1157 行）、`include/analysis.h`（`CcxAnalysisSpec` 新增 `preload_equations`/`preload_equation_count`，533 行）、`src/model/model_contact.c`（新增方程移除、清空、深拷贝快照与释放实现，1165 行）、`src/input/input_internal.h`（解析器状态新增 `equation_mode`，435 行）、`src/input/input.c`（`BLOCK_EQUATION` 结束处理区分普通/REMOVE/REMOVE ALL 并清空全部方程，1853 行，较阶段91 1841 行 +12）、`src/input/input_step.c`（`snapshot_preload` 深拷贝原始方程到分析请求，1254 行，+8）、`src/analysis/analysis.c`（`ccx_analysis_spec_free` 释放方程快照，新增 `ccx_analysis_apply_preload_equations`，1584 行，+19）、`src/analysis/analysis_internal.h`/`dynamics_internal.h`（声明预载方程应用辅助，65/107 行）、`src/analysis/analysis_eigen.c`/`dynamics.c`（预载静力模型副本应用方程快照，各 +1 行）；`Makefile` 加入新生产源与 3 个测试源。历史记录原文保留。
- 新增测试源文件（合计 517 行）：`tests/core/test_core_equation_remove.c`（349 行，3 个测试函数）、`tests/eigen/test_eigen_equation_remove.c`（95 行，1 个测试函数）、`tests/dynamics/test_dynamics_equation_remove.c`（73 行，1 个测试函数），登记于 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/eigen/test_eigen_common.h`/`test_eigen_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c` 与 `Makefile` 源列表；测试 `.c` 源文件由 135 个增至 138 个，内部共享头保持 8 个；所有新增/修改生产与测试文件不超过既有规模基线（`src/input/input.c` 1853、`src/analysis/analysis.c` 1584 为既有超长文件延续，其余新增/修改文件均低于 1500 行）。
- 阶段92验证：自建断言 50504 项（`test_core` 2931、`test_solids` 10941、`test_structures` 12002、`test_eigen` 1977、`test_nlgeom` 6528、`test_material` 6580、`test_contact` 693、`test_dynamics` 6263、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 83 个、脚本实际 PASS 比较 177 项、`make test` 总 PASS 行 181（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、官方比较脚本/容差或范围外文件。

## 阶段93目录和接口变化

- 未新增生产 `.c` 或内部 `.h` 文件（`src/` 仍为 85 个 `.c` 与 15 个内部 `.h`）；新增测试源 `tests/core/test_core_modal_multistep.c`（150 行）、`tests/dynamics/test_dynamics_modal_multistep.c`（239 行），测试 `.c` 源文件由 138 个增至 140 个、内部共享头保持 8 个，登记于对应 `common.h`/`main.c` 与 `Makefile`。修改生产文件：`include/analysis.h`（624 行，新增 `CcxModalDynamicStep`、`CcxAnalysisSpec.has_previous_modal_dynamic/previous_modal_dynamic`、`CcxStaticResult.dynamic_step_numbers` 与快照辅助声明）、`src/analysis/analysis.c`（1770 行，新增 `ccx_analysis_modal_step_snapshot`/`ccx_analysis_modal_step_apply`、释放前一模态步数组）、`src/analysis/analysis_modal.c`（1696 行，拆分 `modal_validate_common`/`modal_annotate_snapshots`/`modal_run_step`/`ccx_analyze_modal_dynamic` 支持两步模态动力与按步能量选择）、`src/analysis/analysis_results.c`（释放 `dynamic_step_numbers`）、`src/input/input_step.c`（1373 行，第三步解析/模态步快照/阻尼复位/选项拒绝）、`src/input/input.c`（1859 行，第三步最终校验）、`src/input/input_steady.c`（560 行，第三步稳态/基础运动拒绝）、`src/input/input_load.c`（1304 行，第三步步内振幅边界拒绝）、`src/model/model.c`（576 行，节点集合重复成员去重）、`src/output/output.c`（594 行，`.sta` 按步号/局部时间）、`src/output/output_dynamic.c`（526 行，`.dat` 按快照步选择请求与频率）、`src/output/output_frd.c`（1308 行，`.frd` 按快照步选择请求与频率）；修改测试/脚本：`tests/compare_modal_dynamic_examples.py`（709→858 行）、`tests/run_official_dynamics.sh`（110→119 行）、core/dynamics 共享头与入口；`Makefile` 加入两个新测试源。所有新增测试/脚本低于 1500 行；`src/analysis/analysis_modal.c` 因阶段93拆分增长超过约 1500 行（既有 `src/analysis/analysis.c`、`src/input/input.c` 等既有超长文件延续）。

## 阶段94目录和接口变化

- 未新增生产 `.c` 或内部 `.h` 文件（`src/` 仍为 85 个 `.c` 与 15 个内部 `.h`）；新增测试源 `tests/core/test_core_boundary_op.c`（209 行）、`tests/eigen/test_eigen_boundary_op.c`（102 行）、`tests/dynamics/test_dynamics_boundary_op.c`（55 行），测试 `.c` 源文件由 140 个增至 143 个、内部共享头保持 8 个，登记于对应 `common.h`/`main.c` 与 `Makefile`。修改生产文件：`include/model.h`（1162 行，新增 `ccx_model_clear_constraints`/`ccx_model_copy_constraints`/`ccx_model_free_constraint_snapshot` 声明）、`include/analysis.h`（627 行，新增 `preload_constraints`/`preload_constraint_count`/`preload_constraint_capacity`）、`src/model/model_load.c`（1040 行，清空/深拷贝/释放约束实现）、`src/input/input_internal.h`（437 行，新增 `boundary_op_new`/`boundary_op_defined`）、`src/input/input_load.c`（1432 行，`parse_boundary_op`/`reject_load_op_option`/`handle_boundary` 扩展与载荷 OP 拒绝）、`src/input/input_step.c`（1384 行，`snapshot_preload` 拷贝约束快照）、`src/analysis/analysis.c`（1786 行，释放约束快照与 `ccx_analysis_apply_preload_constraints`）、`src/analysis/analysis_internal.h`（66 行）与 `src/analysis/dynamics_internal.h`（108 行）声明预载约束应用辅助、`src/analysis/analysis_eigen.c`（1045 行）与 `src/analysis/dynamics.c`（768 行）预载模型副本应用约束快照；`Makefile`（+3 行）加入三个新测试源。所有新增/修改测试与生产文件除既有超长文件外均低于约 1500 行；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或官方比较脚本/容差。

## 阶段95目录和接口变化

- 未新增生产 `.c` 或内部 `.h` 文件（`src/` 仍为 85 个 `.c` 与 15 个内部 `.h`）；新增测试源 `tests/core/test_core_plane8r.c`（136 行）、`tests/solids/test_solids_plane8r.c`（524 行）、`tests/nlgeom/test_nlgeom_plane8r.c`（152 行），测试 `.c` 源文件由 143 个增至 146 个、内部共享头保持 8 个，登记于对应 `common.h`/`main.c` 与 `Makefile`。修改生产文件：`include/element_types.h`（116 行，新增 `CCX_ELEMENT_CPS8R`/`CCX_ELEMENT_CPE8R`）、`src/elements/element_types.c`（104 行，新增两类型表项）、`include/model.h`（1162 行，面节点数量注释更新为 2/3/4/6/8）、`src/elements/solid_geometry.c`（1355 行，类型积分规则、平面应变判定、质量/体力积分规则）、`src/elements/solid_data.c`（277 行，注释）、`src/elements/solid_results.c`（568 行，外推基函数族）、`src/output/output_frd.c`（1310 行，FRD 类型码）、`src/analysis/nlgeom.c`（1283 行，二维支持/错误消息列表）、`src/analysis/nlgeom_solid.c`（1351 行，二维材料/几何/超弹性支持列表、平面应力判定与错误消息）、`src/model/model_contact.c`（1187 行，允许二维实体 2/3 节点线边表面记录与面内法向判定）、`src/analysis/dynamics.c`（799 行，实体 QUAD8/HEX20 负行和集中质量对角缩放回退）。修改测试/脚本：`tests/compare_solid_examples.py`（603 行，无位移参考时跳过位移比较）、`tests/run_official_solids.sh`（31 行，加入 `planestress`/`planestress2`）、`tests/solids/test_solids_support.c`（786 行，`solid_test_types` 18 项与平面应变判定）、其余共享头/入口登记；`Makefile`（358 行）加入三个测试源。所有新增/修改文件低于 1500 行（既有超长文件 `src/analysis/analysis.c`、`src/input/input.c` 等不在本阶段修改范围）；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或官方比较脚本容差。

## 阶段96目录和接口变化

- 未新增生产 `.c` 或内部 `.h` 文件（`src/` 仍为 85 个 `.c` 与 15 个内部 `.h`）；新增测试源 `tests/core/test_core_stage96.c`（159 行）、`tests/solids/test_solids_nodal_thickness.c`（403 行），测试 `.c` 源文件由 146 个增至 148 个、内部共享头保持 8 个，登记于 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/solids/test_solids_common.h`/`test_solids_main.c` 与 `Makefile` 的 `CORE_TEST_SOURCES`/`SOLID_TEST_SOURCES`。
- 修改生产文件：`include/model.h`（1168 行，`CcxSection.nodal_thickness` 注释扩展与 `ccx_model_add_section_nodal_oriented` 声明）、`include/element.h`（172 行，`CcxSolidGeometry.variable_thickness`/`node_thickness[]`、`ccx_solid_geometry_set_nodal_thickness`/`ccx_solid_shape_thickness` 声明）、`src/model/model_section.c`（1624 行，实体截面实现重构支持节点厚度标志与二维平面实体校验、节点厚度校验扩展、验证函数扩展）、`src/input/input_internal.h`（439 行，`CcxPendingSection.nodal_thickness` 与解析器 `section_nodal_thickness`）、`src/input/input_section.c`（1674 行，`*SOLID SECTION,NODAL THICKNESS` 解析/校验/延迟截面与 `*NODAL THICKNESS` 注释）、`src/input/input.c`（1877 行，实体截面块结束创建节点厚度截面、拒绝数据行）、`src/elements/solid_geometry.c`（1449 行，几何字段初始化、节点厚度设置/插值函数、测度与沙漏厚度插值）、`src/elements/solid_loads.c`（717 行，二维压力边插值厚度）、`src/analysis/analysis.c`（1799 行，`build_solid_geometry` 设置节点厚度）、`src/analysis/dynamics_system.c`（1378 行，`dyn_build_solid_geometry` 设置节点厚度）、`src/analysis/nlgeom_kinematics.c`（703 行，非线性缓存几何设置节点厚度）、`src/analysis/nlgeom_solid.c`（1359 行，二维非线性测度使用插值厚度）。
- 修改测试/脚本：`tests/compare_solid_examples.py`（640 行，新增 `compare_plane_frd_displacement` 与 `planestress4` 分支）、`tests/run_official_solids.sh`（31 行，加入 `planestress4`）、core/solids 共享头与入口；`Makefile`（360 行）加入两个新测试源。所有新增/修改文件均低于 1500 行（既有超长文件 `src/input/input.c`、`src/analysis/analysis.c` 等延续）；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、仓库其他文件或官方比较容差（新增 planestress4 分支的位移容差）。

## 阶段96验证记录

- 自建断言 51714→51884 项（`test_core` 3042→3078、`test_solids` 11427→11561，其余不变）；官方算例 86→87 个、脚本实际 PASS 比较 183→184 项、`make test` 总 PASS 行 187→188（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。

## 阶段97目录和接口变化

- 未新增生产 `.c` 或内部 `.h` 文件（`src/` 仍为 85 个 `.c` 与 15 个内部 `.h`）；新增测试源 `tests/core/test_core_stage97.c`（378 行）与官方比较脚本 `tests/compare_beamfsh1_examples.py`（220 行），测试 `.c` 源文件由 148 个增至 149 个、内部共享头保持 8 个，登记于 `tests/core/test_core_common.h`/`test_core_main.c` 与 `Makefile` 的 `CORE_TEST_SOURCES`。
- 修改生产文件：`include/analysis.h`（632 行，新增 `CcxModalDynamicStep`/`CcxPreloadPrintSpec`/`CcxAnalysisSpec` 的 `el_print_me`/`el_file_me` 字段）、`src/input/input_output.c`（1088 行，ME 解析/EL FILE ME 静态限制）、`src/input/input.c`（1880 行，EL FILE 空块校验含 ME 与 `>**` 注释标记跳过）、`src/input/input_material.c`（1676 行，超弹性默认体积系数替换）、`src/input/input_step.c`（1387 行，预载快照与第二分析步复位含 ME）、`src/analysis/analysis.c`（+4 行快照字段）、`src/analysis/analysis_modal.c`（1698 行，复位 ME）、`src/analysis/analysis_steady.c`（1462 行，复位/输出接入 ME）、`src/analysis/analysis_eigen.c`（1046 行，ME 请求与振型结果、质量阈值 `1e-30`）、`src/analysis/analysis_static.c`（+3 行 THE/ME 线性静力限制）、`src/analysis/dynamics_state.c`（852 行，步长包含 ME）、`src/analysis/nlgeom_results.c`（503 行，非线性静力机械应变数组分配/填充）、`src/output/output_dat.c`（1424 行，`write_dat_mechanical_strain` 与块顺序/eigen ME）、`src/output/output_frd.c`（1313 行，独立 MESTRAIN）、`src/output/output_dynamic.c`（532 行，ME 输出与结果需求）、`src/output/output_steady.c`（440 行，ME 输出与打印判定）、`src/output/output.c`（+1 行预载恢复）、`src/output/output_internal.h`（+1 行声明）。
- 修改测试/脚本：`tests/compare_solid_examples.py`（758 行，新增 `compare_modal_frd`/`beamf` 分支，既有逻辑与容差不变）、`tests/run_official_solids.sh`（31 行，新增 5 算例）、`tests/run_official_structures.sh`（90 行，新增 `beamf`）、`tests/run_official_dynamics.sh`（130 行，新增 `beamfsh1`）、`tests/material/test_material_parser.c`/`tests/nlgeom/test_nlgeom_2d_hyperelastic_cases.c`/`test_nlgeom_2d_reduced_hyperelastic_analytical.c` 旧零 D 用例更新；`Makefile`（361 行）加入新测试源。所有新增/修改文件均低于约 1500 行（既有超长文件 `analysis_modal.c` 1698 行、`input_material.c` 1676 行等延续）；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/`、仓库其他文件或官方比较容差。

## 阶段98目录和接口变化

- 未新增生产 `.c` 或内部 `.h` 文件（`src/` 仍为 85 个 `.c` 与 15 个内部 `.h`）；新增测试源 `tests/core/test_core_stage98.c`（311 行）与 `tests/solids/test_solids_stage98.c`（335 行），测试 `.c` 源文件由 149 个增至 151 个、内部共享头保持 8 个，登记于 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/solids/test_solids_common.h`/`test_solids_main.c` 与 `Makefile` 的 `CORE_TEST_SOURCES`/`SOLID_TEST_SOURCES`。
- 修改生产文件：`include/analysis.h`（640 行，新增 `el_print_ener`/预载 `el_print_else`/`el_print_evol` 与 `element_energy_density`/`element_internal_energy`/`element_volume`）、`include/element.h`（176 行，`ccx_solid_integration_weights` 声明）、`include/model.h`（1172 行，`pressure_node_index` 与 `ccx_model_constraint_value` 声明）、`src/model/model_load.c`（1080 行，压力节点索引初始化与约束查询实现）、`src/elements/solid_data.c`（311 行，`solid_c3d20_temperature_weights` 表）、`src/elements/solid_internal.h`（88 行，温度权重与带序号温度插值声明）、`src/elements/solid_geometry.c`（1482 行，三线性温度近似/温差插值）、`src/elements/solid_stiffness.c`（500 行，传积分点序号）、`src/elements/solid_loads.c`（715 行，热载荷温差三线性近似）、`src/elements/solid_results.c`（617 行，`ccx_solid_integration_weights`、温度近似与能量字段调用点）、`src/input/input_load.c`（1542 行，`parse_pressure_node_label`/`apply_pressure_node_to_element`/P?NP 解析与错误边界）、`src/input/input_output.c`（1120 行，ENER/静态 ELSE/EVOL 解析与拒绝）、`src/input/input_step.c`（1391 行，预载能量快照与第二分析步复位）、`src/input/input.c`（1906 行，解析末 P?NP 约束校验）、`src/analysis/analysis.c`（1819 行，模型 P?NP 校验与活动掩码）、`src/analysis/analysis_static.c`（1218 行，结果能量数组分配与 P?NP 压力取值）、`src/analysis/analysis_results.c`（807 行，结果能量数组分配/填充/释放）、`src/analysis/nlgeom_results.c`（554 行，非线性能量数组分配/填充）、`src/analysis/nlgeom_assembly.c`（811 行，非线性 P?NP 压力随边界振幅/时间更新）、`src/analysis/dynamics_system.c`（1384 行，动力 P?NP 拒绝）、`src/analysis/analysis_eigen.c`（1047 行，ENER 拒绝）、`src/analysis/analysis_modal.c`（1699 行，ener 复位）、`src/analysis/analysis_steady.c`（1463 行，ener 复位/拒绝）、`src/output/output.c`（598 行，预载快照恢复）、`src/output/output_dat.c`（1579 行，能量密度/内能/体积块写出与调度）。
- 修改测试/脚本：`tests/core/test_core_modal_dynamic.c`（541 行，静态 ELSE 旧拒绝改正例）、`tests/compare_solid_examples.py`（813 行，能量/体积块解析与比较）、`tests/run_official_solids.sh`（31 行，追加 beam20t/beamd2）；`Makefile`（363 行）加入两个新测试源。所有新增/修改文件中 `src/input/input_load.c`、`src/input/input.c`、`src/analysis/analysis.c`、`src/output/output_dat.c`、`src/analysis/analysis_modal.c` 等为既有超长文件延续，其余低于约 1500 行；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段99目录和接口变化

- 未新增生产 `.c` 或内部 `.h` 文件；新增测试源 `tests/solids/test_solids_follower_pressure.c`（316 行）与 `tests/nlgeom/test_nlgeom_follower_pressure.c`（119 行），测试 `.c` 源文件由 151 个增至 153 个、内部共享头保持 8 个，登记于 `tests/solids/test_solids_common.h`/`test_solids_main.c`、`tests/nlgeom/test_nlgeom_common.h`/`test_nlgeom_main.c` 与 `Makefile` 的 `SOLID_TEST_SOURCES`/`NLGEOM_TEST_SOURCES`。
- 修改生产文件：`include/element.h`（新增 `ccx_solid_pressure_load_follower` 声明）、`src/elements/solid_loads.c`（1028 行，新增随动压力残差与解析载荷切线函数）、`src/analysis/nlgeom_assembly.c`（917 行，新增 `nl_pressure_and_scale` 与 `nl_scatter_local_tangent`，调整当前位移/外载荷装配顺序，按当前构型装配实体压力与载荷切线并对 SPOOLES 路径对称化）。`src/analysis/nlgeom.c`、`nlgeom_internal.h` 未改接口。
- 修改测试/脚本：`tests/nlgeom/test_nlgeom_2d_loads.c`、`test_nlgeom_2d_reduced.c`、`test_nlgeom_2d_hyperelastic_cases.c`、`test_nlgeom_2d_reduced_hyperelastic_analytical.c`（旧死载荷压力合力断言改为当前投影/当前面积随动压力断言）、`tests/compare_solid_examples.py`（`beamnh` 新算例位移相对容差 `3.0e-3`，既有算例逻辑与容差不变）、`tests/run_official_solids.sh`（追加 `beamnh`）；`Makefile` 加入两个新测试源。所有新增/修改源文件均低于 1500 行；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段100 二维接触源码与测试布局

- 新增生产源 `src/contact/contact_geometry_dim.c`（156 行，加入 `Makefile` 的 `COMMON_SOURCES`），承载 `contact_surface_planar_dimension` 二维/三维及平面/轴对称接触面维数识别与混合拒绝；`src/contact/contact_internal.h` 增补该函数声明。
- 修改生产文件：`include/contact.h`（`CcxContactPairCache` 新增 `dimension2`/`axisymmetric` 字段）、`src/contact/contact_geometry.c`（1434 行，新增 2/3 节点线边形函数/1D 投影/面内法向/2D 线边积分与节点面积权重）、`src/contact/contact.c`（1186 行，工作区维数/轴对称识别、二维 TIE 拒绝、二维接触律 z 分量置零与切线掩码）、`src/analysis/nlgeom.c`（1322 行，放开二维非绑定小应变接触并拒绝二维 TIE/NLGEOM/材料非线性/温度/混合维数/非实体组合）；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。
- 新增测试源 `tests/contact/test_contact_2d.c`（646 行），登记于 `tests/contact/test_contact_common.h`、`tests/contact/test_contact_main.c` 与 `Makefile` 的 `CONTACT_TEST_SOURCES`；测试 `.c` 源文件由 153 个增至 154 个，内部共享头保持 8 个；所有新增/修改源文件低于 1500 行。

## 阶段101 薄膜单元源码与测试布局

- 新增生产文件（3 个 `.c` 和 1 个公共头，加入 `Makefile`）：`src/elements/membrane.c`（1053 行，几何/平面应力矩阵/刚度/质量/重力/离心/热载荷/线性积分点结果与结果旋转变换）、`include/membrane.h`（71 行，`CcxMembraneGeometry` 与公开薄膜接口）、`src/analysis/nlgeom_membrane.c`（287 行，总拉格朗日 Green-Lagrange 非线性薄膜内力/材料与几何切线/结果/切线正则）、`src/input/input_controls.c`（96 行，`*CONTROLS,TIME INCREMENTATION` 解析与参数保存）。`src/` 下现有 89 个 `.c` 文件和 15 个内部 `.h` 文件，`include/` 下 19 个公共头文件；测试 `.c` 源文件由 154 个增至 157 个，内部共享头保持 8 个。
- 修改生产文件：`include/element_types.h`（新增 M3D3/M3D4/M3D8 与 `CCX_CATEGORY_MEMBRANE`）、`src/elements/element_types.c`（类型表三项）、`include/model.h`（`CCX_SECTION_MEMBRANE`/`ccx_model_add_membrane_section`/`ccx_model_has_membrane`）、`src/model/model_section.c`（薄膜截面创建与模型薄膜查询）、`include/analysis.h`（`controls_time_incrementation`/`controls_i0`/`controls_integer[8]`/`controls_real[8]`）、`src/input/input_internal.h`（`BLOCK_MEMBRANE_SECTION`/`BLOCK_CONTROLS` 与函数声明）、`src/input/input_section.c`（`handle_membrane_section`/`parse_membrane_section_data`）、`src/input/input_mesh.c`（M3D6/M3D4R/M3D8R 明确拒绝）、`src/input/input.c`（关键字/数据行/块结束分派、解析末薄膜组合与分析类型校验）、`src/input/input_load.c`（薄膜压力载荷明确拒绝、GRAV/CENTRIF 透传）、`src/model/model_load.c`（GRAV/CENTRIF 允许薄膜类别）、`src/analysis/analysis.c`（薄膜模型校验/截面/材料组合、活动自由度仅 3 平移、质量节点几何类别、`build_membrane_geometry`）、`src/analysis/analysis_static.c`（薄膜刚度/重力/离心/热载荷分支与积分点计数）、`src/analysis/analysis_results.c`（薄膜积分点结果/节点平均/能量体积/内力散射与热载荷反力修正）、`src/analysis/analysis_internal.h`（薄膜头与几何构造声明）、`src/analysis/analysis_eigen.c`/`analysis_modal.c`/`analysis_steady.c`/`dynamics.c`（薄膜模型明确拒绝非静力分析）、`src/analysis/nlgeom.c`（薄膜校验/温度分类/线搜索 60 次/`i0` 最大迭代）、`src/analysis/nlgeom_internal.h`（薄膜缓存与接口）、`src/analysis/nlgeom_kinematics.c`（薄膜缓存构造）、`src/analysis/nlgeom_assembly.c`（薄膜温度材料更新/重力/离心）、`src/analysis/nlgeom_beam_shell.c`（单元分派）、`src/analysis/nlgeom_results.c`（薄膜积分点/节点结果/能量体积/温度材料更新）、`src/output/output_frd.c`（M3D3/M3D4/M3D8 FRD 类型码）；`Makefile`（加入 3 个生产源与 3 个测试源）。所有新增文件低于 1500 行；`src/input/input.c`、`input_section.c`、`analysis.c`、`model_section.c` 等为既有超长文件延续。
- 新增测试源（合计 654 行）：`tests/core/test_core_stage101.c`（173 行）、`tests/structures/test_structures_membrane.c`（322 行）、`tests/nlgeom/test_nlgeom_membrane.c`（159 行），登记于各测试目录 `common.h`/`main.c` 与 `Makefile` 的 `CORE_TEST_SOURCES`/`STRUCT_TEST_SOURCES`/`NLGEOM_TEST_SOURCES`；所有新增/修改测试文件不超过约 1500 行。

## 阶段102壳随动压力源码与测试布局

- 未新增生产 `.c` 或内部 `.h` 文件（`src/` 仍为 89 个 `.c` 与 15 个内部 `.h`，`include/` 仍 19 个公共头）；修改生产文件：`include/shell.h`（177 行，新增 `ccx_shell_pressure_load_follower` 声明）、`src/elements/shell.c`（1481 行，新增 `shell_shape_natural` 包装并导出自然坐标形状函数）、`src/elements/shell_internal.h`（44 行，声明 `shell_shape_natural`）、`src/elements/shell_loads.c`（566 行，新增壳随动压力残差/解析切线）、`src/analysis/nlgeom_assembly.c`（939 行，NLGEOM 外载装配与切线循环接入壳压力随动及对称化）。
- 新增测试源 `tests/structures/test_structures_shell_follower.c`（309 行）与 `tests/nlgeom/test_nlgeom_shell_follower.c`（289 行），测试 `.c` 源文件由 157 个增至 159 个、内部共享头保持 8 个，登记于 `tests/structures/test_structures_common.h`/`test_structures_main.c`、`tests/nlgeom/test_nlgeom_common.h`/`test_nlgeom_main.c` 与 `Makefile`（375 行，+2 行）；未修改 `tests/run_official_structures.sh`/`tests/compare_shell_examples.py` 或其他官方脚本/容差。
- 所有新增/修改文件低于 1500 行；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段103 温度相关密度与官方批次源码/测试布局

- 修改生产文件：`include/model.h`（`CcxDensityPoint`、材料密度温度字段、`ccx_model_add_density_point`）、`src/model/model_material.c`（温度密度数据点追加/校验）、`src/model/model.c`（释放密度数据点）、`include/material.h`/`src/materials/material.c`（`ccx_material_density_temperature`、温度解析更新密度）、`src/input/input_material.c`（`*DENSITY` 单/两字段解析与错误边界）、`src/input/input.c`（`*DENSITY` 块允许多行并校验非空）、`src/elements/solid_stiffness.c`（实体质量按积分点温度密度）、`src/analysis/analysis_eigen.c`（预载/当前温度场、实体几何温度、非实体材料温度解析）、`src/analysis/analysis_static.c`/`dynamics_system.c`（重力/离心载荷温度密度解析）、`src/output/output_frd.c`（CELS 节点行改为旧程序接触单元逆序：接触对索引降序、同对从节点号降序，同节点多状态仍合并，新增临时顺序/去重数组并在成功/失败路径释放）。未新增生产源文件。
- 修改测试/脚本：`Makefile` 加入 `tests/core/test_core_stage103.c`（173 行）与 `tests/contact/test_contact_stage103.c`（329 行），登记 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/contact/test_contact_common.h`/`test_contact_main.c`，并更新 `tests/contact/test_contact_output_totals_cels.c` 的 CELS 节点顺序断言；`tests/compare_coupling_examples.py`（184 行，只增 `coupling1`/`coupling2` 到算例元组）、`tests/run_official_structures.sh`（90 行，循环加入两例）、`tests/compare_stage4_examples.py`（161 行，增加 `beamft` 分支）、`tests/run_official_eigen.sh`（21 行，加入 `beamft`）。所有新增/修改文件保持低于约 1500 行（`src/model/model_material.c`、`src/input/input_material.c` 为既有超长文件延续）。

## 阶段104 源码与测试布局

- 修改生产文件：`src/input/input_section.c`（`handle_solid_section` 三维/节点厚度材料前向引用延迟、二维实体厚度可选标志、延迟分支移除材料提前检查）、`src/input/input.c`（二维实体多余厚度数据行错误消息、`*FREQUENCY` 第 4 个逗号字段明确拒绝）。未新增生产 `.c`/公共头。
- 修改测试/脚本：`tests/compare_solid_examples.py`（926 行，新增 `axiplane` 按算例容差、forces 块解析、`compare_forces_block`/`compare_frequency_table`/`compare_frd_direct` 与对应主分支）、`tests/run_official_solids.sh`（循环追加 12 个官方算例）、`tests/core/test_core_plane8r.c`（省略厚度改默认 1.0 正例）、新增 `tests/core/test_core_stage104.c`（86 行）、`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`Makefile`（加入新测试源）。所有新增/修改文件低于约 1500 行（`src/input/input.c`、`input_section.c` 为既有超长文件延续）；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段105 二维 NLGEOM 接触源码与测试布局

- 修改生产文件：`include/contact.h`（186 行，`CcxContactWorkspace` 新增 `u_scratch` 位移暂存数组）、`src/contact/contact_internal.h`（24 行，新增 `contact_update_slave_areas` 声明）、`src/contact/contact_geometry.c`（1521 行，二维线边/单元面/从节点面积函数增加 `u_global` 当前构型参数，新增参考/当前面积内部实现与 `contact_compute_slave_areas`/`contact_update_slave_areas` 包装）、`src/contact/contact.c`（1412 行，新增二维 NLGEOM 数值一致切线辅助、`contact_refresh_slave_areas` 当前面积刷新与切线调用、释放 `u_scratch`）、`src/analysis/nlgeom.c`（1401 行，放开二维 NLGEOM 非绑定接触校验、新增 2D TIE/材料非线性/材料方向/非实体接触拒绝、仅指定位移接触收敛力尺度下限）；未新增生产 `.c`/公共头文件。
- 修改测试：`tests/contact/test_contact_2d.c`（646 行，旧二维 NLGEOM 接触拒绝改为绑定拒绝）、`tests/contact/test_contact_common.h`（146 行，新增 4 个测试声明）、`tests/contact/test_contact_main.c`（61 行，登记调用）、`Makefile`（379 行，加入新测试源）；新增 `tests/contact/test_contact_2d_nlgeom.c`（370 行，4 个测试函数）。所有新增/修改文件保持低于约 1500 行（`src/contact/contact_geometry.c` 1521 行为既有超长文件延续）；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件；官方脚本/计数未改。

## 阶段106 二维小应变接触与材料非线性源码/测试布局

- 修改生产文件：`src/analysis/nlgeom.c`（1401 行，二维小应变接触分支移除已支持材料非线性拒绝、Johnson-Cook 接触拒绝限定为二维小应变非绑定接触以外组合、保留二维 NLGEOM/TIE/温度/各向异性等边界并补充注释）；`src/analysis/nlgeom_solid.c`（1360 行，仅更新二维材料非线性/接触组合函数说明注释）。未新增生产 `.c` 或公共/内部头文件。
- 修改测试：`tests/contact/test_contact_2d.c`（646 行，旧二维塑性接触拒绝改为二维 NLGEOM 接触+塑性拒绝）、`tests/contact/test_contact_common.h`（150 行，新增 4 个测试声明）、`tests/contact/test_contact_main.c`（65 行，新增 4 个调用）、`Makefile`（380 行，`CONTACT_TEST_SOURCES` 加入新测试源）；新增 `tests/contact/test_contact_2d_material.c`（340 行，4 个测试函数）。所有新增/修改文件低于约 1500 行；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件；官方脚本/计数未改。

## 阶段107 静力能量输出源码与测试布局

- 新增生产文件：`src/analysis/analysis_energy.c`（101 行，能量密度口径/类别判定/壳积分点体积权重）、`src/analysis/static_energy.h`（20 行，线性与非线性分析内部共享声明）；修改生产文件：`include/analysis.h`（新增 `nodal_energy_density` 与能量类别支持声明）、`src/analysis/analysis_internal.h`/`nlgeom_internal.h`（包含共享头）、`src/analysis/analysis_results.c`（1010 行，线性壳/薄膜/梁/桁架能量权重与节点能量）、`src/analysis/analysis_static.c`（1290 行，节点能量数组分配）、`src/analysis/nlgeom_results.c`（720 行，非线性壳/薄膜/梁/桁架能量与节点能量）、`src/input/input_output.c`（1127 行，静力 `*EL FILE ENER` 解析）、`src/input/input.c`（1969 行，静力 ENER 最终校验）、`src/output/output_frd.c`（1477 行，静力 FRD ENER 块与块顺序/类别校验）、`src/output/output_dat.c`（1584 行，DAT ENER/ELSE/EVOL 类别支持与报错）；`Makefile` 加入 `analysis_energy.c` 与新测试源。
- 修改/新增测试：新增 `tests/core/test_core_stage107.c`（155 行）与 `tests/structures/test_structures_stage107.c`（224 行），登记 `tests/core/test_core_common.h`/`test_core_main.c` 与 `tests/structures/test_structures_common.h`/`test_structures_main.c`；`tests/` 下 `.c` 源文件共 166 个；生产 `src/` 共 90 个 `.c` 与 16 个 `.h`（其中新增 `analysis_energy.c`/`static_energy.h`）；所有新增/修改文件低于 1500 行（`input.c`、`output_dat.c` 为既有超长文件延续）。
- 未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件；官方脚本/容差与官方计数未改。


## 阶段108 预紧截面源码与测试布局

- 新增生产文件：`src/model/model_pretension.c`（940 行，预紧表面几何/法向/测度、节点复制与连接替换、MPC 生成、映射查询与记录校验）、`src/input/input_pretension.c`（221 行，`*PRE-TENSION SECTION` 选项/法向数据/块提交/最终组合校验）、`src/analysis/analysis_pretension_mpc.c`（220 行，预紧依赖自由度整体块消元）。修改生产文件：`include/model.h`（1226 行，`CcxPretensionSection`/模型字段/API）、`include/analysis.h`（647 行，`internal_forces`）、`src/model/model.c`（579 行，释放预紧映射）、`src/input/input_internal.h`（456 行，数据块与解析状态）、`src/input/input.c`（1985 行，关键字分派/数据块/最终校验）、`src/input/input_load.c`（1581 行，温度同步复制节点）、`src/analysis/analysis.c`（1899 行，分析兼容性校验）、`src/analysis/analysis_static.c`（1370 行，常数偏移 RHS/重构、内部力与预紧块消元接入）、`src/analysis/analysis_internal.h`（69 行，共享声明）、`src/analysis/analysis_eigen.c`（1091 行，适配依赖消元签名）、`src/analysis/analysis_results.c`（1011 行，释放内部力数组）、`src/output/output_dat.c`（1590 行，RF 与 TOTALS 使用旧内力口径）；`Makefile`（388 行，加入新生产源及测试源）。
- 新增测试文件：`tests/core/test_core_pretension.c`（225 行）、`tests/structures/test_structures_pretension.c`（225 行）、`tests/compare_pretension_examples.py`（184 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/structures/test_structures_common.h`、`tests/structures/test_structures_main.c`、`tests/core/test_core_modal_multistep.c`（153 行，补首次解析前模型/分析请求/错误对象初始化）、`tests/run_official_solids.sh`（43 行，追加 pret1/pret2/pret4/pret5/pret6 循环）。`src/` 下现有 `analysis_pretension_mpc.c` 等 93 个 `.c` 文件与 16 个内部 `.h`，`include/` 保持 19 个公共头文件，`tests/` 下 `.c` 源文件 168 个、内部共享头 8 个；所有新增文件低于 1500 行，修改的既有超长文件保持延续（`analysis_static.c` 拆分后为 1370 行）；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段109 梁单元预紧与多节点打印源码/测试布局

- 修改生产文件：`include/model.h`（1239 行，`CcxElement.removed`、`CcxPretensionSection` 梁/依赖系数/参考系数字段与 `ccx_model_add_beam_pretension_section`）、`include/analysis.h`（670 行，`CcxNodePrintRequest`、请求数组字段与追加接口）、`src/model/model.c`（580 行，初始化 `removed`）、`src/model/model_pretension.c`（1228 行，梁预紧法向/依赖选择/MPC/移除、表面预紧系数记录、记录校验）、`src/input/input_pretension.c`（273 行，`ELEMENT=` 解析/梁单元校验/缺省法向/提交与组合校验）、`src/input/input_internal.h`（457 行，解析状态梁单元索引）、`src/input/input.c`（2037 行，多 `*NODE PRINT` 块校验、移除单元校验跳过、步快照）、`src/input/input_output.c`（1177 行，`*NODE PRINT` 多块请求与单块语义）、`src/input/input_step.c`（1392 行，步复位请求计数）、`src/analysis/analysis.c`（1954 行，分析校验允许梁预紧分布耦合、活动掩码/移除跳过、请求数组生命周期）、`src/analysis/analysis_static.c`（1391 行，移除单元跳过与预紧参考节点内力统一系数比）、`src/analysis/analysis_results.c`（1019 行，移除单元结果跳过）、`src/output/output_dat.c`（1665 行，多 `*NODE PRINT` 块依次输出、移除单元跳过）、`src/output/output_frd.c`（1481 行，FRD 网格与能量校验跳过移除单元）、`src/output/output.c`（599 行，预载快照清空请求计数）；`Makefile`（390 行，加入新测试源）。
- 新增测试文件：`tests/core/test_core_pretension_beam.c`（207 行）、`tests/structures/test_structures_pretension_beam.c`（204 行）；修改测试/脚本：`tests/compare_pretension_examples.py`（284 行）、`tests/run_official_solids.sh`（43 行，pret 循环加入 pret3）、`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/structures/test_structures_common.h`、`tests/structures/test_structures_main.c`。`src/` 下共 93 个 `.c` 与 16 个 `.h`，`include/` 保持 19 个公共头，`tests/` 下共 170 个 `.c` 与 8 个内部头；所有新增文件低于 1500 行，修改的既有超长文件保持延续；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段110 局部方向运动耦合源码/测试布局

- 修改生产文件：`include/model.h`（1242 行，新增 `ccx_model_add_kinematic_orientation_equations` 声明）、`src/model/model_coupling.c`（1053→1430 行，`coupling_orientation_axes_for_point` 任意点方向基与参考节点包装、`coupling_cofactor3`/`coupling_kinematic_pivots` 局部基列主元与伴随矩阵、`ccx_model_add_kinematic_orientation_equations` 逐节点投影 MPC 生成）、`src/input/input_load.c`（1580 行，`parse_kinematic_data` 方向耦合局部自由度 1～3 校验、`handle_kinematic` 解除方向拒绝）、`src/input/input.c`（2068 行，`BLOCK_KINEMATIC` 结束分支接入方向方程生成与既有整体方程分支分离）、`src/analysis/analysis_static.c`（1392 行，线性静力非零指定位移限制收窄为仅刚性体模型拒绝，普通 MPC/运动耦合使用既有常数偏移路径）；`Makefile`（392 行，加入新测试源）。
- 新增测试文件：`tests/core/test_core_stage110.c`（222 行）、`tests/structures/test_structures_stage110.c`（408 行）；修改测试/脚本：`tests/core/test_core_stage90.c`（旧方向运动耦合拒绝断言改为转动局部自由度拒绝）、`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/structures/test_structures_common.h`、`tests/structures/test_structures_main.c`、`tests/compare_coupling_examples.py`（178→185 行，`SECTION_PRINT_CASES` 加入 `coupling3`/`cyl`）、`tests/run_official_structures.sh`（90 行，耦合循环追加两例）。`src/` 仍为 93 个 `.c` 与 16 个 `.h`，`include/` 19 个公共头，`tests/` 下共 172 个 `.c` 与 8 个内部头；所有新增文件低于 1500 行，修改的既有超长文件保持延续；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段111 三维实体面面接触源码/测试布局

- 新增生产文件：`src/contact/contact_surface.c`（749 行，三维实体 SURFACE TO SURFACE 积分片生成、间隙调整、投影/接触律/摩擦/力与切线装配）。修改生产文件：`include/model.h`（1250 行，`CcxContactPair` 类型/ADJUST 字段与 `ccx_model_add_contact_pair_typed` 声明）、`include/contact.h`（211 行，`CcxContactPatch` 类型与缓存/状态面面字段）、`include/analysis.h`（676 行，`CcxContactStatus` 积分片几何字段）、`src/model/model_contact.c`（1235 行，typed 接触对创建与 ADJUST+CLEARANCE 冲突检查）、`src/input/input_internal.h`（461 行，解析状态接触类型/ADJUST）、`src/input/input_contact.c`（889 行，TYPE=SURFACE TO SURFACE 与 ADJUST 解析、节点从面拒绝）、`src/input/input.c`/`input_output.c`（2095/1177 行，静力 EL PRINT TOTALS 与接触静力/几何非线性多 NODE PRINT/TOTALS 校验）、`src/contact/contact.c`（1631 行，面面缓存构建/装配/提交/结果分支、N2S ADJUST 间隙平移、接触法向律公共函数）、`src/contact/contact_geometry.c`（1535 行，导出三维面形函数封装）、`src/contact/contact_internal.h`（50 行，内部声明）、`src/analysis/nlgeom_results.c`（731 行，接触非线性 `internal_forces` 结果）、`src/analysis/nlgeom_solid.c`（1362 行，积分点机械应变输出修复）、`src/output/output_contact.c`（636 行，面面接触点坐标/CF 统计/CELS/CNUM 支持）、`src/output/output_dat.c`（1867 行，面面 CDIS/CSTR 块与静态 ELSE/EVOL 总量块）、`src/output/output_frd.c`（1785 行，面面 CONTACT/CELS 节点外推输出）、`src/output/output_internal.h`（71 行，接触点辅助声明）；`Makefile`（394 行，加入 `contact_surface.c` 与测试源）。
- 新增测试文件：`tests/contact/test_contact_s2s.c`（489 行）；修改测试/脚本：`tests/compare_contact_examples.py`（469 行，新增面面官方比较）、`tests/run_official_structures.sh`（103 行，加入 contact4/contact5/contactenergy）、`tests/contact/test_contact_common.h`、`tests/contact/test_contact_main.c`、`tests/contact/test_contact_parser.c`、`tests/core/test_core_stage98.c`、`tests/core/test_core_modal_dynamic.c`。`src/` 下 94 个 `.c` 与 16 个 `.h`，`include/` 19 个公共头，`tests/` 下 173 个 `.c`、8 个内部共享头与 17 个 Python 脚本；所有新增文件低于 1500 行，修改的既有超长文件（`contact.c`、`contact_geometry.c`、`output_dat.c`、`output_frd.c`、`input.c`）保持延续；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段112 二维/轴对称面面接触源码/测试布局

- 修改生产文件：`src/contact/contact_surface.c`（949 行，新增二维 2/3 节点线边形函数验证、2/3 点一维 Gauss 积分片、平面/轴对称线边测度与参考/当前构型切换、二维 x/y 自由度与面外零分量处理，复用既有接触律/摩擦/输出）；`src/contact/contact.c`（1626 行，移除二维面面接触拒绝并接入二维面面缓存/积分片构建）；`src/contact/contact_geometry.c`（1550 行，新增 `contact_surface_line_shape` 导出封装）；`src/contact/contact_internal.h`（53 行，内部声明）；`src/input/input_contact.c`（901 行，`*CONTACT PAIR` 接受 `SMALL SLIDING`/`SMALLSLIDING` 且仅允许 S2S）；`src/analysis/nlgeom.c`（1434 行，新增零温差检测使二维 NLGEOM 线弹性面面接触允许恒定温度场并保持非零温差/材料非线性等拒绝）。
- 新增测试文件：`tests/contact/test_contact_2d_s2s.c`（466 行，3 个测试函数）；修改 `tests/contact/test_contact_common.h`（155 行）、`tests/contact/test_contact_main.c`（70 行）、`tests/contact/test_contact_s2s.c`（496 行，旧二维 S2S 拒绝断言改为解析正例）；修改 `tests/run_official_structures.sh`（103 行，新增 `plate`）；`Makefile`（395 行，登记新测试源）。
- `src/` 下仍为分目录源文件/内部头结构，所有本阶段修改/新增源文件均未采用 `#include "*.c"`，单文件不超过 1500 行（新增测试文件 466 行，修改的既有长文件延续既有超长结构）；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段113 二维几何非线性热弹性源码/测试布局

- 修改生产文件：`src/analysis/nlgeom.c`（1434 行，放开二维 NLGEOM 非零温度载荷拒绝并允许接触组合，接触无自由外载模型以增量首残差为力尺度下限）、`src/analysis/nlgeom_solid.c`（1462 行，新增 `nl_solid_2d_thermal_mechanical` 旧程序 `W=F-H` 机械应变/平面应力 `Szz=0` 求解，移除二维大变形温度拒绝，积分点机械应变输出改用统一数组）、`src/contact/contact_surface.c`（963 行，面面 f2f 扩展 LINEAR 使用旧程序纯线性规律）。未新增生产源文件，仍未采用 `#include "*.c"`，所有源文件不超过 1500 行（`nlgeom_solid.c` 1462 行为本阶段最大改动源文件）。
- 新增测试文件：`tests/nlgeom/test_nlgeom_2d_thermal.c`（391 行，`test_2d_nlgeom_thermal_analytical`）、`tests/contact/test_contact_2d_thermal.c`（142 行，`test_contact_2d_thermal_nlgeom`）；修改测试/脚本：`tests/nlgeom/test_nlgeom_common.h`、`tests/nlgeom/test_nlgeom_main.c`、`tests/nlgeom/test_nlgeom_2d.c`（移除旧的二维 NLGEOM 温度拒绝断言并保留材料非线性拒绝）、`tests/nlgeom/test_nlgeom_nonsolid_temperature.c`（移除已被支持的平面/轴对称 NLGEOM 温度拒绝用例）、`tests/contact/test_contact_2d_nlgeom.c`（移除旧的二维 NLGEOM 接触+温度拒绝用例）、`tests/contact/test_contact_common.h`、`tests/contact/test_contact_main.c`、`tests/compare_contact_examples.py`（487 行，新增仅 `ring1` 的容差覆盖字典，既有默认容差与比较逻辑不变）、`tests/run_official_structures.sh`（103 行，面面接触循环追加 `ring1`/`ring2`）、`Makefile`（登记两个新测试源）。`src/` 下 94 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 176 个 `.c`、8 个内部共享头与 17 个 Python 脚本；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段114 `*VISCO` 与组合黏塑性源码/测试布局

- 新增生产文件：`src/materials/material_viscoplastic.c`（510 行，组合 J2+Norton 黏塑性材料点更新、一致方程标量求解、历史更新与中心差分对称切线）；修改生产文件：`include/analysis.h`（679 行，新增 `has_visco`/`visco_cetol`/`visco_solver` 字段）、`include/material_nl.h`（90 行，新增硬化曲线查询与组合黏塑性更新声明）、`src/input/input_internal.h`（464 行，新增 `BLOCK_VISCO` 与解析函数声明）、`src/input/input_step.c`（1609 行，新增 `parse_visco_data`/`handle_visco`、步骤标记复位及 `*STATIC` 冲突检查）、`src/input/input.c`（2112 行，`*VISCO` 关键字/数据块分派、纯塑性零屈服最终校验）、`src/input/input_material.c`（1705 行，允许非 Johnson-Cook `*PLASTIC`+`*CREEP` 组合）、`src/input/input_output.c`（1179 行，`*EL PRINT` 接受 `PE` 别名）、`src/model/model_material.c`（1680 行，放宽组合拒绝与零屈服暂存校验）、`src/materials/material_nl.c`（1575 行，组合材料分发、硬化曲线查询导出、单独蠕变率记录）、`src/analysis/nlgeom.c`（1494 行，`*VISCO,CETOL` 增量率变化折减与单独蠕变路径纳入）、`Makefile`（401 行，加入新生产源与 3 个新测试源）。
- 新增测试/脚本：`tests/core/test_core_stage114.c`（161 行）、`tests/material/test_material_stage114.c`（223 行）、`tests/nlgeom/test_nlgeom_stage114.c`（115 行）、`tests/compare_visco_examples.py`（133 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/material/test_material_common.h`、`tests/material/test_material_main.c`、`tests/material/test_material_parser.c`、`tests/material/test_material_2d_creep.c`、`tests/nlgeom/test_nlgeom_common.h`、`tests/nlgeom/test_nlgeom_main.c`、`tests/run_official_solids.sh`（55 行，新增 `beamcr` 循环）。
- 目录统计：`src/` 下 95 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 179 个 `.c`、8 个内部共享头与 18 个 Python 脚本；所有新增文件低于 1500 行（`src/materials/material_viscoplastic.c` 510 行、测试文件最大 223 行），修改的既有长文件（`input.c`/`input_material.c`/`model_material.c`/`material_nl.c`）保持既有超长结构；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段115 C3D8I 源码与测试布局

- 生产修改：`include/element_types.h`（新增 `CCX_ELEMENT_C3D8I`、`ccx_element_is_c3d8i`、`ccx_element_total_node_count`）、`src/elements/element_types.c`（C3D8I 静态类型表项与查询）、`include/model.h`/`src/model/model.c`（`CcxNode.internal`、`ccx_model_expand_incompatible_nodes`、`ccx_model_output_node_count`、`ccx_model_has_c3d8i`）、`src/input/input_mesh.c`（C3D8I 额外连接字段忽略）、`src/input/input.c`（解析末节点展开调用、静力 TOTALS 规则）、`src/input/input_step.c`（`*FREQUENCY` 步 `*STEP,INC` 接受）、`src/elements/solid_geometry.c`（C3D8I 8 点规则、中心逆、`shape8hu`/`shape8humass` 分支、几何初始化 11 节点检查）、`src/elements/solid_stiffness.c`（一致质量使用质量形函数）、`src/elements/solid_results.c`（外推仅 8 角节点）、`src/elements/solid_face.c`（C3D8I 压力面支持）、`src/elements/solid_internal.h`（质量形函数声明）、`src/analysis/nlgeom.c`/`nlgeom_internal.h`（C3D8I 组合校验、`has_c3d8i`、线搜索/收敛特化、`*FREQUENCY`/TOTALS 间接调整）、`src/analysis/nlgeom_solid.c`（大变形 H 应变公式）、`src/analysis/nlgeom_results.c`（始终保存内部力）、`src/analysis/analysis_results.c`（线性结果反力/内力数组）、`src/analysis/analysis_eigen.c`（模态 RF 结果支持）、`src/analysis/dynamics.c`/`analysis_modal.c`/`analysis_steady.c`（C3D8I 动力类明确拒绝）、`src/output/output_frd.c`/`output_frd_steady.c`/`output_dat.c`（内部节点输出排除、FRD 8 节点连接、默认 ALL 节点打印排除、模态 RF forces 块）。
- 测试/脚本新增：`tests/core/test_core_stage115.c`（110 行）、`tests/solids/test_solids_stage115.c`（290 行）、`tests/eigen/test_eigen_stage115.c`（65 行）、`tests/nlgeom/test_nlgeom_stage115.c`（119 行）；修改 `Makefile`（加入 4 个新测试源）、4 个测试内部共享头与入口 `test_*_main.c`、`tests/core/test_core_stage90.c`/`test_core_truss_input.c`、`tests/eigen/test_eigen_basic.c`、`tests/run_official_eigen.sh`/`run_official_solids.sh`、`tests/compare_stage4_examples.py`/`compare_solid_examples.py`。
- 目录统计：所有新增源/测试文件单文件远低于 1500 行（最大 `tests/solids/test_solids_stage115.c` 290 行，生产修改最大 `src/elements/solid_geometry.c`、`src/model/model.c` 等在既有拆分结构内）；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段116 三维节点-面接触面积修正源码与测试布局

- 新增生产文件：`src/contact/contact_area.c`（448 行：三维节点从面外部面收集/去重与角节点权重、单元从面权重、`contact_compute_slave_areas_3d`、`contact_master_fallback_area`）；修改生产文件：`src/contact/contact_geometry.c`（1524 行，导出 `contact_face_area_geometry` 并保留二维面积分支、三维委托新模块）、`src/contact/contact.c`（1665 行，三维小应变参考投影冻结、零面积回退/有效面积贯通、NLGEOM 刷新扩展到三维）、`src/contact/contact_internal.h`（64 行，新内部声明）；`Makefile`（407 行，加入 `contact_area.c` 和新测试源）。
- 新增测试文件：`tests/contact/test_contact_stage116.c`（373 行，2 个测试函数）；修改测试/脚本：`tests/contact/test_contact_common.h`（165 行，CT 双立方体面积宏与声明）、`test_contact_blocks_laws.c`（1372 行）、`test_contact_energy_force.c`（1059 行）、`test_contact_output_totals_cels.c`（1073 行）、`test_contact_main.c`（73 行）、`tests/compare_contact_examples.py`（511 行，forces 块解析/比较）、`tests/run_official_structures.sh`（103 行，加入 contact1/contact3/contact6）；`src/` 下 96 个 `.c` 与 16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 184 个 `.c`、8 个内部共享头与 18 个 Python 脚本。
- 所有新增/修改源文件保持单文件规模（新增 `contact_area.c` 448 行、新测试 373 行均低于 1500 行；修改的既有长文件 `contact.c`/`contact_geometry.c` 延续既有拆分结构），未使用 `#include "*.c"` 拼接；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段117 几何非线性预载扰动频率/模态动力源码与测试布局

- 新增生产文件：`src/analysis/analysis_eigen_preload.c`（136 行，预载位移处单元切线重建，调用既有 `nl_build_element_cache`/`nl_update_element_temperature_material`/`nl_element_internal`）。修改生产文件：`include/analysis.h`（688 行，新增预载 NLGEOM/静态控制与频率扰动字段）、`src/analysis/analysis_internal.h`（77 行，切线辅助声明）、`src/analysis/analysis_eigen.c`（1135 行，预载控制传递、NLGEOM 预载切线装配与旧几何刚度分支隔离）、`src/analysis/analysis_modal.c`（1730 行，预载扰动模态动力校验、模态重算与 STEP 3/时间偏移/零初始扰动）、`src/analysis/nlgeom_solid.c`（1522 行，SPRINGA 当前几何切线对角项修正）、`src/input/input_step.c`（1627 行，三分析步预载频率/模态序列解析、频率存储扰动允许、`*STATIC` `step_time` 同步）、`src/input/input.c`（2127 行，预载 NLGEOM 与扰动模态动力最终校验）、`src/output/output.c`（608 行，模态动力 DAT 预载块写出）；`Makefile`（411 行，登记新生产源与 3 个测试源）。
- 新增测试文件：`tests/core/test_core_stage117.c`（129 行）、`tests/eigen/test_eigen_stage117.c`（149 行）、`tests/dynamics/test_dynamics_stage117.c`（128 行）；修改测试/脚本：`tests/core/test_core_perturbation.c`（110 行，扰动频率存储正例）、`tests/core/test_core_common.h`/`test_core_main.c`、`tests/eigen/test_eigen_common.h`/`test_eigen_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c`、`tests/compare_modal_dynamic_examples.py`（874 行，`beamdynamic2` 预载分支）、`tests/compare_stage4_examples.py`（169 行，`spring3` 分支）、`tests/run_official_dynamics.sh`、`tests/run_official_eigen.sh`。
- 目录统计：`src/` 下 97 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 187 个 `.c`、8 个内部共享头与 18 个 Python 脚本；所有新增源/测试文件低于 1500 行（最大新增测试 149 行），未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段118 二维/轴对称绑定源码与测试布局

- 修改生产文件：`include/contact.h`（213 行，`CcxTieCache` 新增 `dimension2`/`axisymmetric`）、`src/contact/contact_geometry.c`（1563 行，`contact_build_tie_cache` 增加二维/轴对称维数判定与线边形函数权重选择、混合维数拒绝）、`src/contact/contact.c`（1649 行，解除二维 TIE/TIED 接触对拒绝、绑定装配按 `dimension2` 仅装配 x/y 两自由度、更新函数注释）、`src/analysis/nlgeom.c`（1546 行，解除二维 TIE 拒绝并放开二维小应变材料非线性+绑定与二维 NLGEOM 线弹性绑定、保留温度/材料非线性/Johnson-Cook/各向异性等拒绝、无自由外载绑定模型残差尺度下限扩展到 `tie_count>0`）。
- 新增测试文件：`tests/contact/test_contact_2d_tie.c`（252 行，3 个测试函数）；修改测试/脚本：`tests/contact/test_contact_common.h`（168 行）、`tests/contact/test_contact_main.c`（76 行）、`tests/contact/test_contact_2d.c`（631 行）、`tests/contact/test_contact_2d_material.c`（340 行）、`tests/contact/test_contact_2d_nlgeom.c`（352 行）、`Makefile`（412 行）；`src/` 下 97 个 `.c`、16 个内部 `.h` 不变，`tests/` 下 188 个 `.c`、8 个内部共享头与 18 个 Python 脚本。
- 所有新增/修改文件保持单文件约 1500 行以下（新增测试 252 行），未使用 `#include "*.c"` 拼接；仅修改 `CalculiX/ccx_2.22/ccx_c/` 下文件与根目录 `CCX_C_REWRITE_PLAN.md`，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段119 预紧组合与边界空字段源码与测试布局

- 新增测试文件：`tests/core/test_core_stage119.c`（150 行，2 个测试函数）、`tests/contact/test_contact_stage119.c`（245 行，2 个测试函数）；修改测试登记：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/contact/test_contact_common.h`、`tests/contact/test_contact_main.c`、`Makefile`（加入两个新测试源）。
- 修改生产文件：`src/input/input.c`（2217 行，新增保留空字段的 `*BOUNDARY` 逗号切分）、`src/input/input_load.c`（1595 行，空第三/第四字段解析与错误边界）、`src/input/input_pretension.c`（273 行，放开接触/绑定组合校验并保留拒绝项）、`src/input/input_output.c`（1200 行，`*CONTACT PRINT,SET=` 解析与节点集校验）、`src/input/input_step.c`（1631 行，预载快照/复位字段）、`src/model/model_pretension.c`（1302 行，预紧后刷新 MODEL 单元面节点）、`src/analysis/analysis.c`（1957 行，模型校验放开接触/绑定组合）、`src/analysis/nlgeom.c`（1568 行，跳过移除单元、预紧通用依赖求解放行、工作区释放固定项）、`src/analysis/nlgeom_assembly.c`（1216 行，`nl_resolve_pretension_dependencies` 与固定自由度系数、每次装配常数偏移重构）、`src/analysis/nlgeom_internal.h`（176 行，展开结构固定项与函数声明）、`src/analysis/nlgeom_results.c`（757 行，移除单元结果跳过与预紧参考节点内力调整）、`src/analysis/analysis_modal.c`/`analysis_steady.c`/`src/output/output.c`（接触打印节点集字段复位/快照复制）、`src/output/output_contact.c`（684 行，节点集输出过滤）。
- 目录统计：`src/` 下 97 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 190 个 `.c`、8 个内部共享头与 18 个 Python 脚本；新增测试共 395 行（单文件均低于 1500 行），生产修改均在既有拆分文件内，未使用 `#include "*.c"` 拼接；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段120 动力多块与过滤 FRD 源码与测试布局

- 新增生产文件：`src/output/output_frd_select.c`（169 行，NSET/ELSET 动态 FRD 节点掩码构建/释放/查询）；修改生产文件：`include/analysis.h`（699 行，`CcxNodePrintRequest` 提前定义，`CcxModelDynamicStep`/`CcxPreloadPrintSpec`/`CcxAnalysisSpec` 新增请求快照与 `el_file_nset`）、`src/input/input_internal.h`（465 行，共享输出频率状态）、`src/input/input.c`（2229 行，共享频率初始化与 EL FILE NSET 校验）、`src/input/input_output.c`（1310 行，动力/模态多 NODE PRINT 与过滤 EL FILE 解析）、`src/input/input_step.c`（1704 行，预载/模态请求深拷贝与步复位）、`src/analysis/analysis.c`（1966 行，释放与模态快照/应用字段）、`src/analysis/analysis_modal.c`（1915 行，TIMEPOINTS 并集/逐块输出校验与快照）、`src/analysis/analysis_modal_adaptive.c`（439 行，使用合并时间点与频率/时点联合落点）、`src/analysis/analysis_modal_internal.h`（65 行，循环上下文时间点指针）、`src/analysis/dynamics_state.c`（869 行，多请求 gcd 步长）、`src/output/output.c`（615 行，预载请求快照应用）、`src/output/output_dynamic.c`（725 行，多块 DAT 输出与逐块频率/时点判定）、`src/output/output_frd.c`（1963 行，过滤 FRD 块/步头与 ENER 外推）、`src/output/output_internal.h`（86 行，选择结构声明）、`src/analysis/analysis_steady.c`（1475 行，复位字段）、`Makefile`（417 行，登记新源与测试）。
- 新增测试文件：`tests/core/test_core_stage120.c`（198 行）、`tests/dynamics/test_dynamics_stage120.c`（330 行）；新增脚本：`tests/compare_stage120_dynamics.py`（239 行）；修改测试/脚本：`tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c`、`tests/run_official_dynamics.sh`（155 行，加入 dashpot5/dashpot6）。
- 目录统计：`src/` 下 98 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 192 个 `.c`、8 个内部共享头与 19 个 Python 脚本；新增/修改文件保持既有拆分结构，未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段121 模态动力阻尼器源码与测试布局

- 新增生产文件：`src/analysis/analysis_modal_dashpot.c`（464 行，阻尼器模态阻尼矩阵投影、缩放平方矩阵指数、耦合模态状态空间积分）；修改生产文件：`src/analysis/analysis_modal_internal.h`（75 行，循环上下文新增 `c_modal`/`has_c_modal` 与投影/耦合积分声明）、`src/analysis/analysis_modal.c`（1915→1965 行，模态校验放通常值阻尼器/拒绝频率表与基础运动组合、分配和构建 `C_modal`、固定步长与自适应循环接入耦合积分、清理释放）、`src/analysis/analysis_modal_adaptive.c`（439→448 行，自适应/时点循环按 `has_c_modal` 调用耦合积分）、`Makefile`（417→420 行，登记新生产源与两个测试源）。
- 新增测试文件：`tests/core/test_core_stage121.c`（95 行）、`tests/dynamics/test_dynamics_stage121.c`（406 行）；修改测试/登记：`tests/dynamics/test_dynamics_modal.c`（1223 行，旧恒定阻尼器模态动力拒绝改为频率相关表拒绝）、`tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c`；未修改 Python 比较脚本与官方运行脚本。
- 目录统计：`src/` 下 99 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 194 个 `.c`、8 个内部共享头与 19 个 Python 脚本；新增/修改文件保持既有拆分结构，未使用 `#include "*.c"` 拼接；未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段122 隐式动力质量/阻尼/beamimpdy 布局更新

- 新增源/测试文件：`tests/dynamics/test_dynamics_stage122.c`（335 行，3 个测试函数）、`tests/compare_stage122_dynamics.py`（86 行）；`Makefile` 在 `DYNAMICS_TEST_SOURCES` 登记 stage122 测试，`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c` 登记入口；`tests/run_official_dynamics.sh` 末尾接入 beamimpdy1/1nodirect/2（+14 行）。
- 修改实现文件：`src/analysis/dynamics.c`（904 行：隐式初始刚度装配/初始加速度/自适应步长/显式初值分支分开）、`src/analysis/dynamics_system.c`（1431 行：局部矩阵选项、初始刚度与系统释放）、`src/analysis/dynamics_state.c`（871 行：残差路径传入隐式质量标志）、`src/analysis/dynamics_internal.h`（111 行：系统字段/函数原型）、`src/elements/solid_data.c`（325 行：`hex20_full_rule`/`tet4_full_rule`）、`src/elements/solid_geometry.c`（1640 行：`solid_implicit_mass_quadrature`）、`src/elements/solid_stiffness.c`（599 行：`solid_stiffness_with_rule`/`ccx_solid_stiffness_implicit`/`solid_mass_with_rule`/`ccx_solid_mass_implicit`）、`src/elements/solid_internal.h`（94 行）、`include/element.h`（186 行）、`src/input/input_step.c`（*DYNAMIC DIRECT 取值与默认最小增量）、`src/analysis/analysis_modal.c`/`analysis_modal_base.c`/`analysis_steady.c`/`analysis_steady_boundary.c`（局部矩阵调用增加 NULL 初始刚度参数，无行为变化）。
- 修改测试：`tests/dynamics/test_dynamics_basic/centrifugal/geometry/output/advanced/modal/equation_remove/boundary_op/stage120.c` 仅将固定步长回归输入补 `DIRECT`；`tests/check_phase9_integration.py` 动力输入补 `DIRECT`。目录结构仍保持 `src/{analysis,elements,input,model,...}`、`include/`、`tests/{core,solids,structures,eigen,nlgeom,material,contact,dynamics,...}`，单源/测试文件均低于约 1500 行。

## 阶段123 *TRANSFORM 与 *NODE PRINT GLOBAL 源码/测试布局

- 新增生产文件：`src/model/model_transform.c`（389 行，变换定义/重复与几何校验、局部基矩阵、整体/局部向量旋转）、`src/input/input_transform.c`（113 行，`*TRANSFORM` 关键字与六数据行解析）、`src/analysis/analysis_transform.c`（327 行，组合/活动自由度校验、单元矩阵与向量块旋转、节点数组整体/局部旋转）。
- 修改生产文件：`include/model.h`（1289 行，`CcxTransform`、节点 `transform_index`、模型变换数组与变换 API）、`include/analysis.h`（704 行，`CcxNodePrintRequest`/`CcxSteadyNodePrint`/`CcxPreloadPrintSpec`/`CcxModalDynamicStep`/`CcxAnalysisSpec` 的 `GLOBAL` 字段）、`src/model/model.c`（712 行，节点初始化与变换数组释放）、`src/input/input_internal.h`/`input.c`（470/2283 行，`BLOCK_TRANSFORM` 分派与组合最终校验）、`src/input/input_output.c`（1339 行，`*NODE PRINT,GLOBAL=` 解析与请求保存）、`src/input/input_step.c`（1715 行，预载快照/步复位）、`src/analysis/analysis_internal.h`/`analysis_static.c`/`analysis_results.c`/`analysis_eigen.c`/`analysis_transform.c`（变换旋转与结果/模态恢复接入）、`src/analysis/analysis.c`/`analysis_modal.c`/`analysis_steady.c`/`dynamics.c`/`nlgeom.c`（快照字段与非支持路径拒绝）、`src/output/output_dat.c`/`output.c`/`output_dynamic.c`（局部 U/RF/模态位移旋转、` L` 标记与快照复制）、`Makefile`（426 行，登记三项新生产源与两个测试源）。
- 新增测试文件：`tests/core/test_core_stage123.c`（156 行）、`tests/solids/test_solids_stage123.c`（276 行）；修改测试/脚本：`tests/core/test_core_common.h`/`test_core_main.c`、`tests/solids/test_solids_common.h`/`test_solids_main.c`、`tests/compare_solid_examples.py`（972 行，局部 ` L` 标记兼容与 `beamprot` forces 分支）、`tests/run_official_solids.sh`（55 行，加入 `beamprot`/`disk2`）。
- 目录统计：`src/` 下 102 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 197 个 `.c`、8 个内部共享头与 20 个 Python 脚本；新增/修改文件保持既有拆分结构，未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段124 复合壳逐层应力应变结果布局

- 修改生产文件：`include/element.h`（192 行：`CcxSolidPointResult` 增加层索引/厚度坐标/层厚与层局部三组六分量）、`include/analysis.h`（712 行：`CcxAnalysisSpec`/`CcxPreloadPrintSpec`/`CcxModalDynamicStep` 增加 `el_print_global`，`CcxStaticResult` 增加 `element_local_stress/strain/mechanical_strain`、`element_ip_layer/element_ip_z`）、`include/shell.h`（180 行：声明 `ccx_shell_result_point_count`）、`src/elements/shell.c`（1484 行：壳几何局部基 `e1` 先归一化修正、非复合壳点 `layer_index=-1`）、`src/elements/shell_composite.c`（1317 行：结果点数查询与逐层结果构造/排序/局部转换）、`src/analysis/analysis_results.c`（1206 行：复合壳结果数组分配/释放、逐层结果填充、层厚加权节点平均、临时大点数组）、`src/analysis/analysis_static.c`（1465 行：结果点数与局部结果数组分配/填充接入及壳截面索引检查）、`src/analysis/analysis_energy.c`（111 行：复合壳体积/能量权重按层厚一半）、`src/analysis/analysis.c`（1970 行）、`src/analysis/analysis_modal.c`（1972 行）、`src/analysis/analysis_steady.c`（1482 行）、`src/input/input_output.c`（1352 行：`*EL PRINT,GLOBAL=YES/NO`）、`src/input/input_step.c`（1717 行：预载快照/步复位）、`src/output/output_dat.c`（2071 行：逐层 S/E/ME 行与层标识/局部整体切换）、`src/output/output.c`（617 行：预载打印快照复制）、`Makefile`（428 行：登记两个新测试源）。
- 新增测试文件：`tests/structures/test_structures_shell_composite_layers.c`（359 行）、`tests/core/test_core_stage124.c`（78 行）；修改测试登记：`tests/structures/test_structures_common.h`/`test_structures_main.c`、`tests/core/test_core_common.h`/`test_core_main.c`。目录统计：`src/` 下 102 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 199 个 `.c`、8 个内部共享头、20 个 Python 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段125 S6 壳刚度秩修复源码与测试布局

- 修改生产文件：`src/elements/shell.c`（1484→1571 行：S6 剪切 3 点规则、`shell_drill_rule`/`shell_mass_rule`/`shell_drill_basis`、钻孔稳定独立积分循环、质量规则切换、膜/弯循环精简）、`src/elements/shell_composite.c`（1317→1344 行：复合壳钻孔稳定独立 6 点循环、复合壳质量切换 6 点规则）、`src/elements/shell_data.c`（46→67 行：新增 `shell_tri6_points`）、`src/elements/shell_internal.h`（44→48 行：新积分表与辅助函数声明）、`Makefile`（428→429 行：登记新测试源）。
- 新增测试文件：`tests/structures/test_structures_stage125.c`（429 行，4 个函数）；修改测试登记：`tests/structures/test_structures_common.h`、`tests/structures/test_structures_main.c`。目录统计：`src/` 下 102 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 200 个 `.c`、8 个内部共享头、20 个 Python 脚本；未使用 `#include "*.c"` 拼接，单文件均低于约 1500 行，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段126 正交/各向异性弹性 + J2 塑性源码与测试布局

- 新增生产文件：`src/materials/material_anisotropic_plastic.c`（695 行，偏应力五维基、各向异性 D 一致性求解、硬化/背应力/历史与中心差分切线）。
- 修改生产文件：`include/material_nl.h`（94 行，新更新接口声明）、`include/analysis.h`（715 行，`el_file_sdv`、积分点/节点 20 分量状态变量数组）、`src/materials/material_nl.c`（1611 行，各向异性塑性分发与蠕变/超弹性/JC 拒绝）、`src/materials/material_plane_stress.c`（330 行，二维各向异性塑性拒绝）、`src/model/model_material.c`（1668 行，放开各向异性 *PLASTIC 设置/数据点）、`src/input/input_material.c`（1726 行，取消 *PLASTIC 各向异性拒绝并增加三维小应变/非 NLGEOM/非 JC 校验）、`src/input/input_output.c`（1364 行，`*EL FILE,SDV` 静力解析）、`src/input/input.c`（2284 行，EL FILE 分量校验）、`src/input/input_step.c`（1718 行，步复位 SDV）、`src/analysis/analysis.c`（1975 行，SDV 仅材料非线性校验）、`src/analysis/analysis_results.c`（1208 行，释放状态变量数组）、`src/analysis/nlgeom.c`（1620 行，放开三维小应变各向异性塑性并拒绝 2D/壳/接触/NLGEOM/JC/蠕变超弹性）、`src/analysis/nlgeom_assembly.c`（1232 行，小应变非线性压力死载荷、NLGEOM 随动保留）、`src/analysis/nlgeom_kinematics.c`（735 行，非线性实体缓存设置材料方向）、`src/analysis/nlgeom_solid.c`（1579 行，积分点材料方向旋转）、`src/analysis/nlgeom_results.c`（825 行，20 分量 SDV 积分点存储/外推/节点平均）、`src/output/output_frd.c`（2049 行，SDV FRD 块与续行格式）、`Makefile`（433 行，登记新生产源/3 个测试源）。
- 新增测试/脚本：`tests/material/test_material_stage126.c`（280 行）、`tests/solids/test_solids_stage126.c`（290 行）、`tests/nlgeom/test_nlgeom_stage126.c`（96 行）、`tests/compare_anipla_examples.py`（146 行）；修改测试/入口/脚本：`tests/core/test_core_parsers.c`、`test_core_advanced_parsers.c`、`test_core_centrifugal_output.c`、`tests/material/test_material_anisotropic.c`、各 `*_common.h`/`*_main.c`、`tests/run_official_solids.sh`（67 行）。
- 目录统计：`src/` 下 103 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 203 个 `.c`、8 个内部共享头、21 个 Python 脚本；单文件均低于约 1500 行（生产），未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或其他仓库文件。

## 阶段127 文件与目录变更

- 修改生产文件：`include/material_nl.h`（99 行，新增 `ccx_material_anisotropic_creep_update` 声明）、`src/materials/material_anisotropic_plastic.c`（946 行，各向异性塑性/蠕变统一回映与切线）、`src/materials/material_nl.c`（1638 行，各向异性 + `*CREEP` 分发与组合拒绝）、`src/materials/material_plane_stress.c`（330 行，二维平面应力各向异性 + `*CREEP`/`*PLASTIC` 拒绝）、`src/input/input_material.c`（1768 行，放开三维各向异性 `*CREEP` 解析并校验硬化组合）、`src/model/model_material.c`（1681 行，蠕变模型设置与硬化组合校验）、`src/input/input_output.c`（1372 行，`CEEQ/CE/PE` 别名解析）、`src/analysis/analysis.c`（2004 行，三维实体各向异性 `*CREEP` 校验）、`src/analysis/nlgeom.c`（1630 行，放开小应变各向异性蠕变校验并保留 NLGEOM 拒绝）、`Makefile`（436 行，登记 3 个新测试源）。
- 新增测试/脚本：`tests/material/test_material_stage127.c`（210 行）、`tests/solids/test_solids_stage127.c`（249 行）、`tests/nlgeom/test_nlgeom_stage127.c`（87 行）；修改测试：`tests/compare_anipla_examples.py`（236 行，新增 DAT 最终块分支）、`tests/run_official_solids.sh`（加入 `anipla`）、`tests/core/test_core_parsers.c`、`tests/core/test_core_advanced_parsers.c`、`tests/material/test_material_anisotropic.c` 及各 `*_common.h`/`*_main.c`。
- 目录统计：`src/` 下 103 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 206 个 `.c`、8 个内部共享头、21 个 Python 脚本；生产单文件仍低于约 1500 行（最长 `src/input/input.c`），未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段128 文件与目录变更

- 新增生产源：`src/analysis/analysis_eigen_contact.c`（562 行，接触/绑定频率校验、预载状态恢复、接触切线装配与绑定罚刚度尺度估算）；修改：`include/analysis.h`（728 行，三步频率配置/约束快照/LINE SEARCH 字段、`CcxEigenResult` 步号与第一步频率指针）、`include/contact.h`（215 行，`tied_patch`/`use_committed_stick_state`）、`include/model.h`（1297 行，TIED 刚度设置与约束更新接口）、`src/analysis/analysis_eigen.c`（1248 行，接触/绑定频率校验、首步频率递归求解、预载接触切线装配、非零约束与首步步号）、`src/analysis/analysis_internal.h`、`analysis_results.c`、`analysis.c`、`src/analysis/nlgeom.c`（1671 行，非活动指定位移忽略、LINE SEARCH 上下界）、`src/contact/contact.c`（1666 行，TIED 摩擦允许、TIED 面面补丁、提交粘着状态切线分支）、`src/contact/contact_surface.c`（1012 行，TIED 双侧面面切线、滑动方向零范数保护）、`src/input/input.c`（2304 行，TIED 数据块行数、CONTROLS 位置字段拆分）、`src/input/input_contact.c`（931 行，TIED 数据行）、`src/input/input_controls.c`（133 行，LINE SEARCH 参数）、`src/input/input_load.c`（1596 行，步内约束覆盖）、`src/input/input_step.c`（1828 行，首步扰动频率/三步序列/预载频率放开与错误边界）、`src/model/model_contact.c`（1272 行，TIED 刚度设置）、`src/model/model_load.c`（1113 行，约束覆盖接口）、`src/output/output.c`（625 行，首步频率输出与步号）、`Makefile`（438 行，登记新源与新测试）。
- 新增测试/脚本：`tests/contact/test_contact_stage128.c`（530 行）、`tests/compare_contact_eigen_examples.py`（130 行）；修改测试/脚本：`tests/contact/test_contact_common.h`、`tests/contact/test_contact_main.c`、`tests/contact/test_contact_parser.c`（1049 行）、`tests/core/test_core_perturbation.c`（121 行）、`tests/run_official_structures.sh`（116 行）。
- 目录统计：`src/` 下 104 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 207 个 `.c`、8 个内部共享头、22 个 Python 脚本；生产单文件仍低于约 1500 行（最长 `src/input/input.c`），未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段129 文件与目录变更

- 修改生产文件：`include/analysis.h`（731 行，新增 `el_file_section_forces`、`nodal_section_forces` 与模态动力快照字段）、`include/beam.h`（73 行，新增 `ccx_beam_section_forces` 声明）、`src/elements/beam.c`（1051 行，截面力计算）、`src/input/input_output.c`（1420 行，SECTION FORCES/OUTPUT=2D 解析）、`src/input/input.c`（2310 行，块结束 S 组合校验）、`src/input/input_step.c`（1829 行，第二分析步复位）、`src/analysis/analysis.c`（2044 行，模型校验与模态快照字段）、`src/analysis/analysis_results.c`（1279 行，节点截面力分配/温度扣除/聚合/释放）、`src/analysis/analysis_internal.h`（110 行，收集函数参数）、`src/analysis/analysis_static.c`（1466 行，传递截面力请求）、`src/analysis/analysis_modal.c`（1973 行，频率副本复位）、`src/analysis/analysis_steady.c`（1483 行，稳态副本复位）、`src/output/output_frd.c`（2070 行，复用 STRESS 块写出截面力）；`Makefile`（440 行，登记新测试源）。
- 新增测试/脚本：`tests/core/test_core_stage129.c`（109 行）、`tests/structures/test_structures_stage129.c`（392 行）、`tests/compare_section_forces_examples.py`（120 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/structures/test_structures_common.h`、`tests/structures/test_structures_main.c`、`tests/run_official_pipe.sh`（32 行）。
- 目录统计：`src/` 下 104 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 209 个 `.c`、8 个内部共享头、23 个 Python 脚本；生产单文件仍低于约 1500 行（最长 `src/input/input.c` 2310 行，沿用既有拆分且未新增生产源文件），未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段130 文件与目录变更

- 新增生产文件：`src/analysis/dynamics_contact.c`（333 行，隐式动力接触校验、参考构型接触切线刚度与接触阻尼装配）；修改生产文件：`include/model.h`（1303 行，`CcxSurfaceInteraction` 接触阻尼字段与设置接口声明）、`src/model/model_contact.c`（1313 行，`ccx_model_set_contact_damping`）、`src/input/input_internal.h`（475 行，`BLOCK_CONTACT_DAMPING`、解析器状态字段与处理/数据函数声明）、`src/input/input_contact.c`（1012 行，`handle_contact_damping`/`parse_contact_damping_data`）、`src/input/input.c`（2319 行，关键字分派/别名/块行数/活动相互作用保持）、`src/analysis/dynamics_internal.h`（114 行，接触与条目装配接口声明）、`src/analysis/dynamics.c`（923 行，放开隐式动力接触校验并在矩阵组合前装配接触刚度/阻尼）、`src/analysis/dynamics_system.c`（1488 行，新增 `dyn_assemble_entry`）、`Makefile`（443 行，登记 `dynamics_contact.c`、新增测试源）。
- 新增测试/脚本：`tests/core/test_core_stage130.c`（157 行）、`tests/dynamics/test_dynamics_stage130.c`（480 行）、`tests/compare_contact_damping_examples.py`（138 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/dynamics/test_dynamics_common.h`、`tests/dynamics/test_dynamics_main.c`、`tests/run_official_dynamics.sh`（182 行，接入 `contdamp1/2/3`）。
- 目录统计：`src/` 下 105 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 210 个 `.c`、8 个内部共享头、24 个 Python 脚本；生产单文件均低于约 1500 行（`dynamics_system.c` 1488 行），未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段131 文件与目录变更

- 新增生产文件：`src/input/input_model_change.c`（241 行，`*MODEL CHANGE` 关键字、数据行、接触对匹配与步类型校验）；修改生产文件：`include/analysis.h`（749 行，`CcxContactPairChange`、当前步变更数组与追加/清空接口声明）、`include/contact.h`（221 行，接触对/绑定缓存 `disabled` 与 `tie_index`、`ccx_contact_workspace_set_pair_disabled` 声明）、`src/contact/contact.c`（1713 行，禁用标志设置与装配/面积刷新/提交跳过）、`src/analysis/analysis.c`（2132 行，变更数组释放/清空/追加入口与模型校验）、`src/analysis/analysis_eigen.c`（1250 行，三步序列第一步与预载副本清空变更）、`src/analysis/analysis_eigen_contact.c`（577 行，按变更设置禁用标志并保留预载状态偏移）、`src/input/input_internal.h`（480 行，`BLOCK_MODEL_CHANGE`、解析器动作字段与函数声明）、`src/input/input.c`（2331 行，关键字分派、数据块行数与最终校验）、`src/input/input_step.c`（1839 行，新步复位与跨步拒绝、`*END STEP` 步类型校验）、`Makefile`（446 行，登记新生产/测试源）。
- 新增测试/脚本：`tests/core/test_core_stage131.c`（201 行）、`tests/contact/test_contact_stage131.c`（442 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/contact/test_contact_common.h`、`tests/contact/test_contact_main.c`、`tests/compare_contact_eigen_examples.py`（130 行，增加 `beamptied3` 分支）、`tests/run_official_structures.sh`（116 行，接触频率循环加入 `beamptied3`）。
- 目录统计：`src/` 下 106 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 213 个 `.c`、8 个内部共享头、24 个 Python 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段132 文件与目录变更

- 新增生产文件：`src/model/model_gap.c`（103 行，`ccx_model_set_gap`）、`src/input/input_gap.c`（96 行，`*GAP` 关键字与数据行解析）、`src/analysis/nlgeom_gap.c`（117 行，GAPUNI 内力与一致切线）；修改生产文件：`include/element_types.h`（125 行，`CCX_ELEMENT_GAPUNI`/`CCX_CATEGORY_GAP`）、`src/elements/element_types.c`（144 行，GAPUNI 类型表项）、`include/model.h`（1312 行，`CcxElement` GAP 字段与 `ccx_model_set_gap` 声明）、`src/model/model.c`（719 行，新字段初始化）、`src/model/model_section.c`（1734 行，GAPUNI 拒绝 `*SOLID SECTION`）、`src/input/input_internal.h`（484 行，`BLOCK_GAP`、`gap_elset` 与函数声明）、`src/input/input.c`（2346 行，关键字分派/块行数/空字段切分/最终校验）、`src/input/input_section.c`（1778 行，GAPUNI 拒绝 `*SOLID SECTION`）、`src/analysis/analysis.c`（2309 行，GAP 组合校验、活动掩码与分布载荷拒绝）、`src/analysis/nlgeom_internal.h`（177 行，`nl_gap_internal` 声明）、`src/analysis/nlgeom_kinematics.c`（736 行，GAP 缓存跳过截面）、`src/analysis/nlgeom_beam_shell.c`（530 行，GAP 分派）、`src/analysis/nlgeom_results.c`（848 行，GAP 无积分点跳过与含 GAP 模型 RF 内部力口径）、`src/output/output_frd.c`（2075 行，FRD 类型码 11 与 FORC 内部力输出）、`Makefile`（451 行，登记新源与测试源）。
- 新增测试/脚本：`tests/core/test_core_stage132.c`（194 行）、`tests/nlgeom/test_nlgeom_stage132.c`（407 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/nlgeom/test_nlgeom_common.h`、`tests/nlgeom/test_nlgeom_main.c`、`tests/compare_solid_examples.py`（1015 行，新增 `gap2` 分支）、`tests/run_official_solids.sh`（67 行，加入 `gap2`）。
- 目录统计：`src/` 下 109 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 215 个 `.c`、8 个内部共享头、24 个 Python 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段133 文件与目录变更

- 新增生产文件：`src/materials/material_mohr_coulomb.c`（1062 行，Mohr-Coulomb 本构、主应力特征分解、扇区返回映射、硬化插值与一致切线）；修改生产文件：`include/model.h`（1326 行，`CcxMaterial` Mohr-Coulomb 字段与模型 API 声明）、`include/material_nl.h`（108 行，Mohr-Coulomb 更新/粘聚力接口与历史前增量字段）、`src/model/model.c`（720 行，释放 `mohr_points`）、`src/model/model_material.c`（1913 行，Mohr-Coulomb 设置/硬化追加与组合校验）、`src/input/input_internal.h`（493 行，块类型与解析声明）、`src/input/input_material.c`（1974 行，关键字处理与数据解析）、`src/input/input.c`（2494 行，块行数/分派/活跃材料/最终校验）、`src/materials/material_nl.c`（1649 行，非线性判定与分发）、`src/analysis/analysis.c`（2439 行，Mohr-Coulomb 模型组合校验）、`src/analysis/nlgeom.c`（1770 行，Mohr-Coulomb 已支持标记/旧程序增量控制与预测）、`src/analysis/nlgeom_solid.c`（1600 行，三维小应变限制与结果恢复）、`Makefile`（454 行，登记源文件与测试）。
- 新增测试/脚本：`tests/core/test_core_stage133.c`（249 行）、`tests/material/test_material_stage133.c`（437 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/material/test_material_common.h`、`tests/material/test_material_main.c`、`tests/compare_solid_examples.py`（1061 行，`PE` 解析与 `mohr1/mohr2` 比较）、`tests/run_official_solids.sh`（67 行，加入 `mohr1 mohr2`）。
- 目录统计：`src/` 下 110 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 217 个 `.c`、8 个内部共享头、24 个 Python 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段134 文件与目录变更

- 新增生产文件：`src/input/input_change_section.c`（171 行，`*CHANGE SOLID SECTION` 关键字解析与校验）；修改生产文件：`include/analysis.h`（805 行，`CcxSolidSectionChange`、预载打印/文件快照扩展、两步静力与修改请求接口声明）、`include/output.h`（37 行，两步静力输出声明）、`src/analysis/analysis.c`（2960 行，修改请求追加/释放、两步静力校验/模型副本材料切换/两段求解）、`src/input/input_step.c`（2041 行，第二 `*STATIC` 兼容校验、预载载荷恢复、`*CHANGE SOLID SECTION` 相关拒绝/第三步拒绝、预载文件请求快照）、`src/input/input_load.c`（1601 行，两步静力拒绝 `*TEMPERATURE`）、`src/input/input.c`（2497 行，关键字分派）、`src/input/input_internal.h`（495 行，处理函数声明）、`src/output/output.c`（776 行，两步静力结果写出与 STA 两步记录）、`src/output/output_dat.c`（2074 行，按 `output_step_number` 输出步号标题）、`src/output/output_frd.c`（2159 行，按步号写 FRD 步长头、拆分静态结果块函数、两步 FRD 文件写出）、`src/output/output_internal.h`（96 行，两步 FRD 接口声明）、`src/core/main.c`（310 行，两步线性静力求解/输出调度）、`Makefile`（457 行，登记新生产源、测试源）。
- 新增测试/脚本：`tests/core/test_core_stage134.c`（215 行）、`tests/solids/test_solids_stage134.c`（302 行）、`tests/compare_static_multistep_examples.py`（222 行，仅标准库）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/core/test_core_stage117.c`、`tests/solids/test_solids_common.h`、`tests/solids/test_solids_main.c`、`tests/run_official_solids.sh`（78 行，接入 `changesolidsection`）、`tests/compare_solid_examples.py`（1061 行，未改逻辑/容差）。
- 目录统计：`src/` 下 111 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 219 个 `.c`、8 个内部共享头、25 个 Python 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段135 文件与目录变更

- 新增生产文件：`src/input/input_physical.c`（116 行，`*PHYSICAL CONSTANTS` 解析与选项规范化）、`src/analysis/dynamics_newton.c`（430 行，NEWTON 引力源缓存、加速度求和、位移构型载荷向量与局部载荷组装）；修改生产文件：`include/model.h`（1334 行，`CCX_DLOAD_NEWTON`、`newton_gravity_defined/newton_gravity`、`ccx_model_set_newton_gravity`/`ccx_model_add_newton` 声明）、`include/element.h`（195 行，`ccx_solid_volume_centroid` 声明）、`include/analysis.h`（808 行，`ccx_analysis_validate_newton` 声明）、`src/model/model.c`（747 行，`ccx_model_set_newton_gravity`）、`src/model/model_load.c`（1208 行，`ccx_model_add_newton`）、`src/elements/solid_geometry.c`（1729 行，`ccx_solid_volume_centroid`）、`src/input/input_internal.h`（499 行，dload 选项标志与 physical 处理声明）、`src/input/input.c`（2505 行，关键字分派与最终 NEWTON 校验）、`src/input/input_load.c`（1656 行，NEWTON 数据行/集合展开/选项与目标检查）、`src/analysis/analysis.c`（3147 行，`ccx_analysis_validate_newton` 与模型校验接入）、`src/analysis/dynamics_internal.h`（143 行，`CcxNewtonBody/CcxNewtonCache` 与 NEWTON 接口声明）、`src/analysis/dynamics_system.c`（1534 行，`dyn_build_dload_local`/`dyn_build_load_set_case` NEWTON 分支与载荷组 0）、`src/analysis/dynamics.c`（1018 行，隐式动力初始加速度与增量预测构型 NEWTON 载荷）、`src/analysis/dynamics_state.c`（914 行，快照残差补充预测构型 NEWTON 载荷）、`Makefile`（461 行，登记新生产源与测试源）。
- 新增测试/脚本：`tests/core/test_core_stage135.c`（223 行）、`tests/dynamics/test_dynamics_stage135.c`（420 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/dynamics/test_dynamics_common.h`、`tests/dynamics/test_dynamics_main.c`、`tests/run_official_dynamics.sh`（194 行，接入 `cubenewt`）；`tests/compare_stage120_dynamics.py` 未改。
- 目录统计：`src/` 下 113 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 221 个 `.c`、8 个内部共享头、25 个 Python 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段136 NLGEOM 大转动刚性体文件与目录变更

- 修改生产文件：`include/analysis.h`（811 行，新增 `ccx_analysis_validate_rigid_nlgeom` 声明）、`src/analysis/analysis.c`（3359 行，新增三维实体类型辅助与 `ccx_analysis_validate_rigid_nlgeom`、模型校验接入）、`src/analysis/analysis_static.c`（1466 行，仅保留刚性体与材料非线性/接触/绑定拒绝，放开纯 NLGEOM 进入几何非线性路径）、`src/analysis/nlgeom.c`（1773 行，工作区 `has_rigid_body` 标志、放开 NLGEOM 刚性体与几何非线性入口和刚性体非零指定位移+MPC 组合）、`src/analysis/nlgeom_assembly.c`（1328 行，新增 `nl_rigid_update_dependents` 精确有限转动从节点更新与动态展开切线）、`src/analysis/nlgeom_kinematics.c`（827 行，新增 `nl_rigid_rotation_derivative`）、`src/analysis/nlgeom_results.c`（906 行，REF/ROT 广义力输出）、`src/analysis/nlgeom_internal.h`（179 行，标志与导数函数声明）、`src/input/input.c`（2508 行，最终校验接入 NLGEOM 刚性体范围校验）。
- 新增/修改测试与脚本：`tests/nlgeom/test_nlgeom_stage136.c`（617 行，4 个测试函数）、`tests/nlgeom/test_nlgeom_common.h`（235 行）、`tests/nlgeom/test_nlgeom_main.c`（117 行）、`tests/structures/test_structures_rigid_input.c`（1078 行，原 NLGEOM 拒绝断言更新为三维实体正例解析）、`tests/compare_solid_examples.py`（1101 行，新增 `compare_rigid_nlgeom_dat` 分支）、`tests/run_official_solids.sh`（78 行，CASE 循环加入 `beamrb beamrb2`）、`Makefile`（462 行，登记新测试源）。
- 目录统计：`src/` 下 113 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 222 个 `.c`、8 个内部共享头、25 个 Python 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段137 文件与目录变更

- 新增生产文件：`src/input/input_initial_strain.c`（197 行，`*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN` 与 `*INITIAL STRAIN INCREASE` 解析/校验/选项匹配）、`src/model/model_initial_strain.c`（251 行，模型初始塑性应变记录存储、校验、查询、稠密提取与剪应变换算）；修改生产文件：`include/model.h`（1370 行，`CcxInitialPlasticStrain`、模型字段与 API 声明）、`include/analysis.h`（832 行，`CcxInitialStrainIncrease`、spec 字段、追加接口与校验声明）、`include/element.h`（205 行，特征应变载荷/结果接口）、`src/model/model.c`（748 行，释放初始应变数组）、`src/input/input_internal.h`（507 行，新数据块与解析声明）、`src/input/input.c`（2516 行，数据行/关键字分派与数据块校验）、`src/input/input_load.c`（1662 行，`TYPE=PLASTIC STRAIN`/别名解析）、`src/input/input_step.c`（2048 行，新步复位与增量位置检查）、`src/analysis/analysis.c`（3684 行，spec 增量释放/追加、模型校验函数、两步模型副本累加增量与临时数组释放）、`src/analysis/analysis_static.c`（1537 行，特征应变装配载荷散射与入口校验）、`src/analysis/analysis_results.c`（1314 行，结果扣除特征应变与内力/反力载荷）、`src/elements/solid_loads.c`（1109 行，`ccx_solid_initial_strain_load`）、`src/elements/solid_results.c`（653 行，`ccx_solid_integration_results_initial_strain`）、`Makefile`（466 行，登记新生产/测试源）。
- 新增测试/脚本：`tests/core/test_core_stage137.c`（197 行）、`tests/solids/test_solids_stage137.c`（382 行）、`tests/compare_initial_strain_examples.py`（130 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/solids/test_solids_common.h`、`tests/solids/test_solids_main.c`、`tests/run_official_solids.sh`（接入 `inistrain`/`inistrain2`）。
- 目录统计：`src/` 下 115 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 224 个 `.c`、8 个内部共享头、26 个 Python 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段138 文件与目录变更

- 新增生产文件：`src/input/input_heat.c`（701 行，`*CONDUCTIVITY`/`*HEAT TRANSFER`/`*DFLUX`/`*CFLUX`/`*FILM` 解析与 `*RADIATE` 等明确拒绝）、`src/model/model_heat.c`（98 行，导热系数与物理常数模型设置）、`src/analysis/heat.c`（1095 行，稳态热传导校验/装配/求解/结果与热请求记录管理）、`src/output/output_heat.c`（255 行，热 DAT 温度/RFL/HFL 与 `.frd/.sta/.cvg` 写出）；修改生产文件：`include/model.h`（1382 行，材料导热/模型物理常数字段与 API）、`include/analysis.h`（938 行，热边界/载荷结构、spec 热配置/输出标志、`CcxHeatResult` 与接口声明、`CcxNodePrintRequest.rfl`）、`include/output.h`（41 行，热结果写出接口）、`src/input/input_internal.h`（524 行，热数据块与解析函数声明）、`src/input/input.c`（2581 行，关键字/数据行分派、数据块校验、材料上下文、最终热校验与材料弹性豁免）、`src/input/input_load.c`（1704 行，热步自由度 11 边界处理与 `OP=NEW` 独立清空、振幅拒绝）、`src/input/input_output.c`（1475 行，热 NT/RFL/HFL 解析限制与 `*NODE FILE`/`*EL FILE` 拒绝）、`src/input/input_physical.c`（155 行，三物理常数支持）、`src/input/input_step.c`（2056 行，热分析类型冲突检查、新步复位、`*END STEP` 接受）、`src/input/input_steady.c`（热类型冲突检查）、`src/model/model_section.c`（1735 行，截面材料允许仅有导热系数以便热模型步前解析）、`src/analysis/analysis.c`（3685 行，spec 释放热数组）、`src/core/main.c`（328 行，热分析分派与结果释放）、`Makefile`（473 行，登记生产/测试源及官方热算例脚本）。
- 新增测试/脚本：`tests/core/test_core_stage138.c`（383 行）、`tests/solids/test_solids_stage138.c`（336 行）、`tests/compare_heat_examples.py`（109 行，仅标准库）、`tests/run_official_heat.sh`（21 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/core/test_core_stage135.c`（仅更新两条旧热学常数拒绝断言）、`tests/solids/test_solids_common.h`、`tests/solids/test_solids_main.c`。
- 目录统计：`src/` 下 119 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 226 个 `.c`、8 个内部共享头、27 个 Python 脚本、8 个 shell 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

- 阶段139目录变化：新增 `src/analysis/heat_data.c`（297 行，热结果/记录管理），`src/analysis/heat.c` 调整为 1306 行（二维/轴对称装配、辐射 Newton），`src/input/input_heat.c` 扩展为 929 行；修改 `include/model.h`（材料比热容字段与 API）、`include/analysis.h`（`CcxThermalRadiate`、辐射 spec 字段与接口）、`src/model/model_heat.c`（比热容设置）、`src/input/input_internal.h`（`BLOCK_RADIATE/BLOCK_SPECIFIC_HEAT` 与解析声明）、`src/input/input.c`（块/关键字分派、材料上下文、无数据行热步、`*STEP,NLGEOM` 热步允许）、`src/input/input_heat.c`（单字段导热/比热容/辐射解析与错误）、`tests/compare_heat_examples.py`（`ax6ht` 单元平均 HFL 分支）、`tests/run_official_heat.sh`（新增 `oneel8ra`、`ax6ht`）、`Makefile`（新增 `heat_data.c` 与阶段139测试源）；新增测试 `tests/core/test_core_stage139.c`（259 行）、`tests/solids/test_solids_stage139.c`（396 行）并登记共享头/入口；更新 `tests/core/test_core_stage138.c` 4 条因新能力冲突的旧断言。未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段140 `*MPC` 几何约束文件与目录变更

- 新增生产文件：`src/model/model_mpc.c`（110 行，`*MPC` 定义/方程登记与依赖冲突检查）、`src/input/input_mpc.c`（662 行，`*MPC` 解析与几何退化/初始线性化）、`src/analysis/nlgeom_mpc.c`（558 行，当前构型依赖更新与切线展开）；修改生产文件：`include/model.h`（1425 行，`CcxMpcConstraintKind/CcxMpcDefinition`、方程元数据、模型字段与 API）、`include/analysis.h`（960 行，`ccx_analysis_validate_mpc` 声明）、`src/model/model.c`（释放 MPC 定义节点数组与数组）、`src/model/model_contact.c`（方程登记元数据、普通方程包装、REMOVE 拒绝几何 MPC 与快照字段复制）、`src/model/model_internal.h`（内部方程登记接口）、`src/input/input_internal.h`（`BLOCK_MPC` 与解析器临时状态/接口）、`src/input/input.c`（关键字/数据块/块结束/最终 MPC 校验与自动 NLGEOM）、`src/input/input_step.c`（`*STEP` 自动 NLGEOM 判定）、`src/analysis/analysis.c`（`ccx_analysis_validate_mpc` 与模型校验接入顺序）、`src/analysis/nlgeom.c`（非零指定位移与几何 MPC 组合放行）、`src/analysis/nlgeom_assembly.c`（装配前调用 `nl_mpc_update_dependents`）、`src/analysis/nlgeom_internal.h`（声明）、`Makefile`（481 行，登记新增生产/测试源）。
- 新增测试/脚本：`tests/core/test_core_stage140.c`（200 行）、`tests/nlgeom/test_nlgeom_stage140.c`（280 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/nlgeom/test_nlgeom_common.h`、`tests/nlgeom/test_nlgeom_main.c`、`tests/compare_solid_examples.py`（1189 行，新增 `MPC_CASE_TOLERANCES`/`compare_mpc_dat`/分派）、`tests/run_official_solids.sh`（104 行，接入 `beammpc`/`beamstraight`/`beamplane`）。
- 目录统计：`src/` 下 123 个 `.c`、16 个内部 `.h`，`include/` 19 个公共头，`tests/` 下 230 个 `.c`、8 个内部共享头、27 个 Python 脚本、8 个 shell 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段141 MEANROT 与 FIELD 控制文件与目录变更

- 修改生产文件：`include/model.h`（1433 行，新增 `CCX_MPC_CONSTRAINT_MEANROT`、`CcxMpcDefinition.axis_node_index`、MEANROT 定义/自动 NLGEOM 判定声明）、`include/analysis.h`（962 行，新增 `controls_field_defined/controls_field[8]`）、`src/model/model_mpc.c`（197 行，定义初始化轴节点、MEANROT 定义登记、`ccx_model_mpc_requires_nlgeom`、方程类型范围扩展）、`src/input/input_mpc.c`（916 行，MEANROT 重复模式/NSET 展开/线性化系数/依赖选择/错误处理与分派）、`src/input/input_controls.c`（174 行，FIELD 选项与参数解析/校验）、`src/input/input.c`（2626 行，FIELD 逗号空字段切分与自动 NLGEOM 条件）、`src/input/input_step.c`（2060 行，自动 NLGEOM 条件改为 `ccx_model_mpc_requires_nlgeom`）、`src/analysis/analysis.c`（3992 行，MEANROT 校验/组合拒绝/FIELD 默认值初始化）、`src/analysis/nlgeom_mpc.c`（873 行，残差/梯度求值与内部 Newton 依赖更新）、`src/analysis/nlgeom_results.c`（999 行，转轴广义反力补充）、`src/analysis/analysis_static.c`（1619 行，线性转轴广义反力补充）、`src/analysis/nlgeom_internal.h`（新增求值接口声明）；未新增生产 `.c` 文件。
- 新增测试/脚本：`tests/core/test_core_stage141.c`（263 行）、`tests/nlgeom/test_nlgeom_stage141.c`（398 行）；修改测试/脚本：`tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/core/test_core_stage140.c`（旧 MEANROT 拒绝断言更新）、`tests/nlgeom/test_nlgeom_common.h`、`tests/nlgeom/test_nlgeom_main.c`、`tests/compare_solid_examples.py`（1242 行，新增 MEANROT 容差与可选 forces 块比较）、`tests/run_official_solids.sh`（117 行，接入 `beammrlin`/`beammr`/`beammrco`）、`Makefile`（登记两测试源）。
- 目录统计：`src/` 下 123 个 `.c`、`tests/` 下 232 个 `.c`、27 个 Python 脚本、8 个 shell 脚本；未使用 `#include "*.c"` 拼接，未修改旧 `CalculiX/ccx_2.22/src/`、旧 `test/` 或仓库其他文件。

## 阶段142 源文件布局

- 新增实现文件：`src/elements/truss3.c`（651 行，T3D3 参考几何/刚度/重力载荷/线性结果/总拉格朗日内力一致切线及横向数值稳定项）、`src/analysis/nlgeom_truss.c`（57 行，T3D3 非线性单元分派与温度拒绝）；新增测试/比较文件：`tests/core/test_core_stage142.c`（180 行）、`tests/solids/test_solids_stage142.c`（336 行）、`tests/compare_oneeltruss.py`（168 行）。
- 修改模块：`include/element_types.h`/`src/elements/element_types.c`（类型表枚举与 T2D2/T3D3 条目）、`include/element.h`/`src/elements/element.c`（T2D2 二维几何与 4x4 刚度、T3D3 接口声明）、`include/analysis.h`（无新增公共字段，T3D3 结果复用既有结果数组）、`src/input/input_section.c`/`src/model/model_section.c`（T3D3 三维桁架面积数据行与截面混合校验）、`src/model/model_load.c`（T3D3 GRAV 允许）、`src/analysis/analysis.c`（活动自由度、T2D2/T3D3 支持范围校验、几何检查、SECTION FORCES 校验）、`src/analysis/analysis_static.c`/`analysis_results.c`（线性静力装配、载荷、结果与截面力）、`src/analysis/nlgeom.c`/`nlgeom_assembly.c`/`nlgeom_kinematics.c`/`nlgeom_beam_shell.c`/`nlgeom_results.c`/`nlgeom_internal.h`（NLGEOM T3D3 缓存、重力、切线稳定/完整 Newton 步、结果与 SZZ）、`src/input/input_output.c`（允许 T3D3 NLGEOM SECTION FORCES 解析）、`src/output/output_frd.c`（T2D2/T3D3 FRD 类型码与连接序）、`Makefile`（登记新源文件和测试）、`tests/core/test_core_common.h`/`test_core_main.c`/`test_core_stage129.c`（登记新测试与更新 NLGEOM SECTION FORCES 解析断言）、`tests/solids/test_solids_common.h`/`test_solids_main.c`（登记新测试）、`tests/run_official_truss.sh`（接入 oneeltruss）。
- 目录统计：`src/**/*.c` 123→125，`include/*.h` 19，`tests/**/*.c` 232→234，`tests/*.py` 27→28，`tests/*.sh` 8；单文件最大新增 `src/elements/truss3.c` 651 行，所有新增/修改源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过。

## 阶段143 瞬态热传导源文件布局

- 新增实现文件：`src/analysis/heat_transient.c`（1144 行，瞬态校验、常值 K/C 预装配、载荷时变、backward Euler 求解、自动时间增量、多增量结果与奇异对角检查）、`src/analysis/heat_internal.h`（35 行，稳态/瞬态共享热装配辅助函数与瞬态入口声明）；新增测试文件：`tests/core/test_core_stage143.c`（154 行）、`tests/solids/test_solids_stage143.c`（289 行）。
- 修改模块：`include/analysis.h`（`step_amplitude` 与 `CcxHeatResult` 历史字段）、`src/analysis/heat.c`（共享装配辅助函数改公开前缀、`ccx_analysis_validate_heat` 分派瞬态、`ccx_analyze_heat` 分派瞬态求解）、`src/analysis/heat_data.c`（释放历史数组）、`src/input/input_heat.c`（瞬态 `*HEAT TRANSFER` 接受、瞬态 `*RADIATE` 拒绝与注释）、`src/input/input.c`（瞬态缺数据行校验、`*STEP,AMPLITUDE` 非热拒绝、单独 `*` 行忽略）、`src/input/input_step.c`（`*STEP,AMPLITUDE=RAMP/STEP` 解析与复位）、`src/input/input_output.c`（热输出提示文字）、`src/output/output_heat.c`（瞬态多增量 DAT、FREQUENCY、历史数组输出，稳态格式不变）、`Makefile`（登记新源/测试）、`tests/compare_heat_examples.py`（瞬态多增量 NT 比较分支）、`tests/run_official_heat.sh`（接入 `oneel20fi2`）、`tests/core/test_core_common.h`/`test_core_main.c`/`test_core_stage138.c`/`test_core_stage139.c`、`tests/solids/test_solids_common.h`/`test_solids_main.c`。
- 目录统计：`src/**/*.c` 125→126，`include/*.h` 19，`src/analysis/*.h` 新增 1 个内部头，`tests/**/*.c` 234→236，`tests/*.py` 28，`tests/*.sh` 8；所有新增/修改源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过且单文件不超过约 1500 行。

## 阶段144 强制对流薄膜与热网络选项源文件布局

- 未新增生产源文件；新增测试文件 `tests/core/test_core_stage144.c`（174 行）、`tests/solids/test_solids_stage144.c`（246 行）。
- 修改模块：`include/analysis.h`（`CcxThermalFilm` 新增 `forced`/`ambient_node_index`，`CcxAnalysisSpec` 新增 `thermal_network`，新增强制薄膜记录 API 声明）、`src/input/input_step.c`（`*STEP` 接受/校验/记录 `THERMAL NETWORK` 并在步开始复位）、`src/input/input.c`（最终校验拒绝非热分析组合）、`src/input/input_heat.c`（`F1FC..F9FC` 标签解析、环境节点字段校验、强制薄膜目标展开与普通 FILM 并存）、`src/analysis/heat_data.c`（强制薄膜追加记录、热边界节点查询辅助）、`src/analysis/heat_internal.h`（辅助函数声明）、`src/analysis/heat.c`（稳态强制环境节点固定边界校验与当前温度 RHS 使用）、`src/analysis/heat_transient.c`（瞬态强制环境节点校验与载荷组装使用当前增量节点温度）、`Makefile`（登记新测试）、`tests/compare_heat_examples.py`（瞬态分支识别 `oneel20fi3`）、`tests/run_official_heat.sh`（接入 `oneel20fi3`）、`tests/core/test_core_common.h`/`test_core_main.c`、`tests/solids/test_solids_common.h`/`test_solids_main.c`。
- 目录统计：`src/**/*.c` 126，`include/*.h` 19，`tests/**/*.c` 236→238，`tests/*.py` 28，`tests/*.sh` 8；所有新增/修改源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过且单文件不超过约 1500 行。

## 阶段145 文件布局变更

- 新增 `src/analysis/nlgeom_two_step.c`（827 行）：判断/校验 DIST、单步 DIST 求解入口、两步几何非线性静力状态延续求解、激活/自由工作区构建与切换、逐增量快照/历史记录。
- 修改 `include/model.h`（DIST 枚举）、`include/analysis.h`（`static_two_step_nlgeom`、`nl_snapshots/nl_snapshot_times`、两步几何非线性 API 声明）、`include/output.h`（两步几何非线性输出 API）；`src/model/model_mpc.c`（MPC 范围/自动 NLGEOM）、`src/input/input_mpc.c`（DIST 解析与混合拒绝）、`src/input/input_step.c`/`input.c`/`input_load.c`（两步 NLGEOM 解析/快照/校验与 NLGEOM CLOAD 覆盖）、`src/analysis/analysis.c`（MPC 校验）、`analysis_results.c`（快照释放）、`analysis_static.c`（两步 NLGEOM 分派）、`nlgeom.c`/`nlgeom_internal.h`/`nlgeom_assembly.c`/`nlgeom_mpc.c`（内部工作区接口、载荷/指定位移起点、DIST 依赖求值与切线）、`src/output/output.c`/`output_dat.c`/`output_frd.c`/`output_internal.h`（逐增量 DAT/FRD/STA/CVG 输出与分块核心）、`src/core/main.c`（两步求解/输出分派）、`Makefile`（新增源文件与测试）；新增 `tests/core/test_core_stage145.c`、`tests/nlgeom/test_nlgeom_stage145.c` 并登记 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/nlgeom/test_nlgeom_common.h`/`test_nlgeom_main.c`；`tests/compare_solid_examples.py` 新增 DIST 比较与容差，`tests/run_official_solids.sh` 接入 `dist`；更新 `tests/core/test_core_stage134.c`/`test_core_stage140.c` 冲突断言；旧 `src/` 与旧 `test/` 只读未改。

## 阶段146 文件布局变更

- 修改 `include/analysis.h`（`CcxElementChangeAction`、`CcxElementChange`、`element_changes`/`preload_element_changes` 字段与元素状态/模型副本 API 声明）、`src/analysis/analysis.c`（释放、元素变更追加/清空、两步活动状态推演、单分析步模型浅复制/释放）、`src/input/input_internal.h`（解析器 `model_change_element/action`）、`src/input/input_model_change.c`（`TYPE=ELEMENT` 解析、元素号/ELSET 展开与错误边界、步校验）、`src/input/input.c`（`BLOCK_MODEL_CHANGE` 多行规则及最终两步/状态校验）、`src/input/input_step.c`（第一分析步元素变更快照与当前步复位）、`src/analysis/nlgeom_two_step.c`（逐步单元状态副本与求解）、`src/output/output_internal.h`/`output_frd.c`/`output.c`（逐步输出模型、FRD 网格/结果节点集、文件请求继承与两步 FRD 接口）、`Makefile`（登记新增测试）。
- 新增测试 `tests/core/test_core_stage146.c`（173 行）、`tests/nlgeom/test_nlgeom_stage146.c`（309 行）并修改 `tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/nlgeom/test_nlgeom_common.h`、`tests/nlgeom/test_nlgeom_main.c`、`tests/compare_solid_examples.py`（新增 `modelchel` 两步 STRESS 比较与容差）、`tests/run_official_solids.sh`（接入 `modelchel`）。
- 目录统计：未新增生产 `.c` 文件；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改；所有新增/修改源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过，单文件规模保持约 1500 行以下。

## 阶段147 文件布局变更

- 新增生产源文件：`src/analysis/nlgeom_initial_strain.c`（218 行，初始应变映射初始化/释放/工作区同步/模型变更应用）、`src/analysis/nlgeom_three_step.c`（385 行，三步序列模型/步快照构建、载荷与指定位移起点、三步求解入口与清理）。新增测试文件：`tests/core/test_core_stage147.c`（181 行）、`tests/nlgeom/test_nlgeom_stage147.c`（307 行）。
- 修改模块：`include/analysis.h`（ADD 注释、`static_three_step_nlgeom`、第二分析步快照字段、三步状态与三步求解 API 声明）、`include/output.h`（三步输出 API）；`src/analysis/analysis.c`（释放第二快照、ADD 状态支持、三步活动状态推演）、`nlgeom.c`（工作区初始应变数组与缓存指针绑定/释放）、`nlgeom_solid.c`（机械应变扣除初始应变、`nl_solid_green_strain`）、`nlgeom_internal.h`（初始应变映射/工作区字段/内部接口、`nl_run_analysis_step` 与通用校验声明）、`nlgeom_two_step.c`（通用序列校验、共享 `nl_run_analysis_step` 接入初始应变映射、两步应力-free 支持）、`nlgeom_three_step.c`/`nlgeom_initial_strain.c`；`src/input/input_model_change.c`（ADD/ADD=STRAINFREE 解析与组合拒绝）、`input_step.c`（第二分析步快照/载荷恢复/第三步校验/第三步步处理与 NLGEOM 继承）、`input.c`（三步最终校验与三步活动状态）；`src/core/main.c`（三步结果与分派）；`src/output/output.c`（通用打印快照/跨步 DAT 打印继承/泛化 STA 与 CVG/三步输出入口）、`output_frd.c`（多步 FRD 泛化与三步入口）、`output_internal.h`；`Makefile`（登记新源与新测试）；`tests/compare_solid_examples.py`（`modelchel2` 解析/比较/容差与积分点映射）、`tests/run_official_solids.sh`（接入 `modelchel2`）；更新 `tests/core/test_core_common.h`/`test_core_main.c`/`test_core_stage117.c`/`test_core_stage145.c`/`test_core_stage146.c`、`tests/nlgeom/test_nlgeom_common.h`/`test_nlgeom_main.c`/`test_nlgeom_basic.c`/`test_nlgeom_stage146.c` 冲突断言（计数不变）。
- 目录统计：`src/**/*.c` 127→129，`tests/**/*.c` 242→244，`tests/*.py` 28，`tests/*.sh` 8；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改；所有新增/修改源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过，单文件规模保持约 1500 行以下。

## 阶段148 文件布局变更

- 新增生产源：`src/analysis/nlgeom_multi_step.c`（550 行，四/五步 NLGEOM 分析视图、载荷/分布载荷/指定位移起点、固定约束解析、逐步求解与清理）、`src/output/output_nlgeom_multi_step.c`（218 行，四/五步 DAT/FRD/STA/CVG 输出）；新增测试：`tests/core/test_core_stage148.c`（218 行）、`tests/nlgeom/test_nlgeom_stage148.c`（318 行）。
- 修改模块：`include/model.h`（`CcxConstraint.fixed_mask` 与固定约束更新 API）、`include/analysis.h`（`CcxNlgeomStepSnapshot`、四/五步标记、额外步快照数组、多步状态/求解/输出声明）、`include/output.h`；`src/model/model_load.c`（固定约束标记更新语义）；`src/input/input_internal.h`/`input_load.c`/`input_model_change.c`/`input_step.c`/`input.c`（FIXED/OP、DLOAD 限制与覆盖、MECH 解析、额外步快照/恢复、通用活动状态与 DLOAD 最终校验）；`src/analysis/analysis.c`（额外快照释放、MECH 状态、通用多步状态推演）、`nlgeom_internal.h`/`nlgeom.c`/`nlgeom_assembly.c`（`dload_baseline`/移除单元跳过/仅固定自由度赋值）、`nlgeom_two_step.c`/`nlgeom_three_step.c`（分布载荷基线、固定约束/初始应变接入）、`nlgeom_initial_strain.c`（MECH 残余应变）；`src/output/output.c`（通用辅助公开）、`output_frd.c`（多步 FRD 入口）、`output_internal.h`；`src/core/main.c`（四/五步分派）；`Makefile`（登记新源与新测试）；`tests/compare_solid_examples.py`（`modelchel3` 比较/容差）、`tests/run_official_solids.sh`（接入 `modelchel3`）；更新 `tests/core/test_core_common.h`/`test_core_main.c`/`test_core_stage145.c`/`stage146.c`/`stage147.c` 与 `tests/nlgeom/test_nlgeom_common.h`/`test_nlgeom_main.c`。
- 目录统计：`src/**/*.c` 129→131，`include/*.h` 19，`tests/**/*.c` 244→246，`tests/*.py` 28，`tests/*.sh` 8；所有新增/修改源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过，单文件规模保持约 1500 行以下；旧 `src/` 与旧 `test/` 只读未修改。

## 阶段149 文件布局变更

- 新增生产源：`src/model/model_initial_stress.c`（226 行，初始应力记录存储、单元/积分点位置校验、覆盖写入、查询与按单元稠密提取）、`src/input/input_initial_stress.c`（91 行，`*INITIAL CONDITIONS,TYPE=STRESS` 数据行解析与写入模型）；新增测试：`tests/core/test_core_stage149.c`（173 行）、`tests/solids/test_solids_stage149.c`（395 行）。
- 修改模块：`include/model.h`（`CcxInitialStress` 与模型初始应力字段/API 声明）、`include/element.h`（`ccx_solid_initial_stress_load` 与 `ccx_solid_integration_results_initial_stress` 声明）、`include/analysis.h`（`ccx_analysis_validate_initial_stress` 声明）；`src/model/model.c`（释放初始应力数组）；`src/input/input_internal.h`/`input_load.c`（`TYPE=STRESS` 分派与 `USER` 选项拒绝/错误信息）；`src/analysis/analysis.c`（单步/组合校验、两步序列拒绝、模型校验接入）、`analysis_static.c`（等效载荷装配与结果内力/反力一致）、`analysis_results.c`（初始应力读取、应力叠加与能量/外推路径）、`heat.c`/`heat_transient.c`（热分析明确拒绝初始应力）、`nlgeom_two_step.c`（多步几何非线性序列明确拒绝）；`src/elements/solid_loads.c`（`ccx_solid_initial_stress_load` 计算 `-∫B^Tσ0 dV`）、`solid_results.c`（公共积分结果辅助与初始应力结果入口）；`Makefile`（登记新生产源与测试）；`tests/compare_solid_examples.py`（`compare_resstress1_dat` 全节点位移/全积分点应力比较与分派）、`tests/run_official_solids.sh`（接入 `resstress1`）；更新 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/solids/test_solids_common.h`/`test_solids_main.c`。
- 目录统计：`src/**/*.c` 131→133，`include/*.h` 19，`tests/**/*.c` 246→248，`tests/*.py` 28，`tests/*.sh` 8；所有新增/修改源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过，单文件规模保持约 1500 行以下；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。
- 阶段150 目录统计：`src/**/*.c` 133→136（新增 `src/analysis/contact_change.c` 186 行、`src/contact/contact_state.c` 189 行、`src/input/input_contact_change.c` 248 行），`include/*.h` 19，`tests/**/*.c` 248→250（新增 `tests/core/test_core_stage150.c` 306 行、`tests/nlgeom/test_nlgeom_stage150.c` 369 行），`tests/*.py` 28→29（新增 `tests/compare_nlgeom_contact_examples.py` 270 行），`tests/*.sh` 8（更新 `tests/run_official_nlgeom.sh`）；修改 `include/analysis.h`、`include/contact.h`、`src/analysis/{analysis,nlgeom,nlgeom_two_step,nlgeom_three_step,nlgeom_multi_step}.c`、`src/analysis/nlgeom_internal.h`、`src/contact/contact_surface.c`、`src/input/{input,input_contact,input_internal,input_step}.h/c`、`src/output/{output,output_frd}.c`、`tests/core/test_core_{common,main}.h/c`、`tests/nlgeom/test_nlgeom_{common,main}.h/c`、`Makefile`；所有新增/修改源文件 C11 且 `-Wall -Wextra -Wpedantic -Werror` 通过，新增源文件均低于约 1500 行，既有大文件保持原拆分；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。

## 阶段151 文件布局变更

- 未新增生产源文件。修改：`include/analysis.h`（`CcxPreloadPrintSpec.node_file_explicit`、`CcxNlgeomStepSnapshot.contact_pair_changes`、`CcxAnalysisSpec` 接触对快照与 `node_file_explicit`）、`include/contact.h`（积分片/缓存 `ramp_start_gap`/`slave_ramp_start_gap`/`activation_ramp`、工作区 `contact_ramp_fraction` 与 `ccx_contact_workspace_prepare_pair_ramp`）、`src/contact/contact_internal.h`（`contact_s2s_prepare_ramp` 声明）、`src/contact/contact.c`（触点 ramp 准备/节点面 gap 偏移/禁用对结果跳过）、`src/contact/contact_surface.c`（S2S ramp 准备与间隙偏移）、`src/contact/contact_state.c`（禁用对状态捕获为空）、`src/input/input_model_change.c`（两步至五步接触对变更校验/重复/混用）、`src/input/input_step.c`（contact_pair 快照复制/步延续允许/温度多步接触校验/安全 header）、`src/input/input_load.c`（多步接触温度放宽）、`src/input/input.c`（接触对变更最终校验/静态多步空 `*NODE FILE`/步校验）、`src/input/input_output.c`（`node_file_explicit`）、`src/analysis/nlgeom.c`（温度起始数组/工作区初始化）、`src/analysis/nlgeom_assembly.c`（温度 ramp 起点、接触 ramp_fraction）、`src/analysis/nlgeom_internal.h`（新参数与辅助声明）、`src/analysis/nlgeom_two_step.c`（接触对累计禁用/ADD ramp/温度状态/联接触状态/新参数与调用）、`src/analysis/nlgeom_three_step.c`/`nlgeom_multi_step.c`（步接触对变更/ramp/温度状态）、`src/analysis/analysis.c`（快照释放/接触对变更校验放宽）、`src/output/output.c`（node_file_explicit 快照/继承条件）、`src/output/output_dat.c`（多步 NLGEOM 逐增量 NODE PRINT 频率筛选）。
- 新增测试：`tests/core/test_core_stage151.c`（207 行）、`tests/nlgeom/test_nlgeom_stage151.c`（319 行）；扩展 `tests/compare_nlgeom_contact_examples.py`（多步 DAT/FRD 分支与新容差）与 `tests/run_official_nlgeom.sh`（接入 contact13/contact14/contact2）；更新 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/nlgeom/test_nlgeom_common.h`/`test_nlgeom_main.c`、`Makefile`。
- 目录统计：`src/**/*.c` 136，`include/*.h` 19，`tests/**/*.c` 250→252，`tests/*.py` 29，`tests/*.sh` 8；所有新增/修改源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过，单文件规模保持约 1500 行以下；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。


## 阶段152 文件布局变更

- 新增测试/比较文件：`tests/compare_stage152_examples.py`（378 行，阶段152 cube2/boxprofile2/zerovel 比较）、`tests/core/test_core_stage152.c`（124 行，2 个测试函数）；修改生产源：`src/input/input.c`（`finish_block` 空 EL FILE 接受与块结束分量检查跳过空块）、`src/input/input_step.c`（`*DYNAMIC` 最小/最大增量允许 0 并按旧程序取默认）、`src/input/input_output.c`（`*NODE FILE` 解析 `GLOBAL=YES` 并明确拒绝 `GLOBAL=NO` 与非法/空值）；修改测试/脚本：`tests/compare_modal_dynamic_examples.py`（dashpot1 增量历史比较与容差）、`tests/run_official_dynamics.sh`（接入 cube2/zerovel/dashpot1）、`tests/run_official_structures.sh`（接入 boxprofile2）、`tests/core/test_core_empty_print_zero_free.c`/`test_core_stage91.c`/`test_core_stage97.c`/`test_core_steady_file.c`/`test_core_steady_phs.c`（空 EL FILE 冲突断言改为正例，检查数不变）、`tests/core/test_core_common.h`/`test_core_main.c`/`Makefile`（登记新测试）；更新 records 8 文件与本计划第 10 节。
- 目录统计：`src/**/*.c` 136（未增），`include/*.h` 19，`tests/**/*.c` 252→253（新增 `test_core_stage152.c`），`tests/*.py` 29→30（新增 `compare_stage152_examples.py`），`tests/*.sh` 8（更新两个 run_official 脚本）；所有修改源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过，`src/input/input_output.c` 1497 行仍低于约 1500 行；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。

## 阶段153 文件布局变更

- 新增生产源：`src/model/model_gap_conductance.c`（146 行，间隙导热压力表保存/插值）、`src/input/input_gap_conductance.c`（109 行，`*GAP CONDUCTANCE` 关键字与数据解析）、`src/analysis/heat_contact.c`（436 行，纯热接触校验与节点-面/面-面间隙导热刚度条目生成）；修改 `include/model.h`（间隙导热点/温度组结构与相互作用字段、读写 API）、`include/analysis.h`（无新增公开字段）、`src/model/model.c`（释放间隙导热表）、`src/input/input_internal.h`/`input.c`/`input_heat.c`（`BLOCK_GAP_CONDUCTANCE` 分派、活动相互作用保持、`C3D8I` 热面允许）、`src/analysis/heat_internal.h`/`heat.c`/`heat_transient.c`（接触校验/条目装配、机械约束忽略、`C3D8I` 热节点数与内部节点排除、瞬态自由/固定温度质量耦合旧语义、稳态接触条目消元）、`Makefile`（登记新源与测试）。
- 新增测试：`tests/core/test_core_stage153.c`（158 行）、`tests/solids/test_solids_stage153.c`（285 行）；修改 `tests/core/test_core_common.h`/`test_core_main.c`/`test_core_stage138.c`、`tests/solids/test_solids_common.h`/`test_solids_main.c`、`tests/compare_heat_examples.py`（`contact7` 瞬态分支）、`tests/run_official_heat.sh`（接入 `contact7`）。
- 目录统计：`src/**/*.c` 136→139，`include/*.h` 19，`tests/**/*.c` 253→255，`tests/*.py` 30，`tests/*.sh` 8；所有新增/修改源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过，`src/analysis/heat.c` 1386 行、`src/input/input.c` 3098 行等既有大文件维持原拆分，新增文件均低于 1500 行；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。


## 阶段154 文件布局变更

- 未新增生产源文件。修改：`include/analysis.h`（`CcxAnalysisSpec.static_solver`、`amplitude_time_offset`、`contact_print_legacy`）、`src/input/input_mesh.c`（`*NSET,FREQUENCY` 接受/校验）、`src/input/input_output.c`（`*CONTACT PRINT,NSET` 别名与冲突）、`src/input/input_step.c`（`*STATIC,SOLVER` 解析/规范化保存、多步接触振幅校验放宽与复位）、`src/input/input_load.c`（多步 `*DLOAD,AMPLITUDE` 允许、仅拒 `LOAD CASE`）、`src/input/input.c`（多步 DLOAD 振幅索引校验）、`src/contact/contact_geometry.c`（三维接触切向基改旧程序法向公式并保持二维线接触基）、`src/analysis/nlgeom.c`/`nlgeom_internal.h`（振幅转折点总时间偏移与导出）、`src/analysis/nlgeom_assembly.c`（振幅按总时间偏移求值、带振幅载荷/指定位移旧语义）、`src/analysis/nlgeom_two_step.c`（多步振幅/序列校验放宽与振幅索引校验、步偏移与振幅转折点裁剪）、`src/analysis/nlgeom_three_step.c`/`nlgeom_multi_step.c`（逐步 amplitude_time_offset 传递）、`src/output/output.c`/`output_nlgeom_multi_step.c`（多步输出置 `contact_print_legacy`）、`src/output/output_dat.c`（旧切向基/应力符号/节点排序/Fortran 时间格式的节点-面多步接触打印）。
- 新增测试/比较文件：`tests/core/test_core_stage154.c`（228 行）、`tests/nlgeom/test_nlgeom_stage154.c`（456 行）、`tests/compare_stage154_examples.py`（220 行）；修改 `tests/run_official_nlgeom.sh`（接入 friction2/friction3）、`tests/core/test_core_common.h`/`test_core_main.c`、`tests/nlgeom/test_nlgeom_common.h`/`test_nlgeom_main.c`、`Makefile`。
- 目录统计：`src/**/*.c` 139（未增），`include/*.h` 19，`tests/**/*.c` 255→257，`tests/*.py` 30→31，`tests/*.sh` 8；所有修改/新增源文件保持 C11、`-Wall -Wextra -Wpedantic -Werror` 通过，新增文件均低于约 1500 行；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。

## 阶段155 文件布局变更

- 新增生产源文件：`src/analysis/coupled.c`（1355 行）、`src/analysis/coupled_thermal.c`（576 行）、`src/analysis/coupled_internal.h`（48 行，内部头，位于 src/analysis 不在 include）、`src/output/output_coupled.c`（375 行）；修改 `Makefile` 加入 `coupled_thermal.c` 与两个新测试文件。
- 修改：`include/analysis.h`（`CcxAnalysisSpec` 耦合字段与 `CcxCoupledResult`/原型）、`include/contact.h`（接触对缓存 `frozen_active`）、`include/output.h`（耦合输出入口）、`src/analysis/analysis.c`（耦合 spec 默认参数）、`src/analysis/nlgeom_internal.h`（`temperature_direct/prescribed_step/legacy_thermal_stretch`）、`src/analysis/nlgeom_assembly.c`（温度直接模式与指定位移阶跃）、`src/analysis/nlgeom_solid.c`（旧 F-Theta 热应变、C3D8 单元平均温度）、`src/contact/contact.c`（冻结活动集强制评估/非活动清零、冻结面积保持与 `force_active` 参数）、`src/core/main.c`（耦合求解/输出分派）、`src/input/input.c`/`input_heat.c`/`input_internal.h`/`input_load.c`/`input_output.c`/`input_step.c`（耦合关键字/数据/边界/输出/冲突校验与稳态解析保存）。
- 新增测试/比较文件：`tests/core/test_core_stage155.c`（163 行）、`tests/solids/test_solids_stage155.c`（255 行）、`tests/compare_coupled_examples.py`（145 行）；修改 `tests/run_official_nlgeom.sh`（接入 contact8/contact9）、`tests/core/test_core_common.h`/`test_core_main.c`、`tests/solids/test_solids_common.h`/`test_solids_main.c`、`Makefile`。
- 目录统计：`src/**/*.c` 139→142（`coupled.c`、`coupled_thermal.c`、`output_coupled.c`），`include/*.h` 19（未增，`coupled_internal.h` 在 src/analysis），`tests/**/*.c` 257→259，`tests/*.py` 31→32，`tests/*.sh` 8；所有新增/修改源文件通过 C11 `-Wall -Wextra -Wpedantic -Werror`，所有源文件不超过 1500 行；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。

## 阶段156 文件布局变更

- 新增生产源：`src/analysis/coupled_steady.c`（770 行，稳态耦合顺序求解、两步混合静态步、稳态导热/线性及几何非线性热弹性结果与输出支持）；修改：`include/analysis.h`（`static_coupled_steady_two_step` 与 `CcxCoupledSteadyResult` 及求解/初始化接口）、`include/output.h`（稳态耦合输出入口）、`src/analysis/coupled.c`（耦合校验序列/输出范围、稳态入口报错）、`src/analysis/nlgeom_internal.h`/`nlgeom.c`（工作区 `absolute_residual_tolerance` 与收敛判据）、`src/core/main.c`（稳态耦合求解/输出分派与结果释放）、`src/input/input_heat.c`（稳态/两步混合序列解析与错误）、`src/input/input_output.c`（耦合步 NODE PRINT/EL PRINT 允许）、`src/input/input_step.c`（第二分析步 NLGEOM 延迟校验、混合后第三步拒绝与冲突文案）、`src/output/output_coupled.c`/`output_dat.c`/`output_internal.h`（稳态耦合 DAT/FRD/STA/CVG 写出与单增量 DAT 包装）。
- 新增测试/比较文件：`tests/core/test_core_stage156.c`（136 行）、`tests/solids/test_solids_stage156.c`（320 行）、`tests/compare_stage156_examples.py`（206 行）；修改 `tests/run_official_solids.sh`（接入 `beamt6`）、`tests/core/test_core_common.h`/`test_core_main.c`、`tests/solids/test_solids_common.h`/`test_solids_main.c`、`tests/solids/test_solids_stage155.c`（冲突稳态错误用例改为缺温度边界，计数不变）、`Makefile`（登记 `coupled_steady.c` 与两个新测试源）。
- 目录统计：`src/**/*.c` 142→143，`include/*.h` 19（未增），`tests/**/*.c` 259→261，`tests/*.py` 32→33，`tests/*.sh` 8；所有新增/修改源文件通过 C11 `-Wall -Wextra -Wpedantic -Werror`，新增/修改生产源低于 1500 行；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。

## 阶段157 文件布局变更

- 新增生产源文件：`src/analysis/dynamics_nlgeom.c`（1474 行，显式三维实体几何非线性积分、Courant 稳定步/质量缩放、随动压力载荷与上下文管理）；修改 `Makefile` 将 `dynamics_nlgeom.c` 加入生产源并登记两个新测试源。
- 修改：`include/element.h`（`ccx_solid_mass_explicit` 声明）、`src/elements/solid_stiffness.c`（标准规则显式实体质量入口）、`src/model/model.c`（单元集合重复成员幂等语义）、`src/input/input_step.c`（`*DYNAMIC,EXPLICIT` 第三字段质量缩放语义与初始增量校验调整）、`src/analysis/dynamics.c`（显式 NLGEOM 分派/校验、显式初始加速度三维实体集中质量修复、显式无偏移质量比例阻尼集中质量装配）、`src/analysis/dynamics_internal.h`（新入口声明）；未修改旧 `CalculiX/ccx_2.22/src/` 与旧 `test/`。
- 新增测试/比较文件：`tests/core/test_core_stage157.c`（179 行）、`tests/dynamics/test_dynamics_stage157.c`（296 行）、`tests/compare_explicit_nlgeom_examples.py`（249 行）；修改 `tests/run_official_dynamics.sh`（接入 6 个显式梁算例）、`tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c`、`Makefile`。
- 目录统计：`src/**/*.c` 143→144（新增 `dynamics_nlgeom.c`），`include/*.h` 19（未增），`tests/**/*.c` 261→263，`tests/*.py` 33→34，`tests/*.sh` 8；所有新增/修改源文件通过 C11 `-Wall -Wextra -Wpedantic -Werror`，新增源文件 1474 行（低于 1500 行），旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。

## 阶段158 文件布局变更

- 新增生产源：`src/analysis/dynamics_massless.c`（1416 行，显式质量less接触主求解：接触自由度静力凝聚、Wb 构建、稠密 LU、闭包互补摩擦、NLGEOM 切线/随动载荷、时间积分与快照）、`src/analysis/dynamics_massless_validate.c`（213 行，模型/分析组合校验）；修改 `Makefile` 加入两个新源并登记两个新测试源。
- 修改：`include/model.h`（接触对类型 3 说明）、`src/input/input_contact.c`（解析 TYPE=MASSLESS）、`src/model/model_contact.c`（允许类型 3）、`src/input/input.c`（BLOCK_DYNAMIC 保留逗号空字段）、`src/input/input_step.c`（动态数据行空最小/最大字段按 0）、`src/input/input_output.c`（`*NODE FILE,NSET` 支持动力并限制非动力/非稳态拒绝）、`src/output/output_frd.c`（动力节点块按 NSET 过滤，静态/模态调用保持 NULL）、`src/analysis/dynamics.c`（显式质量less分派与跳过隐式接触装配）、`src/analysis/dynamics_contact.c`（显式分支转质量less校验，隐式拒绝类型3）、`src/analysis/dynamics_internal.h`（质量less入口/校验声明）、`src/analysis/dynamics_nlgeom.c`（放开显式 NLGEOM 质量less接触并导出稳定步/波速辅助函数）、`src/analysis/nlgeom_internal.h`（导出辅助声明）。
- 新增测试/比较文件：`tests/core/test_core_stage158.c`（215 行）、`tests/dynamics/test_dynamics_stage158.c`（233 行）、`tests/compare_stage158_examples.py`（250 行）；修改 `tests/run_official_dynamics.sh`（接入 5 个 contact15 系列算例）、`tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c`、`tests/dynamics/test_dynamics_stage130.c`（仅同步显式接触拒绝用例描述，检查数不变）、`Makefile`。
- 目录统计：`src/**/*.c` 144→146，`include/*.h` 19（未增），`tests/**/*.c` 263→265，`tests/*.py` 34→35，`tests/*.sh` 8；所有新增/修改源文件通过 C11 `-Wall -Wextra -Wpedantic -Werror`，新增生产源文件均低于 1500 行；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。

## 阶段159 文件布局变更

- 新增生产源：`src/analysis/dynamics_penalty.c`（1894 行，显式罚接触校验/求解/能量/两步混合）；修改 `include/analysis.h`（`CcxContactTypeChange`、`contact_type_changes`、`static_explicit_two_step`、`step_nlgeom_requested`）、`src/analysis/analysis.c`、`src/analysis/dynamics.c`、`dynamics_contact.c`、`dynamics_internal.h`、`dynamics_state.c`、`dynamics_nlgeom.c`、`dynamics_massless.c`、`dynamics_massless_validate.c`、`include/contact.h`、`src/contact/contact.c`、`contact_surface.c`、`include/dynamics.h`、`include/output.h`、`src/input/input.c`、`input_step.c`、`input_internal.h`、`input_contact_change.c`、`input_output.c`、`src/output/output.c`、`output_dynamic.c`、`output_frd.c`、`output_internal.h`、`src/core/main.c`、`Makefile`。
- 新增测试/比较：`tests/core/test_core_stage159.c`（212 行）、`tests/dynamics/test_dynamics_stage159.c`（332 行）、`tests/compare_stage159_examples.py`（285 行）；修改共享测试头/入口、`tests/run_official_dynamics.sh`，并同步阶段158/130旧拒绝用例描述与错误片段（输入和断言数不变）。
- 目录统计：`src/**/*.c` 146→147，`include/*.h` 19（未增），`tests/**/*.c` 265→267，`tests/*.py` 35→36，`tests/*.sh` 8；所有新增/修改源文件通过 C11 `-Wall -Wextra -Wpedantic -Werror`；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。

## 阶段160 文件布局变更

- 新增 `tests/compare_stage160_examples.py`（284 行，仅标准库官方 DAT 比较脚本）；修改 `tests/run_official_structures.sh`（140 行，追加 `segment1`/`segment2`/`segmentf`/`segmentm` 运行与比较循环）；未修改生产源、头文件、`Makefile` 或既有测试。
- 目录统计：`src/**/*.c` 147（未增），`include/*.h` 19（未增），`tests/**/*.c` 267（未增），`tests/*.py` 36→37，`tests/*.sh` 8（未增）；新增脚本低于 1500 行；旧 `CalculiX/ccx_2.22/src/` 与旧 `test/` 只读未修改。

## 阶段161 文件布局变更

- 修改生产源：`src/output/output_frd.c`（3047 行；FRD 应变剪应变张量转换与 20 节点砖单元连接次序）；修改 `Makefile` 登记新测试源 `tests/solids/test_solids_stage161.c`。
- 新增测试/比较文件：`tests/solids/test_solids_stage161.c`（269 行）、`tests/compare_stage161_examples.py`（461 行）；修改 `tests/solids/test_solids_common.h`、`tests/solids/test_solids_main.c`、`tests/run_official_solids.sh`（198 行，追加 5 个官方算例运行与比较循环）；未修改旧 `CalculiX/ccx_2.22/src/` 与旧 `test/`。
- 目录统计：`src/**/*.c` 147（未增），`include/*.h` 19（未增），`tests/**/*.c` 267→268，`tests/*.py` 37→38，`tests/*.sh` 8（未增）；新增/修改源文件通过 C11 `-Wall -Wextra -Wpedantic -Werror`，新增 C 测试与脚本均低于 1500 行，未使用 `#include "*.c"`。


## 阶段162 文件布局变更

- 修改生产/头文件：`include/solver.h`（新增 `ccx_solver_arpack_buckling` 声明）、`src/solver/solver_arpack.c`（992 行；新增反幂移位估计与 ARPACK 屈曲 MODE=4 求解函数）、`src/analysis/analysis_eigen.c`（屈曲分支改调 `ccx_solver_arpack_buckling`）；修改 `Makefile` 登记新测试源 `tests/eigen/test_eigen_stage162.c`。
- 新增测试/比较文件：`tests/eigen/test_eigen_stage162.c`（115 行）、`tests/compare_stage162_examples.py`（336 行）；修改 `tests/eigen/test_eigen_common.h`、`tests/eigen/test_eigen_main.c`、`tests/run_official_solids.sh`（211 行）、`tests/run_official_nlgeom.sh`（88 行）、`tests/run_official_eigen.sh`（32 行，分别追加阶段162算例）；未修改旧 `CalculiX/ccx_2.22/src/` 与旧 `test/`。
- 目录统计：`src/**/*.c` 147（未增），`include/*.h` 19（未增），`tests/**/*.c` 268→269，`tests/*.py` 38→39，`tests/*.sh` 8（未增）；新增/修改源文件通过 C11 `-Wall -Wextra -Wpedantic -Werror`，新增 C 测试与脚本均低于 1500 行，未使用 `#include "*.c"`。

## 阶段163 文件布局

- 新增 `src/contact/contact_mortar.c`（1360 行，MORTAR 校验/构建/装配）；修改 `include/contact.h`（MORTAR 缓存与状态字段）、`include/analysis.h`（接触状态 mortar 标志）、`include/model.h`（接触对类型 4 注释）、`src/contact/contact.c`（工作区构建/装配分派/释放/刷新跳过）、`src/contact/contact_internal.h`（MORTAR 接口）、`src/input/input_contact.c`（TYPE=MORTAR 解析与三维面校验）、`src/input/input_internal.h`、`src/input/input_output.c`（静力 NODE FILE NSET 允许）、`src/model/model_contact.c`（类型 4）、`src/output/output_dat.c`（MORTAR 自动状态表跳过与非线性 INCREMENT 号）、`src/output/output_frd.c`（静态节点选择过滤）。
- 新增 `tests/core/test_core_stage163.c`、`tests/contact/test_contact_stage163.c`、`tests/compare_stage163_examples.py`；修改 `tests/core/test_core_common.h`、`tests/core/test_core_main.c`、`tests/contact/test_contact_common.h`、`tests/contact/test_contact_main.c`、`tests/contact/test_contact_s2s.c`、`tests/run_official_nlgeom.sh`、`Makefile`。
