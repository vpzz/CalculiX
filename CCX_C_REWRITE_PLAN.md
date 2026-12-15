# CalculiX 2.22 经典结构求解器纯 C 重写总计划

## 1. 目标

在 CalculiX 2.22 旁边建立一个独立的 C 实现，只处理经典结构分析，包括几何非线性、材料非线性和边界（接触）非线性。

新程序不调用旧程序，也不沿用旧 Fortran/C 混合调用的内部结构。旧代码用于理解行为、核对公式和生成比较基准；新实现按手册和测试要求重新组织。

新项目放在：

```text
CalculiX/ccx_2.22/ccx_c/
```

旧 `CalculiX/ccx_2.22/src/` 和 `test/` 保持原样。

## 2. 固定约束

- 新项目所有文件不写版权、许可证、作者或来源声明，只保留用途和技术说明。
- 每个 C 函数定义前写中文注释，说明功能和每个参数的含义；有返回值或修改外部数据时一并说明。
- 不复制带版权声明的旧源码块。旧文件不修改，需要参考时只读查看。
- 只支持 64 位平台；只用经典结构功能；不做并行计算。
- 内置数学库不移植、不调用，ARPACK 和 SPOOLES 除外。
- 每个阶段完成并测试后停下，等待检查；得到确认后再做下一阶段。

## 3. 功能范围

### 纳入

- 线性、非线性静力。
- 模态和屈曲。
- 隐式和显式结构动力学，以及后续加入的频率响应等结构分析。
- 二维、三维实体，梁、杆、壳、弹簧、阻尼器，以及接触面。
- 大位移、大转动等几何非线性。
- 线弹性、塑性、超弹性、蠕变、黏弹性等材料模型。
- 接触、摩擦、间隙和绑定约束。
- 集中力、压力、体力、离心力、温度载荷、指定位移、多点约束、振幅和初始条件。

温度只作为给定温度场和热应变的来源，不求解独立热传导。

### 暂不纳入

独立热传导、热-流-固耦合、声学、辐射、流体、电磁、裂纹扩展、网格生成和网格细分、优化、灵敏度、鲁棒设计、用户单元和示例用户材料。

输入里出现未纳入的卡片或选项时明确报错，不忽略后继续计算。

结果范围包括验证所需的 `.dat`、`.frd`、`.sta`、`.cvg` 等文件；通用结果导入、后处理和重启格式后面再安排。

## 4. 数值库和平台

`Lib/` 里的 SLATEC、LAPACK、TOMS 等例程和旧 `Solver/` 封装不进入新程序，也不重写。

连续方程求解通过少量适配代码调用 SPOOLES；特征值问题调用 ARPACK。结构计算确实需要的小算法直接在新代码中实现，不借机重建一套通用数值库。范围内每处对旧数值库的依赖都登记为“用局部实现替代”或“暂不支持”。

索引、节点号、自由度和计数用固定宽度 64 位整数，实数用 `double`，字节数和分配大小用 `size_t`。调用 SPOOLES、ARPACK 时由适配层处理宽度和数组格式，超出库可表示的范围就报错。

新程序不创建线程，不使用 OpenMP 或 pthread，也不迁移并行算法。

## 5. 目录和文件

```text
ccx_c/
  Makefile
  include/       公共类型、模型和分析接口
  src/core/      主程序和通用数值/错误辅助
  src/input/     输入解析核心及按关键字类别的解析源文件
  src/model/     模型核心、材料、截面、载荷/约束和表面/接触
  src/elements/  单元类型、桁架、实体、梁、壳、连接和梁截面几何
  src/materials/ 线弹性、非线性材料和超弹性
  src/contact/   接触几何投影、接触律、绑定和结果填充
  src/analysis/  线性静力、模态/屈曲、几何/材料/接触非线性和动力学
  src/output/    DAT/FRD/静态/动力/特征值输出
  src/solver/    SPOOLES 和 ARPACK 适配层
  tests/         自建测试、测试入口和比较工具
  records/       功能、关键字、模块和测试对应表
```

源码按实际职责分文件并建立模块子目录，不照旧文件逐个翻译；模块内部共享辅助函数和类型放在 `src/<模块>/<模块>_internal.h`，公开接口仍在 `include/`。官方算例从原 `test/` 只读运行，运行结果放在新目录，不复制带声明的输入或参考文件到新项目。

## 6. 数据和接口设计

模型拥有网格、材料、截面、载荷和边界条件；一个分析工况拥有自己的时间步、约束状态和求解状态。

单元、材料点和接触面各自接收需要的数据并返回局部结果，不在这些函数里传整个模型：

- 单元接收几何、积分点和截面等数据，返回单元矩阵、内力和状态。
- 材料接收应变、增量、状态和材料参数，返回应力、切线和更新后的状态。
- 接触接收两个面的数据和当前位移，返回接触贡献和更新后的接触状态。
- 装配过程负责把各部分结果放入总方程。

结构体只组合总是一起出现、含义有关联的数据和长度。标量按值传递；需要修改的数据用明确的输出结构体。大型过程先拆成阶段，再给阶段之间共享的数据建立结构体，不用一个包含全部数据的大对象代替长参数表。

阅读数据的结构体不拥有内存；模型和工作区等少数对象负责分配和释放。数组重新分配后重新取得相关视图。统一用从 0 开始的索引，用户输入的节点号只在边界转换；数组保持一维扁平存储，列主序换算集中处理。

## 7. 需要保存的记录

`records/` 随实现逐步建立以下对应关系：

- 功能范围、对应的新模块，以及暂不支持的项目。
- 输入关键字、参数、处理函数、手册位置和测试。
- 分析类型、单元、材料和接触形式。
- 范围内功能用到的旧数值库例程及替代办法。
- 测试输入、使用的功能、参考结果和运行状态。

每加入一项功能，就同时登记关键字和测试。检查两件事：登记的关键字有测试，测试用到的功能都已登记。旧程序只用来生成比较基准，新程序运行时不依赖它。

手册的 Theory 章节用于核对公式、假设和物理量，Program structure 章节用于理解原程序怎样处理输入、分步和保存状态。新程序的内部结构按新需要设计。

## 8. 阶段安排

### 阶段 1：最小静力路径

建立独立构建和测试入口，完成节点、桁架单元、弹性材料、截面、约束、集中载荷、线性静力步和节点结果输出。输入和输出直接支持现有最小算例 `test/truss.inp`，包括单元打印和节点/单元结果文件。

测试包括：

- 模块级输入检查和单元刚度检查。
- 单杆轴向位移、杆力、反力和节点平衡。
- 该官方算例的结果比较。
- 缺失材料、非法截面、悬空自由度、重复定义和未支持卡片等错误输入。

### 阶段 2：实体静力

加入三角形、四边形、四面体和六面体实体，包括形状函数、积分、刚度、压力、体力、温度载荷和应力输出。先用常应变、刚体位移检查单元，再运行官方算例。

### 阶段 3：梁、壳和连接单元

加入梁、杆、壳、弹簧、阻尼器、多点约束、耦合和相应载荷，完成线性静力功能。楔形实体也在这一阶段实现。

### 阶段 4：模态与屈曲

加入质量矩阵、预载荷和 ARPACK 接口，检查约束、刚体模态、频率和屈曲载荷。

### 阶段 5：几何非线性

加入变形、转动、切线刚度、载荷增量和平衡迭代。先验证只有几何非线性的线弹性算例，再检查小载荷时与线性结果一致。

### 阶段 6：材料非线性

建立积分点状态和材料更新。先完成一种塑性模型，检查加载、卸载和再加加载过程，再增加其他材料模型。

### 阶段 7：接触非线性

先做绑定和一种接触公式，再加入接触搜索、间隙、摩擦和状态更新，并做与另外两类非线性组合的算例。

### 阶段 8：结构动力学

加入隐式和显式动力，检查时间积分、阻尼、初始条件和稳定时间步，并加入其他已约定的结构分析过程。

### 阶段 9：总体验证

核对全部已实现功能，清理无用接口，运行完整测试，检查错误输入、结果重复性和独立构建，整理最终的功能、关键字和测试记录。

## 9. 测试和阶段验收

每个阶段先验证单点公式和边界条件，再验证完整结构算例，最后与旧程序结果对照。比较位移、反力、应力、接触状态、能量或特征值等有物理意义的量，同时检查结果文件内容。

每个阶段都继续运行此前阶段的测试。每阶段结束时报告：

- 本阶段实现的功能。
- 实际运行的测试和结果。
- 已知限制和暂不支持的内容。
- 下一阶段建议。

报告完成后停止，等待检查。整个阶段 1 的代码、测试和运行方式在检查前不改动。

## 10. 当前进度与交接

- 阶段1至阶段8功能已完成，阶段9“总体验证”已完成；阶段10扩展功能（非零指定位移、非线性温度、`*STATIC,DIRECT`/静态 `*STEP,INC`、非线性齐次多点约束/运动耦合、`PIPE`/`BOX` 梁截面、`B31R`/`B32R`、`C3D20R`、扩展超弹性模型、HARD/EXPONENTIAL 接触、`*TIE,ADJUST=YES`、线性桁架/梁/壳温度、增量历史和 `*EL PRINT,PEEQ`）、阶段11材料非线性扩展（J2 `HARDENING=KINEMATIC/COMBINED` 与 `*CYCLIC HARDENING`、高阶 `POLYNOMIAL`/`REDUCED POLYNOMIAL` N=1 到 3 和 `OGDEN` N=1 到 3）、阶段12单点减缩积分与沙漏控制扩展（`CPS4R`、`CPE4R`、`C3D8R`、正交沙漏稳定刚度及非线性沙漏力/切线）、阶段13轴对称实体单元扩展（`CAX3`、`CAX4`、`CAX6`、`CAX8`，含环向应变、`2*pi*r` 体积/质量/载荷积分、三维各向同性本构、热载荷、柱坐标初始应力几何刚度、结果输出和可选厚度截面行）、阶段14 Norton 蠕变扩展（`*CREEP,LAW=NORTON`、蠕变历史、向后欧拉径向回映、中心差分切线和增量时间传递）、阶段15接触扩展（`PRESSURE-OVERCLOSURE=TIED` 绑定接触与 `*CLEARANCE` 初始间隙偏移）、阶段16温度相关材料参数扩展（`*ELASTIC`/`*EXPANSION` 温度数据、secant 热应变、`*HEADING` 与 `*NSET/ELSET,GENERATE`）、阶段17温度相关塑性/循环硬化/蠕变曲线扩展（`*PLASTIC`/`*CYCLIC HARDENING` 多温度段曲线、`*CREEP` 多温度点 A/n/m、按积分点温度插值求值和单轴解析验证）、阶段18离心体力载荷与 `*EL PRINT,CENT` 扩展（`*DLOAD,CENTRIF` 解析/校验、实体/桁架/梁/壳参考构型一致体力、线性/非线性静力载荷接入、动力步拒绝、离心力 `.dat` 块和官方 `achtelc` 比较）、阶段19轴对称减缩积分单元扩展（`CAX4R`、`CAX8R` 类型表/积分规则、`CAX4R` 含环向项沙漏稳定、质量/体力完全积分、热载荷减缩积分、`CAX8R` 双线性外推、模态/动力路径覆盖和官方 `axial` 比较）以及阶段20结果输出扩展（`*NODE PRINT`/`*NODE FILE` 的 `ROT`、`*NODE PRINT` 的 `NT`、`*EL FILE,PEEQ` 的 FRD `PE` 标量块和动力步隐式/显式线性弹性 `S`/`E` 输出，含解析/结果数组/DAT/FRD 块验证）、阶段21壳节点厚度扩展（`*NODAL THICKNESS` 与 `*SHELL SECTION,NODAL THICKNESS`、模型逐节点厚度和解析末完整性校验、壳积分点局部厚度插值及刚度/质量/体力/热/几何刚度接入、模态/屈曲/动力/几何非线性壳路径和官方 `shell1lin` 位移/单元平均应力比较）以及阶段22表面分布压力载荷扩展（`*DSLOAD` 解析与 `*SURFACE,TYPE=ELEMENT` 表面展开、实体/壳压力记录映射、振幅关联、线性/预载/屈曲/非线性/动力路径复用、壳面 S1/S2 压力方向约定和官方 `beamd3` 位移/单元平均应力比较）以及阶段23壳截面偏移扩展（`*SHELL SECTION,OFFSET=value` 有限厚度分数解析与校验、壳几何偏移和中面位移/矩阵/载荷变换 `T/T^T`、全壳类型 S3/S4/S4R/S6/S8/S8R 的线性静力/模态/屈曲/动力/温度/`GRAV`/`CENTRIF`/压力路径接入、偏移与节点厚度/非线性/接触组合拒绝以及自建解析与一致性测试）阶段24梁截面偏移扩展（`*BEAM SECTION,OFFSET1/OFFSET2=value` 尺寸分数解析与校验、梁重心偏移向量 `r_c=(0,-OFFSET1*d1,-OFFSET2*d2)`、B31/B32/B31R/B32R 的 `K/M/K_geo=T^T(·)T` 与载荷 `T^T` 变换、线性静力/预载/模态/屈曲/隐式与显式动力/温度/`GRAV`/`CENTRIF` 路径、重心轴向结果、PIPE/BOX 非零偏移与非线性/接触组合拒绝、显式动力偏移块集中质量以及自建变换/解析/一致性测试）以及阶段25非线性静力温度载荷扩展到桁架、梁和壳扩展（桁架 T3D2、B31/B32/B31R/B32R、S3/S4/S4R/S6/S8/S8R 的平均总温度温度相关 `*ELASTIC`/`*EXPANSION` 解析与 secant 等效膨胀系数、B32 (1,4,1)/6 权重、桁架 Green-Lagrange/梁共旋局部轴向/壳局部膜热应变与切线、`*TEMPERATURE` ramp 与 `*STATIC,DIRECT`/`*STEP,INC` 增量框架、温度+机械/重力/离心/压力/分布载荷组合、节点厚度壳、错误边界和非实体温度+接触/绑定组合拒绝）以及阶段26源码目录拆分重构（按职责建立 `core`、`input`、`model`、`elements`、`materials`、`contact`、`analysis`、`output`、`solver` 子目录，拆分大文件、增加模块内部头、更新 Makefile 子目录构建和依赖生成，保持算法、接口、输出和测试结果不变）均已实现并通过完整测试。
- 阶段3和阶段4已提交为基线；阶段5几何非线性基线提交为 `68f0027`；阶段6材料非线性基线提交为 `48c0893`；阶段7接触非线性和阶段8结构动力学提交为 `145397d`；阶段9至阶段11提交为 `c52ac79`，阶段12提交为 `89f79f8`，阶段13提交为 `57cc9ad`，阶段14、阶段15、阶段16与阶段17代码、测试和记录改动已通过完整验证并提交到 `main`、推送到 `origin/main`（提交哈希见 `git log`）；阶段18、阶段19、阶段20、阶段21、阶段22、阶段23、阶段24和阶段25代码、测试和记录改动已完成并通过完整验证，按本阶段约定暂未创建提交或推送。
- 最近一次验证命令为：

```sh
make -C CalculiX/ccx_2.22/ccx_c clean
make -C CalculiX/ccx_2.22/ccx_c test
```

- 当前自建测试按 10 个测试程序实际输出合计 36631 项断言（阶段49后：`test_core` 724、`test_solids` 6116、`test_structures` 11693、`test_eigen` 1730、`test_nlgeom` 6351、`test_material` 6119、`test_contact` 493、`test_dynamics` 816、`test_beam_section` 78、`test_hyperelastic` 2511）；官方算例 30 个、脚本实际 PASS 比较 58 项通过（此前记录 23 个/51 项与实际 PASS 行存在既有 5 项口径差；阶段47新增 `mass1` 位移 1 项（最大绝对差约 `9.0e-15`）、`mass2` 十阶特征频率 1 项（最大相对差约 `1.5e-7`）、`mass3` 位移与单元平均应力 2 项（位移最大绝对差约 `8.1e-8`、小分量最大相对差约 `5.4e-3`，应力最大绝对差约 `7.2e-3`、最大相对差约 `3.1e-4`，沿用 CAX8R 轴对称容差）；阶段48新增 `aniso` 位移和单元平均应力 2 项（`.dat` 比较值与官方参考逐值一致，最大绝对/相对差均为 0）；阶段22新增 `beamd3` 位移和单元平均应力 2 项，位移最大相对差为 0 量级、平均应力最大相对差约 `9.5e-6`；阶段27新增 `beamprb` FRD 参考节点位移 1 项，最大相对差 `1.025e-6`、最大绝对差 `1.000e-10`；阶段34新增 `ax6` 位移和单元平均应力 2 项，位移最大绝对差约 `2.0e-9`、严格最大相对差约 `2.1e-4`（小分量），应力最大绝对差约 `5.3e-5`、严格最大相对差约 `3.0e-2`（小分量），显著应力分量最大相对差约 `1.5e-3`；阶段45新增 `beamhf` 位移和单元平均应力 2 项，位移最大绝对差约 `6.2e-6`、显著分量最大相对差约 `2.78e-5`，单元平均应力最大绝对差约 `3.01e-7`、显著分量最大相对差约 `3.01e-5`；阶段23、阶段24、阶段25、阶段26、阶段28、阶段29、阶段30、阶段31、阶段32、阶段33、阶段35、阶段36、阶段37、阶段38、阶段39、阶段40、阶段41、阶段42、阶段43、阶段44和阶段46未新增官方算例，阶段47新增 `mass1`/`mass2`/`mass3`，全部既有算例回归通过）；阶段9集成检查 4 组通过；ASan/UBSan 完整测试通过。
- 测试计数口径、阶段7接触/绑定、阶段8隐式/显式结构动力学、阶段10至阶段42扩展实现范围、已知限制、官方算例兼容性和下一次会话的接续步骤见 `CalculiX/ccx_2.22/ccx_c/records/status.md`、`records/limitations.md` 与 `records/tests.md`。
- 阶段26完成后的源码目录、模块职责、内部头、构建规则和旧路径映射见 `CalculiX/ccx_2.22/ccx_c/records/layout.md`；拆分后 53 个源文件和 10 个内部头，最大源文件为 `src/materials/material_nl.c` 1234 行，所有源文件不超过 1500 行。
- 阶段27在阶段26目录结构基础上实现线性静力 `*RIGID BODY` 约束：新增 `src/input/input_rigid.c`、`src/model/model_rigid.c` 和 `include/model.h` 的 `CcxRigidBody`/模型记录接口；解析 `NSET`、`REF NODE`、`ROT NODE`（`ELSET`、缺项、未知节点/集合、非整数、空集合、步内和重复依赖明确报错），按 `u_j(node)-u_j(ref)-Σ_k c_jk q_k=0`（`c q=r×q`，`r=x_node-x_ref`，`q` 为 ROT NODE 1～3 自由度）生成线性 MPC 方程并接入既有活动自由度、依赖自由度消元、载荷/温度投影和反力恢复；从节点仅支持三维实体/三维桁架三个平移自由度，NLGEOM、材料非线性、接触/绑定、模态、屈曲、动力及预载后续分析组合明确拒绝。新增 `test_structures` 刚性体解析/方程/整体测试 127 项（`test_structures` 10015 项，自建断言合计 21944 项）和官方 `beamprb` 比较脚本/自动比较（FRD 参考节点位移，最大相对差 `1.025e-6`、最大绝对差 `1.000e-10`），官方算例合计 21 个、47 项比较；干净构建 `make test`、ASan/UBSan 完整测试通过并恢复普通干净构建再次通过。按本阶段约定未创建提交或推送。
- 阶段28补全结果输出：`*NODE FILE,NT` 解析为 `CcxAnalysisSpec.node_file_nt` 并在新 `*STEP` 复位，静态/非线性 FRD 在 `DISP`、`ROT` 后写出 `-4  NDTEMP      1    1` / `-5  NDTEMP      1    1    0    0` 标量块（取初始温度加 `*TEMPERATURE` 覆盖值，无温度场写初始值或零，与 `*NODE PRINT,NT` 一致）；动力步解除 `NT` 与 `PEEQ` 输出拒绝，`*NODE PRINT,NT` 和 `*NODE FILE,NT` 按节点打印/文件频率和输出快照写出温度块（取模型节点初始温度），`*EL PRINT,PEEQ` 与 `*EL FILE,PEEQ` 按单元打印/文件频率和 `ELSET` 过滤写出零 PEEQ 块；`dyn_output_stride` 纳入这些输出，模态/屈曲步继续拒绝非空新增输出，动力 `CENT` 和 `SDV` 继续明确拒绝。更新 `src/input/input_output.c`、`src/input/input.c`、`src/input/input_step.c`、`include/analysis.h`、`src/analysis/analysis_eigen.c`、`src/analysis/dynamics.c`、`src/analysis/dynamics_state.c`、`src/output/output_internal.h`、`src/output/output_dat.c`、`src/output/output_dynamic.c`、`src/output/output_frd.c`；新增/更新测试 60 项（`test_core` 407、`test_eigen` 1360、`test_nlgeom` 695、`test_dynamics` 332，自建断言合计 22004 项）；阶段28未新增官方算例，保持 21 个官方算例、47 项比较；干净构建 `make test`、ASan/UBSan 完整测试通过并恢复普通干净构建再次通过。按本阶段约定未创建提交或推送。
- 阶段29把三维实体小应变 J2 材料非线性扩展到平面应变和轴对称完全积分实体：新增 `nl_solid_2d_material_supported` 并调整 `nl_validate_geometry`，支持 `CPE3/CPE4/CPE6/CPE8` 与 `CAX3/CAX4/CAX6/CAX8` 的 `*PLASTIC`（各向同性/随动/混合、`*CYCLIC HARDENING`、温度相关曲线），`CPS*`、`CPE4R/CAX4R/CAX8R` 等二维减缩单元、二维 `*HYPERELASTIC`/`*CREEP`、二维 `NLGEOM` 和二维接触/绑定仍明确拒绝；`src/analysis/nlgeom_solid.c` 新增二维积分测度（厚度或 `2*pi*r`）和 B 矩阵（平面应变 `[εxx,εyy,0,γxy,0,0]`、轴对称含环向 `N_i/r` 项的 `[εrr,εyy(轴向),εθθ(环向),γr z,0,0]`），复用既有三维 J2 材料更新（完整六分量应变/应力/6x6 切线与 trial/history），按二维自由度和相应 B 行/切线子块装配内力与切线；逐积分点温度解析和热应变扣除、材料历史按二维积分点数提交/回滚、结果外推/平均、`.dat`/`.frd`、PEEQ 与 `ROT`/`NT` 输出沿用既有路径。更新 `src/analysis/nlgeom.c`、`src/analysis/nlgeom_solid.c`、`src/analysis/nlgeom_internal.h` 和 `tests/test_material.c`（新增 7 个测试函数，`test_material` 1476→2557，自建断言合计 22004→23085）；阶段29未新增官方算例，保持 21 个官方算例、47 项比较全部回归通过；干净构建 `make test`、ASan/UBSan 完整测试通过并恢复普通干净构建再次通过。按本阶段约定未创建提交或推送。

- 阶段30把阶段29的二维小应变 J2 塑性路径扩展到平面应力完全积分实体 `CPS3/CPS4/CPS6/CPS8`：`src/materials/material_plane_stress.c`（新增并加入 `Makefile`）与 `include/material_nl.h` 新增 `ccx_material_plane_stress_update`，在已提交历史和机械平面内应变下以弹性横向收缩为初值，用标量 Newton（带步长限制）加对称区间二分嵌套调用既有三维材料更新 `ccx_material_solid_update_step`，求解机械面外应变使 `σzz=0`；输出 `σzz=σxz=σyz=0`，由完整 6x6 切线按 `D_ij - D_i2 D_2j/D_22` 缩聚并对称化得到 3x3 面内一致切线（`D_22` 过小时改用面内中心差分），`src/materials/material_nl.c` 的随动/混合硬化回映二分容差由 `1e-14` 收紧到 `1e-16` 以降低嵌套求解残差噪声；`src/analysis/nlgeom_solid.c` 新增 `nl_solid_plane_stress_type` 并在 `nl_solid_internal` 对平面应力使用二维 B 矩阵平面内行装配内力和缩聚切线、体积权重乘厚度，积分点输出中 `εzz = 机械 εzz + 热应变`、`σzz=0`（与线性平面应力 `εzz` 约定一致），温度相关材料逐积分点解析、历史提交/回滚、节点外推、`.dat`/`.frd`、`PEEQ`/`ROT`/`NT` 沿用阶段29 路径；`src/analysis/nlgeom.c` 和 `nl_solid_internal` 的校验/错误消息包含 `CPS*`，`CPS4R` 等二维减缩单元、二维 `*HYPERELASTIC`/`*CREEP`、二维 `NLGEOM`、二维接触/绑定仍明确拒绝。更新 `src/analysis/nlgeom.c`、`src/analysis/nlgeom_solid.c`、`src/materials/material_nl.c`、`include/material_nl.h`、`Makefile` 和 `tests/test_material.c`（新增 4 个测试函数并扩展二维拒绝测试；`test_material` 2557→3387，自建断言合计 23085→23915）；阶段30未新增官方算例（官方 `planestress*.inp` 为线弹性/未支持组合，无仅依赖已支持功能且含 `CPS*` + `*PLASTIC` 的独立算例），保持 21 个官方算例、47 项比较全部回归通过；阶段9集成检查 4 组通过；干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 通过。按本阶段约定未创建提交或推送。

- 阶段31把二维小应变 J2 塑性扩展到二维减缩积分实体 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`：`src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_material_supported` 加入四种类型，`nl_solid_plane_stress_type` 加入 `CPS4R`，新增局部 `nl_solid_reduced_2d_hourglass_type`；`src/analysis/nlgeom.c` 和 `nl_solid_internal` 的错误消息同步列出全部二维类型。`nl_solid_internal` 继续使用 `ccx_solid_quadrature` 既有减缩规则（`CPS4R`/`CPE4R`/`CAX4R` 原点单点权重 4，`CAX8R` 2x2 四点权重 1）计算二维 J2 内力和切线，`CPS4R` 走阶段30平面应力缩聚、`CPE4R` 按平面应变 B 行和厚度测度、`CAX4R`/`CAX8R` 按轴对称 B 行和 `2*pi*r` 测度；`CPS4R`/`CPE4R`/`CAX4R` 在单点本构后按参考构型累加沙漏内力 `K_hg*u` 和常切线 `K_hg`（复用 `ccx_solid_hourglass_stiffness`，与线性静力刚度一致，CAX4R 含环向 `u_r/r` 项和 `2*pi*r` 测度，温度相关材料按节点平均温度解析剪切模量），`CAX8R` 为 2x2 减缩积分不设沙漏项；材料历史按实际积分点数（1/1/1/4）分配 `state_offset` 并提交/回滚；温度按积分点解析温度相关 `*ELASTIC`/`*EXPANSION`/`*PLASTIC`/`*CYCLIC HARDENING` 并扣除热应变；积分点结果按实际点数输出，单点常值外推、`CAX8R` 四点双线性基外推，`.dat`/`.frd`、PEEQ、`ROT`/`NT` 沿用既有路径；二维 `*STEP,NLGEOM`、二维 `*HYPERELASTIC`/`*CREEP`、二维接触/绑定仍明确拒绝，线弹性减缩二维单元刚度/质量/载荷/结果不变。更新 `src/analysis/nlgeom_solid.c`、`src/analysis/nlgeom.c` 和 `tests/test_material.c`（新增 `test_2d_reduced_plastic_element_types`、`test_2d_reduced_hourglass`、`test_2d_reduced_cycle_and_output`、`test_2d_reduced_axisym_and_cylinder`、`test_2d_reduced_temperature` 并更新 `test_2d_plastic_rejections`；`test_material` 3387→4446，自建断言合计 23915→24974）；阶段31未新增官方算例（官方 `test/` 中二维塑性历史算例依赖 `NLGEOM`、多分析步或未支持卡片，未找到仅依赖已支持功能且含二维减缩单元 + `*PLASTIC` 的独立算例），保持 21 个官方算例、47 项比较全部回归通过；阶段9集成检查 4 组通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。
- 阶段32把 Norton 蠕变材料路径扩展到全部二维实体：`src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 和 `src/analysis/nlgeom.c` 的 `nl_validate_geometry` 移除二维 `*CREEP` 拒绝，`src/materials/material_plane_stress.c` 移除平面应力 `*CREEP` 拒绝；支持平面应变 `CPE3/CPE4/CPE4R/CPE6/CPE8`、平面应力 `CPS3/CPS4/CPS4R/CPS6/CPS8` 和轴对称 `CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R` 的 `*CREEP,LAW=NORTON` 小应变材料非线性静力（温度相关 A/n/m 曲线、初始温度和 `*TEMPERATURE` ramp、温度相关 `*ELASTIC`/`*EXPANSION` 的 secant 热应变），平面应变/轴对称沿用三维 Norton 向后欧拉更新，平面应力通过既有标量 Newton+二分在给定已提交历史和增量时间/分析步时间下求解满足 `σzz=0` 的机械面外应变并缩聚面内 3x3 切线；沿用二维 B 矩阵、厚度或 `2*pi*r` 测度、`CPS4R`/`CPE4R`/`CAX4R` 单点沙漏内力/切线与 `CAX8R` 2x2 无沙漏约定、按实际积分点数的历史提交/回滚、节点外推以及 `.dat`/`.frd`、`PEEQ`（保持零）、`ROT`/`NT` 输出；二维 `*CREEP` 与 `*PLASTIC`/`*HYPERELASTIC` 组合、二维 `*STEP,NLGEOM`、二维 `*HYPERELASTIC`、二维接触/绑定、蠕变应变 `CEEQ`/`SDV` 输出、二维减缩几何非线性沙漏和沙漏能量输出仍明确拒绝，三维蠕变和二维 J2 塑性保持回归。更新 `src/analysis/nlgeom.c`、`src/analysis/nlgeom_solid.c`、`src/materials/material_plane_stress.c` 和 `tests/test_material.c`（新增 `test_2d_creep_element_types`、`test_2d_creep_constant_load`、`test_2d_creep_plane_strain_fixed_lateral`、`test_2d_creep_material_points`、`test_2d_creep_time_increments`、`test_2d_creep_temperature`、`test_2d_creep_axisym_cylinder`、`test_2d_creep_reduced_hourglass`、`test_2d_creep_rejections` 并更新 `test_2d_plastic_rejections`；`test_material` 4446→5978，自建断言合计 24974→26506）；阶段32未新增官方算例（官方二维蠕变算例依赖未支持组合/多分析步/正交弹性等），保持 21 个官方算例、47 项比较全部回归通过；阶段9集成检查 4 组通过；干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。

- 阶段33把二维几何非线性静力扩展到完全积分平面应变 `CPE3/CPE4/CPE6/CPE8` 和轴对称 `CAX3/CAX4/CAX6/CAX8`：`src/analysis/nlgeom_solid.c` 新增 `nl_solid_2d_nlgeom_supported`，`nl_solid_internal` 的二维大变形分支以面内 2x2 变形梯度（平面应变 `Fzz=1`、`Ezz=0`）或轴对称当前半径 `r_cur=ΣN_i(r_i+u_ri)`、环向伸长 `λθ=r_cur/r_ref`、`Eθθ=0.5(λθ²-1)` 构造总拉格朗日 Green-Lagrange 应变，调用既有三维线弹性材料更新得到第二 Piola-Kirchhoff 应力和 6x6 切线，按二维 B 行装配内力和材料切线并累加面内及轴对称 `Sθθ*N_a*N_b/R²` 几何切线，体积权重为厚度或参考构型 `2*pi*r_ref`，检查参考/当前积分点半径正且变形梯度行列式正；积分点结果输出 Green-Lagrange 应变和 Cauchy 应力 `F*S*F^T/J`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 与入口校验仅开放上述类型，平面应力 `CPS*`、二维减缩单元、二维几何非线性与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`/温度载荷/接触/绑定组合明确报错；增量 Newton、线搜索、增量回退、振幅、参考构型死压力/重力/离心、`*STATIC,DIRECT`、`*STEP,INC`、齐次 MPC/非零指定位移和 `.dat`/`.frd`/`.sta`/`.cvg` 输出复用既有路径。更新 `src/analysis/nlgeom.c`、`src/analysis/nlgeom_solid.c`、`src/analysis/nlgeom_internal.h` 和 `tests/test_nlgeom.c`（新增二维数组辅助函数、`test_2d_nlgeom_element_types`、`test_2d_nlgeom_rejections`、`test_2d_nlgeom_plane_strain_analytical`、`test_2d_nlgeom_axisymmetric_analytical`、`test_2d_nlgeom_objectivity`、`check_2d_nlgeom_internal_tangent`、`test_2d_nlgeom_tangent_energy`、`test_2d_nlgeom_geometry_errors`、`test_2d_nlgeom_loads_and_increments`、`test_2d_nlgeom_results_output`、`build_2d_axisym_cylinder_input`、`test_2d_nlgeom_thick_cylinder_and_cutback`、`test_2d_nlgeom_mpc` 并更新 `test_nlgeom_errors`；`test_nlgeom` 695→1165，自建断言合计 26506→26976）；阶段33未新增官方算例（官方 `ax6.inp` 手工试算与参考位移最大绝对差约 `2e-9` 可作后续候选，`axiplane.inp`/`ring*.inp`/`plate.inp` 依赖未支持组合），保持 21 个官方算例、47 项比较全部回归通过；阶段9集成检查 4 组通过；干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。

- 阶段34把二维几何非线性扩展到完全积分平面应力 `CPS3/CPS4/CPS6/CPS8` 并接入官方 `ax6` 自动比较：`src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_nlgeom_supported` 加入四种平面应力类型，新增局部 `nl_solid_plane_stress_stvk`（由 `Szz=λ(E_xx+E_yy+E_zz)+2μE_zz=0` 得 `E_zz=-λ/(λ+2μ)(E_xx+E_yy)`、厚度伸长 `λ_z=sqrt(1+2E_zz)`，校验 `1+2E_zz>0` 与有限性）和 `nl_solid_plane_stress_tangent`（完整 6x6 切线按 `D_ab-D_a2 D_2b/D_22` 缩聚为面内一致切线，其余行列清零）；`nl_solid_internal` 的二维大变形分支对平面应力构造面内 2x2 变形梯度、`F=[[F_in,0],[0,λ_z]]`、`J=det(F_in)*λ_z` 正性检查，积分点输出 Green-Lagrange 应变（第三分量 Ezz）和 Cauchy 应力 `F*S*F^T/J`（σzz≈0），按面内 B 行和缩聚切线装配内力和材料切线、面内几何切线，参考构型厚度体积权重；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 与入口消息同步。仍明确拒绝 `CPS4R` 等二维减缩单元几何非线性、二维 NLGEOM 与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`/温度/接触/绑定组合；阶段33 CPE/CAX 全部回归。`tests/run_official_solids.sh` 在实体算例循环加入 `ax6`，`tests/compare_solid_examples.py` 仅新增 `ax6` 按算例容差（位移 rel 5e-4/abs 1e-8，应力平均 rel 5e-3/abs 5e-4），比较 `.dat` 位移和单元平均应力 2 项；实测位移最大绝对差约 `2.0e-9`、严格最大相对差约 `2.1e-4`（小分量），应力最大绝对差约 `5.3e-5`、严格最大相对差约 `3.0e-2`（小分量），显著应力分量最大相对差约 `1.5e-3`；官方算例由 21 个/47 项增至 22 个/49 项。更新 `src/analysis/nlgeom.c`、`src/analysis/nlgeom_solid.c`、`tests/test_nlgeom.c`（新增 `nl_2d_cps_type_names`/`nl_2d_cps_meshes`/`nl_2d_cps_block_mesh_text`、`test_2d_nlgeom_plane_stress_types`、`test_2d_nlgeom_plane_stress_analytical`、`test_2d_nlgeom_plane_stress_loads_and_increments`、`test_2d_nlgeom_plane_stress_results_output`，扩展 `test_2d_nlgeom_rejections`、`test_2d_nlgeom_objectivity`、`test_2d_nlgeom_tangent_energy`、`test_2d_nlgeom_geometry_errors` 并移除旧平面应力拒绝断言；`test_nlgeom` 1165→1399，自建断言合计 26976→27210）以及 `tests/run_official_solids.sh`、`tests/compare_solid_examples.py`；干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。

- 阶段35把二维线弹性 StVK 几何非线性扩展到减缩积分实体：`src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_nlgeom_supported` 加入 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`，`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 与 `nl_solid_internal` 入口消息同步列出全部 16 种二维实体；复用阶段33/34 的总拉格朗日 StVK 运动学、平面应力 `Szz=0`/`λz`、平面应变 `Ezz=0` 和轴对称环向伸长 `λθ`；`CPS4R`/`CPE4R`/`CAX4R` 使用原点单点权重 4 并在非线性内力和切线中累加参考构型沙漏项 `K_hg*u`/`K_hg`（`K_hg` 取自 `ccx_solid_hourglass_stiffness`，与线性静力一致，`CAX4R` 含环向 `u_r/r` 项与 `2*pi*r` 测度），`CAX8R` 使用 2x2 四点权重 1 且不设沙漏项；积分点按实际点数输出（1/1/1/4），单点常值外推、`CAX8R` 四点双线性外推，Green-Lagrange 应变/Cauchy 应力与 `.dat`/`.frd`/`.sta`/`.cvg` 沿用既有路径。仍明确拒绝二维减缩几何非线性与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`/温度载荷/接触/绑定组合，几何非线性沙漏能量输出仍未实现。更新 `src/analysis/nlgeom.c`、`src/analysis/nlgeom_solid.c`、`tests/test_nlgeom.c`（新增 `replace_substring_copy`、`build_2d_nl_case_text`、`check_2d_reduced_zero_tangent`、`check_2d_reduced_hourglass_force`、`check_2d_reduced_tangent`、`build_2d_axisym_patch_input`、`build_2d_axisym_cylinder_cax8_input`、`test_2d_reduced_nlgeom_types`、`test_2d_reduced_nlgeom_hourglass`、`test_2d_reduced_nlgeom_analytical`、`test_2d_reduced_nlgeom_loads_increments`、`test_2d_reduced_nlgeom_cylinder`、`test_2d_reduced_nlgeom_results_output`，并更新 `test_nlgeom_errors`、`test_2d_nlgeom_rejections`、`test_2d_nlgeom_objectivity`；`test_nlgeom` 1399→2457，自建断言合计 27210→28268）以及 `records/` 下相关记录；阶段35未新增官方算例（官方 `test/` 中仅 `bolt.inp` 同时含 `NLGEOM` 与 `CAX8R`，但还依赖 `CPS8R`、接触对、`*TEMPERATURE` 等未支持组合），保持 22 个官方算例、49 项比较全部回归通过；阶段9集成检查 4 组通过；干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。

- 阶段36补齐截面偏移组合：梁 PIPE/BOX 截面新增非零 `OFFSET1/OFFSET2` 支持，`src/elements/beam.c` 的 `beam_centroid_offset` 统一按截面形状计算重心偏移（RECT/CIRC 用 `d1,d2`，PIPE 用外径 `d1=d2=2R`，BOX 用外尺寸 `d1=a,d2=b`，`r_c=(0,-OFFSET1*d1,-OFFSET2*d2)`），移除 `src/input/input_section.c`、`src/model/model_section.c` 的 PIPE/BOX 拒绝，`src/analysis/dynamics_system.c` 的 `dyn_beam_offset_transform` 改为调用该函数；PIPE/BOX 零偏移不变，线性/预载/模态/屈曲/隐式显式动力/温度/重力/离心路径沿用阶段24框架，非线性与接触绑定组合仍拒绝。壳解除 `*SHELL SECTION,OFFSET` 与 `NODAL THICKNESS` 组合限制：`src/elements/shell.c` 在积分点用 `t(ξ)=ΣN_i t_i`、`e(ξ)=offset*t(ξ)` 直接形成含 `de/dx`、`de/dy` 乘积法则项的膜和钻转矩阵，`ccx_shell_stiffness`/`ccx_shell_mass`/`ccx_shell_geometric_stiffness`/`ccx_shell_integration_results` 与 `ccx_shell_gravity_load`/`ccx_shell_centrifugal_load`/`ccx_shell_thermal_load` 改为积分点直接积分（质量含 `ρt`、`ρt³/12`、`ρt e` 耦合和 `ρt e²` 平行轴项；压力仍为平壳中面法向载荷且无偏移力矩；结果仍为中面膜应力/总膜应变）；均匀节点厚度偏移退化为阶段23等厚偏移，零偏移退化为阶段21；`src/analysis/dynamics.c` 新增 `ccx_dynamics_model_has_shell_offset`，存在非零壳偏移的显式动力改用单元一致质量块并经 SPOOLES 求解质量方程，零偏移保持对角质量路径；非线性与接触绑定组合仍拒绝。更新 `src/elements/beam.c`、`include/beam.h`、`src/elements/beam_internal.h`、`src/elements/shell.c`、`src/elements/shell_internal.h`、`src/elements/shell_loads.c`、`src/input/input_section.c`、`src/model/model_section.c`、`src/analysis/dynamics.c`、`src/analysis/dynamics_system.c`、`src/analysis/dynamics_state.c`、`src/analysis/dynamics_internal.h` 及 `tests/test_core.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_dynamics.c`、`tests/test_nlgeom.c`；`test_core` 407→427、`test_structures` 10015→11357、`test_eigen` 1360→1432、`test_dynamics` 332→398、`test_nlgeom` 2457→2460，自建断言合计 28268→29771。阶段36未新增官方算例（`beamcom`/`beammix` 依赖 `NLGEOM` 或复合材料/多材料梁截面，壳无非零偏移独立官方算例），保持 22 个官方算例、49 项比较和阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。

- 阶段37把可压缩超弹性从三维实体扩展到完全积分二维实体 `CPE3/CPE4/CPE6/CPE8`、`CPS3/CPS4/CPS6/CPS8`、`CAX3/CAX4/CAX6/CAX8` 的 `*STEP,NLGEOM` 静力，覆盖现有全部超弹性模型（NEO HOOKE、MOONEY-RIVLIN、YEOH、ARRUDA-BOYCE、OGDEN N=1..3、POLYNOMIAL N=1..3、REDUCED POLYNOMIAL N=1..3，`D_i>0`）。`src/analysis/nlgeom_solid.c` 新增 `nl_solid_2d_hyperelastic_supported`、局部 `nl_solid_hyperelastic_szz` 和 `nl_solid_plane_stress_hyperelastic_solve`：平面应变在面内 2x2 变形梯度上取 `Fzz=1`，轴对称取 `r_cur=ΣN_i(r_i+u_ri)`、`Fzz=λθ=r_cur/r_ref`，构造 3D `C=F^T F` 调用既有超弹性应力和材料切线；平面应力以 `1/det(F_in)` 为初值扩展 `Szz` 异号区间并用二分法求 `Szz(λz)=0` 的厚度伸长（检查区间、正性、有限与收敛，失败明确报错），再用既有 `nl_solid_plane_stress_tangent` 按 `D_ab-D_a2 D_2b/D_22` 缩聚面内切线，与二维几何刚度组成总切线；积分点输出 Green-Lagrange 应变（平面应力含 `Ezz=0.5(λz²-1)`）和 Cauchy 应力 `F*S*F^T/J`（平面应力 `σzz≈0`）。`include/material_nl.h`、`src/materials/material_nl.c` 新增超弹性应力只求值接口 `ccx_material_hyperelastic_stress`；`src/analysis/nlgeom.c` 新增 `model_has_plastic_or_creep`，`nl_validate_geometry` 与 `nl_solid_internal` 开放 12 种完全积分二维超弹性并拒绝二维减缩积分超弹性、二维超弹性与 `*PLASTIC`/`*CREEP` 材料共存、温度、接触/绑定及既有不支持参数/模型组合；`src/analysis/nlgeom_internal.h` 增加类型判定声明。`tests/test_nlgeom.c` 新增 Neo-Hooke 独立解析参考、横向伸长二分、单单元缓存、全部模型与 N 范围材料表、等效模量提取、切线/能量检查辅助和 `test_2d_hyperelastic_element_types`、`test_2d_hyperelastic_models`、`test_2d_hyperelastic_3d_consistency`、`test_2d_hyperelastic_plane_strain_analytical`、`test_2d_hyperelastic_plane_stress_analytical`、`test_2d_hyperelastic_axisymmetric_analytical`、`test_2d_hyperelastic_objectivity`、`test_2d_hyperelastic_tangent_energy`、`test_2d_hyperelastic_large_deformation_types`、`test_2d_hyperelastic_loads_increments`、`test_2d_hyperelastic_output`、`test_2d_hyperelastic_rejections`，并更新 `test_2d_nlgeom_rejections`；`test_nlgeom` 2460→4250，自建断言合计 29771→31561。阶段37未新增官方算例（官方 `beamnh.inp`/`beamog.inp` 为三维 C3D20R 超弹性，官方 `test/` 中无仅依赖已支持组合的二维超弹性独立输入），保持 22 个官方算例、49 项比较和阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。

- 阶段38把阶段37的二维完全积分超弹性扩展到减缩积分实体 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`：`src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_hyperelastic_supported` 加入四种类型，`src/analysis/nlgeom.c` 与 `nl_solid_internal` 移除二维减缩超弹性专用拒绝分支，保留二维超弹性与 `*PLASTIC`/`*CREEP` 共存、温度、接触/绑定、未启用 `NLGEOM`、`D_i=0`/温度依赖/`N>3` 等拒绝；沿用阶段37二维统一约定（平面应变 `Fzz=1`、轴对称 `Fzz=λθ=r_cur/r_ref`、平面应力二分求 `Szz=0` 的 `λz` 与面内切线缩聚）和既有减缩积分规则（`CPS4R`/`CPE4R`/`CAX4R` 原点单点权重 4，`CAX8R` 2x2 四点权重 1）；单点单元按参考构型累加与线性/StVK/J2 路径相同的沙漏项 `K_hg*u`/`K_hg`（`CAX4R` 含环向 `u_r/r` 项与 `2*pi*r` 测度），`CAX8R` 2x2 无沙漏项；`src/elements/solid_geometry.c` 的 `solid_hourglass_shear_modulus` 修正多项式模型（6）从 `hyperelastic_poly_c[0]+hyperelastic_poly_c[1]`、减缩多项式模型（7）从 `hyperelastic_poly_c[0]` 取初始剪切模量，避免高阶/减缩多项式超弹性沙漏剪切模量非正。积分点按实际点数 1/1/1/4 输出，单点常值外推、`CAX8R` 四点双线性外推，Green-Lagrange 应变/Cauchy 应力、`.dat`/`.frd`/`.sta`/`.cvg`、增量历史、PEEQ（零）、`ROT`/`NT` 沿用既有路径；死载荷、振幅、`*STATIC,DIRECT`、多增量、`*STEP,INC`、线搜索/回退、齐次 MPC 复用既有框架。`tests/test_nlgeom.c` 新增 `check_2d_reduced_hyperelastic_zero_tangent`、`check_2d_reduced_hyperelastic_tangent` 及 `test_2d_reduced_hyperelastic_types`、`test_2d_reduced_hyperelastic_models`、`test_2d_reduced_hyperelastic_uniform_consistency`、`test_2d_reduced_hyperelastic_hourglass`、`test_2d_reduced_hyperelastic_analytical`、`test_2d_reduced_hyperelastic_cylinder`、`test_2d_reduced_hyperelastic_loads_increments`、`test_2d_reduced_hyperelastic_output`、`test_2d_reduced_hyperelastic_rejections`，并更新 `test_2d_nlgeom_rejections`；`test_nlgeom` 由 4250 增至 6102（+1852，含移除旧二维减缩超弹性拒绝 4 项），自建断言合计 31561→33413。阶段38未新增官方算例（官方 `test/` 中无仅依赖已支持组合的二维减缩积分超弹性独立输入），保持 22 个官方算例、49 项比较和阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。

- 阶段39扩展现有线性 `*RIGID BODY`：`src/input/input_rigid.c` 新增 `rigid_body_expand_elset`，`handle_rigid_body` 支持 `NSET`/`ELSET` 二选一（`ELSET` 仅三维实体单元、展开单元全部节点按索引去重并跳过 REF/ROT），保留未知/空集合、混用单元、同时给出、步内、缺项、未知选项和重复依赖冲突错误；`include/model.h`/`src/model/model_rigid.c` 更新集合名称注释。`src/input/input.c`、`src/analysis/analysis.c`、`analysis_static.c` 放宽刚性体组合校验并保留 `NLGEOM`/材料非线性/接触绑定拒绝；`src/analysis/analysis_eigen.c` 移除模态/屈曲拒绝并在屈曲几何刚度组装后对零对角自由方程加 `1e-12*max|diag|` 正则化以稳定小秩几何刚度的 ARPACK 求解；`src/analysis/dynamics.c` 移除隐式动力拒绝并明确拒绝显式动力学+刚性体（对角集中质量与多点约束非对角耦合）。质量、几何刚度、阻尼、载荷与预载均复用既有 MPC 展开 `T^T(·)T` 投影。`tests/test_structures.c` 新增 `test_rigid_body_elset` 并扩展 `test_rigid_body_input_and_equations`（+138），`tests/test_eigen.c` 新增 `test_rigid_body_eigen`（+33，解析模态 150、预载 135、屈曲 10/21/13、预载屈曲 5500/2600、ELSET/NSET 模态一致和输出），`tests/test_dynamics.c` 新增 `test_rigid_body_dynamics`（+58，隐式自由振动/预载响应、双自由度广义转角、ROT/NT 输出和显式拒绝）；自建断言合计 33413→33642。阶段39未新增官方算例（`beamrb`/`beamrb2` 依赖 NLGEOM 大转动），保持 22 个官方算例、49 项比较和阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。

- 阶段40扩展 `*SURFACE BEHAVIOR` 压力-过盈律：`LINEAR` 数据行支持 1～3 个正有限字段 `K[,sigma_inf[,c0]]`，仅给第一字段时保持阶段7既有双线性律 `p=-K*min(g,0)`、激活阈值 `1e-10*(1+|x|)`，显式给出第二/第三字段时按旧程序 `p=K*d*(0.5+atan(d/epsilon)/pi)`（`d=-g`、`epsilon=sigma_inf*pi/K`、缺省 `sigma_inf=K/70000`、`c0=1e-3`）、切线 `dp/dd=K*(f+d/(pi*epsilon*(1+(d/epsilon)^2)))` 和激活阈值 `g<=c0*sqrt(slave_area)`；新增 `PRESSURE-OVERCLOSURE=TABULAR`，按“压力,过盈”两有限数逐行读取至少 2 点、过盈严格递增且间隔 `>1e-10` 的共享表格，表内分段线性插值（区间端点取相邻段斜率）、表外端点常值且零切线，激活阈值固定 `1e-3*sqrt(slave_area)`，允许负过盈/负压力，表格由模型拥有并由同一相互作用所有接触对共享；同一相互作用重复定义、字段数/非有限数/非递增过盈/未知选项/ TIED 数据行及 TIED+TABULAR 组合明确报错；接触摩擦容量改用 `mu*|p|`，TABULAR 省略切向刚度时取首个弹性材料 `E/2`。新增/更新文件：`include/model.h`、`include/contact.h`、`src/model/model_contact.c`、`src/model/model.c`、`src/input/input_contact.c`、`src/input/input_internal.h`、`src/input/input.c`、`src/contact/contact.c`、`tests/test_contact.c`；`test_contact` 由 241 增至 379 项（+138），自建断言合计 33642→33780；阶段40未新增官方自动算例（官方接触算例依赖面面接触、`NLGEOM`、多分析步或未支持组合），保持 22 个官方算例、49 项比较与阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。


- 阶段41实现接触结果输出：接触状态补充主面投影局部切向基 `tangent1/tangent2`（`src/contact/contact_geometry.c` 新增 `contact_tangent_basis`，`contact_project_surface` 填充）及 `local_traction[2]`/`local_relative[2]`（`include/contact.h`、`include/analysis.h`、`src/contact/contact.c` 的 `contact_evaluate_node_law` 和 `ccx_contact_fill_result`），`local_traction` 为物理切向接触应力在局部基上的投影，`local_relative` 为相对接触位移的局部切向分量（非累计滑移标量 `slip`），激活/分离分支均计算且不改变既有接触力、切线、摩擦和滑移数值；`src/input/input_output.c` 新增 `handle_contact_file`/`parse_contact_file_data`/`handle_contact_print`/`parse_contact_print_data`，`src/input/input.c` 增加块结束/分派/无接触对校验，`src/input/input_step.c` 步复位，`include/analysis.h` 增加 `contact_file_cdisp/cstress/frequency/nset` 与 `contact_print_cdis/cstr/frequency/slave/master`；`*CONTACT FILE` 支持 `FREQUENCY=`、`OUTPUT=3D`、`NSET=` 和 `CDISP`/`CDIS`、`CSTRESS`/`CSTR`，`*CONTACT PRINT` 支持 `FREQUENCY=`、`SLAVE=`、`MASTER=` 和 `CDIS`/`CDISP`、`CSTR`/`CSTRESS`，`CELS`/`CNUM`/`CF`/`CFN`/`CFS` 明确报未实现；`src/output/output_frd.c` 新增 `write_frd_contact` 写出旧格式 ` -4  CONTACT     6    1` 与 `COPEN/CSLIP1/CSLIP2/CPRESS/CSHEAR1/CSHEAR2` 六分量块（按从节点输出，分离节点仍输出零压力/剪切，TIED 无状态，NSET 过滤，仅非线性静力最终状态），`src/output/output_dat.c` 新增 `contact_print_selected`/`write_dat_contact_print` 在保留既有 `contact status` 表后追加旧程序风格 CDIS/CSTR 块（SLAVE/MASTER 面过滤）；`tests/test_contact.c` 新增 5 个文本解析/查找辅助、1 个错误期望辅助与 `test_contact_output_parser`/`test_contact_output_blocks`/`test_contact_output_inactive_and_filters`/`test_contact_output_friction_sliding` 并扩展 `test_contact_projection_and_friction`，`test_contact` 由 379 增至 493 项（+114），自建断言合计 33780→33894；更新 `records/status.md`、`records/features.md`、`records/keywords.md`、`records/tests.md`、`records/physics.md`、`records/limitations.md`、`records/numeric_libraries.md` 和本节；阶段41未新增官方自动算例（官方接触输出算例依赖面面接触/NLGEOM/多分析步/CELS 等未支持组合），保持 22 个官方算例、49 项比较与阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。


- 阶段42实现动力离心死载荷扩展：移除 `*DLOAD,CENTRIF` 的解析和动力学入口拒绝，在 `src/analysis/dynamics_system.c` 的 `dyn_build_dload_local` 增加 `CCX_DLOAD_CENTRIF` 分支，按单元类别复用 `ccx_solid_centrifugal_load`/`ccx_truss_centrifugal_load`/`ccx_beam_centrifugal_load`/`ccx_shell_centrifugal_load` 及既有几何构造（实体/平面/轴对称/减缩、梁/壳偏移与节点厚度），随既有动力载荷分组：无 `*AMPLITUDE` 保持整个动力步常值满额，带 `*AMPLITUDE` 按分析步时间缩放；初始加速度（`t=0`）、隐式 HHT-α 每步 `t_{n+1}`、显式中心差分每步 `t+h` 及快照反力/能量均使用对应离心载荷；保留全部既有轴/ω²/密度/唯一性/平面/轴对称/单元类别校验和动力对 `NLGEOM`、材料非线性、接触/绑定、温度载荷、非零指定位移的拒绝。解除动力 `CENT` 输出拒绝：`write_dat_centrifugal` 增加时间参数供静态/动力共用，`src/output/output_dynamic.c` 按单元打印频率/ELSET 过滤在每个快照写出输入 ω²（不按时间/振幅缩放），`src/analysis/dynamics_state.c` 的 `dyn_output_stride` 纳入 `el_print_cent`；`*EL FILE,CENT` 仍明确拒绝。`tests/test_dynamics.c` 新增 `read_dat_last_centrifugal`、`compare_centrifugal_static_dynamic` 及 `test_dynamics_centrifugal_parser`、`test_dynamics_centrifugal_truss_response`、`test_dynamics_centrifugal_element_loads`、`test_dynamics_centrifugal_output`，更新 `test_dynamic_output_parser_errors`；`test_dynamics` 由 456 增至 743（+287），自建断言合计 33894→34181；覆盖动力 CENTRIF 解析正例/振幅/错误边界、单自由度桁架隐式解析（位移/速度/反力/应变能）、振幅与等价 CLOAD、初始条件/阻尼/预载/显式一致性及显式初始加速度、C3D8/C3D8R/CAX4/CAX4R/偏移 B32/偏移 S4 动力-静力反力/力矩一致及解析合力力矩、动力 CENT 块频率/输入 ω² 不缩放/S/E/ROT/NT/ENER 共存。阶段42未新增官方自动算例（官方旋转/离心动力算例依赖未支持的旋转系、多分析步、接触或材料组合），保持 22 个官方算例、49 项比较与阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。

- 阶段43实现模态与屈曲步结果输出扩展：`src/analysis/analysis_eigen.c` 解除模态/屈曲步 `*NODE PRINT`/`*EL PRINT` 非空分量与 `*NODE FILE`/`*EL FILE` 除 U 外输出的整类拒绝，仅明确拒绝 `NT`/`RF`/`V`/`PEEQ`/`CENT`/`ENER`，`*EL FILE,NOE` 接受，`*NODE PRINT`/`*EL PRINT` 空块 `FREQUENCY=0` 仍关闭；`include/analysis.h` 的 `CcxEigenResult` 新增 `CcxStaticResult *mode_results`，`analysis_eigen.c` 新增 `eigen_mode_results_requested`/`evaluate_eigen_mode_results`，按需对每个模态把振型向量以整体 6 自由度布局直接输入既有 `ccx_analysis_evaluate_linear_results` 计算线性弹性积分点应力/应变与节点平均结果（复用静态单元逻辑，不重新归一化/改相位），`ccx_eigen_result_free` 按模态释放；`src/output/output.c` 新增 `eigen_mode_output_due` 并把 `ccx_output_write_eigen_results` 改为逐模态调用 `write_dat_eigen_mode`/`write_frd_eigen_mode`。模态/屈曲输出的 `FREQUENCY=n` 定义为从第 1 阶起每 n 阶输出一次（`n=0` 关闭），打印与文件输出频率独立选择模态。`src/output/output_dat.c` 新增 `format_output_time_label`、`write_dat_dof3_block`、`write_dat_stress_labeled`、`write_dat_strain_labeled`、`write_dat_eigen_mode_header`、`eigen_mode_label`、`write_dat_eigen_mode`，静态/动力既有块格式文本不变；每模态写 `M O D E <n>  EIGENVALUE <λ>  FREQUENCY <f>`（屈曲 `BUCKLING FACTOR <λ>`）标题，U、ROT、E、S 块标题后缀改为 `and mode <n>, eigenvalue <λ>, frequency <f>`（屈曲 `buckling factor`），支持 NSET/ELSET 和频率过滤。`src/output/output_frd.c` 新增 `write_frd_eigen_step_header`、`write_frd_eigen_displacement`、`write_frd_eigen_mode`，每模态写含 `1PSTEP`/`1PGM`/`1PGK`/`1PHID`/`1PSUBC`/`1PMODE` 与 `100CL ... MODAL` 的模态步头，并按请求写 DISP（既有振型格式和数值不变）、ROT、STRESS、TOSTRAIN；`src/output/output_internal.h` 增加共享声明。`tests/test_eigen.c` 新增 12 个文本解析/比较辅助和 `test_eigen_output_parser`、`test_eigen_output_numerical`、`test_eigen_output_blocks`，更新 `test_eigen_errors` 拒绝分量表；`test_eigen` 1465→1596 项（+131），自建断言合计 34181→34309；阶段43未新增官方自动算例（`beam8f`/`beam8b` 仅用 `FREQUENCY=0` 空打印块，特征值/屈曲因子表和既有振型 FRD 回归通过），保持 22 个官方算例、49 项比较与阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过。按本阶段约定未创建提交或推送。


- 阶段44实现线性 `*RIGID BODY` 梁/壳转动从节点扩展：`src/input/input_rigid.c` 的 `rigid_body_expand_elset` 允许 `ELSET` 展开三维实体、梁（B31/B32/B31R/B32R）和壳（S3/S4/S4R/S6/S8/S8R）混合集合，仍拒绝桁架/二维实体/连接单元，按节点索引去重并跳过 REF/ROT；`src/model/model_rigid.c` 新增局部 `rigid_body_node_dof_mask` 按单元连接确定 3 或 6 自由度并校验不支持类别，`ccx_model_add_rigid_body` 对平移自由度保留 `u_j(node)-u_j(ref)-(q×r)_j=0`，对梁/壳节点整体自由度 4～6 生成 `θ_j(node)-q_j=0`（ROT NODE 1～3 广义转角），仅生成活动自由度方程（实体/桁架 3 个、梁/壳 6 个），依赖冲突检查覆盖全部 6 个自由度，失败回滚；`ccx_model_validate_rigid_bodies` 使用同一分类，二维实体/轴对称和仅由带转动自由度弹簧/阻尼器支持的节点明确拒绝，梁/壳与带转动自由度弹簧/阻尼器共节点按 6 自由度支持；`include/model.h` 更新注释。线性静力、模态、屈曲、隐式动力及预载路径复用既有活动自由度、依赖自由度消元、`T^T(·)T` 质量/几何刚度/阻尼投影、载荷/温度投影和反力恢复，梁/壳转角结果等于 `q`、位移为 `u_ref+q×r`；显式动力、`NLGEOM`、材料非线性、接触/绑定、非零指定位移组合拒绝保持。`tests/test_core.c` 新增 `test_rigid_body_rotational_parser`（+5），`tests/test_structures.c` 新增 `rigid_equation_for_dof`、`rigid_result_zero_stress`、`test_rigid_body_rotational_input`、`test_rigid_body_rotational_overall` 并更新旧梁节点拒绝断言（11495→11570，+75），`tests/test_eigen.c` 新增 `parse_beam_rigid_case`、`run_beam_rigid_case`、`test_rigid_body_rotational_eigen`（1596→1647，+51），`tests/test_dynamics.c` 新增 `test_rigid_body_rotational_dynamics`（743→752，+9）；自建断言实际合计 34452 项，覆盖梁/壳解析与转动方程系数、ELSET 混合展开/去重/跳过 REF/ROT、转动依赖冲突/重叠/循环依赖、弹簧转动节点/二维实体拒绝、B31 Timoshenko 弯曲解析、B32 弯曲、S4/S8R 膜解析、梁/壳/混合实体+梁纯刚体转动零应变零内力、梁端刚性体模态/屈曲/预载一致与振型方程、壳纯刚体转动模态解析、壳单角刚性体模态/预载等价、梁/壳隐式动力预载自由振动解析和显式动力拒绝；阶段44未新增官方自动算例（`beamrb`/`beamrb2` 依赖 NLGEOM 大转动，`beamprb` 已覆盖三维实体刚性体），保持 22 个官方算例、49 项比较与阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过；更新 `records/features.md`、`keywords.md`、`tests.md`、`physics.md`、`limitations.md`、`numeric_libraries.md`、`status.md` 和本节。按本阶段约定未创建提交或推送。


- 阶段45实现泡沫超弹性 `*HYPERFOAM`（N=1..3）与官方 `beamhf` 自动比较：新增 `src/input/input_material.c` 的 `handle_hyperfoam`/`parse_hyperfoam_data`、`src/input/input_internal.h` 的 `BLOCK_HYPERFOAM` 与跨行状态、`src/input/input.c` 的关键字/数据行分派、块结束校验、材料上下文和 `*STEP` 前位置校验；按旧程序顺序读取 N=1 `μ1,α1,ν1`、N=2 `μ1,α1,μ2,α2,ν1,ν2`、N=3 两行（第一行 μ/α 三对加 ν1、ν2，第二行 ν3），拒绝未知/重复选项、N 非 1..3、温度列/多余字段、字段不足、重复定义、与 `*ELASTIC`/`*HYPERELASTIC`/`*PLASTIC`/`*CREEP` 组合以及 α=0、ν 越界、初始剪切/体积模量非正、非有限参数。`include/model.h` 新增泡沫模型字段（order、μ、α、ν、β）和 `ccx_model_set_hyperfoam` 声明，`src/model/model_material.c` 实现参数校验/保存；`include/hyperelastic.h` 新增 `CCX_HYPERELASTIC_HYPERFOAM` 与 foam 参数数组；`src/materials/hyperelastic.c` 新增泡沫 β 与体积项极限、主伸长特征分解、能量 `U=Σ(2μ_i/α_i²)[Σλ_j^{α_i}-3+(J^{-α_iβ_i}-1)/β_i]` 和第二 Piola-Kirchhoff 应力 `S=Σ(2μ_i/α_i)[Σλ_j^{α_i-2}n_j⊗n_j-J^{-α_iβ_i}C^{-1}]`（β=0 取 `-α_i ln J` 并用 `expm1`），切线沿用既有中心差分并对称化；`src/materials/material_nl.c` 新增模型 8 参数分派，`src/elements/solid_geometry.c` 沙漏剪切模量新增 `Σμ_i` 回退；通过共享超弹性路径支持 3D 实体和全部二维完全/减缩积分实体，仍需 `*STEP,NLGEOM`，温度、与塑性/蠕变/接触/绑定组合、非实体单元和 ν=0.5 明确拒绝。`tests/test_hyperelastic.c` 新增 N=1/2/3 参数样本、小应变剪切样本、非法参数检查、独立对角公式参考和 `test_hyperfoam_reference_and_moduli`（能量-应力中心差分、初始剪切/体积模量、36 分量身份切线、转动客观性、体积响应、切线对称/中心差分、压缩稳定性）；`tests/test_material.c` 新增 `test_hyperfoam_parser_and_combinations`（N 缺省/1/2/3 正例与参数保存、N=3 两行、全部解析/选项/位置/重复/组合/α、ν、模量、非有限错误）并在 3D 超弹性立方体其他材料表加入 N=2 泡沫；`tests/test_nlgeom.c` 二维超弹性模型表由 13 组增至 14 组（自动覆盖全部二维完全/减缩类型、小应变等效、3D 一致性、均匀场、沙漏/切线与输出测试），扩展减缩零切线/沙漏一致性检查并新增 `test_hyperfoam_solid_overall`（C3D8/C3D8R/C3D20R 单轴拉伸/压缩、`*DSLOAD` 压力、`GRAV`、`CENTRIF`、`*AMPLITUDE`、`*STATIC,DIRECT`/`*STEP,INC`、大压缩回退、DAT/FRD/STA/CVG 输出、未启用 NLGEOM 和非实体单元拒绝）。`tests/run_official_solids.sh` 加入 `beamhf`，复用 `tests/compare_solid_examples.py` 未改既有容差；官方算例由 22 个/49 项增至 23 个/51 项，实测 `beamhf` 位移最大绝对差约 `6.2e-6`、显著分量最大相对差约 `2.78e-5`，单元平均应力最大绝对差约 `3.01e-7`、显著分量最大相对差约 `3.01e-5`，均通过默认紧容差。按 10 个测试程序实际输出自建断言合计 35657 项（`test_core` 432、`test_solids` 5796、`test_structures` 11570、`test_eigen` 1647、`test_nlgeom` 6336、`test_material` 6042、`test_contact` 493、`test_dynamics` 752、`test_beam_section` 78、`test_hyperelastic` 2511）；阶段9集成检查 4 组回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过；更新 `records/features.md`、`keywords.md`、`tests.md`、`physics.md`、`limitations.md`、`numeric_libraries.md`、`status.md` 和本节。按本阶段约定未创建提交或推送。

- 阶段46将 `*KINEMATIC` 运动耦合扩展到转动自由度 4～6：`src/input/input_internal.h` 的 `kinematic_dofs` 扩展为 6 项；`src/input/input_load.c` 的 `parse_kinematic_data` 接受 1～6（要求 1≤起始≤终止≤6，拒绝空数据/非整数/越界/逆序和同一耦合内重复范围），`handle_kinematic` 清零 6 项；`src/input/input.c` 新增 `kinematic_node_has_rotation`，在 `BLOCK_KINEMATIC` 结束校验请求 4～6 时每个非参考表面节点必须连接梁或壳单元（B31/B32/B31R/B32R、S3/S4/S4R/S6/S8/S8R 等 6 自由度节点；实体/二维/轴对称/桁架/连接单元/仅带转动弹簧阻尼器节点和混合表面明确报错），随后对每个节点按所选自由度生成平移方程（保持 `u=u_ref+θ_ref×r`）与转动方程 `θ_j(node)-θ_j(ref)=0`（无位置交叉项），参考节点无单元连接时其转动自由度由既有活动自由度掩码通过方程项激活；`*COUPLING` 的 `ORIENTATION` 仍按未知选项拒绝。线性静力、模态、屈曲、隐式动力、线性静力预载、非线性静力齐次 MPC 路径支持转动耦合，B32/壳纯转动耦合显式动力可用（集中质量保持对角），B31 显式因既有集中质量缺少转动分量明确报错，组合耦合非零偏移 `r` 的显式动力按既有非对角质量检查报错；静力 DAT/FRD `ROT` 与模态 `ROT` 块写出表面/参考节点相等转角。`tests/test_core.c` 新增 `test_kinematic_rotational_parser`，`tests/test_structures.c` 新增 `test_kinematic_rotational_input_and_equations` 和 `test_kinematic_rotational_overall`，`tests/test_eigen.c` 新增 `test_kinematic_rotational_eigen`，`tests/test_dynamics.c` 新增 `test_kinematic_rotational_dynamics`，`tests/test_nlgeom.c` 新增 `test_kinematic_rotational_nonlinear`；自建断言实际合计 35863 项（`test_core` 490、`test_solids` 5796、`test_structures` 11643、`test_eigen` 1682、`test_nlgeom` 6351、`test_material` 6042、`test_contact` 493、`test_dynamics` 777、`test_beam_section` 78、`test_hyperelastic` 2511）。阶段46未新增官方自动算例（官方 `coupling1/2/3/cyl/hinge` 依赖未实现 `*SECTION PRINT`、`ORIENTATION` 或大转动 `NLGEOM`，且为无转动自由度实体表面），保持 23 个官方算例、51 项比较与阶段9集成检查 4 组全部通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过；更新 `records/features.md`、`keywords.md`、`tests.md`、`physics.md`、`limitations.md`、`numeric_libraries.md`、`status.md` 和本节。按本阶段约定未创建提交或推送。

- 阶段47实现点质量单元 `MASS` 与 `*MASS`：新增 `include/mass.h`、`src/elements/mass.c`（`ccx_mass_local_mass` 对角质量、`ccx_mass_gravity_load`、`ccx_mass_centrifugal_load`）并加入 `Makefile`；`include/element_types.h`/`src/elements/element_types.c` 新增 `CCX_ELEMENT_MASS`/`CCX_CATEGORY_MASS` 与 `MASS` 类型表项（1 节点、3 平移自由度、0 积分点、0 载荷面）；`include/model.h`/`src/model/model.c` 保存 `mass_defined`/`mass_value`，`src/model/model_section.c` 新增 `ccx_model_set_mass`（先校验后写入）；`src/input/input_internal.h`/`src/input/input_section.c`/`src/input/input.c` 新增 `BLOCK_MASS`、`handle_mass`/`parse_mass_data`、关键字/数据分派、块结束与缺少 `*MASS` 校验，`*SOLID SECTION` 等误用明确拒绝；`src/model/model_load.c` 允许 MASS 的 GRAV/CENTRIF 且不要求密度/截面，`src/analysis/analysis.c` 新增 `mass_node_geometry_class` 并接入模型校验、离心轴限制与活动自由度掩码（仅 MASS 节点 3 平移、连接平面实体节点仅面内 2 平移；二维/轴对称非活跃载荷分量清零），`src/analysis/analysis_static.c` 零刚度与 GRAV/CENTRIF 载荷装配、温度/结果跳过，`src/analysis/analysis_eigen.c` 质量对角项按既有自由方程/MPC 展开装配，`src/analysis/analysis_results.c` 跳过 MASS 结果，`src/analysis/dynamics_system.c` 接入隐式一致质量与显式集中质量及 GRAV/CENTRIF 载荷，`src/analysis/nlgeom.c` 明确拒绝非线性静力 MASS，`src/model/model_rigid.c` 将 MASS 节点按平移自由度处理，`src/output/output_frd.c` 跳过 MASS 几何单元；轴对称 MASS 使用全周 `2*pi*r` 约定，质量值直接使用（不与旧程序 2 度楔形 `/180` 混用）。官方 `tests/run_official_solids.sh` 新增 `mass1`/`mass3`（`compare_solid_examples.py` 为 mass3 增加 CAX8R 轴对称容差，未改既有容差/逻辑），`tests/run_official_eigen.sh` 新增 `mass2`（`compare_stage4_examples.py` 增加十阶特征值分支）；官方算例 23→26 个、脚本实际 PASS 比较 46→50 项（新增 4 项），实测 mass1 位移误差约 `9.0e-15`、mass2 特征值最大相对差约 `1.5e-7`、mass3 位移最大绝对差约 `8.1e-8`/主分量相对差约 `5.8e-5`/小分量约 `5.4e-3`，平均应力最大绝对差约 `7.2e-3`/最大相对差约 `3.1e-4`。`tests/test_core.c` 新增 `test_mass_parser`、`tests/test_solids.c` 新增 `test_mass_solid_input`、`tests/test_structures.c` 新增 `test_mass_static_overall`、`tests/test_eigen.c` 新增 `test_mass_eigen`、`tests/test_dynamics.c` 新增 `test_mass_dynamics`；自建断言实际合计 36012 项（`test_core` 547、`test_solids` 5802、`test_structures` 11693、`test_eigen` 1698、`test_nlgeom` 6351、`test_material` 6042、`test_contact` 493、`test_dynamics` 797、`test_beam_section` 78、`test_hyperelastic` 2511）；阶段9集成检查 4 组通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过；更新 `records/features.md`、`keywords.md`、`tests.md`、`physics.md`、`limitations.md`、`numeric_libraries.md`、`status.md`、`layout.md` 和本节。按本阶段约定未创建提交或推送。

- 阶段48实现三维实体各向异性/正交各向异性线弹性与官方 `aniso` 自动比较：`include/model.h` 新增 `CcxElasticType` 和 `CcxMaterial.elastic_type/elastic_matrix[36]`，`src/model/model_material.c` 新增 `ccx_model_set_elastic_anisotropic`（21 常数，按旧程序顺序 `D1111,D1122,D2222,D1133,D2233,D3333,D1112,D2212,D3312,D1212,D1113,D2213,D3313,D1213,D1313,D1123,D2223,D3323,D1223,D1323,D2323` 映射到 6x6 Voigt 矩阵）和 `ccx_model_set_elastic_orthotropic`（9 常数 `D1111,D1122,D2222,D1133,D2233,D3333,D1212,D1313,D2323`），`src/materials/material.c` 新增 `ccx_material_is_anisotropic_elastic` 和 `ccx_elastic_matrix_validate`（6x6 有限/对称/Cholesky 正定校验），`src/input/input_material.c`/`input_internal.h`/`input.c` 扩展 `*ELASTIC` 解析（`TYPE=ANISOTROPIC/ANISO` 与 `TYPE=ORTHO/ORTHOTROPIC`，单行/多行累计，字段不足/多余/温度列错误，`ENGINEERING CONSTANTS` 明确未支持）和解析末材料/温度/初始温度/接触绑定/非三维实体校验；各向异性材料与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`/`*HYPERFOAM`/`*EXPANSION` 组合及重复定义在解析/模型接口明确拒绝。`src/elements/solid_geometry.c` 的 `solid_material_matrix` 拒绝二维/轴对称各向异性，`solid_hourglass_shear_modulus` 对各向异性取 `(D1212+D1313+D2323)/3` 等效剪切模量；全部三维实体 `C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R` 的刚度、积分点应力/应变、反力、质量/重力/离心及线性静力/预载/模态/屈曲/隐式显式动力均使用同一 D 矩阵，各向同性退化与既有 `E,ν` 路径一致；`src/analysis/analysis.c`/`nlgeom.c` 拒绝各向异性与温度/接触绑定/非三维实体/几何或材料非线性静力组合，热应变路径拒绝非零温差。官方 `tests/run_official_solids.sh` 加入 `aniso`，复用 `tests/compare_solid_examples.py` 的 `.dat` 位移和单元平均应力比较（默认紧容差，未改既有容差/逻辑），输出值与 `aniso.dat.ref` 逐值一致（解析最大差为 0）；官方算例 26→27 个、脚本实际 PASS 比较 50→52 项。`tests/test_core.c` 新增 `test_anisotropic_elastic_parser`、`tests/test_solids.c` 新增 `test_anisotropic_elastic_elements`/`test_anisotropic_element_results`/`test_anisotropic_solid_loads_and_rejections`/`test_anisotropic_static_inputs`、`tests/test_material.c` 新增 `test_anisotropic_elastic_materials`、`tests/test_eigen.c` 新增 `test_anisotropic_eigen`、`tests/test_dynamics.c` 新增 `test_anisotropic_dynamics`；自建断言实际合计 36380 项（`test_core` 642、`test_solids` 6000、`test_structures` 11693、`test_eigen` 1720、`test_nlgeom` 6351、`test_material` 6082、`test_contact` 493、`test_dynamics` 810、`test_beam_section` 78、`test_hyperelastic` 2511），相对阶段47 增加 368 项；阶段9集成检查 4 组通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过；更新 `records/features.md`、`keywords.md`、`tests.md`、`physics.md`、`limitations.md`、`numeric_libraries.md`、`status.md`、`layout.md` 和本节。按本阶段约定未创建提交或推送。


- 阶段49实现矩形材料方向 `*ORIENTATION` 与各向异性/正交各向异性温度数据，并加入官方 `beampo1/2/3` 自动比较：`include/model.h` 新增 `CcxOrientation`/`CcxModel.orientations`、`CcxElasticMatrixPoint`/`CcxMaterial.elastic_matrix_points`、`CcxSection.orientation_index` 与相关接口；新增 `src/model/model_elastic.c`（331 行）保存各向异性/正交矩阵展开、正定校验与温度数据点设置，加入 `Makefile`；`src/model/model_section.c` 新增 `ccx_model_add_orientation`（矩形六数按旧程序 `transformatrix` 归一化/正交化、可选 Rodrigues 旋转、重复/退化/非法 SYSTEM 报错）与 `ccx_model_add_section_oriented`（方向索引仅三维实体、未定义方向/非实体/梁壳拒绝）；`src/input/input_section.c` 新增 `handle_orientation`/`parse_orientation_data`，`*SOLID SECTION` 支持 `ORIENTATION=名称`；`src/input/input_material.c` 的 `*ELASTIC,TYPE=ANISOTROPIC/ORTHO/ORTHOTROPIC` 支持每组常数末尾温度列与多温度点（旧格式 ORTHO 8+1、ANISO 8+8+5），温度严格递增、常值/温度混用与类型混用拒绝，插值后矩阵仍校验对称正定；`src/materials/material.c` 新增 `ccx_elastic_matrix_rotate`（四阶张量 `C_global=A^4 C_local`、对称化/正定校验）与 `ccx_material_elastic_matrix_temperature`（分段线性插值、端点截断），并让 `ccx_material_resolve_temperature` 更新解析副本矩阵；`include/element.h`/`src/elements/solid_geometry.c` 新增几何方向并应用于三维实体矩阵与 C3D8R 沙漏，`src/analysis/analysis.c` 的 `build_solid_geometry` 和 `dynamics_system.c` 的 `dyn_build_solid_geometry` 从截面方向设置几何；各向异性非零初始温度允许用于矩阵求值，`*TEMPERATURE`、`*EXPANSION`、塑性/蠕变/超弹性/泡沫、接触绑定、NLGEOM、二维/轴对称、梁壳/桁架、`ENGINEERING CONSTANTS`、圆柱/其他 SYSTEM、分布方向等仍明确拒绝。`tests/run_official_solids.sh` 加入 `beampo1/2/3`；`tests/compare_solid_examples.py` 扩展解析局部应力行尾方向标签并从官方输入读取 `*ORIENTATION` 将局部参考应力旋转到整体坐标后比较（既有容差/逻辑不变），三算例各 2 项 PASS，官方算例 27→30 个、脚本实际 PASS 比较 52→58 项；实测 `beampo1` 位移最大绝对差约 `4.43e-14`、应力最大绝对差约 `1.25e-8`/显著分量最大相对差约 `6.17e-8`，`beampo2/3` 位移最大绝对差约 `4.68e-14`、应力（`beampo3` 旋转后）最大绝对/相对差为 0。`tests/test_core.c` 新增 `test_orientation_and_anisotropic_temperature_parser`、`tests/test_solids.c` 新增 `test_orientation_solid_elements`/`test_orientation_static_inputs`、`tests/test_material.c` 新增 `test_anisotropic_temperature_and_orientation`、`tests/test_eigen.c` 新增 `test_orientation_anisotropic_eigen`、`tests/test_dynamics.c` 新增 `test_orientation_anisotropic_dynamics`；自建断言实际合计 36380→36631 项（`test_core` 724、`test_solids` 6116、`test_structures` 11693、`test_eigen` 1730、`test_nlgeom` 6351、`test_material` 6119、`test_contact` 493、`test_dynamics` 816、`test_beam_section` 78、`test_hyperelastic` 2511）；阶段9集成检查 4 组通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过；更新 `records/features.md`、`keywords.md`、`tests.md`、`physics.md`、`limitations.md`、`numeric_libraries.md`、`status.md`、`layout.md` 和本节。按本阶段约定未创建提交或推送。
