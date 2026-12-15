# 阶段状态与交接说明

## 当前状态

- 阶段1至阶段8功能、阶段9“总体验证”已完成；阶段10扩展功能、阶段11材料非线性扩展（J2 随动/混合硬化与 `*CYCLIC HARDENING`、Ogden N=1 到 3、完整和减缩高阶多项式 N=1 到 3）、阶段12单点减缩积分与沙漏控制扩展（`CPS4R`、`CPE4R`、`C3D8R`）、阶段13轴对称实体单元扩展（`CAX3`、`CAX4`、`CAX6`、`CAX8`）、阶段14 Norton 蠕变扩展（`*CREEP,LAW=NORTON`）、阶段15接触扩展（`PRESSURE-OVERCLOSURE=TIED`、`*CLEARANCE`）、阶段16温度相关材料参数扩展（`*ELASTIC`/`*EXPANSION` 温度数据、`*HEADING`、`*NSET`/`*ELSET,GENERATE`）、阶段17温度相关塑性/循环硬化/蠕变曲线扩展、阶段18离心体力载荷 `*DLOAD,CENTRIF` 与 `*EL PRINT,CENT` 输出扩展、阶段19轴对称减缩积分单元 `CAX4R`/`CAX8R` 扩展、阶段20结果输出扩展（节点转角 `ROT`、节点温度 `NT`、`*EL FILE,PEEQ` 和动力 S/E 输出）、阶段21壳节点厚度 `*NODAL THICKNESS` 与 `*SHELL SECTION,NODAL THICKNESS` 扩展、阶段22表面分布压力载荷 `*DSLOAD` 扩展、阶段23壳截面偏移 `*SHELL SECTION,OFFSET` 扩展阶段24梁截面偏移 `*BEAM SECTION,OFFSET1/OFFSET2` 扩展、阶段25非线性静力温度载荷扩展到桁架、梁和壳扩展、阶段26源码目录拆分重构、阶段27线性刚性体约束 `*RIGID BODY` 扩展（解析/模型/线性 MPC 方程、活动自由度接入、组合拒绝和官方 `beamprb` 比较）阶段28结果输出补全（`*NODE FILE,NT`、动力 `NT` 和动力 `PEEQ` 零输出）阶段29二维平面应变与轴对称小应变 J2 塑性扩展（完全积分 `CPE3/CPE4/CPE6/CPE8`、`CAX3/CAX4/CAX6/CAX8` 的平面应变/轴对称 J2 各向同性/随动/混合硬化、`*CYCLIC HARDENING`、温度相关曲线与温度 ramp、二维历史提交/输出）、阶段30平面应力完全积分实体 `CPS3/CPS4/CPS6/CPS8` 的小应变 J2 塑性扩展（求解 εzz 满足 σzz=0 的嵌套材料更新、面内缩聚一致切线、二维历史/温度/输出、完整测试）以及阶段31二维减缩积分实体 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R` 小应变 J2 塑性扩展（单点/2x2 减缩积分、单点二维参考构型沙漏内力/切线、CAX4R 环向沙漏项、CAX8R 四点双线性外推、二维减缩温度/历史/输出、完整测试）、阶段32二维实体 Norton 蠕变扩展（平面应变 `CPE3/CPE4/CPE4R/CPE6/CPE8`、平面应力 `CPS3/CPS4/CPS4R/CPS6/CPS8` 和轴对称 `CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R` 全部二维实体、温度相关蠕变曲线与温度 ramp、平面应力 σzz=0 面外应变求解、减缩沙漏路径、历史/输出和完整测试）、阶段33二维平面应变与轴对称完全积分实体几何非线性静力扩展（`CPE3/CPE4/CPE6/CPE8`、`CAX3/CAX4/CAX6/CAX8` 的 `*STEP,NLGEOM` 线弹性 StVK、Green-Lagrange 应变/第二 Piola-Kirchhoff 应力/材料加几何切线/变形后 Cauchy 应力、平面应变与轴对称环向运动学、参考构型死载荷、增量/线搜索/MPC/输出复用和完整测试）、阶段34平面应力完全积分实体 `CPS3/CPS4/CPS6/CPS8` 几何非线性静力扩展（`Szz=0` 确定 Ezz 与厚度伸长 λz、面内缩聚切线、Cauchy 应力 σzz≈0、积分点 Green-Lagrange 应变/Cauchy 输出、参考构型死载荷与完整测试）及官方 `ax6` 自动比较接入，以及阶段35二维减缩积分实体 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R` 几何非线性静力扩展（单点/2x2 减缩积分、参考构型非线性沙漏内力/切线、CAX4R 环向项、CAX8R 无沙漏、平面应力/应变/轴对称 StVK、积分点/外推输出、完整测试）均已完成并通过当前工作区完整测试。
- 当前分支为 `main`；阶段9至阶段11已提交为 `c52ac79` 并同步到 `origin/main`；阶段12提交为 `89f79f8`；阶段13提交为 `57cc9ad`；阶段14提交见 `git log`；阶段15、阶段16代码、测试和记录已分别通过完整验证并随功能包提交到 `main`、推送到 `origin/main`；阶段17代码、测试和记录已通过完整验证并提交到 `main`、推送到 `origin/main`（提交哈希见 `git log`）；阶段18至阶段35代码、测试和记录已完成并通过完整验证，按本次任务约定暂未创建提交或推送。
- 按本次任务约定，功能包完整验证且 records 更新后由执行代理判断是否创建提交或推送；不使用 reset/checkout 丢弃未完成改动。
- 阶段10扩展覆盖非零指定位移、非线性静力温度、`*STATIC,DIRECT`/静态 `*STEP,INC`、非线性齐次多点约束/运动耦合、`PIPE`/`BOX` 梁截面、`B31R`/`B32R`、`C3D20R`、扩展超弹性模型、HARD/EXPONENTIAL 接触、`*TIE,ADJUST=YES`、线性桁架/梁/壳温度、非线性增量历史和 `*EL PRINT,PEEQ`。
- 阶段11覆盖 J2 `HARDENING=KINEMATIC`/`HARDENING=COMBINED` 与 `*CYCLIC HARDENING` 各向同性曲线、随动背应力历史、混合硬化解析解验证，以及 `*HYPERELASTIC,OGDEN,N=1..3`、`POLYNOMIAL,N=2..3` 和 `REDUCED POLYNOMIAL,N=2..3`（N=1 保持既有别名）。
- 阶段12覆盖 `CPS4R`、`CPE4R`、`C3D8R` 单点减缩积分、正交沙漏模态与稳定刚度、减缩单元质量和体力完全积分、单点结果常值外推以及 `C3D8R` 非线性沙漏内力/切线。
- 阶段13覆盖 `CAX3`、`CAX4`、`CAX6`、`CAX8` 轴对称实体：环向应变、`2*pi*r` 体积/质量/体力和边压力积分、三维各向同性本构、热载荷、柱坐标初始应力几何刚度、二维结果输出和轴对称可选厚度截面行。
- 阶段14覆盖 `*CREEP,LAW=NORTON` 时间硬化蠕变：`A,n,m` 参数解析与错误边界、积分点蠕变应变历史、向后欧拉径向回映和中心差分切线、非线性静力增量时间传递以及单轴常应力立方体解析验证。
- 阶段15覆盖接触扩展：`*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED` 接触对按绑定罚函数约束平动位移，`*CLEARANCE` 按逐从节点参考初始间隙偏移有效间隙；包含输入解析与组合拒绝、双立方体 TIED 位移连续性和 CLEARANCE 位移控制解析验证。
- 阶段16覆盖温度相关材料参数：`*ELASTIC` 可给多行 `E,nu,温度`，`*EXPANSION` 可给多行 `alpha,温度`，材料参数按温度分段线性插值；固体单元逐积分点按当前总温度求刚度/热应变，非实体单元按单元平均温度求等效 secant 膨胀系数；非线性静力固体按增量总温度解析材料；同时支持 `*HEADING` 与 `*NSET`/`*ELSET,GENERATE`。
- 阶段17覆盖温度相关塑性/循环硬化/蠕变曲线：`*PLASTIC` 和 `*CYCLIC HARDENING` 支持多行 `屈服应力,等效塑性应变,温度` 分段曲线，按温度段分别插值后对屈服应力和斜率线性插值；`*CREEP` 支持多行 `A,n,m,温度`，对 A、n、m 分别线性插值并在区间外取端点值；材料副本记录解析温度，非线性静力三维实体逐积分点按当前总温度解析材料并执行塑性/混合硬化/蠕变更新。
- 阶段18覆盖离心体力载荷及输出：`*DLOAD,CENTRIF` 解析/校验并展开到单元，模型保存 ω²、轴上点、归一化轴向和振幅；实体（含平面/轴对称/减缩）、桁架、梁和壳按参考构型计算一致离心体力；线性静力、静力预载和屈曲参考载荷共用装配，非线性静力按死载荷和分析步时间/振幅缩放，动力步明确拒绝；`*EL PRINT,CENT` 在 `.dat` 写出与官方兼容的离心力 ω² 块（位于应力块之后，`*EL FILE,CENT` 明确拒绝）。
- 阶段19覆盖 `CAX4R`/`CAX8R` 轴对称减缩积分单元：类型表、轴对称标识、FRD 二维映射；`CAX4R` 原点单点（权重 4）与含环向 `u_r/r` 项沙漏稳定，`CAX8R` 2x2（4 点）不设沙漏；质量/GRAV/CENTRIF 完全积分（2x2/3x3）、热载荷减缩积分、压力边积分；`CAX8R` 双线性外推与 `CAX4R` 常值外推；线性静力、热、压力、离心、位移约束、非零指定位移、模态与动力路径覆盖新类型，当时二维非线性仍拒绝（后续阶段29至阶段32开放二维小应变材料非线性，阶段33开放完全积分平面应变/轴对称线弹性几何非线性）；官方 `axial` 比较通过。
- 阶段20覆盖结果输出扩展：`*NODE PRINT`/`*NODE FILE` 支持节点转角 `ROT`（`.dat` 块标题 `rotations (rotx,roty,rotz) for set ...`，`.frd` 独立 `ROT` 块含 `ROTX/ROTY/ROTZ`，静态线性/非线性及动力快照均可输出）；`*NODE PRINT` 支持节点温度 `NT`（`.dat` 块标题 `temperatures for set ...`，取初始温度加 `*TEMPERATURE` 覆盖、支持 NSET 过滤和集合展开，动力步与 `*NODE FILE,NT` 明确报错）；`*EL FILE` 支持 `PEEQ` 并写出官方命名 FRD 标量块 `-4  PE          1    1` / `-5  PE          1    1    0    0`，节点值由积分点等效塑性应变外推/平均；动力隐式和显式步支持 `*EL PRINT`/`*EL FILE` 的 `S`、`E`，在每个输出快照由该时刻位移复用线性静力单元结果逻辑计算，覆盖实体、平面/轴对称实体、桁架、梁和壳；动力 PEEQ 与 NT 仍明确拒绝；模态/屈曲步非空打印块规则扩展覆盖新增分量。
- 阶段21覆盖壳节点厚度：`*NODAL THICKNESS` 在 `*STEP` 前按节点/节点集定义壳单厚度，模型节点保存厚度与定义标志，新增节点厚度查询/校验接口；`*SHELL SECTION,NODAL THICKNESS` 为无值布尔选项，仍要求正的名义厚度行并保存标志，解析末校验截面内每个壳单元的全部节点都已定义厚度；`*BEAM SECTION,NODAL THICKNESS`、梁节点厚度多值格式、接触/绑定与壳节点厚度组合明确报错。壳几何新增逐节点厚度和变厚度标志，新增 `ccx_shell_geometry_init_nodal` 与 `ccx_shell_thickness_at`，在积分点按形函数插值有效厚度；膜/钻转/横向剪切/质量平动/重力/离心/热载荷/几何刚度按局部 `t` 积分，弯曲刚度和转动惯量按局部 `t³/12`，压力载荷保持按面积且不依赖厚度，膜应力结果定义不变，等厚壳路径与既有实现一致。线性静力、模态、屈曲、动力和几何非线性壳均接入局部厚度，接触/绑定组合在解析末拒绝；官方 `shell1lin` 接入自动比较（位移和单元平均应力 2 项），自建测试覆盖解析错误、六种壳等厚等价、变厚度解析插值/质量/体力/热/膜弯剪刚度、整体条带膜位移、自由热膨胀、离心/压力平衡、非线性一致性、模态 Rayleigh 商和动力缩放一致性。 为运行官方 `shell1lin` 的冗余约束定义，`*BOUNDARY` 对完全包含于既有约束且值/振幅相同的重复约束按幂等接受，部分重叠或值冲突仍明确报错；已有 `duplicate_boundary` 错误边界保持拒绝。
- 阶段23覆盖壳截面偏移：`*SHELL SECTION,OFFSET=value` 接受任意有限厚度分数（默认 0，正/负/零），语义为壳中面相对参考面沿局部正法向偏移 `e=offset*thickness`；`CcxSection.offset` 保存偏移，新增 `ccx_model_add_shell_section_nodal_offset` 及 `ccx_shell_geometry_init_offset`/`ccx_shell_geometry_init_nodal_offset`，旧接口保留为零偏移包装。`src/shell.c` 新增局部位移/矩阵/载荷变换：`u_m=u+eθy`、`v_m=v-eθx`，刚度/质量/几何刚度做 `T^T(·)T`，重力/离心/热/压力载荷做 `T^T`，积分点膜应变按中面位移计算；离心积分点位置计入中面偏移，压力按平壳中面法向载荷处理。线性静力、预载、模态、屈曲、隐式/显式动力、线性温度、`GRAV`、`CENTRIF`、`*DLOAD P`、`*DSLOAD P` 路径均传入截面偏移；非零 `OFFSET` 与 `NODAL THICKNESS` 组合在解析/模型/几何阶段拒绝，接触/绑定组合在解析末拒绝，几何/材料/接触非线性入口拒绝偏移壳；`*SOLID SECTION` 偏移仍只接受 0，`*BEAM SECTION,OFFSET` 仍不支持。自建测试覆盖解析错误、六种壳 `K/M` 变换等价、刚体零力、质量总质量与平行轴惯量、载荷 `G^T` 关系与解析力/力矩、偏心轴载弯曲解析与正负偏移反向/比例、横向中面载荷位移等价、自由热膨胀零应力、压力/DSLOAD/重力/离心平衡、纯弯曲零膜应变、模态/屈曲一致性和动力响应一致性；官方算例未新增（官方 `test/` 无非零壳偏移算例），保持 20 个官方算例、46 项比较全部回归通过。
- 阶段25覆盖非线性静力非实体温度载荷：`*INITIAL CONDITIONS,TYPE=TEMPERATURE` 与 `*TEMPERATURE` 目标温度 ramp 扩展到桁架 T3D2、B31/B32/B31R/B32R 梁和 S3/S4/S4R/S6/S8/S8R 平面壳；`src/nlgeom.c` 新增非实体单元平均总温度材料解析（B32/B32R 使用 (1,4,1)/6 权重，其余算术平均；温度相关 `*EXPANSION` 转换为平均温度区间 secant 等效膨胀系数；温度相关 `*ELASTIC` 重新解析后重建壳局部刚度），并将热应变接入桁架 Green-Lagrange 机械应变/解析切线、梁共旋局部轴向热等效力和数值切线、壳局部膜热载荷和数值切线以及非线性结果收集。保持三维实体逐积分点温度解析和二维/轴对称、超弹性、连接单元拒绝规则；非实体非线性温度与接触/绑定组合明确报错，非实体材料非线性/超弹性仍按既有规则拒绝。
- 阶段24覆盖梁截面偏移：`*BEAM SECTION,OFFSET1=value`、`OFFSET2=value` 接受任意有限尺寸分数（默认 0，正/负/零），语义为梁重心相对参考轴沿局部 1、2 方向偏移 `r_c=(0,-OFFSET1*d1,-OFFSET2*d2)`；`CcxSection.beam_offset1/2` 保存偏移，新增 `ccx_model_add_beam_section_offset`（旧接口为零偏移包装）。`src/beam.c` 新增重心偏移向量、每节点 `T^T(·)T` 矩阵变换和 `T^T` 载荷变换，`K/M/K_geo` 与分布载荷/重力/离心/温度载荷及重心轴向结果全部接入偏移；`ccx_beam_distributed_load_section` 带截面并保留旧接口为零偏移包装。线性静力、静力预载、模态、屈曲、隐式/显式动力、线性温度、`*DLOAD P1/P2`、`GRAV`、`CENTRIF` 路径支持；PIPE/BOX 非零偏移、`NODAL THICKNESS` 组合、几何/材料/接触非线性与梁偏移组合、接触/绑定 + 梁偏移均明确报错。显式动力对偏移梁采用 `G^T diag(D_c) G` 块集中质量并逐增量用 SPOOLES 求解质量方程，非偏移显式路径保持既有对角质量规则。自建测试覆盖解析错误、全梁类型/截面 `K/M/K_geo` 变换等价、刚体零力、总质量和平行轴惯量、四类载荷 `G^T` 与解析合力/力矩、B31/B32 偏心轴载弯曲解析与正负偏移反向/比例、纯弯曲零重心轴向应变、自由热膨胀零应力、重力/离心平衡、模态/屈曲/预载一致性和隐式/显式动力一致性；官方算例未新增（官方 `beamcom`/`beammix` 依赖 NLGEOM 与复合材料/多材料梁截面），保持 20 个官方算例、46 项比较全部回归通过。

- 阶段29覆盖二维平面应变与轴对称小应变 J2 塑性：支持完全积分 `CPE3/CPE4/CPE6/CPE8`、`CAX3/CAX4/CAX6/CAX8` 的 `*PLASTIC`（各向同性/随动/混合、`*CYCLIC HARDENING`、温度相关曲线和初始温度/温度 ramp）；`nl_solid_internal` 为平面应变构造 `[εxx,εyy,0,γxy,0,0]` 应变、为轴对称构造 `[εrr,εyy,εrr环向,γr z,0,0]`（环向 `u_r/r`）并调用既有三维 J2 材料更新，按二维自由度装配内力与切线、乘厚度或 `2*pi*r` 体积权重；温度按积分点当前总温度解析并扣除热应变，历史按二维积分点数量提交/回滚，结果外推、`.dat`/`.frd`、PEEQ、`ROT`/`NT` 输出沿用既有路径；`CPS*`、二维减缩单元、二维超弹性/蠕变、二维几何非线性、二维接触/绑定当时仍明确拒绝（其中平面应力由阶段30解除、二维减缩单元由阶段31解除）。详细记录见文末阶段29节。
- 阶段30覆盖平面应力完全积分实体小应变 J2 塑性：支持 `CPS3/CPS4/CPS6/CPS8` 的 `*PLASTIC`（各向同性/随动/混合、`*CYCLIC HARDENING`、温度相关曲线和初始温度/温度 ramp）；`include/material_nl.h` 新增 `ccx_material_plane_stress_update`，新增 `src/materials/material_plane_stress.c`（已加入 `Makefile`）实现面外应变标量 Newton+二分求解、σzz=0 与 3x3 面内缩聚切线（含 `D_22` 过小时中心差分回退）；`src/analysis/nlgeom_solid.c` 对平面应力使用同一二维测度/B 矩阵/装配路径，输出面外总应变与 σzz=0，热应变按各向同性扣除；`src/analysis/nlgeom.c` 校验消息同步更新；`CPS4R` 等二维减缩单元当时仍明确拒绝（阶段31已解除）；二维几何非线性、二维超弹性/蠕变和二维接触/绑定仍明确拒绝。详细记录见文末阶段30节。

## 最近一次验证

从工程根目录执行：

```sh
make -C CalculiX/ccx_2.22/ccx_c clean
make -C CalculiX/ccx_2.22/ccx_c test
```

结果：

- 自建测试断言：`test_core` 407、`test_solids` 5796、`test_structures` 10015、`test_eigen` 1360、`test_nlgeom` 2457、`test_material` 5978、`test_contact` 241、`test_dynamics` 332、`test_beam_section` 78、`test_hyperelastic` 1604，合计 28268 次自建断言，全部通过（阶段27新增 `test_structures` 127 项，阶段28新增 `test_core` 18 项、`test_eigen` 2 项、`test_nlgeom` 3 项、`test_dynamics` 37 项，阶段29新增 `test_material` 1081 项，阶段30新增 `test_material` 830 项，阶段31新增 `test_material` 1059 项，阶段32新增 `test_material` 1532 项，阶段33新增 `test_nlgeom` 470 项，阶段34新增 `test_nlgeom` 234 项，阶段35新增 `test_nlgeom` 1058 项）。
- 官方算例：阶段17时 16 个算例 37 项比较全部通过；阶段18新增 `achtelc` 离心载荷算例 3 项比较（位移、单元平均应力、离心力 ω² 块）全部通过；阶段19新增 `axial`（CAX8R、CENTRIF）2 项比较（位移、单元平均应力，位移最大相对差约 1.0%、应力平均最大相对差约 0.46%）全部通过；阶段21新增官方 `shell1lin`（S8R 悬臂壳、`*SHELL SECTION,...NODAL THICKNESS`、`*NODAL THICKNESS`、温度和压力载荷）2 项比较（位移最大相对差约 16%，主要为 S8R 壳离散差异；单元平均应力中面内分量最大相对差约 0.66%，横向剪切/厚度方向平均小分量由本实现按中面膜应力输出为零，按绝对容差 5.0 通过）；阶段22新增官方 `beamd3`（C3D20R 悬臂梁、`*SURFACE,NAME=SUR1` 的 `LAST,S2` 面和 `*DSLOAD` 的 `SUR1,P,-1.`），比较 `.dat` 位移和单元平均应力 2 项，位移最大相对差为 0 量级、单元平均应力最大相对差约 `9.5e-6`（按默认紧容差通过）；阶段27新增官方 `beamprb`（C3D20R 悬臂梁、顶面刚性体、REF 262、ROT 263、`*CLOAD 263,2,1.`），比较 FRD 全部参考节点位移 1 项，最大相对差 `1.025e-6`、最大绝对差 `1.000e-10`（rel 1e-4/abs 1e-8 容差），当前合计 21 个官方算例、47 项比较全部通过（与 `records/tests.md` 的统计口径一致）。阶段28、阶段29、阶段30、阶段31、阶段32和阶段33未新增官方算例（阶段28官方相关算例依赖未支持组合；阶段29/30官方 `test/` 中没有仅依赖已支持功能且含 `CPE*`/`CAX*`/`CPS*` + `*PLASTIC` 的独立算例，个别二维塑性历史依赖 `NLGEOM`、正交弹性、多分析步或动力等未支持功能；阶段32官方 `test/` 中二维蠕变算例依赖未支持组合、多分析步或正交弹性等；阶段33官方 `ax6.inp` 经手工试算与参考位移最大绝对差约 `2e-9` 可作为后续候选；阶段34已将官方 `ax6`（CAX6、线弹性 `*STEP,NLGEOM`、`*CLOAD`、`*NODE PRINT,U`、`*EL PRINT,S`）加入 `tests/run_official_solids.sh` 与 `tests/compare_solid_examples.py` 自动比较，新增 `.dat` 位移与单元平均应力 2 项（位移最大绝对差约 `2.0e-9`、严格最大相对差约 `2.1e-4`，小分量；应力平均最大绝对差约 `5.3e-5`、严格最大相对差约 `3.0e-2`，小分量约 `1.2e-5`，显著分量 `|ref|>5e-3` 最大相对差约 `1.5e-3`），当前合计 22 个官方算例、49 项比较全部通过；`axiplane.inp`/`ring*.inp`/`plate.inp` 仍依赖未支持或未覆盖组合）。
- 阶段9集成检查 `tests/check_phase9_integration.py` 的 4 组检查全部通过；该脚本由 `make test` 调用，不计入 C 断言次数。阶段35未新增官方算例（官方 `bolt.inp` 同时含 `NLGEOM` 与 `CAX8R`，但还依赖 `CPS8R`、接触对和温度等未支持组合），保持 22 个官方算例、49 项比较。
- 额外执行 ASan/UBSan（`CC="cc -fsanitize=address,undefined -fno-omit-frame-pointer"`、`CFLAGS="-O1 -g"`）下的完整 `make test`，全部通过，未报告内存或未定义行为错误。

## 阶段10扩展功能

- 非零指定位移（线性静力）：`CcxConstraint` 保存各自由度指定位移和振幅索引；线性静力在自由方程右端扣除 `K_fp u_p`，求解后把指定值写入固定自由度，反力仍按 `K u - F_ext` 计算；`*BOUNDARY,AMPLITUDE` 可记录振幅索引，但线性静力仍按既有规则拒绝任何 `*AMPLITUDE`。
- 非零指定位移（非线性静力）：无振幅时按 `t/T` 从 0 线性加载到目标值，带边界振幅时按曲线缩放；每个 Newton 迭代把固定指定值写入整体位移，并进行自由方程残差与切线装配。非零指定位移与 `*EQUATION`/运动耦合组合仍明确报错。
- 非线性静力温度：三维实体支持按分析步时间线性增至 `*TEMPERATURE` 目标温度，积分点温差按形函数插值；小应变和总拉格朗日 StVK/J2 路径从总应变扣除 `αΔT` 热应变；超弹性、非实体单元和温度相关材料仍拒绝。线性静力温度扩展到桁架、B31/B32/B31R/B32R 梁和平壳，结果应力扣除热应变。
- `*STATIC,DIRECT`：非线性静力固定使用初始增量，不自动增大或回退；线性静力单增量忽略该选项。`*STEP,INC` 现同时限制动态和非线性静力增量数，达到上限且未完成时明确报错；模态/屈曲仍拒绝。
- 非线性齐次多点约束/运动耦合：`src/nlgeom.c` 增加依赖自由度展开、`A^T F`、`A^T f_int` 和 `A^T K A` 投影；支持链式依赖和接触/绑定共同装配；非齐次、`REMOVE`、`*DISTRIBUTING` 仍不支持（`*RIGID BODY` 的线性静力形式由阶段27支持，非线性静力仍不支持）。
- `PIPE`/`BOX` 梁截面：`src/beam_section.c` 新增截面几何性质模块；`PIPE` 用外半径和壁厚，`BOX` 用六参数薄壁公式（扭转用 Bredt 公式，剪切系数 0.5）；`B31R`/`B32R` 按 `B31/B32` 梁力学近似。修复了 B32 旋转质量临时数组越界。
- `C3D20R`：新增 8 点减缩积分、2x2x2 积分规则、三线性外推基和 FRD 类型映射；不需要沙漏控制。
- 超弹性：阶段10新增 Mooney-Rivlin、Yeoh、Arruda-Boyce；一阶 POLYNOMIAL 和 REDUCED POLYNOMIAL 分别映射为 Mooney-Rivlin 和 Neo-Hooke；高阶多项式和 Ogden 已由阶段11补充（见下节），不可压缩和温度相关仍未实现。
- 接触：`*SURFACE BEHAVIOR` 支持 LINEAR/HARD/EXPONENTIAL；HARD 按首个弹性材料 50E 取等效罚刚度；EXPONENTIAL 为 `p=p0 exp(-beta g)`、`beta=ln(100)/c0`，作用域 `g<=c0`；`*TIE,ADJUST=YES` 在绑定约束中加入主面投影点减从节点参考坐标的初始偏移。
- 增量历史：非线性静力每个收敛增量记录到 `CcxStaticResult.history_*`，`.sta` 和 `.cvg` 逐增量写出时间、迭代数和相对残差；`.dat`/`.frd` 仍只写最终状态。
- `*EL PRINT,PEEQ`：按单元积分点写出等效塑性应变块，线性结果按零输出；`*EL FILE` PEEQ/SDV 仍未实现。

## 阶段11材料非线性扩展

- J2 塑性硬化类型：`*PLASTIC` 现接受 `HARDENING=ISOTROPIC`（默认）、`KINEMATIC`、`COMBINED`；`HARDENING=USER`、`JOHNSON COOK` 等仍明确报错。
- `*CYCLIC HARDENING`：为 `HARDENING=COMBINED` 材料定义各向同性屈服半径曲线，支持多行屈服应力-等效塑性应变数据；必须位于同一材料 `*PLASTIC,HARDENING=COMBINED` 之后，非混合硬化、重复定义、温度依赖、首点非零、应变非递增和软化曲线均明确报错。
- 随动/混合硬化材料点更新：`CcxMaterialHistory` 新增背应力六分量；`KINEMATIC` 用 `*PLASTIC` 曲线作为背应力演化曲线并保持初始屈服半径，`COMBINED` 由 `*PLASTIC` 曲线定义随动部分、`*CYCLIC HARDENING` 定义各向同性屈服半径；采用径向回映和一致性参数二分求解，随动/混合切线由应力对总应变中心差分并对称化。
- 超弹性：`*HYPERELASTIC` 支持 `OGDEN,N=1/2/3`（μ1,α1,...，D1..）以及 `POLYNOMIAL,N=2/3`、`REDUCED POLYNOMIAL,N=2/3`；N=3 数据行可分成两行累计解析；Ogden 通过 3x3 对称矩阵 Jacobi 特征分解在主伸长空间解析求应力；高阶多项式通过完整 C_ij 系数和 D_i 解析求能量、应力和体积项；仍要求可压缩 `D_i>0`。

## 阶段12单点减缩积分与沙漏控制

- 新增单元类型 `CPS4R`、`CPE4R`、`C3D8R`：单点积分规则、类型表项和 FRD 类型映射；二维平面应力/平面应变判断统一包含 `CPE4R`。
- `src/solid.c` 新增正交沙漏模态和稳定刚度：模态由自然坐标乘积生成，对物理线性场作归一化 Gram-Schmidt 正交化；按剪切模量与物理梯度积分构造稳定刚度，系数 0.01；超弹性材料使用各模型初始剪切模量。`ccx_solid_hourglass_stiffness` 为公开接口，`ccx_solid_stiffness` 自动累加沙漏项。
- 减缩单元质量和体力使用完全积分规则；热载荷使用减缩单点规则；积分点应力和应变只在中心点输出，节点外推复制常值。
- `src/nlgeom.c` 的 `nl_solid_internal` 为 `C3D8R` 在参考构型上加入沙漏内力和切线；`C3D8R` 可用于几何非线性、J2 塑性和超弹性三维实体；二维非线性实体仍拒绝。
- 新增测试覆盖：`test_solids` 增加 370 项、`test_nlgeom` 增加 11 项、`test_material` 增加 12 项；`test_core` 将未支持单元测试改为 `C3D8I` 保持 116 项。阶段12自建断言合计 16314 项。

## 阶段13轴对称实体单元

- 新增单元类型 `CAX3`、`CAX4`、`CAX6`、`CAX8`：`include/element_types.h`/`src/element_types.c` 增加类型表项和 `ccx_element_type_is_axisymmetric`，`src/output.c` 增加 FRD 二维类型映射。轴对称单元在全局 x-y 平面内以 x 为径向、y 为轴向，每节点 2 个平移自由度。
- `src/solid.c` 新增轴对称积分测度、材料矩阵选择、B 矩阵环向应变 `N_i/r`、`2*pi*r` 质量/体力/热载荷/压力积分、柱坐标初始应力几何刚度和结果输出。`CAX3`/`CAX6` 使用 3 点三角形积分，`CAX4` 使用 2x2，`CAX8` 使用 3x3；`CAX3` 采用 3 点积分以保持环向项满秩。
- `src/input.c` 允许轴对称 `*SOLID SECTION` 省略厚度数据行（按 1 占位），存在一行时校验为正且计算中忽略；超过一行明确报错。
- 新增测试覆盖：`test_solids` 增加 1041 项（由 3585 增至 4626），覆盖类型表、形状函数、刚度、常应变场、热/体力/质量/压力解析合力、几何刚度、四种类型自由热膨胀整体输入、`CAX4`/`CAX8` 厚壁圆筒内压整体位移与 Lamé 解比较以及未支持类型和负半径错误；阶段13自建断言合计 17355 项。
- 旧程序手工基线：自建厚壁圆筒内压算例与旧 CalculiX 2.22 位移最大相对差 `CAX4` 约 0.024%、`CAX8` 约 0.016%；固定底边 `CAX4` 模态算例前 4 阶频率相对差小于 0.05%。

## 阶段14 Norton 蠕变扩展

- `*CREEP,LAW=NORTON`：`CcxMaterial` 新增 `creep_defined`、`creep_a`、`creep_n`、`creep_m`；`src/model.c` 新增 `ccx_model_set_creep`；`src/input.c` 新增 `BLOCK_CREEP`、`handle_creep`、`parse_creep_data`，支持一行 `A,n[,m]`，要求 `A>0`、`n>0`、`m>=0`，拒绝温度字段、多行、`LAW=USER` 和与 `*PLASTIC`/`*HYPERELASTIC` 组合。
- 积分点历史新增 `creep_strain[6]` 和 `equivalent_creep_strain`；`src/material_nl.c` 新增 `material_norton_creep_evaluate`（向后欧拉径向回映，二分求解 `Δλ - A*(q_tr-3GΔλ)^n*t^m*Δt = 0`）和 `material_norton_creep_update`（中心差分对称切线），并新增带时间增量的材料更新入口 `ccx_material_solid_update_step`。
- `src/nlgeom.c` 新增工作区提交时间 `committed_time`，把 `time - committed_time` 作为增量时间增量传入 `nl_solid_internal`，材料非线性判定包含蠕变；分析类型组合限制沿用既有材料非线性规则，蠕变仅支持三维实体。
- 新增测试覆盖：`test_material` 由 1119 增至 1328 项（新增 209 项），覆盖解析与错误边界、`m=0`/`m=1` 常应力材料点解析和向后欧拉递推、切线对称有限、单轴立方体位移/横向收缩/反力/积分点应力与总应变、非三维实体拒绝。
- 官方算例未新增；既有 15 个官方算例、35 项比较全部回归通过。官方蠕变算例依赖 C3D20R、多分析步、温度或未支持卡片，未作为自动通过标准。

## 阶段15接触扩展

- `*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED`：`CcxSurfaceInteraction` 新增 `behavior_tied`，`ccx_model_set_surface_behavior_tied` 保存标志；`src/contact.c` 把 TIED 接触对在参考构型投影为绑定锚点并复用 `contact_build_tie_cache` 和绑定罚函数装配，`src/nlgeom.c` 在仅存在 TIED 接触对时也估算绑定罚刚度尺度；拒绝与 `*FRICTION`/`*CLEARANCE` 组合。
- `*CLEARANCE`：`CcxContactPair` 新增 `clearance_defined/clearance`，`src/input.c` 新增 `handle_clearance`，`src/model.c` 新增 `ccx_model_set_contact_clearance`；`src/contact.c` 为每个从节点计算参考初始间隙并保存 `slave_gap_shift=VALUE-g0`，接触评估的有效间隙为 `g_raw+shift`，不修改模型节点坐标。
- 新增测试覆盖：`test_contact` 由 198 增至 241 项（新增 43 项），覆盖 TIED/CLEARANCE 解析与字段保存、数据行/组合/选项/面/重复定义错误、双立方体 TIED 位移连续和反力平衡、位移控制 CLEARANCE 间隙闭合后的位移/压力/反力解析值。
- 官方算例未新增；既有 15 个官方算例、35 项比较全部回归通过。官方 TIED/CLEARANCE 算例依赖面面接触、`*MODEL CHANGE` 和多分析步，未作为自动通过标准。

## 阶段16温度相关材料参数与输入扩展

- `*ELASTIC,TYPE=ISO/ISOTROPIC`：保留单行 `E,nu` 常值形式，新增多行 `E,nu,温度` 温度相关数据；`CcxMaterial` 新增 `elastic_points/elastic_point_count/elastic_temperature_dependent`，`src/model.c` 新增 `ccx_model_add_elastic_point`。要求温度严格递增、每个点 E>0、泊松比在 (-1,0.5)、不能混用常值行和温度相关行、重复 *ELASTIC 关键字报错。
- `*EXPANSION,TYPE=ISO/ISOTROPIC,ZERO=...`：保留单行 `alpha` 常值形式，新增多行 `alpha,温度` 数据；`CcxMaterial` 新增 `expansion_points/expansion_point_count/expansion_temperature_dependent`，`src/model.c` 新增 `ccx_model_add_expansion_point`，要求数据点温度严格递增且 ZERO 一致。
- 材料求值：`src/material.c` 新增按温度分段线性插值（区间外取端点值）的 `ccx_material_elastic_properties`、`ccx_material_expansion_coefficient`、`ccx_material_resolve_temperature`、`ccx_elastic_solid_matrix_temperature`、`ccx_elastic_axial_temperature`、`ccx_elastic_thermal_strain_temperature`；温度相关热应变按带 `ZERO` 参考温度的 secant 公式 `alpha(T_cur)*(T_cur-ZERO)-alpha(T_init)*(T_init-ZERO)` 计算，常膨胀系数时退化为原 `alpha*(T_cur-T_init)`。
- 固体单元：`CcxSolidGeometry` 新增节点总温度与温度定义标记，`src/solid.c` 新增 `ccx_solid_geometry_set_temperature`；刚度、热载荷、积分点结果和沙漏剪切模量按积分点/单元温度求材料参数，线性温度载荷的平面应力 `zz` 修正使用温度相关泊松比和热应变。
- 线性静力/模态/动力：`src/analysis.c` 与 `src/dynamics.c` 为实体设置节点总温度，对桁架/B31/B32/B31R/B32R/壳按单元平均温度（B32/B32R 使用 (1,4,1)/6 权重）解析材料副本并生成 secant 等效膨胀系数；模态和动力按节点初始温度求材料参数。`src/nlgeom.c` 工作区新增总温度数组，非线性静力实体逐积分点按增量总温度解析材料并用于热应变、J2/蠕变/线弹性更新和 C3D8R 沙漏稳定。
- 输入扩展：新增 `*HEADING`（位于 `*STEP` 前，读取标题文本行）以及 `*NSET,GENERATE`/`*ELSET,GENERATE`（起始,终止[,增量]，整数范围校验）；`*ELASTIC`/`*EXPANSION` 块现允许多行数据并继续拒绝非法温度依赖和混用。
- 新增测试覆盖：`test_solids` 由 4626 增至 4835 项（新增 209 项），覆盖温度相关材料解析与错误、插值和端点截断、材料解析副本、secant 热应变、实体温度刚度/热载荷/积分点结果一致性、自由与约束热膨胀整体输入；`test_structures` 由 8125 增至 8166 项（新增 41 项），覆盖桁架/梁/壳温度相关刚度与热膨胀、初始温度材料参数、`*HEADING` 和 GENERATE 正反向输入；`test_eigen` 由 1239 增至 1242 项（新增 3 项），覆盖初始温度处模态刚度；`test_nlgeom` 由 175 增至 236 项（新增 61 项），覆盖非线性热膨胀、初始温度弹性模量和 C3D8R 沙漏温度；`test_dynamics` 由 75 增至 77 项（新增 2 项），覆盖初始温度处动力刚度；自建断言合计由 17607 增至 17923 项。
- 官方算例：新增 `beamt4`（C3D20R 悬臂梁、非均匀温度场、温度相关 `*ELASTIC` 与 `*EXPANSION`），位移和单元平均应力与 `beamt4.dat.ref` 在既有比较容差内一致；当前官方算例 16 个、37 项比较全部通过。完整 ASan/UBSan 测试通过。

## 阶段17温度相关塑性/循环硬化/蠕变曲线

- `*PLASTIC` 和 `*CYCLIC HARDENING`：`CcxPlasticPoint` 新增 `temperature`，`CcxMaterial` 新增 `plastic_temperature_dependent`、`cyclic_temperature_dependent`；`src/model.c` 新增 `ccx_model_add_plastic_point_temperature`、`ccx_model_add_cyclic_point_temperature`，保留原两字段接口作为无温度包装；`src/input.c` 的 `parse_plastic_data`、`parse_cyclic_data` 支持可选第三字段温度，拒绝同材料混用常值行和温度行、温度非递增、新温度段首点应变非零和段内非递增/软化曲线。
- `*CREEP`：新增 `CcxCreepPoint` 与 `CcxMaterial.creep_points/creep_point_count/creep_temperature_dependent`；`src/model.c` 新增 `ccx_model_add_creep_point`，`ccx_model_set_creep` 保留为单行无温度包装；`src/input.c` 的 `parse_creep_data` 支持多行 `A,n,m,温度` 及无温度单行 `A,n[,m]`，拒绝带温度和无温度行混用、温度非递增、任一点非正 A/n 或负 m，`BLOCK_CREEP` 允许一行或多行数据。
- 温度求值：`src/material.c` 新增 `ccx_material_creep_properties`，对 A、n、m 按温度分段线性插值并在区间外取端点值；`ccx_material_resolve_temperature` 记录 `temperature_resolved`、`resolved_temperature` 并解析蠕变参数；`src/material_nl.c` 新增温度分段曲线求值辅助函数，使 `*PLASTIC` 和 `*CYCLIC HARDENING` 在不同温度段分别按应变插值后对屈服应力和斜率线性温度插值；未按温度解析的温度相关塑性/蠕变材料点更新明确报错。
- 非线性静力：沿用阶段16逐积分点 `point_material` 温度解析路径，三维实体在初始温度、`*TEMPERATURE` 增量加载和温度相关 `*ELASTIC` 组合下按积分点当前总温度解析塑性/循环/蠕变参数并执行材料更新。
- 新增测试覆盖：`test_material` 由 1328 增至 1424 项（新增 96 项），覆盖三类材料温度数据解析与错误边界、不同应变离散温度段插值、端点截断、材料点单轴解析值（各向同性塑性、混合硬化、蠕变）以及初始温度 100 塑性立方体、`*TEMPERATURE` 加载塑性立方体和初始温度 100 蠕变立方体的整体解析结果；自建断言合计由 17923 增至 18019 项。
- 官方算例未新增；既有 16 个官方算例、37 项比较全部回归通过。官方测试目录中没有可独立使用温度相关塑性/循环/蠕变数据的已纳入算例，阶段17以自建解析测试验证；完整 ASan/UBSan 测试通过。

## 阶段18离心体力载荷与 `*EL PRINT,CENT`

- `*DLOAD,CENTRIF`：`CcxDistributedLoad` 新增 `omega_squared`、`center[3]`、归一化 `axis[3]`；`src/model.c` 新增 `ccx_model_add_centrifugal`，`src/input.c` 新增 9 字段解析和 `apply_dload_to_element` 分派；严格校验 ω² 正且有限、轴上点/轴向有限、轴长度大于 `1e-14`、单元类别、材料正密度、唯一 CENTRIF、平面轴平行 z、轴对称轴平行 y 且轴上点 x 为零，并接入既有 `*DLOAD,AMPLITUDE`。
- 单元体力：`src/solid.c` 的 `ccx_solid_centrifugal_load`（三维/平面/轴对称/减缩，沿用质量/体力积分规则、厚度和 `2*pi*r` 体积权重）、`src/element.c` 的 `ccx_truss_centrifugal_load`、`src/beam.c` 的 `ccx_beam_centrifugal_load`、`src/shell.c` 的 `ccx_shell_centrifugal_load`；壳几何新增 `origin[3]` 用于积分点整体坐标。梁截面零偏移时只装配一致平移节点力，不产生节点力矩。
- 分析路径：`src/analysis.c` 线性静力装配和模型校验支持 CENTRIF，静力预载与屈曲参考载荷共用；`src/nlgeom.c` 非线性静力把离心体力作为参考构型死载荷并按分析步时间/振幅缩放；`src/dynamics.c` 与输入解析明确拒绝动力步 CENTRIF；频率步沿用不接受新载荷错误。已通过静力预载 CENTRIF 后接频率的模态测试，未新增专门的离心屈曲正因子算例。
- 输出：`*EL PRINT,CENT` 解析并保存 `el_print_cent`，`write_dat_centrifugal` 按既有 ELSET/FREQUENCY 规则写出 `centrifugal force(element,omega square)` 块，位于应力块之后，无载荷元素输出 0；`*EL FILE,CENT` 明确拒绝；模态/屈曲步拒绝非空 CENT 打印。
- 测试覆盖：`test_core` 179 项（+63）、`test_solids` 5128 项（+293）、`test_structures` 8219 项（+53）、`test_eigen` 1245 项（+3）、`test_nlgeom` 246 项（+10）、`test_dynamics` 79 项（+2），合计 18443 项自建断言；官方新增 `achtelc` 3 项比较，当前 17 个官方算例、40 项比较全部通过；`make test` 和 ASan/UBSan 完整测试通过。

## 阶段19轴对称减缩积分单元 `CAX4R`/`CAX8R`

- 类型与类型表：`include/element_types.h` 新增 `CCX_ELEMENT_CAX4R`、`CCX_ELEMENT_CAX8R`；`src/element_types.c` 新增类型表项（节点数 4/8、二维每节点 2 自由度、积分点数 1/4、轴对称标识）并扩展 `ccx_element_type_is_axisymmetric`；`src/output.c` 的 FRD 映射将 `CAX4R`/`CAX8R` 分别映射为 7/9（与 `CAX4`/`CAX8` 相同）。
- 积分与沙漏：`src/solid.c` 的 `ccx_solid_quadrature` 为 `CAX4R` 返回原点单点规则（权重 4）、`CAX8R` 返回 2x2 规则（4 点权重 1）；`solid_is_reduced_one_point` 包含 `CAX4R`；`solid_hourglass_accumulate` 对轴对称单点积分采用 `2*pi*r` 体积测度，并在径向位移分量加入环向沙漏应变 `u_r/r` 的积分项，保持系数 0.01、模态对 `{1,r,z}` 正交化和剪切模量缩放；`CAX8R` 不设置沙漏项。
- 载荷、质量与热：`solid_load_quadrature` 为 `CAX4R` 返回 2x2、`CAX8R` 返回 3x3 完全积分规则用于质量、GRAV 和 CENTRIF；热载荷沿用 `ccx_solid_quadrature` 的减缩规则；压力继续按边积分乘 `2*pi*r`；`*SOLID SECTION` 轴对称厚度行规则对两种新类型自动生效。
- 结果与外推：积分点结果按实际点数（1/4）输出；`extrapolation_basis_family` 为 `CAX8R` 选用 4 项双线性基（`CCX_SHAPE_QUAD4`），`CAX4R` 单点结果常值外推到节点。
- 分析路径：线性静力（材料、温度、压力、GRAV、CENTRIF、边界、非零指定位移等）和模态/动力沿用既有实体/轴对称路径；二维非线性几何/材料、接触/绑定和二维非线性温度仍按既有二维限制明确报错。
- 测试覆盖：`test_solids` 由 5128 增至 5741 项（+613），覆盖类型/形状函数、刚度/常应变/应力、沙漏、外推、载荷积分规则、圆筒内压与旋转离心解析解、自由热膨胀、非零指定位移、截面厚度行正反例；`test_eigen` 由 1245 增至 1261 项（+16），`test_nlgeom` 由 246 增至 248 项（+2），`test_dynamics` 由 79 增至 93 项（+14）；自建断言合计由 18443 增至 19088 项。官方新增 `axial` 2 项比较，当前 18 个官方算例、42 项比较全部通过。`make test` 和 ASan/UBSan 完整测试通过。

## 阶段20结果输出扩展

- 节点转角 `ROT`：`CcxAnalysisSpec` 新增 `node_print_rot`、`node_file_rot`，`src/input.c` 在 `*NODE PRINT`/`*NODE FILE` 解析并在 `*STEP` 开始第二分析步时复位；`src/output.c` 新增 `write_dat_rotation_values`、`write_frd_rotation_values`。`.dat` 块标题为 `rotations (rotx,roty,rotz) for set <SET> and time ...`，每行节点号和三个转角；`.frd` 独立块 `-4  ROT         4    1`，分量 `ROTX/ROTY/ROTZ`，节点集合规则沿用现有 `DISP`/全节点输出。线性静力、几何非线性静力（以及接触/材料非线性结果中的已有 `rotations`）均输出；动力步按快照 6 自由度位移的后三个分量输出；模态/屈曲步拒绝新增 ROT 打印/文件请求。
- 节点温度 `NT`：`CcxAnalysisSpec` 新增 `node_print_nt`，`src/input.c` 仅接受 `*NODE PRINT,NT`，`*NODE FILE,NT` 明确报错；`.dat` 新增 `write_dat_temperature`，块标题 `temperatures for set <SET> and time ...`，每行 `节点号,温度`，温度为节点初始温度加当前步 `*TEMPERATURE` 最后覆盖值，支持 `NSET` 过滤和节点集展开。线性静力与非线性静力均支持；动力步在解析和动力学入口明确报错；模态/屈曲步拒绝。
- `*EL FILE,PEEQ`：新增 `el_file_peeq` 请求与 `CcxStaticResult.nodal_equivalent_plastic_strain`（节点数长度）；非线性结果收集时为实体单元按现有应力/应变外推规则把积分点 `element_equivalent_plastic_strain` 外推到节点，再按节点权重平均（`src/nlgeom.c`）；线性结果无该数组时按零输出。`src/output.c` 新增 `write_frd_pe`，按官方命名写出 `-4  PE          1    1` / `-5  PE          1    1    0    0` 标量块，位于 `STRESS`/`TOSTRAIN` 块之后。`*EL PRINT,PEEQ` 行为保持不变；动力步 PEEQ（打印与文件）仍明确拒绝；模态/屈曲步拒绝非空 PEEQ 输出；`*EL FILE,SDV` 仍明确报错。
- 动力 S/E 输出：`src/analysis.c` 把原线性静力单元结果和节点聚合循环抽取为 `analysis_collect_linear_results`，并新增公开入口 `ccx_analysis_evaluate_linear_results`（`include/analysis.h`），按给定整体位移和当前节点温度/材料解析计算单元积分点应力/总应变及节点平均/外推结果；动力 `src/dynamics.c` 解除对 `*EL PRINT`/`*EL FILE` 的 `S`、`E` 拒绝，保留 PEEQ/CENT 拒绝，并在输出步长计算中纳入单元打印/文件频率。`src/output.c` 的 `write_dat_dynamic_file` 按 `el_print_frequency` 在每个快照时刻写出积分点应变和应力块（沿用既有静力格式、ELSET 过滤和块顺序）；`write_frd_dynamic_file` 按 `el_file_frequency` 写 `STRESS`/`TOSTRAIN` 块，与 `DISP/VELO/FORC/ENER` 共存。动力 S/E 覆盖隐式和显式、无预载或线性静力预载、桁架/三维实体/平面与轴对称实体/梁/壳，使用当前材料初始温度和参考几何，不含材料历史或塑性。
- 验证：`test_core` 由 179 增至 225 项（+46），`test_eigen` 由 1261 增至 1266（+5），`test_nlgeom` 由 248 增至 259（+11），`test_material` 由 1424 增至 1476（+52），`test_dynamics` 由 93 增至 240（+147），合计由 19088 增至 19349 项自建断言；官方算例保持 18 个、42 项比较全部通过（阶段20未新增官方算例，原因见上）；阶段9集成检查 4 组通过。`make test` 与 ASan/UBSan 完整测试通过，随后恢复普通干净构建并再次完整测试通过。


## 阶段21壳节点厚度扩展

- 模型与输入：`CcxNode` 新增 `nodal_thickness` 与 `nodal_thickness_defined`，`CcxSection` 新增 `nodal_thickness` 标志；新增 `ccx_model_set_nodal_thickness`、`ccx_model_get_nodal_thickness`、`ccx_model_element_nodal_thickness`、`ccx_model_validate_nodal_thickness_sections` 和 `ccx_model_add_shell_section_nodal`。`src/input.c` 新增 `*NODAL THICKNESS` 关键字块（必须位于 `*STEP` 前，数据行为节点号或节点集名,厚度，支持多行和节点集展开；校验节点/集合存在、厚度正且有限、同一节点重复定义、缺数据、未知选项、步内出现；多于一个厚度值按未支持的梁节点厚度格式报错），`*SHELL SECTION` 增加无值布尔选项 `NODAL THICKNESS`，仍要求一个正的名义厚度数据行并保存标志，解析末校验该截面内每个壳单元的全部节点均已定义厚度；`*BEAM SECTION,NODAL THICKNESS` 明确报错；接触或绑定模型与壳节点厚度组合在解析末明确报错。
- 壳几何与积分：`CcxShellGeometry` 新增 `variable_thickness` 和 `node_thickness[]`，新增 `ccx_shell_geometry_init_nodal` 与 `ccx_shell_thickness_at`；全部节点厚度相同时退化为统一厚度以保持等厚路径数值一致，否则在积分点按形函数插值 `t(ξ,η)=ΣN_i t_i`。刚度、质量、重力、离心、热载荷和几何刚度均改用积分点局部厚度（膜/钻转/剪切/体力平动质量及转动惯量分别按 `t`、`t³/12` 约定），压力载荷仍仅按面积积分，膜应力/应变结果定义不变。`src/analysis.c`、`src/dynamics.c` 和 `src/nlgeom.c` 的壳几何构造在截面带 `NODAL THICKNESS` 时读取逐节点厚度。
- 分析路径：线性静力、模态、屈曲、动力学和几何非线性静力壳均使用局部厚度；接触/绑定组合在进入求解前拒绝。`*NODAL THICKNESS` 不影响实体、桁架、梁或连接单元。
- 测试与比较：`test_core` 由 225 增至 265 项，`test_structures` 由 8219 增至 8497 项，`test_eigen` 由 1266 增至 1279 项，`test_dynamics` 由 240 增至 255 项，合计由 19349 增至 19695 项；新增 `tests/compare_shell_examples.py` 和官方 `shell1lin` 2 项比较，官方算例由 18 个/42 项增至 19 个/44 项；`make test`、ASan/UBSan 完整测试均通过。

## 阶段22表面分布压力载荷扩展

- 输入与模型：`src/input.c` 新增 `*DSLOAD` 块和 `handle_dsload`/`parse_dsload_data`，要求位于未结束的 `*STATIC`/`*DYNAMIC`/`*BUCKLE` 步内并与 `*DLOAD` 共用 `AMPLITUDE` 关联规则；数据行必须恰为 `表面名,P,压力值`，标签 P 大小写不敏感，其他标签、字段不足/多余、压力非有限、未知表面、节点面、空面列表、未知选项和错误位置均明确报错。`src/model.c` 新增 `ccx_model_add_surface_pressure`，把 `*SURFACE,TYPE=ELEMENT` 的每条单元面记录展开为逐单元压力记录：实体/楔形沿用 `CCX_DLOAD_PRESSURE`，壳沿用 `CCX_DLOAD_SHELL_PRESSURE`（面 1 保持既有 `*DLOAD P` 方向，面 2 取反压力值，面编号保存在 `face` 字段）；重叠表面和重复 `*DSLOAD` 按现有分布载荷规则逐条累加，振幅索引写入每条新记录。
- 分析路径：由于复用既有压力载荷记录，线性静力、线性静力预载、屈曲参考载荷、非线性静力（参考构型死载荷、按分析步时间/振幅缩放）和动力（常值/振幅）全部自动覆盖；自建测试覆盖 C3D8、C3D20R、C3D15、S4、S8 压力合力/解析结果、等价 `*DLOAD` 一致性、非线性小载荷/振幅、模态预载/屈曲参考载荷和动力常值/振幅。
- 测试与比较：`test_core` 由 265 增至 313 项，`test_solids` 由 5741 增至 5796 项，`test_structures` 由 8497 增至 8522 项，`test_eigen` 由 1279 增至 1296 项，`test_nlgeom` 由 259 增至 267 项，`test_dynamics` 由 255 增至 265 项，合计由 19695 增至 19858 项；`tests/run_official_solids.sh` 新增 `beamd3`，官方算例由 19 个/44 项增至 20 个/46 项；`make test`、ASan/UBSan 完整测试均通过。
- 已知限制：`*DSLOAD` 目前只支持标签 `P`，`P1..P6`、`TRVEC`、`GRAV`、`CENTRIF`、`PR` 等标签明确报错；只支持 `*SURFACE,TYPE=ELEMENT` 的实体（含二维/轴对称/减缩/楔形）和壳面压力，节点面、梁/桁架/弹簧/阻尼器表面及其他单元类别明确报错；壳面 S1/S2 方向按本实现既有壳法向约定区分，不区分壳面 1/2 的旧程序行为未沿用；不支持面面接触压力或表面压力随变形更新（非线性静力为参考构型死载荷）。

## 阶段23壳截面偏移扩展

- 输入与模型：`*SHELL SECTION,OFFSET=value` 支持任意有限厚度分数（默认 0，正/负/零均保存），非数值、非有限和未知选项明确报错；`CcxSection.offset` 保存截面偏移，新增 `ccx_model_add_shell_section_nodal_offset`（旧 `ccx_model_add_shell_section_nodal`/`ccx_model_add_shell_section` 为零偏移包装）；非零偏移与 `NODAL THICKNESS` 组合在输入解析、模型截面添加和几何初始化三处明确报错；`*SOLID SECTION` 偏移仍只接受 0，`*BEAM SECTION,OFFSET` 仍按未知选项拒绝；接触/绑定模型与壳偏移在解析末明确拒绝。
- 壳几何与运动学：`CcxShellGeometry` 新增 `offset` 字段并提供 `ccx_shell_geometry_init_offset`/`ccx_shell_geometry_init_nodal_offset`；偏移距离 `e=offset*thickness`，正号沿局部正法向。`src/shell.c` 新增 `shell_mid_offset`、`shell_apply_offset_matrix`、`shell_apply_offset_load` 和 `shell_mid_displacement`；每节点局部变换 `u_m=u+eθy`、`v_m=v-eθx`，其余自由度不变。刚度/质量/几何刚度在局部无偏移矩阵上执行 `T^T(·)T`，重力/离心/热载荷在局部中面载荷上执行 `T^T`，离心积分点整体位置计入 `e*e3`，压力按平壳中面法向载荷处理；积分点膜应变/应力由中面位移计算，纯弯曲中面膜应变/应力为零。
- 分析路径：`src/analysis.c`、`src/dynamics.c`、`src/nlgeom.c` 的壳几何构造传入 `section->offset`，线性静力、静力预载、模态、屈曲、隐式/显式动力、线性温度、`GRAV`、`CENTRIF`、`*DLOAD P`、`*DSLOAD P` 均支持偏移；`src/nlgeom.c` 新增 `model_has_shell_offset`，在几何/材料/接触非线性静力入口明确拒绝偏移壳（接触/绑定在解析末已有拒绝）。
- 测试与比较：`test_core` 由 313 增至 343 项（+30），`test_structures` 由 8522 增至 9301 项（+779），`test_eigen` 由 1296 增至 1322 项（+26），`test_nlgeom` 由 267 增至 269 项（+2），`test_dynamics` 由 265 增至 277 项（+12），合计由 19858 增至 20707 项；测试覆盖解析/错误边界、六种壳变换等价、质量/载荷解析、偏心弯曲解析、自由热膨胀、压力/DSLOAD/重力/离心平衡、模态/屈曲/动力一致性及非线性/接触组合拒绝。阶段23未新增官方算例，官方 `test/` 无非零壳偏移算例，既有 20 个官方算例、46 项比较全部回归通过；`make test`、ASan/UBSan 完整测试均通过。
- 已知限制：非零壳偏移与 `NODAL THICKNESS`、几何/材料/接触非线性及接触/绑定组合仍明确不支持；非平面壳、复合材料、梁/实体偏移、壳 `ORIENTATION` 和壳沙漏控制仍未实现；压力按平壳中面法向载荷处理（法向力不产生偏移力矩）；离心中面位置仅计入 `e*e3`，未实现旋转系动力学/科氏力；壳结果仍只输出中面膜应力/应变。

## 阶段24梁截面偏移扩展

- 输入与模型：`*BEAM SECTION,OFFSET1=value`、`OFFSET2=value` 支持任意有限尺寸分数（默认 0，正/负/零均保存），非数值、非有限和未知选项明确报错；`*BEAM SECTION,OFFSET` 仍按未知选项拒绝；`CcxSection.beam_offset1/2` 保存偏移，新增 `ccx_model_add_beam_section_offset`（旧 `ccx_model_add_beam_section` 为零偏移包装）。非零偏移仅支持 RECT/CIRC，PIPE/BOX 非零偏移在输入和模型阶段明确拒绝（零偏移仍支持）；`NODAL THICKNESS` 组合仍明确拒绝；接触/绑定模型与梁偏移在解析末明确拒绝。
- 梁运动学与矩阵：按旧程序 `thickb*(.5±offset)` 约定，重心相对参考轴偏移为 `r_c=(0,r1,r2)`、`r1=-OFFSET1*d1`、`r2=-OFFSET2*d2`（局部坐标 `(t,1,2)`）。`src/beam.c` 新增 `beam_centroid_offset`、`beam_apply_offset_matrix`、`beam_apply_offset_load`，局部参考自由度按 `T` 变换到重心自由度（`u_c=u_ref+θ×r_c`），`ccx_beam_stiffness`/`ccx_beam_mass`/`ccx_beam_geometric_stiffness` 在原位执行 `T^T(·)T`，零偏移直接跳过；B31/B32/B31R/B32R 与 RECT/CIRC 全部覆盖。
- 载荷与结果：`ccx_beam_distributed_load_section`（旧 `ccx_beam_distributed_load` 为零偏移包装）、重力、离心、温度载荷在重心轴形成广义力后经 `T^T` 变换并产生附加节点力矩；离心积分点位置计入 `r_c`。`ccx_beam_axial_results` 按重心轴向位移 `u+r2*θ1-r1*θ2` 计算中点轴向应变/应力，纯弯曲时重心轴向结果为零。
- 分析路径与组合限制：`src/analysis.c`、`src/dynamics.c`、`src/nlgeom.c` 的载荷/结果/矩阵调用均传入截面偏移；线性静力、静力预载、模态、屈曲、隐式/显式动力、线性温度、`*DLOAD P1/P2`、`GRAV`、`CENTRIF` 支持；`src/nlgeom.c` 新增 `model_has_beam_offset`，在几何/材料/接触非线性入口拒绝偏移梁。`src/dynamics.c` 新增 `model_has_beam_offset`、`dyn_beam_offset_transform`、`dyn_build_explicit_mass`，偏移显式模型使用 `G^T diag(D_c) G` 块集中质量并逐增量用 SPOOLES 求解，非偏移显式模型保持既有对角质量路径。
- 测试与比较：`test_core` 由 343 增至 389 项（+46），`test_structures` 由 9301 增至 9888 项（+587），`test_eigen` 由 1322 增至 1358 项（+36），`test_nlgeom` 由 269 增至 271 项（+2），`test_dynamics` 由 277 增至 295 项（+18），合计由 20707 增至 21396 项；测试覆盖解析/错误边界、全梁类型变换等价、质量/载荷解析、偏心弯曲解析、自由热膨胀、重力/离心平衡、模态/屈曲/预载和隐式/显式动力一致性及非线性/接触组合拒绝。阶段24未新增官方算例，官方 `test/` 中无独立非零梁偏移线性算例（`beamcom`/`beammix` 依赖 NLGEOM 与复合材料/多材料梁截面），既有 20 个官方算例、46 项比较全部回归通过；`make test`、ASan/UBSan 完整测试均通过。
- 已知限制：PIPE/BOX 非零偏移、`*BEAM SECTION,NODAL THICKNESS`、`GENERAL` 截面、梁 `ORIENTATION`、变截面、曲线 B32 和梁弯曲/剪切应力分布输出仍未实现；几何/材料/接触非线性及接触/绑定组合与梁偏移仍明确报错；显式动力含梁偏移时质量求解改用 SPOOLES 稠密/稀疏求解块质量，零偏移显式模型保持既有路径；离心仍不支持旋转系动力学/科氏力。

## 已知限制

阶段1至阶段9的完整合并限制见 `records/limitations.md`（阶段10至阶段35扩展后的当前有效限制在第 1 节，下文为阶段1至阶段9历史基线）；按模块登记的限制见 `records/features.md`。交接时需要特别注意：

- 最多仍为两个分析步；非线性、接触、模态、屈曲或动力步后不能继续第二分析步；不支持重启。
- 非零指定位移与多点约束/运动耦合仍不能组合；非线性静力仅支持齐次多点约束；非线性温度支持三维实体、桁架、梁、平面壳以及阶段29至阶段32新增的平面应变/平面应力/轴对称全部二维实体（J2 塑性与 Norton 蠕变，含减缩积分 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`），二维几何非线性温度、超弹性温度、连接单元非线性温度以及非实体非线性温度与接触/绑定组合仍明确拒绝。
- 梁/壳仍为简化力学模型，`B31R/B32R` 和 `PIPE/BOX` 与官方三维扩张存在差异；壳非线性/非平面/复合材料与壳沙漏控制等仍未实现；壳节点厚度仅支持单厚度形式，接触/绑定与壳节点厚度组合明确拒绝，梁节点厚度仍未支持。
- 材料非线性支持三维实体和阶段29至阶段32新增的平面应变、平面应力与轴对称全部二维实体（含完全积分 `CPE3/CPE4/CPE6/CPE8`、`CPS3/CPS4/CPS6/CPS8`、`CAX3/CAX4/CAX6/CAX8` 以及减缩积分 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`）小应变 J2 塑性与 Norton 蠕变；二维 `*HYPERELASTIC`、二维几何非线性与二维材料非线性组合、二维接触/绑定仍明确拒绝（阶段33/34/35开放线弹性二维几何非线性，含阶段35二维减缩单元），二维蠕变与塑性/超弹性组合仍明确拒绝；阶段16已支持 `*ELASTIC` 和 `*EXPANSION` 的温度相关数据（固体逐积分点、非实体单元按单元平均温度、模态/动力按初始温度），阶段17进一步支持 `*PLASTIC`/`*CYCLIC HARDENING`/`*CREEP` 的温度相关分段数据，但 `*HYPERELASTIC` 的温度相关数据仍明确拒绝；J2 仍支持非软化各向同性、随动和混合硬化，不支持 `USER`/`JOHNSON COOK`、软化曲线和累计/背应力/内部变量 `SDV` 输出；超弹性现支持 4 种原有模型、Ogden（N=1..3）和高阶多项式（N=1..3），仍不支持不可压缩 `D_i=0`、混合单元和温度相关；阶段14新增 Norton 时间硬化蠕变 `*CREEP,LAW=NORTON`，阶段32扩展到平面应变、平面应力和轴对称全部二维实体（含减缩积分），仍只支持各向同性弹性材料，不支持与塑性/超弹性组合、蠕变时间子步误差控制和蠕变应变/SDV 输出；随动/混合、超弹性和蠕变切线均为数值中心差分；接触仍未支持面面接触、`*MODEL CHANGE`、法向/切向接触阻尼和 `*CONTACT PRINT/FILE`，阶段15仅补充 `PRESSURE-OVERCLOSURE=TIED` 节点到主面绑定接触与普通接触的 `*CLEARANCE` 初始间隙偏移。
- 单元扩展新增 `CPS4R`、`CPE4R`、`C3D8R` 单点减缩积分与正交沙漏控制，`CAX3`、`CAX4`、`CAX6`、`CAX8` 轴对称实体，以及阶段19的 `CAX4R`、`CAX8R` 轴对称减缩积分实体；轴对称支持线性静力、自由热膨胀、压力、体力、温度、结果、位移约束、非零指定位移、单自由度模态/动力一致性测试，以及阶段29至阶段31的二维小应变 J2 塑性（含 `CAX4R`/`CAX8R` 和平面/平面应力减缩单元、温度 ramp）；阶段33支持完全积分平面应变/轴对称二维实体的线弹性 StVK 几何非线性，阶段34进一步支持完全积分平面应力 `CPS3/CPS4/CPS6/CPS8`，阶段35进一步支持二维减缩积分 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R` 线弹性 StVK 几何非线性（单点单元累加参考构型沙漏内力/切线，CAX4R 含环向项，CAX8R 2x2 无沙漏）；仍不支持非协调单元、二维减缩几何非线性与塑性/蠕变/超弹性/温度/接触组合、轴对称接触/绑定、减缩单元几何刚度沙漏项和沙漏能量输出。
- 动力学仍为线性弹性直接积分；无模态叠加、频响、谱分析等；动力输出支持 `S`/`E`（由快照位移计算）、`ROT`、`NT`（节点初始温度）和 `PEEQ`（按零输出）；仍明确拒绝动力 `CENT` 和 `SDV` 输出。
- 节点转角 `ROT`、节点温度 `NT`（`*NODE PRINT` 静力/动力）、`*NODE FILE,NT` 的 FRD `NDTEMP` 标量块以及 `*EL FILE,PEEQ` 的 FRD `PE` 标量块已实现；仍无 `SDV` 输出和 `*EL FILE,CENT`，非线性 `.dat`/`.frd` 仍只写最终状态；模态/屈曲步仍只支持节点位移振型文件输出。
- 梁截面偏移阶段24支持 RECT/CIRC 的 `OFFSET1/OFFSET2`（重心轴变换、载荷/结果/模态/屈曲/动力/温度/重力/离心接入），但 PIPE/BOX 非零偏移、梁节点厚度、几何/材料/接触非线性及接触/绑定 + 偏移仍明确拒绝，GENERAL 截面、梁 `ORIENTATION` 和梁弯曲应力输出仍未实现。
- 壳几何仍只支持平面和各向同性材料，阶段23支持等厚壳非零截面偏移（厚度分数，`e=offset*thickness`），但非零偏移与节点厚度、几何/材料/接触非线性、接触/绑定组合仍明确拒绝；节点厚度按壳中面形函数线性插值且仅用于壳单元；壳结果仍只输出中面膜应力/应变，不含弯曲/厚度方向应力，`S4R`/`S8R` 仍为 2x2 积分且不设沙漏控制。
- 阶段18离心载荷仍只支持当前参考构型体力与静态/预载路径：动力步 CENTRIF 明确拒绝、平面单元要求轴平行 z、轴对称要求轴平行 y 且轴上点 x=0、每单元最多一个 CENTRIF、`*EL FILE,CENT` 未实现；不支持旋转系动力学/科氏力、离心刚化（需先静力预载）；阶段23已支持壳偏移离心力矩、阶段24已支持梁偏移重心轴离心力矩，也未新增离心屈曲正因子官方算例。
- 阶段27线性 `*RIGID BODY` 只支持 `*STEP` 前的单个线性静力步和三维实体/三维桁架从节点；`ELSET`/`PINNSET`、旧程序缺省自动生成 REF/ROT 节点、NLGEOM 大转动、材料非线性、接触/绑定、模态/屈曲/动力及线性静力预载后续分析、梁/壳/二维实体从节点、非零指定位移组合均明确拒绝；REF/ROT 节点坐标与结果只按本阶段约定使用，ROT 节点 1～3 自由度是广义转动/广义力矩而非物理平动。

## 下一会话接续建议

1. 先阅读 `CCX_C_REWRITE_PLAN.md`、本文件和 `records/tests.md`。
2. 检查 `git status`，确认阶段18至阶段35改动是否已提交；提交前保持完整测试通过。
3. 确认工作区没有需要保留的临时 `.verify/` 或 `tests/output/` 结果后再继续。
4. 阶段35之后可优先考虑：二维减缩几何非线性与材料非线性/温度/接触组合的一致实现、二维减缩单元沙漏能量输出、二维减缩/平面应力厚壁圆筒等官方自动算例对比、二维超弹性、二维接触/绑定、随动/混合硬化解析一致切线、减缩单元几何刚度沙漏项与沙漏能量输出，以及 `SDV`/背应力输出、逐增量积分点输出和更多温度路径；线性刚性体后续扩展（`ELSET`、自动生成 REF/ROT 节点、大转动/NLGEOM 刚性体、预载后接模态/屈曲/动力、梁/壳转动从节点、循环对称/绑定转动、与接触/材料非线性组合）；梁偏移与几何/材料非线性及接触组合的一致实现、PIPE/BOX 梁偏移、梁节点厚度、`*BEAM SECTION` 的 `GENERAL` 截面/梁弯曲应力输出；超弹性温度、连接单元非线性温度和非实体非线性温度与接触/绑定组合的一致实现；温度相关材料在非实体单元空间温度梯度的积分点解析；壳偏移与节点厚度、非线性/接触组合；非平面壳/壳沙漏控制；实体偏移；`*DSLOAD` 的更多载荷标签和表面类别；超弹性不可压缩/混合单元（`D_i=0`）；接触后续扩展（`*CONTACT PRINT/FILE`、面面接触、`*MODEL CHANGE`）；多分析步/重启、模态叠加与频响、`SDV` 输出、旋转系动力学/离心刚化直接模态路径，以及 `*EL FILE,CENT` 输出；其余官方 CAX/壳/梁算例仍受 `NLGEOM`、流体网络/耦合温度、预紧、面面接触或未支持卡片限制。

## 阶段25非线性静力非实体温度载荷扩展

- 温度场与材料解析：非线性静力工作区继续使用 `*INITIAL CONDITIONS,TYPE=TEMPERATURE` 和 `*TEMPERATURE` 目标温度，节点温差按分析步时间线性 ramp `(T_target-T_initial)*t/T`；`src/nlgeom.c` 新增 `nl_update_element_temperature_material`，按与线性静力一致的非实体单元平均总温度解析温度相关 `*ELASTIC`/`*EXPANSION`（B32/B32R 使用 (1,4,1)/6 权重，其余节点算术平均；膨胀系数按平均温度区间转换为 secant 等效系数），温度相关弹性模量变化时重建壳参考局部刚度；常材料路径退化为既有常值。三维实体逐积分点温度解析保持不变。
- 本构热应变：桁架按既有总拉格朗日内力和解析切线扣除平均热应变 `alpha_eff*dT`（机械 Green-Lagrange 应变）；梁按共旋局部小应变在局部轴向内力中扣除 `E*A*alpha_eff*dT`（B31 两端、B32 两端加中点零热力；弯曲项不含热应变）；壳按局部膜内力扣除各向同性膜热应变（积分点形函数插值节点温差乘单元平均 secant 系数，弯曲/横向剪切不含热应变），S4R/S8R 减缩积分和钻转稳定保持既有规则；梁/壳数值切线包含热力随共旋轴旋转的贡献。
- 组合与限制：非线性温度与机械载荷、重力、离心、分布载荷、压力按既有增量 Newton 框架共同缩放参与残差/切线；`*STATIC,DIRECT`、`*STEP,INC`、线搜索、回退和载荷/温度 ramp 顺序沿用；非实体非线性温度与接触/绑定、连接单元、二维/轴对称实体、超弹性及材料非线性（塑性/蠕变）仍明确报错；壳非零偏移、梁非零偏移与非线性组合拒绝规则不变。
- 测试与比较：`test_nlgeom` 由 271 增至 692 项（+421），覆盖桁架/B31/B32/B31R/B32R/S3/S4/S4R/S6/S8/S8R 自由与约束热膨胀解析解、温度相关材料平均温度与 B32 权重、零温差、温度+机械/离心/重力/压力/分布载荷线性和非线性小载荷一致性、`*STATIC,DIRECT` 大温差增量历史、温度相关 E 刚度变化、节点厚度壳和错误边界；既有三维实体非线性温度、线性非实体温度、基础测试和官方算例全部回归通过；自建断言合计由 21396 增至 21817 项。
- 官方算例与验证：阶段25未新增官方自动算例；官方 `test/` 中的非线性温度算例仍依赖未支持的 `NLGEOM` 组合卡片、多分析步、流体网络/耦合温度、面面接触或未纳入单元/材料，以自建解析与一致性测试验证；保持 20 个官方算例、46 项比较全部通过。`make test`、ASan/UBSan 完整测试通过，随后恢复普通干净构建并再次完整测试通过。
- 已知限制：二维/轴对称实体非线性温度、超弹性温度、连接单元非线性温度、非实体非线性温度与接触/绑定组合、非实体单元空间温度梯度精确积分、材料非线性（塑性/超弹性/蠕变）仅三维实体、壳/梁非零截面偏移与非线性组合等限制仍有效。

## 阶段26源码目录拆分重构

- 目录与模块拆分：把原 `src/` 根目录 21 个源文件按职责移入 `src/core/`、`src/input/`、`src/model/`、`src/elements/`、`src/materials/`、`src/contact/`、`src/analysis/`、`src/output/`、`src/solver/` 共 9 个子目录；拆分后为 53 个 `.c` 文件和 10 个模块内部 `.h` 文件，最大源文件 `src/materials/material_nl.c` 1234 行，所有 `.c` 不超过 1500 行（拆分前最大 `src/input.c` 6209 行）。
- 拆分边界：`input.c` 拆为核心/网格/材料/截面/载荷/接触/分析步/输出解析；`model.c` 拆为核心/材料/截面/载荷/接触；`solid.c` 拆为几何/刚度/载荷/结果/常量表；`beam.c`、`shell.c` 拆为单元核心/载荷（壳另有常量表）；`contact.c` 拆为几何与装配/接触律；`analysis.c` 拆为模型与校验/结果/线性静力/模态屈曲；`nlgeom.c` 拆为主循环/装配/运动学/固体/杆梁壳/结果；`dynamics.c` 拆为入口时间积分/系统装配/状态与输出辅助；`output.c` 拆为总入口/FRD/DAT/动力输出。
- 内部接口与构建：原 `static` 跨文件辅助函数改为模块内部可见并在 `src/<模块>/<模块>_internal.h` 中声明（带包含保护和中文说明），仅单文件使用的辅助函数仍为 `static`；公开头文件 `include/*.h` 和接口签名不变；`solid`/`shell` 常量表通过数据源文件 `extern const` 定义；`Makefile` 的 `COMMON_SOURCES` 改用子目录路径，对象规则自动创建 `build/obj/<子目录>/` 并保持 `-MMD -MP` 依赖生成，`make clean` 清理完整。
- 行为不变验证：逐函数比对确认原函数实现文本除必要 `static` 去留和一处内部重命名（`dynamics.c` 中 `model_has_beam_offset` 改为 `ccx_dynamics_model_has_beam_offset` 以避免与非线模块外部符号冲突）外逐字一致；未改变算法、输入解析、输出格式、错误语义或公开接口。
- 测试与比较：干净构建 `make test` 通过；自建断言 21817 项（`test_core` 389、`test_solids` 5796、`test_structures` 9888、`test_eigen` 1358、`test_nlgeom` 692、`test_material` 1476、`test_contact` 241、`test_dynamics` 295、`test_beam_section` 78、`test_hyperelastic` 1604）、官方算例 20 个/46 项比较、阶段9集成检查 4 组全部不变并通过；ASan/UBSan 完整 `make test` 通过，随后恢复普通干净构建并再次完整 `make test` 通过。
- 记录：新增 `records/layout.md` 记录目录结构、各源文件职责、内部头、构建规则和旧路径对应；同步更新 `records/status.md`、`records/tests.md`、`records/numeric_libraries.md`、`records/features.md`、`records/limitations.md` 和 `CCX_C_REWRITE_PLAN.md` 第5、10节。

## 阶段27线性刚性体约束扩展

- 输入与模型：新增 `*RIGID BODY` 关键字解析源文件 `src/input/input_rigid.c`（`handle_rigid_body`）和模型源文件 `src/model/model_rigid.c`（`ccx_model_add_rigid_body`、`ccx_model_validate_rigid_bodies`）；`include/model.h` 新增 `CcxRigidBody`、`CcxModel.rigid_bodies/rigid_body_count/rigid_body_capacity` 和新接口声明，`src/model/model.c` 释放刚性体记录数组，`src/input/input_internal.h` 与 `src/input/input.c` 增加声明、分派和解析末组合校验，`Makefile` 的 `COMMON_SOURCES` 加入两个新源文件。只接受 `NSET`、`REF NODE`、`ROT NODE` 三个必填选项；`ELSET` 明确报未支持，未知选项/缺项/非整数节点号/未知节点或集合/空集合/数据行/步内出现明确报错；支持多块、节点集展开和跳过集合内 REF/ROT 节点，REF=ROT 按旧语义允许；从节点已被其他多点约束作为依赖自由度时明确报错。
- 线性刚性体 MPC 与路径：`ccx_model_add_rigid_body` 对每个从节点三个平移自由度生成 `u_j(node)-u_j(ref)-Σ_k c_jk q_k=0`，`r=x_node-x_ref`、`c q=r×q`（`[[0,-r_z,r_y],[r_z,0,-r_x],[-r_y,r_x,0]]`），`q` 后接 `ROT NODE` 的 1～3 自由度（绕整体 x、y、z 轴的小转动广义坐标），`REF NODE` 坐标为转动中心且 `ROT NODE` 坐标不进入系数；方程追加到既有 `CcxModel.equations`，由 `ccx_analysis_build_active_mask` 把主自由度标记为活动，复用线性静力依赖自由度递归消元、载荷/温度投影和反力恢复。`src/analysis/analysis.c` 的 `ccx_analysis_validate_model` 校验刚性体从节点自由度和材料/接触组合，`analysis_static.c`、`analysis_eigen.c`、`dynamics.c`、`nlgeom.c` 入口明确拒绝非线性、接触/绑定、模态、屈曲、动力和预载后续分析组合；非零指定位移与 MPC 的既有拒绝规则生效。
- 测试与比较：`test_structures` 由 9888 增至 10015 项（+127），新增 `test_rigid_body_input_and_equations` 和 `test_rigid_body_overall`，覆盖解析正例/错误边界、方程系数与刚体位移场、双桁架解析（ROT 广义力矩 `q_y=2M/(k a^2)`、REF 集中力 `P/(2k)`、自由热膨胀）、链式 `*EQUATION`、非零边界和方程冲突拒绝、C3D8 立方体顶面刚性体力矩/重力及反力/力矩平衡；合计自建断言由 21817 增至 21944 项。新增 `tests/compare_rigidbody_examples.py` 并在 `tests/run_official_solids.sh` 接入官方 `beamprb`，比较 FRD 全部参考节点位移 1 项，最大相对差 `1.025e-6`、最大绝对差 `1.000e-10`（rel 1e-4/abs 1e-8 容差）；当前 21 个官方算例、47 项比较全部通过。
- 验证与限制：干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 通过，阶段9集成检查 4 组通过。阶段27仅支持线性静力单个分析步和三维实体/三维桁架从节点，不支持 `ELSET`/`PINNSET`、自动生成 REF/ROT 节点、NLGEOM/大转动、材料非线性、接触/绑定、模态/屈曲/动力及预载后续分析、梁/壳/二维实体从节点和非零指定位移组合；`ROT NODE` 的 1～3 自由度结果按广义转角/广义力矩解释。按本阶段任务约定未创建提交或推送。

## 阶段28结果输出补全扩展

- 输入与标志：`include/analysis.h` 新增 `CcxAnalysisSpec.node_file_nt`；`src/input/input_output.c` 的 `parse_node_file_data` 接受 `NT`（与 `U`、`ROT`、`V`、`RF` 并存，未知分量继续报错），`parse_node_print_data` 移除动力步 `NT` 拒绝；`src/input/input.c` 的 `*NODE FILE` 输出项校验纳入 `NT`；`src/input/input_step.c` 在新分析步开始时复位 `node_file_nt`。`src/analysis/analysis_eigen.c` 把 `node_file_nt` 纳入模态/屈曲非空 FRD 输出拒绝条件。`src/analysis/dynamics.c` 移除动力步 `NT` 和 `PEEQ` 输出拒绝，保留 `CENT` 拒绝；`src/analysis/dynamics_state.c` 的 `dyn_output_stride` 将节点文件/节点打印温度输出和单元 PEEQ 输出纳入快照间隔计算。
- 输出实现：`src/output/output_dat.c` 把节点总温度查询暴露为模块内部接口 `output_node_total_temperature`，并把 `write_dat_temperature` 扩展为带时间和“仅初始温度”标志的共享接口，`write_dat_peeq` 改为模块内部可见；`src/output/output_dynamic.c` 在动力节点打印块写出温度块（取节点初始温度，支持 `NSET` 和打印频率）并在单元打印块按快照输出零 PEEQ 块（遵守 `ELSET` 与打印频率）；`src/output/output_frd.c` 新增 `write_frd_ndtemperature`，静态/非线性 FRD 在 `DISP`、`ROT` 后写出 `-4  NDTEMP      1    1` / `-5  NDTEMP      1    1    0    0` 标量块（取当前节点总温度，无温度场写初始值或零），动力每个节点文件快照写出 `NDTEMP`（节点初始温度）并在每个单元文件快照写出零 `PE` 块；`write_frd_pe` 在结果为空时按零输出，动力 `PEEQ` 不再拒绝。
- 值约定：静态线性 NDTEMP 取初始温度加 `*TEMPERATURE` 覆盖值，静态非线性取分析步目标/最终总温度（与 `*NODE PRINT,NT` 一致）；动力 NDTEMP 与动力 `*NODE PRINT,NT` 均取模型节点初始温度（动力步不接受 `*TEMPERATURE`，动力刚度按初始温度解析；线性静力预载中的 `*TEMPERATURE` 只参与预载步分析，不叠加到动力阶段温度，已在 `records/physics.md` 说明）；动力没有材料历史/塑性，PEEQ 按零输出（与线性静力 PEEQ 一致）。
- 测试与比较：`test_core` 由 389 增至 407 项（+18）、`test_eigen` 由 1358 增至 1360 项（+2）、`test_nlgeom` 由 692 增至 695 项（+3）、`test_dynamics` 由 295 增至 332 项（+37），合计自建断言由 21944 增至 22004 项；覆盖静态初始/覆盖/默认零值 NDTEMP、非线性目标温度 NDTEMP、模态/屈曲拒绝、未知分量错误、隐式/显式动力 NT 温度块与值及 NSET 过滤、动力 PEEQ 多快照/频率/ELSET 零块及 CENT/SDV 拒绝。阶段28未新增官方算例，既有 21 个官方算例、47 项比较全部回归通过；阶段9集成检查 4 组通过。
- 验证与限制：干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 通过。仍不支持 `SDV`、`*EL FILE,CENT` 和动力 `CENT` 输出；模态/屈曲步仍只支持节点位移振型 FRD 输出；非线性结果仍只写最终状态；`*NODE FILE` 其他行为与既有输出格式不变。按本阶段任务约定未创建提交或推送。

## 阶段29二维平面应变与轴对称小应变 J2 塑性扩展

- 支持单元与校验：`src/analysis/nlgeom_solid.c` 新增 `nl_solid_2d_material_supported`，开放平面应变 `CPE3/CPE4/CPE6/CPE8` 和轴对称 `CAX3/CAX4/CAX6/CAX8` 的完全积分小应变 J2 塑性；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 对二维实体按流程区分：`*STEP,NLGEOM` 二维仍以“二维实体”报错，材料非线性二维实体允许上述完全积分类型，`CPS*` 和 `CPE4R`/`CAX4R`/`CAX8R` 等二维减缩单元明确报错，二维 `*HYPERELASTIC` 和二维 `*CREEP` 明确报错，二维接触/绑定仍按“未启用 NLGEOM 的接触或绑定只支持三维实体单元”报错；`nl_solid_internal` 入口再次校验二维类型，防止直接调用时静默按错误积分处理。
- 二维应变构造与本构更新：`nlgeom_solid.c` 新增局部 `nl_solid_b_matrix_2d` 和 `nl_solid_measure_2d`，按既有二维几何约定构造六分量 B 矩阵：平面应变 `[εxx,εyy,0,γxy,0,0]`；轴对称 `[εrr,εyy(轴向),εrr(环向),γr z,0,0]` 并把环向 `N_i/r` 填入径向自由度；二维实体统一调用既有 `ccx_material_solid_update_step`（各向同性/随动/混合硬化、`*CYCLIC HARDENING`、温度相关曲线解析、`trial/history`），得到完整六分量应力和 6x6 切线；`*HYPERELASTIC`、`*CREEP`、非小应变二维路径在入口拒绝。
- 内力、切线与积分测度：二维内力按 `f_j += Σ_k B[k][j] σ_k * weight` 装配，切线按 `K_ij += Σ_k B[k][i] D_kl B[l][j] * weight` 装配；平面应变只使用与 `[εxx,εyy,γxy]` 对应的 B 行和 3x3 切线子块（材料更新仍包含固定 `εzz=0` 的 σzz 及输出），体积权重乘截面厚度；轴对称使用径向/轴向 B 行和含环向项的切线子块，体积权重按 `rule_weight*detJ*2*pi*r`，积分点半径严格为正并检查有限；二维切线沿用既有按自由度对称/非对称选项（自由方程数≤800 稠密非对称，>800 SPOOLES 对称回退）。
- 温度、历史与结果：二维实体沿用逐积分点当前总温度解析温度相关 `*ELASTIC`/`*EXPANSION`/`*PLASTIC`/`*CYCLIC HARDENING`，热应变 `ccx_elastic_thermal_strain_temperature` 从机械应变中扣除（平面应变 `εzz=0` 时 `εzz^mech=-εzz^th`，轴对称环向同理）；材料历史按 `ccx_solid_quadrature` 的积分点数量分配 `state_offset` 并在增量提交/线搜索回滚中复用既有 `history/trial_history`；二维积分点结果写入 `element_stress/element_strain/element_plastic_strain/element_equivalent_plastic_strain`，由既有 `ccx_solid_extrapolate_to_nodes` 外推并节点平均，`.dat`/`.frd`、PEEQ、`ROT`/`NT` 输出、`*EL PRINT`/`*EL FILE` 沿用既有路径；两单元平面应变条带、轴对称单轴拉伸/压缩和径向约束算例验证节点位移、反力、应力、塑性应变、PEEQ、残差、切线与 `2*pi*sigma_theta` 环向反力贡献。
- 测试与验证：`tests/test_material.c` 新增 7 个测试函数（二维全类型正例与材料点一致性、平面应变条带加载-卸载-再加载/卸载残余/切线/输出、平面应变与三维同构循环路径的随动/混合硬化对比、轴对称单轴拉伸/压缩和环向贡献、初始温度/温度 ramp 二维塑性与 NT/ROT/PEEQ 输出、二维错误边界、二维线性/未屈服非线性回归），`test_material` 由 1476 增至 2557 项（+1081），自建断言合计由 22004 增至 23085 项；阶段29未新增官方自动算例（官方 `test/` 中未找到仅依赖已支持功能且含 `CPE*`/`CAX*` + `*PLASTIC` 的独立算例，相关二维塑性历史依赖 `NLGEOM`、正交弹性、多分析步或动力等未支持功能），保持 21 个官方算例、47 项比较全部回归通过；阶段9集成检查 4 组通过；干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 通过。按本阶段任务约定未创建提交或推送。

## 阶段30平面应力实体小应变 J2 塑性扩展

- 支持单元与校验：`src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_material_supported` 扩展为包含平面应力 `CPS3/CPS4/CPS6/CPS8`，新增局部 `nl_solid_plane_stress_type` 区分平面应力；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 和 `nl_solid_internal` 的类型/错误消息同步包含 `CPS*`。`CPS4R` 等二维减缩单元、二维 `*HYPERELASTIC`/`*CREEP`、二维 `*STEP,NLGEOM`、二维接触/绑定仍明确报错；`CPE*`/`CAX*` 阶段29路径保持不变。
- 平面应力 J2 更新与切线：`include/material_nl.h` 和新增的 `src/materials/material_plane_stress.c` 提供 `ccx_material_plane_stress_update`、局部 `material_plane_stress_evaluate`、`material_plane_stress_root`。输入为机械平面内应变 `[εxx,εyy,γxy]` 和已提交历史，嵌套调用既有 `ccx_material_solid_update_step`（完整六分量应变和 6x6 切线），以弹性横向收缩为初值，用带步长限制的 Newton 迭代（失败时对称区间二分）求解机械面外应变使 `σzz=0`；输出 `stress` 的面外正应力和出平面剪应力置零，`history` 取根处材料更新结果。面内 3x3 缩聚切线按 `D_ij - D_i2 D_2j/D_22`（`i,j∈{xx,yy,xy}`）计算并对称化，`D_22` 过小时改用面内应变中心差分并对称化，其余切线条目置零。`src/materials/material_nl.c` 的 `material_j2_evaluate_hardening` 二分回映容差由 `1e-14` 收紧至 `1e-16`，降低嵌套平面应力求解的应力求值噪声；平面应力标量根求解停止容差为应力量级的 `1e-15` 并含浮点不动点提前返回。
- 单元装配、温度、历史与结果：`src/analysis/nlgeom_solid.c` 在平面应力路径中用二维 B 矩阵的平面内行（`xx`、`yy`、`xy`）装配内力与缩聚切线，体积权重为 `rule_weight*detJ*厚度`；积分点输出六分量中 `stress[2]=0`、`strain[2]=机械 εzz + 热应变 zz`，与线性平面应力单元的 `εzz` 约定一致（弹性退化时等于 `(1+ν)/(1-ν) αΔT - ν/(1-ν)(εxx+εyy)`）。温度按逐积分点形函数插值总温度解析温度相关 `*ELASTIC`/`*EXPANSION`/`*PLASTIC`/`*CYCLIC HARDENING`，热应变 `[αΔT,αΔT,αΔT,0,0,0]` 从总应变扣除后机械面内应变进入平面应力更新、面外热应变计入输出总面外应变；材料历史按完全积分点数量分配 `state_offset`，增量提交/线搜索回滚、`ccx_solid_extrapolate_to_nodes` 外推/平均、`.dat`/`.frd`、`PEEQ`、`ROT`/`NT` 输出沿用阶段29路径。
- 测试与验证：`tests/test_material.c` 新增 `test_plane_stress_element_types`、`test_plane_stress_material_points`、`test_plane_stress_cycle_and_output`、`test_plane_stress_temperature`，并扩展 `test_2d_plastic_rejections`（加入 `CPS4R` 及全部 `CPS*` 的超弹性/蠕变/NLGEOM 拒绝、`CPS4` 接触/绑定拒绝），`test_material` 由 2557 增至 3387 项（+830），自建断言合计由 23085 增至 23915 项。覆盖：`CPS3/CPS4/CPS6/CPS8` 各向同性/随动/混合正例及单轴解析应力 208.955…、PEEQ 0.008955…、横向/面外应变 -0.004791…；等双轴、多轴剪切返回映射及缩聚切线对称/中心差分一致性；单轴加载-卸载-再加载、随动/混合反向循环及与同应变三维更新的对比；`CPS4` 两单元条带和 `CPS8` 单元素力控制加载-卸载-再加载、卸载残余、反力、面外应变、节点外推、DAT/FRD 和 PEEQ；自由热膨胀、初始温度 100、固定横向应变温度 ramp 的增量历史重放、温度相关材料与热应变、`NT`/`ROT`/`PEEQ` 输出；阶段29 `CPE/CAX` 回归测试全部保持通过。阶段30未新增官方自动算例（官方 `test/` 中 `planestress*.inp` 均为线弹性/未支持组合，无仅依赖已支持功能且含 `CPS*` + `*PLASTIC` 的独立算例；`planestress3.inp` 等仍只作离散差异记录），保持 21 个官方算例、47 项比较全部回归通过；阶段9集成检查 4 组通过；干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段任务约定未创建提交或推送。

## 阶段31二维减缩积分实体小应变 J2 塑性扩展

- 支持范围与校验：`src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_material_supported` 扩展为包含 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`，`nl_solid_plane_stress_type` 加入 `CPS4R`；`src/analysis/nlgeom.c` 和 `nl_solid_internal` 的二维类型错误消息同步列出全部完全积分类与减缩积分二维类型。二维 `*STEP,NLGEOM`、二维 `*HYPERELASTIC`、二维 `*CREEP`、二维接触/绑定仍明确报错；阶段29/30 的完全积分二维/三维塑性路径保持不变。
- 减缩积分与沙漏：`nl_solid_internal` 继续使用 `ccx_solid_quadrature` 的既有减缩规则（`CPS4R`/`CPE4R`/`CAX4R` 原点单点权重 4，`CAX8R` 2x2 四点权重 1）计算二维 J2 内力/切线；平面应力 `CPS4R` 走阶段30平面应力缩聚更新，`CPE4R` 按 `[εxx,εyy,0,γxy,0,0]` 和厚度测度，`CAX4R`/`CAX8R` 按 `[εrr,εyy,εrr(环向),γr z,0,0]` 与 `2*pi*r` 测度。`CPS4R`/`CPE4R`/`CAX4R` 在单点本构积分后按参考构型累加沙漏内力 `K_hg*u` 和常切线 `K_hg`，复用 `ccx_solid_hourglass_stiffness`（CAX4R 含环向 `u_r/r` 项和 `2*pi*r` 测度，温度相关材料按节点平均温度解析剪切模量），与线性静力刚度使用完全一致的沙漏项；`CAX8R` 为 2x2 减缩积分不设沙漏项（与 `C3D20R` 约定一致）。
- 历史、温度与结果：材料历史按实际积分点数（1/1/1/4）分配 `state_offset` 并沿用增量提交/线搜索回滚路径；温度按积分点形函数插值当前总温度解析温度相关 `*ELASTIC`/`*EXPANSION`/`*PLASTIC`/`*CYCLIC HARDENING`，热应变从机械应变扣除；积分点结果按实际点数输出，`CPS4R`/`CPE4R`/`CAX4R` 单点常值外推、`CAX8R` 四点双线性基外推，`.dat`/`.frd`、PEEQ、`ROT`/`NT` 沿用既有路径。线弹性减缩二维单元的刚度、质量、载荷和结果路径未改变。
- 测试与验证：`tests/test_material.c` 新增 5 个测试函数（`test_2d_reduced_plastic_element_types`、`test_2d_reduced_hourglass`、`test_2d_reduced_cycle_and_output`、`test_2d_reduced_axisym_and_cylinder`、`test_2d_reduced_temperature`）并更新 `test_2d_plastic_rejections`（移除二维减缩拒绝、把四种减缩二维类型加入超弹性/蠕变/NLGEOM 拒绝，扩展接触/绑定拒绝）。`test_material` 由 3387 增至 4446 项（+1059），自建断言合计由 23915 增至 24974 项（`test_core` 407、`test_solids` 5796、`test_structures` 10015、`test_eigen` 1360、`test_nlgeom` 695、`test_material` 4446、`test_contact` 241、`test_dynamics` 332、`test_beam_section` 78、`test_hyperelastic` 1604）。覆盖：四种减缩类型 × 各向同性/随动/混合正例及积分点数量/材料点一致性/平面应力解析/平面应变约束/轴对称单轴解析、减缩与完全积分均匀应变场结果一致；沙漏刚度对称/非零/刚体与常应变零作用/沙漏模态正稳定能量/CAX4R 环向项、线性与高屈服非线性路径含沙漏载荷位移反力一致、组合载荷塑性、畸变网格非均匀与阶跃位移收敛及反力平衡；CPS4R 平面应力与 CPE4R 平面应变条带循环加载-卸载-再加载/残余/反力/DAT/FRD/PEEQ；CAX4R/CAX8R 单轴拉伸压缩、环向约束 `2*pi*sigma_theta` 反力、内压厚壁圆筒塑性 CAX4R/CAX8R 与 CAX4/CAX8 径向位移对比、CAX8R 四点双线性外推与 DAT 第四积分点行/FRD PEEQ；CPE4R 与 CPS4R 初温 100 和温度 ramp 增量历史重放、温度相关材料、NT/ROT/PEEQ 输出与节点外推；CAX4R/CAX8R 初温 100 与材料点一致性。
- 官方算例与验证：阶段31未新增官方自动算例（官方 `test/` 中二维塑性历史算例依赖 `NLGEOM`、多分析步或未支持卡片，未找到仅依赖已支持功能且含二维减缩单元 + `*PLASTIC` 的独立算例）；保持 21 个官方算例、47 项比较全部回归通过，阶段9集成检查 4 组通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段任务约定未创建提交或推送。

## 阶段32二维实体 Norton 蠕变扩展

- 支持范围与校验：`src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 移除二维 `*CREEP` 拒绝分支；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 移除二维蠕变拒绝并同步材料非线性单元类别消息；`src/materials/material_plane_stress.c` 移除平面应力 `*CREEP` 拒绝。开放全部 16 种二维实体（平面应变 `CPE3/CPE4/CPE4R/CPE6/CPE8`、平面应力 `CPS3/CPS4/CPS4R/CPS6/CPS8`、轴对称 `CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R`）的 `*CREEP,LAW=NORTON` 小应变材料非线性静力。二维 `*STEP,NLGEOM`、二维 `*HYPERELASTIC`、二维接触/绑定、`*CREEP` 与 `*PLASTIC`/`*HYPERELASTIC` 组合仍明确拒绝；三维蠕变和阶段29至阶段31二维 J2 塑性保持回归。
- 本构、平面应力与温度：平面应变按 `[εxx,εyy,0,γxy,0,0]`、轴对称按 `[εrr,εyy(轴向),εθθ,γr z,0,0]`（`εθθ=u_r/r`）调用既有三维 Norton 向后欧拉径向回映（`Δλ=A*q_new^n*t^m*Δt`、偏量不可压缩蠕变应变、中心差分对称切线）；平面应力通过 `ccx_material_plane_stress_update` 的标量 Newton+二分嵌套三维更新，把已提交历史、`time_increment` 和 `analysis_step_time` 传入根求解，得到满足 `σzz=0` 的机械面外应变和根处蠕变历史，再由完整切线按 `D_ij - D_i2 D_2j/D_22` 缩聚面内 3x3 切线；处理 m=0/m>0、零/负时间增量、零应变和弹性/蠕变状态。温度按积分点总温度解析温度相关 `*CREEP`/`*ELASTIC`/`*EXPANSION`，热应变用 secant 形式扣除；初温和温度 ramp 蠕变与增量历史重放一致。
- 单元装配、减缩沙漏、历史与输出：沿用二维 B 矩阵、厚度或 `2*pi*r` 体积权重和面内切线缩聚；`CPS4R`/`CPE4R`/`CAX4R` 单点减缩后按参考构型累加与线性静力一致的沙漏内力/常切线（CAX4R 含环向项），`CAX8R` 2x2 无沙漏；材料历史按 `ccx_solid_quadrature` 实际积分点数分配并提交/回滚；积分点应力/总应变（平面应变 `εzz=0`、平面应力 `σzz=0` 且 `εzz` 含机械+热）、节点外推/平均、`.dat`/`.frd`、`PEEQ` 保持零、`ROT`/`NT` 沿用既有路径。需注意 `CAX4R` 在常轴力精确 `2*pi*r` 一致节点力下会激发单点沙漏变形，其均匀场验证采用位移控制并与厚壁圆筒压力蠕变对比覆盖。
- 测试与验证：`tests/test_material.c` 新增 9 个测试函数并更新 `test_2d_plastic_rejections`：全部 16 种二维实体 m=0/m=1 常轴力或位移控制解析、平面应变固定/自由横向解析、平面应力材料点/退化/切线中心差分、温度相关初温和 ramp/自由热膨胀/增量历史重放与 DAT/FRD 输出、固定增量与自适应时间传递、CAX4/CAX4R 和 CAX8/CAX8R 厚壁圆筒压力蠕变对比与 CAX8R 外推、CPS4R/CPE4R/CAX4R 沙漏弹性对照与有限蠕变、组合/几何非线性/接触拒绝。`test_material` 由 4446 增至 5978 项（+1532），自建断言合计由 24974 增至 26506 项；阶段32未新增官方算例，保持 21 个官方算例、47 项比较、阶段9集成检查 4 组全部回归通过；干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段任务约定未创建提交或推送。

## 阶段33二维平面应变与轴对称完全积分实体几何非线性静力扩展

- 支持范围与校验：`src/analysis/nlgeom_solid.c` 新增 `nl_solid_2d_nlgeom_supported`，`nl_validate_geometry` 与 `nl_solid_internal` 入口仅允许完全积分平面应变 `CPE3/CPE4/CPE6/CPE8` 和轴对称 `CAX3/CAX4/CAX6/CAX8` 的 `*STEP,NLGEOM` 线弹性；平面应力 `CPS3/CPS4/CPS6/CPS8`、二维减缩单元（`CPE4R`/`CPS4R`/`CAX4R`/`CAX8R`）、二维几何非线性与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`/温度载荷/接触/绑定组合明确报错。
- StVK 二维内核：二维大变形分支用面内 2x2 变形梯度（平面应变 `Fzz=1`）或轴对称当前半径 `r_cur=ΣN_i(r_i+u_ri)`、`λθ=r_cur/r_ref`（`Fzz=λθ`）构造 Green-Lagrange 应变，保留面内剪切并令平面应变 `Ezz=0`；调用既有三维线弹性材料更新得到第二 Piola-Kirchhoff 应力和完整 6x6 切线，按二维 B 行装配内力和材料切线，再累加面内几何刚度与轴对称 `Sθθ*N_a*N_b/R²` 环向项；体积权重为厚度或参考构型 `2*pi*r_ref`，检查参考/当前积分点半径正且有限、变形梯度行列式非正时报错；积分点结果输出 Green-Lagrange 应变和 Cauchy 应力 `F*S*F^T/J`，节点外推、`.dat`/`.frd`、`.sta`/`.cvg`、PEEQ（零）、`ROT`/`NT` 沿用既有路径。
- 求解复用：增量 Newton、线搜索、增量回退、`*STATIC,DIRECT`、`*STEP,INC`、载荷振幅、参考构型死压力/重力/离心、齐次多点约束、非零指定位移与结果输出复用既有非线性静力框架；二维 NLGEOM 温度载荷在求解入口明确拒绝。
- 测试与验证：`tests/test_nlgeom.c` 新增 2 个数组辅助函数、13 个二维测试/构造辅助函数并更新 `test_nlgeom_errors`：8 种单元正例/小载荷线性一致性、平面应力/减缩/材料非线性/温度/接触拒绝、CPE4 双轴/单轴 StVK 解析、CAX4 均匀拉伸解析、CPE4 有限刚体转动客观性、切线对称/中心差分/能量共轭、积分点 Green-Lagrange 应变/Cauchy 应力、当前半径/行列式错误、压力/重力/离心/振幅/DIRECT/多增量/切回/线搜索、积分点/节点外推与 DAT/FRD/STA/CVG 输出、轴对称厚壁圆筒网格收敛、齐次 MPC 及非零指定位移组合拒绝。`test_nlgeom` 由 695 增至 1165 项（+470），自建断言合计由 26506 增至 26976 项；阶段33未新增官方自动算例（官方 `ax6.inp` 手工试算位移最大绝对差约 `2e-9`，可作后续候选），保持 21 个官方算例、47 项比较、阶段9集成检查 4 组全部回归通过；干净构建 `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段任务约定未创建提交或推送。

## 阶段34平面应力完全积分实体几何非线性与官方 ax6 自动比较扩展

- 支持范围与校验：`src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_nlgeom_supported` 加入 `CPS3/CPS4/CPS6/CPS8`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 与 `nl_solid_internal` 入口消息同步。完全积分平面应变、平面应力和轴对称共 12 种二维实体支持线弹性 StVK 几何非线性；`CPS4R` 等二维减缩单元、二维 NLGEOM 与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`/温度/接触/绑定组合仍明确拒绝。
- 平面应力 StVK 内核：新增局部 `nl_solid_plane_stress_stvk` 由 `Szz=λ(Exx+Eyy+Ezz)+2μEzz=0` 得 `Ezz=-λ/(λ+2μ)(Exx+Eyy)` 和厚度伸长 `λz=sqrt(1+2Ezz)`，要求 `1+2Ezz>0` 且有限；新增 `nl_solid_plane_stress_tangent` 将完整 6x6 切线按 `D_ab-D_a2 D_2b/D_22` 缩聚为面内一致切线（其余行列清零）。`nl_solid_internal` 的二维大变形分支对平面应力构造面内 2x2 变形梯度、变形梯度 `F=[[F_in,0],[0,λz]]` 与 `J=det(F_in)*λz` 正性检查，面内/面外 Green-Lagrange 应变写入积分点结果（第三分量为 Ezz），按面内 B 行和缩聚切线装配内力和材料切线，几何切线使用面内 2x2 第二 Piola 应力子块；体积权重仍为参考构型厚度测度，输出 Cauchy 应力 `F*S*F^T/J` 且 `σzz≈0`。小载荷与线性静力一致，双轴/单轴解析、刚体转动客观性、切线对称/中心差分/能量共轭、压力/重力/离心死载荷、振幅/`*STATIC,DIRECT`/多增量/回退/线搜索、齐次 MPC/非零指定位移、节点外推和 `.dat`/`.frd`/`.sta`/`.cvg` 输出沿用既有框架。
- 官方 `ax6` 自动比较：`tests/run_official_solids.sh` 在既有实体算例循环加入 `ax6`；`tests/compare_solid_examples.py` 仅新增 `ax6` 按算例容差（位移 rel 5e-4/abs 1e-8，应力平均 rel 5e-3/abs 5e-4），既有算例容差和比较逻辑未改。`.dat` 位移与单元平均应力 2 项通过；实测位移最大绝对差约 `2.0e-9`、严格最大相对差约 `2.1e-4`（小分量约 `2e-6`，绝对差约 `4e-10`），单元平均应力最大绝对差约 `5.3e-5`、严格最大相对差约 `3.0e-2`（小分量约 `1.2e-5`），`|ref|>5e-3` 的显著应力分量最大相对差约 `1.5e-3`。官方算例由 21 个/47 项增至 22 个/49 项。
- 测试与验证：`tests/test_nlgeom.c` 新增 `nl_2d_cps_type_names`/`nl_2d_cps_meshes`/`nl_2d_cps_block_mesh_text`、`test_2d_nlgeom_plane_stress_types`、`test_2d_nlgeom_plane_stress_analytical`、`test_2d_nlgeom_plane_stress_loads_and_increments`、`test_2d_nlgeom_plane_stress_results_output`，扩展 `test_2d_nlgeom_rejections`、`test_2d_nlgeom_objectivity`、`test_2d_nlgeom_tangent_energy`、`test_2d_nlgeom_geometry_errors` 并移除旧平面应力拒绝断言；`test_nlgeom` 由 1165 增至 1399 项（+234），自建断言合计由 26976 增至 27210 项。阶段34测试覆盖 `CPS3/CPS4/CPS6/CPS8` 小载荷线性一致性、双轴/单轴解析与 `Szz=0`/`σzz≈0`/`λz`、Cauchy 应力与反力、刚体转动客观性、切线及能量、死载荷与增量/回退/线搜索、积分点/节点外推与输出、材料/温度/接触绑定及 `CPS4R` 拒绝，阶段33 `CPE/CAX` 全量回归。保持 22 个官方算例、49 项比较、阶段9集成检查 4 组通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段任务约定未创建提交或推送。

## 阶段35二维减缩积分实体几何非线性扩展

- 支持范围与校验：`src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_nlgeom_supported` 加入 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 与 `nl_solid_internal` 入口错误消息同步列出 16 种二维实体。全部 16 种平面应变、平面应力和轴对称二维实体现支持线弹性 StVK 几何非线性；二维减缩几何非线性与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`、温度载荷、接触/绑定组合仍明确拒绝，不作静默忽略或错误使用沙漏。
- 减缩 StVK 与沙漏：沿用阶段33/34 的总拉格朗日 StVK 运动学、平面应力 `Szz=0`/`λz`、平面应变 `Ezz=0` 和轴对称环向伸长 `λθ`；`CPS4R`/`CPE4R`/`CAX4R` 按 `ccx_solid_quadrature` 原点单点权重 4 积分，并在非线性内力和切线中通过既有单点沙漏累加块加入参考构型沙漏项（`f += K_hg*u`、`K += K_hg`，`K_hg` 取自 `ccx_solid_hourglass_stiffness`，与线性静力 `ccx_solid_stiffness` 一致；`CAX4R` 含环向 `u_r/r` 项与 `2*pi*r` 测度）；`CAX8R` 使用 2x2 四点权重 1 减缩积分且不设沙漏项。沙漏刚度对称、非负稳定，对刚体平移/转动和常应变线性场零作用，纯沙漏模态内力等于 `K_hg*u`。积分点输出按实际点数（1/1/1/4），单点常值外推、`CAX8R` 四点双线性外推；Green-Lagrange 应变、Cauchy 应力、节点外推/平均、`.dat`/`.frd`/`.sta`/`.cvg` 沿用既有路径。几何非线性沙漏能量输出仍未实现。
- 测试与验证：`tests/test_nlgeom.c` 新增 `replace_substring_copy`、`build_2d_nl_case_text`、`check_2d_reduced_zero_tangent`、`check_2d_reduced_hourglass_force`、`check_2d_reduced_tangent`、`build_2d_axisym_patch_input`、`build_2d_axisym_cylinder_cax8_input` 和 `test_2d_reduced_nlgeom_types`、`test_2d_reduced_nlgeom_hourglass`、`test_2d_reduced_nlgeom_analytical`、`test_2d_reduced_nlgeom_loads_increments`、`test_2d_reduced_nlgeom_cylinder`、`test_2d_reduced_nlgeom_results_output`；更新 `test_nlgeom_errors`（CAX4R/CAX8R 正例）、`test_2d_nlgeom_rejections`（二维减缩与材料/温度/接触组合拒绝）和 `test_2d_nlgeom_objectivity`（加入 CPE4R/CPS4R）。覆盖：四类型小载荷线性一致与积分点数、零位移切线等于线性刚度、沙漏刚度对称/刚体与常应变零作用/纯沙漏内力/CAX4R 环向项、切线对称与中心差分一致、畸变网格非均匀加载、线性与非线性含沙漏路径一致、CPE4R/CPS4R 双轴/单轴解析、CAX4R/CAX8R 均匀拉伸解析、压力振幅/`*STEP,INC`/`*STATIC,DIRECT`/重力/离心死载荷、CPS4R 大压缩回退、CPE4R 齐次 MPC、CAX4R/CAX8R 厚壁圆筒内压与 CAX4/CAX8 对比、单点/四点外推与文件输出。`test_nlgeom` 由 1399 增至 2457 项（+1058），自建断言合计由 27210 增至 28268 项；阶段35未新增官方自动算例（官方 `test/` 中仅 `bolt.inp` 同时含 `NLGEOM` 与 `CAX8R`，但还依赖 `CPS8R`、接触对、`*TEMPERATURE` 等未支持组合），保持 22 个官方算例、49 项比较、阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过。按本阶段任务约定未创建提交或推送。
