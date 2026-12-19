# 阶段1至阶段9数值库使用与替代登记表

阶段26源码目录拆分后，下列历史条目中的 `src/*.c` 概念路径按 `records/layout.md` 的旧新路径对应关系映射到 `src/<模块>/` 下的源文件；外部数值库仍只有 SPOOLES 和 ARPACK，适配逻辑和调用方式不变。当前 SPOOLES/ARPACK 适配文件位于 `src/solver/solver_spooles.c`、`src/solver/solver_arpack.c`，非线性静力和动力学入口位于 `src/analysis/nlgeom*.c`、`src/analysis/dynamics*.c`。

## 允许调用的外部数值库

| 库 | 用途 | 适配位置 | 状态 |
| --- | --- | --- | --- |
| SPOOLES 2.2 | 线性静力方程组、模态/屈曲位移反迭代中移位刚度方程的稀疏直接求解；非线性自由方程数大于 800 时的对称切线回退求解；隐式动力质量初始加速度和每步有效动力刚度求解 | `src/solver/solver_spooles.c`、`src/solver/solver_arpack.c`、`src/analysis/nlgeom*.c`、`src/analysis/dynamics*.c` | 阶段1至阶段8已使用 |
| ARPACK 2.1 | 对称广义特征值问题的隐式重启 Lanczos | `src/solver/solver_arpack.c` | 阶段4已使用 |

## SPOOLES 适配约定

- 新程序侧方程数、行列索引和自由度为 64 位；调用前检查是否超出 SPOOLES 的 32 位整数范围。
- 稀疏条目按行列排序并合并重复项，只保留上三角条目后写入 `InpMtx`，避免对称项被重复计入。
- 采用 `SPOOLES_REAL`、`SPOOLES_SYMMETRIC`、`SPOOLES_NO_PIVOTING` 和 `NO_LOCK`。
- 适配层只负责数据转换、调用和对象生命周期管理，不在其中加入结构物理逻辑。
- 新程序调用 `dsaupd_`/`dseupd_` 的对称位移反迭代模式，不调用旧 `Lib/` 的 SLATEC、LAPACK、TOMS 例程，也不链接旧 `Solver/` 封装。

## ARPACK 适配约定

- 新程序方程数和自由度为 64 位；调用 ARPACK 前检查是否超出 32 位整数范围，并将方程数、请求数量、工作区长度转换为库接口的 32 位整数。
- 阶段9在模态/屈曲入口分配工作数组前把请求模态数限制到实际自由方程数以内；ARPACK 适配层仍把方程数大于 1 时的请求数限制到方程数减 1，再转换为 32 位整数。
- 求解 `A*x=lambda*B*x`，采用 `MODE=3`、`BMAT='G'`、`WHICH='LA'`、零位移，`OP*x=A^{-1}*(B*x)`；每次反迭代的 `A` 方程通过 SPOOLES 适配层求解。
- 适配层只进行稀疏矩阵向量乘、位移反迭代回调、工作区和特征向量转换；不在其中加入结构物理逻辑。
- 链接 `libarpack_INTEL.a` 和 Fortran 运行时库，新程序的计算部分仍全部由 C 代码组织。

## 局部实现替代

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 桁架长度、方向和刚度 | `src/element.c` | 两节点轴向常应变桁架 |
| 桁架质量矩阵和轴力几何刚度 | `src/element.c` | 一致质量与横向投影几何刚度 |
| 实体形状函数和自然/整体导数 | `src/solid.c` | 三角形、四边形、四面体、六面体、六节点和十五节点楔形 |
| 实体完全积分规则 | `src/solid.c` | 平面、三维和楔形一阶/二阶积分规则 |
| 实体刚度、B 矩阵、压力、体力和热载荷 | `src/solid.c` | 六分量应变和材料矩阵，楔形面按三角形/四边形分别积分 |
| 实体一致质量和初始应力刚度 | `src/solid.c` | `∫ρN^T N dv` 和 `∫∇N^T σ ∇N dv` |
| 积分点结果向节点外推 | `src/solid.c` | 最小二乘多项式外推，覆盖楔形的低阶多项式基 |
| 轴对称减缩积分规则与节点外推 | `src/solid.c` | `CAX4R` 原点单点（权重 4）、`CAX8R` 2x2（4 点权重 1）；`CAX8R` 采用 4 项双线性外推基，`CAX4R` 单点常值外推 |
| 轴对称减缩单元沙漏稳定 | `src/solid.c` | 正交沙漏模态相对 `{1,r,z}` 正交化，按 `2*pi*r` 测度积分物理梯度，径向分量加入环向 `u_r/r` 项，系数 0.01 乘剪切模量；`CAX8R` 不设沙漏项 |
| 梁几何、局部坐标系和 Timoshenko 梁刚度 | `src/beam.c` | B31 使用闭式 Timoshenko 刚度；B32 使用二次插值和两点减缩积分 |
| 梁分布载荷、重力和轴向应力 | `src/beam.c` | 一致节点力和轴向应变计算 |
| 梁一致质量和轴力几何刚度 | `src/beam.c` | B31 Euler-Bernoulli 弯曲一致质量、轴力 Hermitian/二次几何刚度 |
| 平壳膜、Mindlin 弯曲和横向剪切刚度 | `src/shell.c` | 平面应力膜矩阵、弯曲矩阵、减缩剪切积分和刚体兼容钻转稳定 |
| 壳压力、重力和中面膜应力 | `src/shell.c` | 面内积分和局部到整体张量变换 |
| 壳一致质量和面内预应力几何刚度 | `src/shell.c` | 平动/转动惯量和横向挠度初始应力项 |
| 弹簧/阻尼器刚度 | `src/connection.c` | 线性 SPRINGA/1/2；阻尼器静态零刚度 |
| 非线性弹簧曲线求值与切线 | `src/model/model_spring.c`、`src/elements/connection.c` | 本地分段线性插值、端点常值零切线外推、内部断点右侧斜率、SPRINGA 当前构型几何切线及 SPRING1/2 固定方向切线；未引入外部数值库 |
| 多点约束自由度消元 | `src/analysis.c` | 依赖自由度递归消去并合并自由方程系数 |
| 单元面节点展开 | `src/model.c` | 实体、楔形和壳的面节点映射 |
| 稀疏条目排序与重复项合并 | `src/solver_spooles.c` | 为 SPOOLES 输入准备无重复上三角条目 |
| 悬空自由度检查 | `src/analysis.c` | 在自由方程空间按变换后的总刚对角线检查 |
| 几何非线性稠密非对称线性求解 | `src/nlgeom.c` | 自由方程数不超过 800 时用部分主元高斯消元求解完整切线，保留共旋梁/壳的非对称项 |
| 几何非线性实体/桁架/梁/壳/弹簧切线 | `src/nlgeom.c` | 实体/桁架/弹簧解析切线；梁/壳中心差分数值切线 |
| J2 塑性径向回映与一致切线 | `src/material_nl.c` | 屈服曲线插值/外推、无迭代二分法求解一致性参数、解析一致切线（含工程剪应变度量） |
| Neo-Hooke 应力与材料切线 | `src/material_nl.c` | 由右 Cauchy-Green 张量解析计算第二 Piola-Kirchhoff 应力；材料切线由应力对 Green-Lagrange 工程应变中心差分并对称化 |
| 积分点材料状态提交/回滚 | `src/material_nl.c`、`src/nlgeom.c` | 已提交历史与试验历史分离；线搜索和失败增量不修改已提交历史，收敛增量后重新装配并提交 |
| 载荷振幅插值 | `src/model.c`、`src/nlgeom.c` | 分段线性插值、端点截断、振幅转折点限制增量目标时间 |
| 接触主面最近点投影 | `src/contact.c` | 三角形/四边形线性与二次面形函数，候选初值、自然坐标限制和二维 Gauss-Newton 投影；读取参考或当前构型坐标 |
| 接触法向罚公式与面积加权 | `src/contact.c` | 局部计算间隙、法向压力、残差力、局部切线；从节点面积按单元面面积均分或相邻面近似 |
| 库仑摩擦返回与接触状态更新 | `src/contact.c` | 局部粘着/滑动返回、切向应力限制、滑移累积；增量收敛后提交试验状态 |
| 绑定投影与罚函数约束 | `src/contact.c`、`src/nlgeom.c` | 参考构型最近点投影和形函数权重罚函数；初始结构切线最大对角值估算绑定罚刚度 |
| 接触/绑定全局装配回调 | `src/nlgeom.c` | 将接触局部节点力和切线映射到自由方程；SPOOLES 回退路径对局部切线对称化 |
| 非实体非线性温度材料平均解析与热应变 | `src/nlgeom.c` | 按与线性静力一致的单元平均总温度（B32/B32R 使用 (1,4,1)/6 权重，其余算术平均）更新桁架/梁/壳材料副本，温度相关膨胀转换为平均温度区间 secant 等效系数，壳刚度按温度相关材料重建；桁架 Green-Lagrange、梁共旋局部轴向、壳局部膜内力和结果中扣除热应变，不新增外部数值库依赖 |
| 隐式 HHT-α 时间积分 | `src/dynamics.c` | 一致质量、Rayleigh/阻尼器阻尼和 HHT-α 有效刚度/右端组合；每步调用 SPOOLES 求解 |
| 显式中心差分与稳定步长 | `src/dynamics.c` | 集中质量行和、速度 Verlet/中心差分、Gershgorin 最大频率界和 `0.8` 稳定安全系数 |
| 动力学载荷分组与振幅求值 | `src/dynamics.c` | 按 `*AMPLITUDE` 分组预装配载荷向量并在分析步时间线性组合；无振幅动载荷保持常值 |
| 动力学初始条件与预载衔接 | `src/dynamics.c`、`src/analysis.c` | 初始位移/速度按自由度和多点约束展开检查；静力预载结果转换为动力初始位移 |
| 动力学节点残差与应变能 | `src/dynamics.c` | 用单元局部 K/M/C 计算整体动态残差和 `0.5*u^T*K*u` 节点分配应变能 |
| 动力学时间快照与输出 | `src/dynamics.c`、`src/output.c` | 动态时间/增量/位移/速度/加速度/反力/能量快照，动态 FRD/DAT/STA 输出 |

阶段8和阶段9仍未引入新的外部数值库；HHT-α/Newmark 时间积分、显式中心差分、Gershgorin 稳定步长估算、Rayleigh 阻尼矩阵、阻尼器阻尼、动力学载荷分组与快照输出均为局部实现。频响和模态叠加动力学尚未实现，没有移植或重建通用数值库。

## 阶段10扩展后的数值实现登记

阶段10未新增外部数值库，仍只调用 SPOOLES 和 ARPACK；新增计算均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 非零指定位移右端项与反力 | `src/analysis.c`、`src/nlgeom.c` | 线性静力在自由方程右端扣除 `K_fp u_p`；非线性静力把指定值直接放入整体位移并只对自由方程装配残差/切线 |
| 温度载荷（桁架/梁/壳） | `src/element.c`、`src/beam.c`、`src/shell.c` | 常热膨胀系数下按形函数积分生成等效节点热载荷，并在结果应力中扣除热应变 |
| 梁截面几何性质 | `src/beam_section.c` | RECT/CIRC/PIPE/BOX 的面积、惯性矩、扭转常数和有效剪切面积；PIPE/BOX 采用解析/薄壁封闭公式 |
| 超弹性应力与切线 | `src/hyperelastic.c`、`src/material_nl.c` | 4 种可压缩超弹性模型的能量、解析第二 Piola-Kirchhoff 应力和 Green-Lagrange 工程应变中心差分切线 |
| C3D20R 积分与节点外推 | `src/solid.c`、`src/element_types.c` | 2x2x2 Gauss 8 点积分；外推采用 8 项三线性基，节点自然坐标按 HEX20 顺序 |
| 接触压力-过盈律 | `src/contact.c` | LINEAR、HARD（50E 等效刚度）、EXPONENTIAL（`p=p0 exp(-beta g)`, `beta=ln(100)/c0`）及一致切线；TIE `ADJUST=YES` 投影偏移 |
| 非线性多点约束消元 | `src/nlgeom.c` | 与线性静力一致的依赖自由度展开、外载/内力投影和 `A^T K A` 切线变换 |
| 非线性增量历史 | `src/nlgeom.c`、`src/output.c` | 每个收敛增量的时间、迭代数和相对残差写入 `.sta`/`.cvg` |
| PEEQ 文本输出 | `src/output.c` | 从 `element_equivalent_plastic_strain` 按单元积分点写出 DAT 块 |

## 阶段11材料扩展后的数值实现登记

阶段11仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；新增计算均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 随动/混合硬化曲线插值和径向回映 | `src/material_nl.c` | 分段线性屈服曲线插值（首点归零、末段外推）、`KINEMATIC/COMBINED` 一致性参数二分求解、背应力与塑性应变历史更新 |
| 随动/混合硬化材料切线 | `src/material_nl.c` | 对总应变工程六分量中心差分（12 次应力更新）并对称化；弹性状态使用线弹性矩阵 |
| 3x3 对称矩阵 Jacobi 特征分解 | `src/hyperelastic.c` | 用于 Ogden 主伸长和主方向；局部循环 Jacobi 旋转，不调用外部线性代数库 |
| 高阶多项式超弹性能量与导数 | `src/hyperelastic.c` | 解析计算多项式应变能、`dU/dI1_bar`、`dU/dI2_bar` 和体积项导数，应力按 `a I+b C+c C^{-1}` 组装；N<=3 |
| 高阶超弹性参数跨行累计解析 | `src/input.c` | 累计 `*HYPERELASTIC` 字段并校验温度依赖和数据完整性；N=3 支持两行数据 |

## 阶段12减缩积分扩展后的数值实现登记

阶段12仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；新增计算均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 四节点/八节点单点减缩积分规则 | `src/solid.c` | `quad1_rule_points` 与 `hex1_rule_points`，自然坐标原点和参考权重 4/8 |
| 正交沙漏模态与稳定刚度 | `src/solid.c` | 自然坐标乘积模态对物理线性场作归一化 Gram-Schmidt 正交化；按 `∫|∇(Nγ)|²dV` 积分并乘剪切模量和系数 0.01；不调用外部线性代数库 |
| 减缩单元质量和体力完全积分 | `src/solid.c` | 质量和体力使用 2x2/2x2x2 完全积分视图，保证体积和总载荷精确 |
| C3D8R 非线性沙漏内力/切线 | `src/nlgeom.c` | 参考构型沙漏刚度乘总位移并加入内力和切线 |

## 阶段13轴对称单元扩展后的数值实现登记

阶段13仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；轴对称几何、积分和矩阵组装均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 轴对称积分测度与半径校验 | `src/solid.c` | `solid_integration_measure` 用形函数插值半径 `r=ΣN_i x_i`，乘 `2*pi*r` 得到体积权重，非正半径明确报错 |
| 轴对称应变-位移矩阵环向项 | `src/solid.c` | `build_b_matrix` 在二维 z 分量行加入 `N_i/r`，刚度、热载荷和结果共用 |
| 轴对称压力边积分 | `src/solid.c` | 边形函数插值半径并把压力线积分乘 `2*pi*r` |
| 轴对称柱坐标初始应力几何刚度 | `src/solid.c` | 径向位移分量梯度 `[∂N/∂r, N/r, ∂N/∂y]`，轴向分量梯度 `[∂N/∂r, 0, ∂N/∂y]`，按柱坐标应力重排后积分 |
| 轴对称截面可选厚度行 | `src/input.c` | 轴对称 `*SOLID SECTION` 允许零或一行厚度数据，省略按 1 占位，存在时校验为正且计算中忽略 |

## 阶段14 Norton 蠕变扩展后的数值实现登记

阶段14仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；蠕变积分和切线均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| Norton 蠕变向后欧拉径向回映 | `src/material_nl.c` 的 `material_norton_creep_evaluate` | 标量一致性方程 `Δλ - A*(q_tr-3GΔλ)^n*t^m*Δt = 0` 在 `[0,q_tr/(3G)]` 上二分求解，不调用外部非线性求解器 |
| 蠕变材料切线 | `src/material_nl.c` 的 `material_norton_creep_update` | 应力对总应变六分量中心差分并对称化；未蠕变时直接返回线弹性矩阵 |
| 增量时间传递与历史提交 | `src/nlgeom.c` 的 `CcxNlWorkspace.committed_time`、`nl_assemble_system`、`nl_solid_internal` | 以 `time - committed_time` 作为增量时间增量，沿用既有试验/已提交历史分离和收敛后提交机制 |

## 阶段15接触扩展后的数值实现登记

阶段15仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；TIED 接触和 CLEARANCE 间隙偏移均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| TIED 接触绑定缓存构建 | `src/contact.c` 的 `contact_build_tie_cache` 和 `ccx_contact_workspace_build` | 复用参考构型主面投影、形函数权重和绑定罚函数装配；TIED 接触对追加到绑定缓存数组并共享 `workspace->tie_stiffness` |
| 初始间隙偏移 | `src/contact.c` 的 `ccx_contact_workspace_build` 和 `contact_evaluate_node_law` | 按参考构型投影计算 `VALUE-g0` 并加到法向间隙，不修改节点坐标 |

## 阶段16温度相关材料扩展后的数值实现登记

阶段16仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；温度相关材料插值、secant 热应变和总温度传递均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 温度相关弹性/膨胀数据插值 | `src/material.c` 的 `ccx_material_elastic_properties`、`ccx_material_expansion_coefficient` | 温度分段线性插值，区间外截断到端点值；不调用外部插值库 |
| 温度相关热应变 secant 积分 | `src/material.c` 的 `ccx_elastic_thermal_strain_temperature` | `α(T_cur)*(T_cur-ZERO)-α(T_init)*(T_init-ZERO)`，常系数退化为 `α*(T_cur-T_init)` |
| 材料温度浅拷贝解析 | `src/material.c` 的 `ccx_material_resolve_temperature` | 按查询温度更新副本的 E、ν、α，共享数据点数组指针，不复制或释放内部数组 |
| 实体单元积分点温度解析 | `src/solid.c` 的 `solid_point_temperature` 与逐积分点材料矩阵 | 用形函数插值节点总温度，在刚度、热载荷、结果和沙漏中按温度求材料参数 |
| 非线性静力总温度传递 | `src/nlgeom.c` 的 `CcxNlWorkspace.temperature_total` 和 `nl_solid_internal` | 每增量计算节点总温度并逐积分点解析材料；非实体单元在缓存建立时按初始平均温度解析 |

## 阶段18离心体力载荷后的数值实现登记

阶段18仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；离心体力载荷、节点力积分和输出均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 旋转轴归一化与离心体力几何校验 | `src/model.c` 的 `ccx_model_add_centrifugal`、`src/analysis.c` 的 `ccx_analysis_validate_model` | 轴长度阈值 `1e-14`、单位化、平面/轴对称轴限制、材料密度、单元类别与重复 CENTRIF 校验，不调用外部库 |
| 实体离心体力积分 | `src/solid.c` 的 `ccx_solid_centrifugal_load` | 复用 `solid_load_quadrature` 与 `solid_integration_measure`，按 `N_i ρ ω² r_perp` 积分；平面乘厚度，轴对称乘 `2*pi*r`，减缩单元沿用质量/体力完全积分规则 |
| 桁架、梁和壳离心体力积分 | `src/element.c`、`src/beam.c`、`src/shell.c` 的 `ccx_*_centrifugal_load` | 沿/面上用既有形函数和高斯积分得到一致节点力，壳通过新增几何原点和局部轴计算积分点整体坐标；不调用外部积分库 |
| 线性/非线性静力载荷装配 | `src/analysis.c`、`src/nlgeom.c` 的分布载荷装配分支 | 线性静力与屈曲参考载荷共用装配；非线性静力在参考构型装配并按分析步时间/振幅缩放，不修改刚度、材料或接触算法 |
| `.dat` 离心力块输出 | `src/output.c` 的 `write_dat_centrifugal` | 从模型 `CCX_DLOAD_CENTRIF` 记录读取 ω² 并按既有单元打印集合写出；无新数值库 |

## 阶段20结果输出扩展后的数值实现登记

阶段20仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；结果外推、单元结果重算和文本/FRD 块写出均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 线性单元结果与节点聚合复用 | `src/analysis.c` 的 `analysis_collect_linear_results`、`ccx_analysis_evaluate_linear_results`；`include/analysis.h` | 从原线性静力结果循环抽取共享实现，按给定整体位移、节点温度和材料解析执行单元应力/应变、轴向结果、实体外推、节点权重平均和（静力路径）反力/内力累加；动力输出调用时传入空自由方程映射的哑数组，不调用外部库 |
| 动力快照 S/E 重算与输出 | `src/output.c` 的 `write_dat_dynamic_file`、`write_frd_dynamic_file`；`src/dynamics.c` 的 `dyn_output_stride` | 每个输出快照调用共享线性结果入口，写出积分点/节点 S/E 块；频率取输出项频率的局部最大公约数，不调用外部后处理库 |
| 节点等效塑性应变外推 | `src/nlgeom.c` 的 `nl_prepare_result`、`nl_collect_element_results`；`include/analysis.h` 的 `CcxStaticResult.nodal_equivalent_plastic_strain` | 使用既有最小二乘/外推规则处理单分量等效塑性应变，无新增数值库 |
| ROT/NT/PE 输出块 | `src/output.c` 的 `write_dat_rotation_values`、`write_dat_temperature`、`write_frd_rotation_values`、`write_frd_pe`；`src/input.c` 的分量解析和 `*STEP` 复位 | 固定列宽格式化写出；温度覆盖读取复用 `CcxAnalysisSpec` 温度记录，无新增数值库 |

## 阶段21壳节点厚度扩展后的数值实现登记

阶段21仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；节点厚度表、壳局部厚度插值和所有壳刚度/质量/载荷/几何刚度修改均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 节点厚度存储与校验 | `src/model.c` 的 `ccx_model_set_nodal_thickness`、`ccx_model_get_nodal_thickness`、`ccx_model_element_nodal_thickness`、`ccx_model_validate_nodal_thickness_sections` | 逐节点正有限厚度、重复定义检查和截面节点完整性检查，不使用外部库 |
| 壳厚度插值 | `include/shell.h` 的 `ccx_shell_geometry_init_nodal`、`ccx_shell_thickness_at`；`src/shell.c` 的 `shell_shape_thickness` | 复用既有壳形函数在积分点加权节点厚度；均匀节点厚度退化为统一厚度 |
| 局部厚度壳单元积分 | `src/shell.c` 的 `ccx_shell_stiffness`、`ccx_shell_mass`、`ccx_shell_geometric_stiffness`、`ccx_shell_gravity_load`、`ccx_shell_centrifugal_load`、`ccx_shell_thermal_load` | 各积分点按局部 `t`/`t³/12` 缩放既有矩阵和载荷积分，不改变壳高斯规则 |
| 壳几何构造与分析路径 | `src/analysis.c`、`src/dynamics.c`、`src/nlgeom.c` 的壳几何构造分支 | 从模型逐节点厚度构造 `CcxShellGeometry`，接入线性静力、模态/屈曲、动力和几何非线性；不改动 SPOOLES/ARPACK 适配层 |

## 阶段22表面分布压力扩展后的数值实现登记

阶段22仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；`*DSLOAD` 解析、表面展开和压力记录生成均在 C 代码中实现，压力节点力、装配、线性求解、增量迭代、模态/屈曲和动力时间积分全部复用既有路径。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| `*DSLOAD` 解析与振幅关联 | `src/input.c` 的 `BLOCK_DSLOAD`、`handle_dsload`、`parse_dsload_data` | 逐字段校验表面、标签和有限压力；查找表面和振幅索引，错误信息带行号；不调用外部解析库 |
| 表面压力逐单元展开 | `src/model.c` 的 `ccx_model_add_surface_pressure`、`include/model.h` 声明 | 遍历 `CcxSurface.faces`，按单元类别调用既有 `ccx_model_add_pressure` 或 `ccx_model_add_shell_pressure`，写入面编号/振幅索引；不新增数值库或矩阵运算 |
| 压力等效节点力与装配 | 复用 `src/solid.c` 的 `ccx_solid_pressure_load`、`src/shell.c` 的 `ccx_shell_pressure_load` 以及 `src/analysis.c`、`src/nlgeom.c`、`src/dynamics.c` 的既有分布载荷装配分支 | 不修改单元积分、装配和求解算法；线性/非线性/模态/屈曲/动力共用同一压力记录路径 |
| 官方 `beamd3` 比较 | `tests/run_official_solids.sh`、`tests/compare_solid_examples.py` | 只做 `.dat` 位移和单元平均应力的文本比较，沿用默认容差，不引入新的比较库 |

## 阶段23壳截面偏移扩展后的数值实现登记

阶段23仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；壳截面偏移的输入解析、几何变换和矩阵/载荷/结果修改均在 C 代码中实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 壳截面偏移输入与模型保存 | `src/input.c` 的 `handle_shell_section`/`parse_shell_section_data`；`src/model.c` 的 `ccx_model_add_shell_section_nodal_offset` | 有限数值校验、默认 0、与节点厚度组合拒绝；不调用外部解析或数值库 |
| 壳中面偏移变换 | `src/shell.c` 的 `shell_mid_offset`、`shell_apply_offset_matrix`、`shell_apply_offset_load`、`shell_mid_displacement`；`include/shell.h` 的偏移几何初始化接口 | 对每节点局部块执行 `T^T A T`（逐列/逐行稀疏组合）和 `T^T f`（平移-转角耦合），没有通用矩阵乘法库或动态稠密变换矩阵；零偏移直接跳过 |
| 壳刚度/质量/载荷/结果偏移化 | `src/shell.c` 的 `ccx_shell_stiffness`、`ccx_shell_mass`、`ccx_shell_geometric_stiffness`、`ccx_shell_gravity_load`、`ccx_shell_centrifugal_load`、`ccx_shell_thermal_load`、`ccx_shell_pressure_load`、`ccx_shell_integration_results` | 沿用既有壳高斯积分和平面应力材料矩阵；仅在局部矩阵/载荷/中面位移处插入偏移变换；离心积分点位置加入 `e*e3` |
| 分析路径与组合校验 | `src/analysis.c`、`src/dynamics.c`、`src/nlgeom.c` 的壳几何构造传入截面偏移；`src/input.c` 解析末接触/绑定拒绝；`src/nlgeom.c` 的 `model_has_shell_offset` | 复用既有线性静力、模态/屈曲、动力、预载和非线性入口；无新增外部求解器或并行 |


## 阶段24梁截面偏移扩展后的数值实现登记

阶段24仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；梁截面偏移输入解析、偏移几何与矩阵/载荷/结果变换均在 C 代码中实现，显式动力偏移模型求解质量方程复用既有 SPOOLES 适配层。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 梁截面偏移输入与模型保存 | `src/input.c` 的 `handle_beam_section`、`CcxParserState.beam_offset1/2`；`src/model.c` 的 `ccx_model_add_beam_section_offset` | 有限数值校验、默认 0、PIPE/BOX 非零拒绝；不调用外部解析或数值库 |
| 梁重心偏移矩阵/载荷变换 | `src/beam.c` 的 `beam_centroid_offset`、`beam_apply_offset_matrix`、`beam_apply_offset_load`；`include/beam.h` 的 `ccx_beam_distributed_load_section` | 固定最大 18×18 局部矩阵的逐节点 `T^T*K*T`/`T^T*f` 变换；零偏移直接跳过；无通用稠密矩阵库或动态变换矩阵分配 |
| 梁刚度/质量/几何刚度/载荷/结果偏移化 | `src/beam.c` 的 `ccx_beam_stiffness`、`ccx_beam_mass`、`ccx_beam_geometric_stiffness`、`ccx_beam_gravity_load`、`ccx_beam_centrifugal_load`、`ccx_beam_thermal_load`、`ccx_beam_axial_results` | 复用既有梁两点高斯积分和解析截面性质；仅在局部矩阵/载荷/位移处插入偏移变换；离心积分点位置加入重心偏移向量 |
| 显式动力偏移块集中质量 | `src/dynamics.c` 的 `model_has_beam_offset`、`dyn_beam_offset_transform`、`dyn_build_explicit_mass`、`dyn_run_explicit` | 偏移梁由零偏移质量行和（必要时局部对角）经 `G^T diag(D_c) G` 变换为节点块质量，非偏移单元沿用行和对角；仅在含梁偏移的显式模型逐增量调用 SPOOLES 求解质量方程，非偏移显式路径保持原对角除法 |
| 分析路径与组合校验 | `src/analysis.c`、`src/dynamics.c`、`src/nlgeom.c` 的梁几何构造与载荷装配传入截面；`src/input.c` 解析末接触/绑定拒绝；`src/nlgeom.c` 的 `model_has_beam_offset` | 复用既有线性静力、预载、模态/屈曲、动力、温度和非线性入口；无新增外部求解器或并行 |

阶段25仅复用既有 SPOOLES/ARPACK 适配和局部单元/材料实现，不引入新的外部数值库或线程。

## 阶段27线性刚性体约束后的数值实现登记

阶段27仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库；`*RIGID BODY` 解析、模型记录、刚性体线性 MPC 方程生成和从节点自由度类别校验均在 C 代码中实现，线性方程求解和依赖自由度消元完全复用既有线性静力路径。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| `*RIGID BODY` 解析与选项校验 | `src/input/input_rigid.c` 的 `handle_rigid_body`；`src/input/input_internal.h` 声明；`src/input/input.c` 关键字分派和解析末组合校验 | 解析 NSET/REF NODE/ROT NODE、整数节点号和节点集展开，拒绝 ELSET/未知选项/缺项/步内出现；展开节点集后调用模型接口；不调用外部解析库 |
| 刚性体记录与方程生成 | `src/model/model_rigid.c` 的 `ccx_model_add_rigid_body`、`ccx_model_validate_rigid_bodies`；`include/model.h` 的 `CcxRigidBody`/`CcxModel` 字段和公开声明；`src/model/model.c` 释放记录数组 | 按 `r=x_node-x_ref` 直接计算反对称系数 `c_jk`（线性组合，无通用矩阵库或动态稠密矩阵分配），校验从节点重复依赖；遍历单元检查梁/壳/二维/转动自由度类别，不引入额外数值算法 |
| 线性静力消元与活动自由度 | 复用 `src/analysis/analysis_static.c` 的依赖自由度递归消元、载荷/温度投影和反力恢复；`src/analysis/analysis.c` 的 `ccx_analysis_build_active_mask` 把刚性体方程引用自由度标为活动；新增线性静力/模态/屈曲/动力/非线性入口的刚性体拒绝检查 | 只生成齐次线性方程，SPOOLES 直接求解消元后的自由方程；没有新的线性求解器、迭代法或并行线程 |
| 官方 `beamprb` 比较 | `tests/compare_rigidbody_examples.py`、`tests/run_official_solids.sh` | 只读运行官方 `beamprb.inp` 并逐节点比较 FRD `DISP` 块；纯 Python 文本解析，不引入新的比较库 |

## 阶段28结果输出补全后的数值实现登记

阶段28仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；输出分量解析、温度/塑性标量块写出和动力输出频率控制均在 C 代码中实现，不改变求解器调用。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| `*NODE FILE,NT` 解析与标志复位 | `src/input/input_output.c` 的 `parse_node_file_data`；`src/input/input.c` 的 `BLOCK_NODE_FILE` 校验；`src/input/input_step.c` 的新步复位；`include/analysis.h` 的 `node_file_nt` | 仅登记布尔输出标志并复用既有选项校验，不调用外部解析库 |
| FRD `NDTEMP` 与 DAT 温度块 | `src/output/output_frd.c` 的 `write_frd_ndtemperature`；`src/output/output_dat.c` 的 `output_node_total_temperature`、`write_dat_temperature`；`src/output/output_internal.h` 声明 | 复用既有节点初始温度数组和 `*TEMPERATURE` 覆盖数组，按固定列宽格式化写出；无新增数值算法或库 |
| 动力 NT 与 PEEQ 输出 | `src/output/output_dynamic.c` 的 `write_dat_dynamic_file`、`src/output/output_frd.c` 的 `write_frd_dynamic_file`、`write_frd_pe`；`src/analysis/dynamics_state.c` 的 `dyn_output_stride`；`src/analysis/dynamics.c` 的输出拒绝检查 | 温度取节点初始温度，PEEQ 复用线性弹性零输出规则；输出频率纳入快照间隔最大公约数计算；不改变时间积分、材料或求解器路径 |
| 测试 | `tests/test_core.c`、`tests/test_eigen.c`、`tests/test_nlgeom.c`、`tests/test_dynamics.c` | 自建 C 断言与文本块检查，不引入新的比较库 |

## 阶段29二维平面应变与轴对称小应变 J2 塑性后的数值实现登记

阶段29仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；二维完全积分实体的应变构造、体积测度、内力/切线装配、温度材料解析和结果收集全部在既有 C 代码中实现，求解器调用与阶段28相同。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 二维实体类型范围校验 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_material_supported`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry`；`src/analysis/nlgeom_internal.h` 声明 | 仅登记型判断和错误分支，不引入数值库或动态分配 |
| 二维积分测度与 B 矩阵 | `src/analysis/nlgeom_solid.c` 的局部 `nl_solid_measure_2d`、`nl_solid_b_matrix_2d` | 直接复用既有形函数/雅可比结果；平面应变乘厚度，轴对称按 `2*pi*r` 局部积分，B 矩阵行顺序与三维六分量一致，不调用外部线性代数库 |
| 二维 J2 内力/切线装配 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` | 复用既有三维 `ccx_material_solid_update_step` 材料更新，按二维自由度和 B 行组装的直接稠密小矩阵循环；二维切线进入既有稠密（≤800 方程）或 SPOOLES 对称回退求解路径 |
| 二维温度与热应变 | `src/analysis/nlgeom_solid.c` 逐积分点调用 `ccx_material_resolve_temperature`、`ccx_elastic_thermal_strain_temperature` | 复用既有温度分段插值和 secant 热应变函数，无新增数值算法 |
| 二维历史、结果与测试 | `src/analysis/nlgeom.c`、`nlgeom_results.c` 的既有历史/积分点结果路径；`tests/test_material.c` | 按 `ccx_solid_quadrature` 点数分配历史；结果外推复用 `ccx_solid_extrapolate_to_nodes`；测试仅用 C 断言与既有文本输出解析，不引入新的比较库 |

## 阶段30平面应力小应变 J2 塑性后的数值实现登记

阶段30仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；平面应力面外应变标量求解、切线缩聚和二维单元分派均在既有 C 代码中实现，求解器调用与阶段29相同。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 平面应力面外应变求解 | 新增 `src/materials/material_plane_stress.c` 的局部 `material_plane_stress_evaluate`、`material_plane_stress_root`；`include/material_nl.h` 声明 | 标量 Newton 迭代（弹性横向收缩初值、步长限制、完整切线 `D_22`）加对称区间二分回退；局部标量运算，不调用通用线性代数或非线性库；每步嵌套调用既有 `ccx_material_solid_update_step`，失败时返回错误 |
| 平面应力缩聚一致切线 | `src/materials/material_plane_stress.c` 的 `ccx_material_plane_stress_update` | 由完整 6x6 切线按 `D_ij - D_i2 D_2j/D_22` 缩聚 3x3 面内切线并对称化；`D_22` 过小时对平面内应变做中心差分（`h=1e-7*max(1,|ε|)`）；其余切线条目置零，全部为局部稠密小矩阵运算 |
| 材料回映精度调整 | `src/materials/material_nl.c` 的 `material_j2_evaluate_hardening` | 随动/混合硬化回映二分容差由 `1e-14` 收紧到 `1e-16`，降低嵌套平面应力求解的应力求值噪声；仍为标量二分，不引入外部数值库 |
| 平面应力类型与单元装配 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_plane_stress_type`、`nl_solid_internal`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` | 复用二维 B 矩阵/积分测度、`ccx_material_resolve_temperature`、`ccx_elastic_thermal_strain_temperature` 和现有内力/切线装配循环；平面应力使用面内 B 行和缩聚切线，平面应力面内/面外结果写入既有 `CcxSolidPointResult`；无新增分配器或求解器 |
| 测试 | `tests/test_material.c` 的 4 个新增测试函数和扩展拒绝测试 | 仅使用 C 断言、既有结果数组和文本输出检查，不引入新的比较库或数值依赖 |

## 阶段31二维减缩积分实体小应变 J2 塑性后的数值实现登记

阶段31仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；二维减缩积分类型校验、单点沙漏内力/切线累加、减缩积分二维 J2 装配、温度材料解析和结果路径均在既有 C 代码中实现，求解器调用与阶段30相同。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 二维减缩类型判定 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_material_supported`、`nl_solid_plane_stress_type`、局部 `nl_solid_reduced_2d_hourglass_type`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 错误分支 | 仅类型判断和错误分支，不引入数值库或动态分配 |
| 单点减缩积分与沙漏内力/切线 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 复用既有 `ccx_solid_quadrature` 积分点循环和 `ccx_solid_hourglass_stiffness`；新增 `nl_solid_reduced_2d_hourglass_type` 条件分支 | 单点二维单元（`CPS4R`/`CPE4R`/`CAX4R`）在既有单点材料内力/切线后按参考构型累加 `K_hg*u` 和 `K_hg` 到局部自由自由度数组；`K_hg` 由既有沙漏模态 Gram-Schmidt 和 2x2 数值积分构造，无新增线性代数库；`CAX8R` 不进入沙漏分支 |
| 二维 J2 装配与积分测度 | `src/analysis/nlgeom_solid.c` 的既有 `nl_solid_measure_2d`、`nl_solid_b_matrix_2d`、平面应力分支和 `nl_solid_internal` | 复用阶段29/30二维 B 矩阵、厚度/`2*pi*r` 测度、`ccx_material_solid_update_step`、`ccx_material_plane_stress_update` 和局部小矩阵内力/切线循环；减缩规则只改变积分点数和权重，不新增数值算法 |
| 温度、历史与结果 | 复用 `ccx_material_resolve_temperature`、`ccx_elastic_thermal_strain_temperature`、`ccx_solid_extrapolate_to_nodes`、既有历史数组和输出路径 | 按 `ccx_solid_quadrature` 点数分配 `state_offset`；温度相关材料逐积分点解析；单点常值或 CAX8R 四点双线性基外推；无新增求解器或数值库 |
| 测试 | `tests/test_material.c` 新增 5 个测试函数并更新二维拒绝测试 | 仅使用 C 断言、既有结果数组和文本输出检查；厚壁圆筒塑性对比测试使用 CAX4R/CAX8R 与 CAX4/CAX8 自建算例，不引入新的比较库 |

## 阶段32二维实体 Norton 蠕变后的数值实现登记

阶段32仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；二维 Norton 蠕变复用既有三维 Norton 径向回映和二维平面应力标量求解，不新增求解器、矩阵库或并行依赖。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 二维蠕变类型校验与分派 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal`（移除二维 `*CREEP` 拒绝）；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` | 仅移除二维蠕变类型/材料拒绝分支并复用既有二维 B 矩阵、积分测度和装配循环；二维 `*STEP,NLGEOM`、二维超弹性、二维接触/绑定和蠕变-塑性/超弹性组合拒绝分支保持不变 |
| 平面应力蠕变面外应变求解 | `src/materials/material_plane_stress.c` 的 `ccx_material_plane_stress_update`、`material_plane_stress_root`（移除 `*CREEP` 拒绝；复用 `material_plane_stress_evaluate` 调用 `ccx_material_solid_update_step`） | 标量 Newton+对称区间二分嵌套既有三维 Norton 更新，传入时间增量、分析步时间和已提交历史；局部标量运算，不调用外部非线性求解器；缩聚 3x3 切线仍为局部稠密小矩阵运算 |
| 二维 Norton 本构与切线 | 复用 `src/materials/material_nl.c` 的 `material_norton_creep_evaluate`、`material_norton_creep_update`、`ccx_material_solid_update_step` | 平面应变/轴对称在完整六分量机械应变上调用既有向后欧拉径向回映与中心差分对称切线；无新增数值算法，仅扩展调用适用范围至二维应变向量 |
| 二维温度、历史与结果 | 复用 `ccx_material_resolve_temperature`、`ccx_elastic_thermal_strain_temperature`、`ccx_solid_quadrature` 点数分配、`ccx_solid_extrapolate_to_nodes` 与既有输出路径 | 逐积分点总温度解析温度相关 `*CREEP`/`*ELASTIC`/`*EXPANSION`，热应变 secant 扣除；按实际二维积分点数量（含减缩 1/4 点）提交/回滚历史；结果外推/节点平均/文本输出均复用既有实现，无新增库调用 |
| 测试 | `tests/test_material.c` 新增 9 个二维蠕变测试函数并更新 `test_2d_plastic_rejections` | 仅使用 C 断言、既有结果数组、文本输出检查及既有 `ccx_solid_extrapolate_to_nodes`/材料更新接口；不引入新的比较库、Python 依赖或数值库 |

## 阶段33二维完全积分实体几何非线性后的数值实现登记

阶段33仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；二维 StVK 的应变/应力/切线计算在既有 C 代码中完成，求解器调用与阶段32相同。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 二维大变形运动学与 B 矩阵 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 二维大变形分支，复用局部 `nl_solid_measure_2d` 测度 | 2x2 面内变形梯度和 3x3 轴对称环向伸长 `λθ` 的局部小矩阵运算（`F^T F`、3x3 行列式 `nl_mat3_det`、B 矩阵行），无新增数值库或动态分配 |
| 二维材料与几何切线 | 同一 `nl_solid_internal`；复用 `ccx_material_solid_update_step` 的三维线弹性矩阵与既有 `D` 装配循环 | 6x6 材料矩阵与 B 矩阵的小矩阵乘加（`B^T D B`）和面内 2x2 几何刚度、环向标量项，均位于单元循环内；无新求解器或并行依赖 |
| 积分点 Cauchy/Green-Lagrange 输出 | 同一 `nl_solid_internal` 的 `points` 分支；既有 `nlgeom_results.c` 的 `ccx_solid_extrapolate_to_nodes` | 3x3 `F*S*F^T/J` 局部乘加和 6x6/3x3 结果写出；节点外推和输出复用既有实现 |
| 增量求解与载荷 | `src/analysis/nlgeom.c`、`nlgeom_assembly.c` 既有 Newton/线搜索/增量回退/MPC/载荷装配路径 | 二维大变形复用同一全局求解流程，未新增线性代数、时间积分或外部库 |
| 测试 | `tests/test_nlgeom.c` 新增二维大变形测试与辅助函数 | 仅使用 C 断言、内部单元接口调用、既有结果数组和文本输出检查；未引入新 Python 依赖或比较库 |

## 阶段34平面应力完全积分实体几何非线性后的数值实现登记

阶段34仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；平面应力 StVK 的面外应变/伸长计算、面内切线缩聚和二维装配均在既有 C 代码中完成。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 平面应力 StVK 面外应变与厚度伸长 | `src/analysis/nlgeom_solid.c` 的局部 `nl_solid_plane_stress_stvk` | 由材料解析后的 E、ν 计算 λ、μ，按 `Ezz=-λ/(λ+2μ)(Exx+Eyy)` 和 `λz=sqrt(1+2Ezz)` 做局部标量运算，检查分母、有限性和 `1+2Ezz>0`；不调用外部库或动态分配 |
| 平面应力面内切线缩聚 | 同一文件的局部 `nl_solid_plane_stress_tangent` | 复制 6x6 切线并做 `D_ab-D_a2 D_2b/D_22` 局部标量缩聚，检查 `D_22` 正且有限；矩阵仅 6x6 局部小数组，不引入新的线性代数库 |
| 二维大变形装配与输出 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 二维大变形分支；复用 `nl_mat3_det`、既有三维材料更新与 `ccx_solid_extrapolate_to_nodes` | 3x3 变形梯度/行列式、B 矩阵、内力/材料/几何切线、`F*S*F^T/J` Cauchy 应力和 Green-Lagrange 应变输出均为单元内局部乘加；求解器调用与阶段33相同 |
| 官方 `ax6` 比较 | `tests/run_official_solids.sh`、`tests/compare_solid_examples.py` | 复用既有 `.dat` 位移/单元平均应力解析与 `math.isclose` 比较，仅新增 `ax6` 按算例容差；不引入新的 Python 依赖或数值库 |
| 测试 | `tests/test_nlgeom.c` 新增平面应力测试函数与辅助表并扩展拒绝/客观性/切线/几何错误测试 | 仅使用 C 断言、内部单元接口、既有结果数组和文本输出检查；不引入新比较库 |

## 阶段35二维减缩积分实体几何非线性后的数值实现登记

阶段35仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；二维减缩单元的大变形运动学、StVK 材料/几何切线、参考构型沙漏累加和结果外推均复用既有 C 实现。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 减缩积分规则与 StVK 内力/切线 | 既有 `ccx_solid_quadrature`（`CPS4R`/`CPE4R`/`CAX4R` 原点单点权重 4，`CAX8R` 2x2 四点权重 1）与 `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 二维大变形分支 | 复用阶段33/34 的面内变形梯度、Green-Lagrange 应变、三维材料更新、缩减切线、几何切线及积分点结果计算；无新数值库或动态分配 |
| 非线性沙漏项 | `nl_solid_internal` 既有单点沙漏累加块调用 `ccx_solid_hourglass_stiffness` | 按参考构型累加 `K_hg*u` 与 `K_hg`，与线性静力 `ccx_solid_stiffness` 的沙漏项一致；矩阵规模为单元自由度平方，不改变全局求解 |
| 类型校验 | `nl_solid_2d_nlgeom_supported`、`nl_validate_geometry` | 仅类型集合与错误消息扩展，无新增求解流程 |
| 测试 | `tests/test_nlgeom.c` 新增阶段35测试与辅助函数 | 仅使用 C 断言、内部单元接口、既有结果数组和文本输出检查；不引入新 Python 依赖或比较库 |

## 阶段36截面偏移组合扩展后的数值实现登记

阶段36仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；新增的梁偏移尺寸计算、壳变厚度偏移积分和显式动力壳偏移质量路径均由既有 C 代码完成。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| PIPE/BOX 梁偏移尺寸与重心偏移 | `src/elements/beam.c` 的 `beam_centroid_offset`；`src/analysis/dynamics_system.c` 的 `dyn_beam_offset_transform` | 根据截面形状将 `OFFSET1/OFFSET2` 乘以尺寸基准（RECT/CIRC `d1,d2`，PIPE 外径 `2R`，BOX `a,b`）得到局部 `r1,r2`；纯标量运算，无外部库 |
| 壳变厚度/偏移运动学与积分 | `src/elements/shell.c` 的 `shell_strain_matrices`、`ccx_shell_stiffness`、`ccx_shell_mass`、`ccx_shell_geometric_stiffness`、`ccx_shell_integration_results`；`src/elements/shell_loads.c` 的载荷函数 | 在既有面内/剪切/钻转积分点循环内计算 `t(ξ)`、`e(ξ)`、`de/dx/de/dy` 和相应膜/钻转矩阵，直接装配刚度与一致质量（含耦合/平行轴项），载荷在积分点直接形成平移与偏移力矩；全部为局部小矩阵运算，无新增线性代数库或动态分配 |
| 显式动力壳偏移质量 | `src/analysis/dynamics_state.c` 的 `dyn_build_explicit_mass` 对非零偏移壳复制局部一致质量块；`src/analysis/dynamics.c` 的 `use_offset_mass` 选择块质量路径 | 质量方程仍由既有 SPOOLES 适配接口求解，与阶段24偏移梁块质量共用同一装配/求解路径；零偏移壳仍使用既有对角集中质量路径，不改变数值库调用 |
| 测试 | `tests/test_core.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_dynamics.c`、`tests/test_nlgeom.c` | 仅使用 C 断言、既有单元/结果接口和既有输出检查；未引入新的比较库、Python 依赖或数值库 |

## 阶段37二维完全积分超弹性后的数值实现登记

阶段37仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；二维超弹性的变形梯度构造、平面应力厚度伸长标量求解、切线缩聚和单元装配均在既有 C 代码中完成。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 超弹性应力只求值接口 | `include/material_nl.h`、`src/materials/material_nl.c` 的 `ccx_material_hyperelastic_stress` | 由材料记录提取通用参数并调用既有 `ccx_hyperelastic_stress`；只做应力求值，不形成切线，供平面应力标量求根重复调用；无新增数值库或动态分配 |
| 二维平面应力厚度伸长求解 | `src/analysis/nlgeom_solid.c` 的局部 `nl_solid_hyperelastic_szz`、`nl_solid_plane_stress_hyperelastic_solve` | 以 `1/det(F_in)` 为初值，按倍增/减半扩展 `Szz=0` 异号区间，再以二分法求根；局部标量运算和 3x3 矩阵复制，检查有限性、正性与收敛容差；不调用外部非线性求解器 |
| 平面应力切线缩聚 | 复用 `src/analysis/nlgeom_solid.c` 的 `nl_solid_plane_stress_tangent` | 完整 6x6 超弹性材料切线按 `D_ab-D_a2 D_2b/D_22` 局部缩聚，检查 `D_22` 正且有限；矩阵为 6x6 局部小数组 |
| 二维超弹性装配、几何刚度与输出 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 二维大变形分支；复用既有 B 矩阵、积分测度、`nl_mat3_det` 和 Cauchy/Green-Lagrange 输出 | 平面应变 `Fzz=1`、轴对称环向伸长 `λθ`、平面应力 `Fzz=λz` 构造 `C=F^T F` 后调用既有 `ccx_hyperelastic_stress_tangent`；`B^T D B`、`B^T S`、面内/环向几何切线和 `F*S*F^T/J` 均为单元内局部乘加；无新增全局求解流程 |
| 类型校验与求解复用 | `nl_solid_2d_hyperelastic_supported`、`nl_validate_geometry`、`nl_solid_internal` 入口校验；`src/analysis/nlgeom.c`/`nlgeom_assembly.c` 既有增量、线搜索、回退、载荷和输出路径 | 仅类型集合、错误消息和材料组合检查扩展；二维超弹性复用既有 Newton、稠密/SPOOLES 求解和结果外推路径 |
| 测试 | `tests/test_nlgeom.c` 新增阶段37辅助函数与测试 | 独立解析参考解、二分横向伸长、内部单元缓存调用和既有结果数组检查；不引入新比较库、Python 依赖或数值库 |

## 阶段38二维减缩积分超弹性后的数值实现登记

阶段38仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；二维减缩超弹性复用阶段37二维超弹性内核、既有减缩积分规则和参考构型沙漏刚度，仅扩展类型集合、修正超弹性多项式沙漏剪切模量回退并补充测试。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 减缩类型校验与超弹性分派 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_hyperelastic_supported`、`nl_solid_internal`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` | 类型集合加入 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`，移除二维减缩超弹性专用拒绝分支；仅类型与错误分支变化，无新增数值库或动态分配 |
| 平面应力厚度伸长与切线缩聚 | 复用阶段37 `nl_solid_plane_stress_hyperelastic_solve`、`nl_solid_plane_stress_tangent` 及 `ccx_material_hyperelastic_stress`/`ccx_neo_hooke_stress_tangent` | 标量二分和 6x6 小矩阵缩聚；`CPS4R` 走既有平面应力路径，无新求解器或外部数值库 |
| 单点沙漏稳定 | `src/analysis/nlgeom_solid.c` 既有单点沙漏累加块调用 `ccx_solid_hourglass_stiffness`；`src/elements/solid_geometry.c` 的 `solid_hourglass_shear_modulus` | 单点单元按参考构型累加 `K_hg*u`/`K_hg`，`CAX4R` 含环向项与 `2*pi*r` 测度，`CAX8R` 无沙漏；修正模型 6/7 从 `hyperelastic_poly_c[0]` 与 `hyperelastic_poly_c[1]` 读取初始剪切模量，纯局部标量计算 |
| 积分点结果与输出 | 复用 `ccx_solid_extrapolate_to_nodes`、`src/analysis/nlgeom_results.c` 和既有输出路径 | 按实际减缩点数（1/1/1/4）输出、单点常值/CAX8R 四点双线性外推、`.dat`/`.frd`/`.sta`/`.cvg` 与增量历史；无新增库调用 |
| 测试 | `tests/test_nlgeom.c` 新增 2 个辅助函数和 9 个阶段38测试函数并更新拒绝测试 | 仅使用 C 断言、内部单元接口、既有结果数组和文本输出检查；不引入新比较库、Python 依赖或数值库 |

## 阶段39线性刚性体约束扩展后的数值实现登记

阶段39仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；`ELSET` 展开、刚性体记录、模态/屈曲/隐式动力投影与输出均复用既有 C 实现和求解器适配层。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| `ELSET` 展开与去重 | `src/input/input_rigid.c` 的 `rigid_body_expand_elset` | 遍历单元集合并校验三维实体类型，使用 `unsigned char` 节点标记数组按节点索引线性去重，跳过 REF/ROT；仅局部数组和 malloc/calloc，无新增库或线程 |
| 方程消元与质量/几何/阻尼投影 | 既有 `src/analysis/analysis_static.c` 的 `assemble_element_stiffness`、`resolve_dependent_dof`，`src/analysis/analysis_eigen.c` 与 `src/analysis/dynamics_system.c` 的 `dyn_assemble_element_matrix` | 继续通过 `T^T(·)T` 变换装配刚度、一致质量、几何刚度和阻尼，仅解除刚性体在模态/屈曲/隐式动力及预载路径的入口拒绝；结果收集和输出沿用既有路径 |
| 屈曲几何刚度零对角正则化 | `src/analysis/analysis_eigen.c`（ARPACK 调用前） | 对 `|diagonal_b| <= 1e-14*max|diagonal_b|` 的自由方程追加对角项 `1e-12*max|diagonal_b|` 到稀疏几何矩阵，避免小秩几何刚度（多零对角）导致 ARPACK `-9999` 不收敛；正则化仅改变零对角方向的无限特征值支路，有限屈曲因子精度不受影响，原矩阵完全为零时仍在 `entry_count_b==0` 明确报错；不改变 ARPACK 适配层接口 |
| 隐式动力与显式拒绝 | `src/analysis/dynamics.c` | 隐式动力复用既有 SPOOLES/质量方程求解，仅移除刚性体拒绝；显式对角集中质量路径与多点约束产生非对角耦合，入口明确报错，无新增求解器 |
| 测试 | `tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_dynamics.c` | 仅使用 C 断言、既有模型/结果数组、`ccx_output_write_eigen_results`/`ccx_output_write_results` 文本输出检查和解析公式；不引入新比较库、Python 依赖或数值库 |

## 阶段40接触压力-过盈律扩展后的数值实现登记

阶段40仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；LINEAR 第二/第三字段和 TABULAR 表格压力-过盈律均为局部标量/分段解析运算，表格数据由模型动态数组存储（`reserve_array` 倍增扩容），接触力与切线仍通过既有接触装配回调和 SPOOLES/稠密求解路径。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| LINEAR 扩展压力与切线 | `src/contact/contact.c` 的 `contact_evaluate_node_law`（`pressure_law==2`） | 用 `atan` 计算 `p=K*d*(0.5+atan(d/epsilon)/pi)` 及解析导数 `dp/dd`，无迭代求解或外部库；`epsilon=sigma_inf*pi/K` 在工作区构建时校验有限正性 |
| TABULAR 分段线性插值与端点外推 | `src/contact/contact.c` 的 `contact_evaluate_node_law`（`pressure_law==3`） | 对严格递增过盈表做 O(log N) 二分定位，局部线性插值和常值端点外推；切线为段斜率，无矩阵求逆或数值库调用 |
| 表格存储、校验与释放 | `src/model/model_contact.c` 的 `ccx_model_set_surface_behavior_tabular`/`ccx_model_add_surface_tabular_point`、`src/model/model.c` 释放循环、`src/input/input_contact.c` 解析 | `reserve_array` 动态扩容 `CcxContactTabularPoint` 数组（16 起始倍增），逐点检查有限性和严格递增；模型释放时按相互作用释放；无外部库 |
| 激活阈值与摩擦容量 | `contact_evaluate_node_law` 激活判断 `1e-10*(1+|x|)`/`c0`/`c0*sqrt(area)`/`1e-3*sqrt(area)`；摩擦容量 `mu*|p|`；TABULAR 摩擦缺省刚度取 `0.5*E` | 仅局部标量运算；接触工作区仍由既有 SPOOLES/稠密求解器求解，不改变全局方程规模 |
| 测试 | `tests/test_contact.c` 新增 6 个测试函数与接触装配回调/工作区辅助 | 仅使用 C 断言、`sqrt`/`atan` 解析公式、接触工作区试验状态、力/切线回调数组和既有结果数组；不引入新比较库、Python 依赖或数值库 |


## 阶段41接触结果输出扩展后的数值实现登记

阶段41仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；接触局部切向基由主面形函数导数、点积/叉积/平方根直接计算，接触输出解析与 DAT/FRD 文本写出使用 `snprintf`/`fprintf` 风格的既有 `write_text` 路径，不改变求解器、矩阵存储或方程规模。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 局部切向基构造 | `src/contact/contact_geometry.c` 的 `contact_tangent_basis`（由 `contact_project_surface` 调用） | 仅局部 3 维向量点积、叉积、范数和标量归一化；优先自然切向、去法向分量、退化轴回退，`tangent2 = normal × tangent1`；无新库、无动态分配、无线程 |
| 局部切向应力/相对位移分量 | `src/contact/contact.c` 的 `contact_evaluate_node_law`、`ccx_contact_fill_result` | 在既有接触节点状态更新后追加两个局部点积和状态字段复制，不改变压力-过盈律、摩擦返回映射、力/切线装配或 SPOOLES/稠密求解路径；数值为 `double`，状态字段随既有结构拷贝 |
| 关键字解析与频率/过滤 | `src/input/input_output.c`、`src/input/input.c`、`src/input/input_step.c` | 字符串比较、整数/双精度解析和既有动态/静态模型表面/节点集查找；过滤在输出时按节点号或面名线性扫描，无新数值算法 |
| FRD CONTACT 块与 DAT 接触块输出 | `src/output/output_frd.c` 的 `write_frd_contact`、`src/output/output_dat.c` 的 `write_contact_print_selected`/`write_dat_contact_print` | 复用既有 `write_text` 文本输出、`%10` 节点号和 `%12.5E`/`%13.6E` 格式化；仅遍历 `CcxStaticResult.contact_statuses` 数组，不重新求解或修改结果 |
| 测试 | `tests/test_contact.c` 新增 5 个文本解析/查找辅助、错误期望辅助和 4 个测试函数，扩展投影/摩擦测试 | 仅使用 C 断言、`strtod`/`strtoll`、`fopen`/`fgets` 文本读取和既有结果数组；不引入新比较库、Python 依赖或数值库 |

## 阶段42动力离心死载荷后的数值实现登记

阶段42仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库或线程；动力离心载荷复用既有单元体力积分和既有动力载荷分组/时间积分，输出只增加既有 `write_dat_centrifugal` 的时间参数与动态调用。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 动力离心单元等效节点力 | `src/analysis/dynamics_system.c` 的 `dyn_build_dload_local`；既有 `ccx_solid_centrifugal_load`、`ccx_truss_centrifugal_load`、`ccx_beam_centrifugal_load`、`ccx_shell_centrifugal_load`；既有 `dyn_build_solid_geometry`/`dyn_build_shell_geometry`/`dyn_build_beam_geometry` 与 `dyn_element_coordinates` | 与静力装配共用单元积分函数和几何构造（参考构型、材料正密度、平面/轴对称/减缩积分规则、梁/壳截面偏移），不新增数值算法、矩阵库或动态分配 |
| 动力载荷分组与时间缩放 | 既有 `dyn_build_load_set`、`dyn_evaluate_load_vector`、`dyn_dof_terms`、`dyn_scatter_load`；`src/analysis/dynamics.c` 的初末载荷求值；`src/analysis/dynamics_state.c` 的快照载荷 | 无振幅进入第 0 组常值；带振幅进入振幅索引+1组并按 `ccx_model_amplitude_value` 在分析步时间求值；`t=0` 初始加速度、隐式 `t_{n+1}`、显式 `t+h` 和快照反力/能量共用该机制，不新增时间积分或线性求解器 |
| 动力 `CENT` DAT 输出 | `src/output/output_dat.c` 的 `write_dat_centrifugal`（新增时间参数、供静态/动力共用）；`src/output/output_dynamic.c` 的 `write_dat_dynamic_file`；`src/output/output_internal.h`；`src/analysis/dynamics_state.c` 的 `dyn_output_stride` | 读取模型既有 `CCX_DLOAD_CENTRIF` 记录的输入 ω²，按单元打印频率和 ELSET 过滤写出；输出值不缩放；`dyn_output_stride` 将 `el_print_cent` 纳入快照间隔；仅 `write_text` 格式化，无新数值库 |
| 测试 | `tests/test_dynamics.c` 的 `read_dat_last_centrifugal`、`compare_centrifugal_static_dynamic` 及 4 个阶段42测试函数 | 仅使用 C 断言、既有解析/单元/结果接口和文本输出检查；不引入 Python 依赖、比较库或数值库 |

## 阶段43模态与屈曲结果输出扩展后的数值实现登记

阶段43仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库、线程或并行；模态/屈曲求解本身（刚度/质量/几何刚度装配、ARPACK 广义特征值、振型归一化与展开）未改动，新增的 S/E 结果复用既有线性静力单元结果入口，输出只增加按模态的文本格式化与模态选择逻辑。

| 计算 | 局部实现位置 | 说明 |
| --- | --- | --- |
| 按模态单元应力/应变 | `src/analysis/analysis_eigen.c` 的 `eigen_mode_results_requested`、`evaluate_eigen_mode_results`；既有 `ccx_analysis_evaluate_linear_results`、`analysis_collect_linear_results`；`include/analysis.h` 的 `CcxEigenResult.mode_results`；`src/analysis/analysis_results.c` 的 `ccx_eigen_result_free` | 对每个模态直接以 `mode_shapes` 中的整体 6 自由度振型向量调用既有线性静力单元结果入口，不新增本构、积分规则、B 矩阵或求逆算法；单元/节点结果数组按模态数分配并用 `ccx_static_result_free` 释放；不调用 LAPACK/BLAS 之外的新库（ARPACK 既有接口不变），未创建线程 |
| 模态/屈曲输出频率判定 | `src/output/output.c` 的 `eigen_mode_output_due`（输出模块共享，`src/output/output_internal.h` 声明） | 仅整数取模判断 `(mode-1) % n == 0`，`n=0` 关闭；无浮点迭代、无动态分配 |
| DAT 模态块输出 | `src/output/output_dat.c` 的 `format_output_time_label`、`write_dat_dof3_block`、`write_dat_stress_labeled`、`write_dat_strain_labeled`、`write_dat_eigen_mode_header`、`eigen_mode_label`、`write_dat_eigen_mode`；`write_dat_rotation_values`/`write_dat_stress`/`write_dat_strain` 改为既有标签格式包装 | 仅使用既有 `write_text` 的 `fprintf` 风格格式化、`snprintf` 生成模态标签（长度检查失败时置空）和既有 `printed_node_at`/`element_in_print_set` 过滤；静态/动力调用格式文本不变，模态步把标题后缀替换为模态标识；不引入新数值算法或数值库 |
| FRD 模态块输出 | `src/output/output_frd.c` 的 `write_frd_eigen_step_header`、`write_frd_eigen_displacement`、`write_frd_eigen_mode`；旧 `src/output/output.c` 静态 `write_frd_mode_displacement` 移入该文件 | `1PSTEP`/`1PGM`/`1PGK`/`1PSTEP` 模态头与 `DISP`/`ROT`/`STRESS`/`TOSTRAIN` 块仅由既有 `write_text` 写出；`DISP` 数值格式化与既有模态振型输出相同（`%12.5E`），`STRESS`/`TOSTRAIN` 复用既有 `write_frd_stress`/`write_frd_strain` 读取 `mode_results` 节点平均数组，不求解或修改结果 |
| 测试 | `tests/test_eigen.c` 的 12 个文本解析/比较辅助和 `test_eigen_output_parser`、`test_eigen_output_numerical`、`test_eigen_output_blocks`；`test_eigen_errors` 更新拒绝分量表 | 仅使用 C 断言、`sscanf`/`strtod`/`fopen`/`fread` 文本读取和既有结果/输出接口；与 `ccx_analysis_evaluate_linear_results` 的直接调用结果逐项比较以验证复用一致性；不引入 Python、数值比较库或外部依赖 |


## 阶段44梁/壳转动节点刚性体后的数值实现登记

阶段44仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库、线程或并行计算。梁/壳节点自由度分类、`ELSET` 展开和转动约束方程均在 C 代码中直接生成，全部线性代数、质量/刚度/几何刚度投影和特征值求解复用既有适配层与装配代码。

| 功能 | 文件/接口 | 数值实现 |
| --- | --- | --- |
| 从节点自由度分类 | `src/model/model_rigid.c` 的局部 `rigid_body_node_dof_mask` | 遍历单元连接按类别和弹簧/阻尼器自由度确定位掩码，无矩阵或外部库调用 |
| 转动约束方程生成 | `src/model/model_rigid.c` 的 `ccx_model_add_rigid_body` | 直接构造整数自由度索引和 ±1 系数项追加到既有 `CcxModel.equations`，平移项复用既有叉乘系数公式；冲突检查遍历已有方程首项 |
| 梁/壳方程消元与投影 | 复用 `src/analysis/analysis_static.c`、`analysis_eigen.c`、`dynamics_system.c`、`dynamics_state.c` | 转动自由度方程与既有 MPC 方程走同一依赖自由度递归消元、`T^T(·)T` 质量/刚度/几何刚度/阻尼装配、载荷/温度投影和反力恢复；SPOOLES/ARPACK 接口调用方式不变 |
| 测试与验证 | `tests/test_core.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_dynamics.c` | 解析/方程/整体解析/模态/屈曲/动力测试均使用自建输入和解析参考，未新增数值库 |

## 阶段45泡沫超弹性 `*HYPERFOAM` 后的数值实现登记

阶段45仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库、线程或并行计算。泡沫超弹性的主伸长/特征向量计算复用既有 3x3 对称矩阵循环 Jacobi 分解，能量/应力为标量幂、对数和 `expm1` 运算，切线沿用既有材料切线中心差分入口；模型参数解析、校验、二维/三维单元分派和结果输出均复用既有代码。

| 功能 | 文件/接口 | 数值实现 |
| --- | --- | --- |
| 泡沫超弹性参数校验 | `src/materials/hyperelastic.c` 的 `hyperelastic_validate_parameters` 模型 8 分支；`src/model/model_material.c` 的 `ccx_model_set_hyperfoam` | 仅有限性、非零和区间判断，β=ν/(1-2ν) 与 `Σμ_i`、`Σ2μ_i(1/3+β_i)` 标量累加；无外部库、动态分配或迭代 |
| 泡沫主伸长/能量/应力 | `src/materials/hyperelastic.c` 的 `hyperelastic_foam_beta`、`hyperelastic_foam_volume_term`、`hyperelastic_foam_j_factor`、`hyperelastic_foam_kinematics`、`hyperelastic_foam_energy`、`hyperelastic_foam_stress`；复用 `hyperelastic_eigen_symmetric`（循环 Jacobi，最多 100 次旋转，收敛阈值 `1e-15*scale`） | 3x3 对称特征分解求 `C` 特征值和特征向量，`λ=sqrt(特征值)`；能量用 `pow`、`log` 和 `expm1`，`β=0` 取 `-α ln J` 极限；应力按 `Σ(2μ/α)[Σ λ^{α-2} n⊗n - J^{-αβ} C^{-1}]` 组装，含既有 3x3 逆张量；未调用 LAPACK/BLAS 或新数值库 |
| 泡沫材料切线 | 复用 `src/materials/hyperelastic.c` 的 `ccx_hyperelastic_stress_tangent` | 既有对右 Cauchy-Green 张量各分量的中心差分（步长 `1e-7*scale`，每次扰动 2 次应力求值）、6x6 对称化；不新增解析切线、矩阵求逆或迭代算法 |
| 3D/2D 分派与沙漏剪切模量 | `src/materials/material_nl.c` 的 `material_hyperelastic_parameters` 模型 8 分支；`src/elements/solid_geometry.c` 的 `solid_hourglass_shear_modulus` 模型 8 分支；既有 `nlgeom_solid.c` 二维/三维超弹性单元路径 | 参数结构复制与 `Σμ_i` 求和；二维平面应力沿用既有二分法求厚度伸长、面内切线缩聚；单点单元沿用既有参考构型沙漏刚度；线性代数仍经既有装配调用 SPOOLES，没有新增求解器 |
| 官方 `beamhf` 比较与测试 | `tests/run_official_solids.sh`、`tests/compare_solid_examples.py`（未改比较逻辑）、`tests/test_hyperelastic.c`、`tests/test_material.c`、`tests/test_nlgeom.c` | 仅用既有 Python 标准库 `.dat` 文本解析和 C 断言；自建泡沫公式参考实现只用 `math` 基础函数，无新比较库或数值依赖 |


## 阶段46 `*KINEMATIC` 转动自由度 4～6 后的数值实现登记

阶段46仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库、线程或并行计算。自由度解析和方程生成仅使用整数范围校验和既有多点约束项结构，转动方程为整数自由度索引与 ±1 系数；求解、质量/刚度/几何刚度/阻尼投影、模态/屈曲和动力学时间积分全部复用既有适配层和装配代码。

| 功能 | 文件/接口 | 数值实现 |
| --- | --- | --- |
| 自由度范围与重复检查 | `src/input/input_load.c` 的 `parse_kinematic_data`、`handle_kinematic`；`src/input/input_internal.h` 的 `kinematic_dofs[6]` | 仅 64 位整数解析、1～6 边界和已置位检查；无浮点运算或外部库 |
| 表面节点转动支持判断 | `src/input/input.c` 的 `kinematic_node_has_rotation` | 遍历既有单元类型表与节点连接判断类别为 BEAM/SHELL，返回 0/1；复杂度为单元数×节点数，无动态分配或数值库 |
| 转动方程生成 | `src/input/input.c` 的 `BLOCK_KINEMATIC` 方程生成 | 直接构造 `CcxMpcTerm` 项（节点自由度 4～6 系数 +1、参考节点同自由度系数 -1）并调用既有 `ccx_model_add_equation`；平移方程保持既有 2～5 项叉乘系数；全部后续消元/装配/输出复用既有代码，不新增线性代数例程 |
| 测试 | `tests/test_core.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_dynamics.c`、`tests/test_nlgeom.c` | 全部为 C 断言和自建输入文本，直接调用既有模型/分析/输出接口；未引入 Python 或外部数值依赖，未创建线程 |


## 阶段47点质量单元 `MASS` 后的数值实现登记

阶段47仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库、线程或并行计算。点质量单元新增独立元素模块 `include/mass.h`、`src/elements/mass.c`（已加入 `Makefile` 的 `COMMON_SOURCES`），其质量矩阵、重力载荷和离心载荷均为标量乘法和 3 分量向量运算；所有求解、装配、模态/屈曲特征值、动力学时间积分和 MPC 投影均复用既有代码路径。

| 功能 | 文件/接口 | 数值实现 |
| --- | --- | --- |
| 点质量局部矩阵与载荷 | `src/elements/mass.c` 的 `ccx_mass_local_mass`、`ccx_mass_gravity_load`、`ccx_mass_centrifugal_load`；`src/model/model_section.c` 的 `ccx_model_set_mass` | 3x3 对角质量矩阵（平移自由度对角为 `m`）、3 分量 `m*g*n` 与 `m*ω²*r_perp` 载荷；全部为直接赋值/乘加和有限性/正性校验，无矩阵分解、迭代或动态分配；MASS 单元质量值保存在既有 `CcxElement` 记录中，不新增模型拥有内存 |
| 活动自由度与载荷筛选 | `src/analysis/analysis.c` 的 `mass_node_geometry_class` 与活动掩码；`analysis_static.c`、`dynamics_system.c` 的 MASS 分支 | 仅遍历既有单元连接和节点坐标，按类别位掩码决定平移自由度激活；二维/轴对称非活跃载荷分量直接置零；无新数值算法 |
| 静力/模态/屈曲装配 | `src/analysis/analysis_static.c`、`analysis_eigen.c`、`analysis_results.c` | MASS 刚度为零，质量矩阵以既有 `assemble_element_stiffness` 稀疏条目累加并按既有 MPC/约束映射投影；质量矩阵对自由方程仍为对角加和，调用既有 SPOOLES 静力求解、ARPACK 广义特征值求解和屈曲正则化逻辑，不新增线性代数例程 |
| 动力学装配与时间积分 | `src/analysis/dynamics_system.c` 的 `dyn_element_local_matrices`、`dyn_build_dload_local`、`dyn_build_load_set`；`src/analysis/dynamics_state.c` 的既有集中质量/残差/能量路径 | MASS 对角质量通过既有 `dyn_assemble_element_matrix` 累加到一致质量矩阵和 `lumped_global`；显式路径行和等于 `m`，MPC 展开继续使用既有对角/非对角检查；隐式 HHT-α/Newmark 与显式中心差分、初始加速度 SPOOLES 质量求解、载荷振幅分组和快照能量全部复用既有实现 |
| 测试与官方比较 | `tests/test_core.c`、`test_solids.c`、`test_structures.c`、`test_eigen.c`、`test_dynamics.c`；`tests/run_official_solids.sh`、`run_official_eigen.sh`、`compare_solid_examples.py`、`compare_stage4_examples.py` | 全部为 C 断言、自建输入和既有 Python 文本解析；未新增 Python 库、外部依赖、线程或数值算法 |


## 阶段48各向异性/正交各向异性线弹性后的数值实现登记

阶段48仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库、线程或并行计算。各向异性/正交各向异性线弹性使用材料内保存的 6x6 稠密刚度矩阵（36 个 double 行主序），矩阵组装/校验、单元刚度、积分点结果和沙漏等效剪切模量均为 6x6 小矩阵乘法与标量运算；分析装配、静力求解、模态/屈曲特征值、动力时间积分和输出均复用既有代码。

| 功能 | 文件/接口 | 数值实现 |
| --- | --- | --- |
| 材料常数保存与对称正定校验 | `include/model.h` 的 `CcxElasticType`/`elastic_matrix[36]`；`src/model/model_material.c` 的 `ccx_model_set_elastic_anisotropic`/`ccx_model_set_elastic_orthotropic`；`src/materials/material.c` 的 `ccx_elastic_matrix_validate` | 21/9 常数按固定下标映射到 6x6 矩阵（0/1 赋值式线性填充），无动态分配或求逆；校验先检查 36 个有限数、对称性（相对容差 1e-12），再用 6x6 Cholesky 分解检查正定（主元阈值 1e-12×最大对角元）；纯 C 标量运算，无外部库 |
| 各向异性本构矩阵查询 | `src/materials/material.c` 的 `ccx_elastic_solid_matrix`/`ccx_elastic_solid_matrix_temperature`；`src/elements/solid_geometry.c` 的 `solid_material_matrix` | 三维实体直接 `memcpy` 已存 6x6 矩阵；二维/平面应变/轴对称在单元层或矩阵层返回明确错误；各向同性路径仍用既有 `material_elastic_matrix` 解析式；无新求解器或矩阵分解 |
| 单元刚度与结果 | `src/elements/solid_stiffness.c`、`solid_results.c`、`solid_loads.c` 复用既有 `solid_material_matrix` 和 B 矩阵 | 每个积分点用既有稠密/小矩阵乘加装配 `K=B^T D B` 和 `σ=D(ε-ε_th)`；各向异性只替换 D 的来源，积分规则、形函数、体积权重、外推与输出不变；无新线性代数例程 |
| 沙漏等效剪切模量 | `src/elements/solid_geometry.c` 的 `solid_hourglass_shear_modulus` | 各向异性材料取 `(D[3][3]+D[4][4]+D[5][5])/3` 的标量平均值并检查正有限；各向同性退化时与原 `E/[2(1+ν)]` 一致；沿用既有沙漏刚度的标量缩放与单元装配，无新增数值算法 |
| 分析/官方比较/测试 | `src/analysis/analysis.c`、`nlgeom.c`、`src/analysis/analysis_static.c`、`analysis_eigen.c`、`dynamics_system.c`、`tests/run_official_solids.sh`、`tests/compare_solid_examples.py`、各 C 测试程序 | 线性静力/预载/模态/屈曲/隐式显式动力沿用既有 SPOOLES/ARPACK 适配调用与装配；官方 `aniso` 直接用既有 `.dat` 文本比较逻辑，未新增脚本依赖；自建测试只使用 C 标准库函数和既有断言框架，无 Python 数值库或外部依赖 |


## 阶段49矩形材料方向与各向异性温度数据后的数值实现登记

阶段49仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库、线程或并行计算。方向变换和温度插值均为 36 元素稠密小矩阵运算；线性静力/模态/屈曲/动力求解与装配全部复用既有代码路径。

| 功能 | 文件/接口 | 数值实现 |
| --- | --- | --- |
| 矩形方向构造 | `src/model/model_section.c` 的 `ccx_model_add_orientation`；`include/model.h` 的 `CcxOrientation` | 3 维向量归一化、点积投影、叉乘和可选 Rodrigues 旋转均用标准 `sqrt`/`sin`/`cos` 标量运算，无矩阵分解、迭代或动态库；方向数组由模型统一 `realloc` 拥有并在 `ccx_model_free` 释放 |
| 刚度矩阵方向变换 | `src/materials/material.c` 的 `ccx_elastic_matrix_rotate` | 由局部 6x6 矩阵展开 3^4 四阶分量，再按 `A A A A` 四重求和（固定 6x6×3^4 标量循环）得到整体 6x6，处理剪应变时不做 1/2 缩放；随后对称化并调用既有 `ccx_elastic_matrix_validate`（Cholesky）检查正定；无外部线性代数库 |
| 温度矩阵插值 | `src/model/model_elastic.c` 的 `ccx_model_add_elastic_anisotropic_point`/`ccx_model_add_elastic_orthotropic_point`；`src/materials/material.c` 的 `ccx_material_elastic_matrix_temperature`、`ccx_material_resolve_temperature` | 每个温度点构造 6x6 矩阵并按温度顺序存入模型拥有的动态数组；查询用区间二分定位（顺序循环）与逐分量线性插值 `left + (right-left)*ratio`，区间外取端点，单点直接复制；插值后用既有 Cholesky 校验对称正定；无新数值库 |
| 单元/分析路径 | `src/elements/solid_geometry.c` 的 `solid_material_matrix`/`solid_hourglass_accumulate`、`ccx_solid_geometry_set_orientation`；`src/analysis/analysis.c` 的 `build_solid_geometry`、`src/analysis/dynamics_system.c` 的 `dyn_build_solid_geometry` | 仅把整体 D 矩阵交给既有 `K=B^T D B`、积分点应力和沙漏标量缩放；温度相关矩阵按既有节点/积分点温度传入；SPOOLES/ARPACK 求解器、装配、模态/动力时间积分和输出代码均未改动 |
| 官方比较与测试 | `tests/run_official_solids.sh`、`tests/compare_solid_examples.py`、各 C 测试程序 | 官方比较新增标准库纯 Python 解析：读取 `*ORIENTATION` 构造方向矩阵、将局部应力六分量按 `AσA^T` 旋转到整体坐标；未引入 NumPy/SciPy 等库；自建测试使用 C 标准库 `math.h` 与既有断言框架，未创建线程 |


## 阶段50分布方向后的数值实现登记

阶段50仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库、线程或并行计算。分布方向选择只是按单元集成员循环查表和向量正交化/旋转，最终仍生成与阶段49相同的 3x3 方向余弦矩阵并复用既有 6x6 材料矩阵旋转、单元刚度/积分点和求解代码。

| 功能 | 文件/接口 | 数值实现 |
| --- | --- | --- |
| 分布方向记录与正交化 | `include/model.h` 的 `CcxDistribution`/`CcxDistributionEntry`；`src/model/model_section.c` 的 `orientation_build_axes`、`ccx_model_add_distribution*`、`ccx_model_validate_distributions` | 每行六数做 3 维归一化、投影、叉乘，可选 Rodrigues 旋转复用 `sqrt`/`sin`/`cos` 标量运算；覆盖条目数组由模型 `realloc` 拥有并在 `ccx_model_free` 释放；单元集存在性/空集合校验仅查既有集合表，无新数值算法 |
| 逐单元方向查询 | `src/model/model_section.c` 的 `ccx_model_orientation_axes_for_element`；`src/analysis/analysis.c` 的 `build_solid_geometry`、`src/analysis/dynamics_system.c` 的 `dyn_build_solid_geometry` | 按覆盖条目顺序遍历集合成员 ID 做整数比较，最后命中者胜出；复制或重算 9 元素方向余弦数组；无动态分配、矩阵分解或外部库 |
| 材料矩阵旋转与单元路径 | 复用阶段49 `ccx_elastic_matrix_rotate`、`solid_material_matrix`、`ccx_solid_geometry_set_orientation`、`solid_hourglass_accumulate` 及既有 SPOOLES/ARPACK 求解 | 每单元把有效方向作为常量传入既有四阶张量旋转/6x6 小矩阵运算；积分点、装配、模态/屈曲、动力时间积分与输出代码均复用既有实现，无新增求解器 |
| 官方 `COORD` 输出 | `src/output/output_dat.c` 的 `write_dat_coordinates` | 由参考构型节点坐标与积分点形状函数值做 3 分量标量加权和，复用既有 `ccx_solid_quadrature`/`ccx_solid_shape_evaluate`；纯 C 循环，无新数值库 |
| 官方比较与测试 | `tests/run_official_solids.sh`、`tests/compare_solid_examples.py`、`tests/test_core.c`、`tests/test_solids.c`、`tests/test_eigen.c`、`tests/test_dynamics.c` | 官方比较复用既有纯 Python `.dat` 文本解析，未新增依赖或修改容差；自建测试仅用 C 标准库与既有断言框架，未创建线程 |

## 阶段51工程常数转换后的数值实现登记

阶段51未引入新的外部数值库、线程或并行计算。工程常数到刚度矩阵的转换只使用标量双精度加减乘除、`isfinite` 检查和既有 Cholesky 正定校验，随后复用阶段48至阶段50的各向异性矩阵存储、方向旋转、温度插值、单元装配和 SPOOLES/ARPACK 求解代码；工程常数输入解析仍为纯 C 字符串到 double 转换，无新增依赖。

| 功能 | 文件/接口 | 数值实现 |
| --- | --- | --- |
| 工程常数到刚度矩阵 | `src/model/model_elastic.c` 的 `model_engineering_matrix`、`ccx_model_set_elastic_engineering`、`ccx_model_add_elastic_engineering_point` | 标量计算 `nu21/nu31/nu32`、`delta`、`gamma` 与 9 个刚度项，填入 6x6 对称矩阵的 3 个法向对角、3 个法向耦合和 3 个剪切对角；有限性、E/G 正性、柔度正定条件检查后用既有 `ccx_elastic_matrix_validate`（Cholesky）校验；无矩阵求逆库或迭代求解，公式等价于柔度求逆 |
| 输入与温度数据 | `src/input/input_material.c` 的 `parse_elastic_data`/`elastic_store_constants`/`elastic_store_point`；`src/model/model_elastic.c` 温度点接口；既有 `ccx_material_elastic_matrix_temperature` | 沿用既有字符串解析、跨行累计与严格递增温度检查；每个温度点一组 9 常数转换后复制入动态数据点数组（模型 `realloc` 拥有），插值仍为既有逐分量线性公式和端点截断，插值后复用既有 Cholesky 校验 |
| 单元/分析与求解 | 既有 `solid_material_matrix`、`ccx_solid_geometry_set_orientation`、`solid_hourglass_accumulate`、`ccx_solid_stiffness`、`src/analysis` 装配与 `src/solver/solver_spooles.c`/`solver_arpack.c` | 仅把工程常数转换后的 6x6 矩阵交给既有 `K=B^T D B`、积分点应力/应变、沙漏、质量和集中/一致质量动力装配；方向旋转与温度插值复用既有函数；未修改求解器、时间积分或输出数值算法 |
| 测试与验证 | `tests/test_core.c`、`tests/test_solids.c`、`tests/test_material.c`、`tests/test_eigen.c`、`tests/test_dynamics.c` | 自建测试只使用 C 标准库 `math.h` 与既有断言框架；官方比较脚本未修改；未创建线程或引入 NumPy/SciPy 等库 |

## 阶段52测试源码拆分后的数值实现登记

阶段52未改动 `src/`、`include/` 或任何数值算法，仍只调用 SPOOLES 和 ARPACK，未引入新的外部数值库、线程或并行计算。测试源码仅按测试程序/主题拆分到 `tests/<name>/` 子目录，共享断言宏、计数、工作目录、常量和辅助函数声明移入各程序内部共享头与支持源；共享字符串常量改为共享头宏仅为保持静态局部数组初值常量表达式，值不变。官方比较脚本和阶段9集成检查脚本未修改，测试仍只使用 C 标准库与既有断言框架。

| 功能 | 文件/接口 | 数值实现 |
| --- | --- | --- |
| 测试构建入口 | `Makefile` 的 `CORE_TEST_SOURCES`、`SOLID_TEST_SOURCES`、`STRUCT_TEST_SOURCES`、`EIGEN_TEST_SOURCES`、`NLGEOM_TEST_SOURCES`、`MATERIAL_TEST_SOURCES`、`CONTACT_TEST_SOURCES`、`DYNAMICS_TEST_SOURCES` 及 `BEAM_SECTION_TEST_SOURCE`、`HYPERELASTIC_TEST_SOURCE` | 测试源直接编译链接到原 `build/tests/test_<name>` 二进制，链接的库对象、SPOOLES/ARPACK 库和 `LDLIBS` 不变；未新增数值库或测试运行时算法 |
| 测试共享代码 | 各 `tests/<name>/test_<name>_common.h`、`test_<name>_support.c`、`test_<name>_helpers.c` | 仅重新组织宏、计数/工作目录、共享常量和测试辅助函数；测试函数体与原实现逐字一致，输入文本和解析/输出辅助流程不变，不涉及新的数值计算 |
| 官方比较与阶段9检查 | `tests/run_official_*.sh`、`tests/compare_*.py`、`tests/check_phase9_integration.py` | 路径、比较逻辑、容差和 Python 标准库文本解析未改动；数值比较项与阶段9检查组数保持不变 |

## 阶段53圆柱材料方向的数值实现登记

阶段53未引入新的外部数值库、线程或并行计算，仍只调用 SPOOLES 和 ARPACK。圆柱方向计算只使用标量双精度平方根、绝对值、加减乘除、叉乘和既有四阶张量 6x6 旋转循环；每个积分点的方向基和旋转矩阵均按需进行 9/36 元素的小数组计算，无矩阵分解、动态分配或新的迭代算法。模型方向记录仅增加轴点和归一化轴向两个 3 元素数组。

| 功能 | 文件/接口 | 数值实现 |
| --- | --- | --- |
| 圆柱轴定义与解析 | `src/model/model_section.c` 的 `orientation_build_cylindrical`、`ccx_model_add_orientation`；`src/input/input_section.c` 的 `handle_orientation` | 由两点差做 3 分量 `sqrt` 归一化并检查长度阈值 `1e-12`；复用既有字符串到 double 解析和 `isfinite` 检查；无新数值库或矩阵运算 |
| 逐积分点方向基 | `src/elements/solid_geometry.c` 的 `ccx_solid_orientation_axes_at`、`solid_point_coordinates` | 标量点积、投影、3 分量 `sqrt` 归一化、叉乘和旧程序轴上回退分支；积分点坐标由既有形状函数线性插值；每积分点计算 9 元素方向余弦，不保存额外积分点数组 |
| 材料矩阵旋转与单元路径 | `solid_material_matrix` 新增积分点坐标并调用既有 `ccx_elastic_matrix_rotate`；`solid_hourglass_accumulate` 在 C3D8R 中心点调用同一方向查询；`src/analysis/analysis.c`/`dynamics_system.c` 按方向定义查询结果设置几何 | 每积分点一次 6x6 局部矩阵（含温度插值）与 3x3 方向余弦的既有四阶张量旋转（36 元素输出，内部 3^4/6^2 标量循环和对称化/Cholesky 校验）；刚度、结果、热载荷、沙漏、模态/屈曲、隐式和显式动力装配及 SPOOLES/ARPACK 求解均复用既有实现；无新增分配、线程或外部库 |
| 测试与验证 | `tests/core/test_core_advanced_parsers.c`、`tests/solids/test_solids_cylindrical.c`、`tests/material/test_material_anisotropic.c`、`tests/eigen/test_eigen_rotational_anisotropic.c`、`tests/dynamics/test_dynamics_advanced.c` | 自建测试只使用 C 标准库数学函数与既有断言框架；参考刚度在测试内用独立标量装配；官方比较脚本、容差和阶段9脚本未修改；未创建线程或引入新数值库 |

## 阶段54二维各向异性线弹性后的数值实现登记

- 平面应力缩聚：`src/materials/material.c` 的 `material_plane_stress_condense` 对完整 6x6 刚度矩阵按 `C_cond,ab=D_ab-D_a2*D_2b/D_22` 计算面内 3x3 缩聚块（仅需标量除法），显式校验 `D_22` 为正有限、缩聚矩阵对称（相对容差 1e-12）并用 3x3 Cholesky（主元阈值 `1e-12*max|diag|`）校验正定，无矩阵求逆库调用；`ccx_material_plane_stress_ezz` 用完整矩阵第 2 行直接计算面外应变。
- 温度数据二维求值：复用 `ccx_material_elastic_matrix_temperature` 的分段线性插值/端点截断和 `ccx_elastic_matrix_validate` 的 6x6 对称正定 Cholesky 校验；二维平面应力在温度插值得到完整矩阵后再执行同一缩聚/校验流程，无新增数值库。
- 二维沙漏剪切模量：`src/elements/solid_geometry.c` 的 `solid_hourglass_accumulate` 对二维各向异性单点减缩类型取 `solid_material_matrix` 返回的二维有效矩阵面内剪切分量 `D[3][3]`，不再调用三维三剪切对角均值接口（三维路径保持原规则）；温度为沙漏平均温度。
- 外部库：本阶段未引入 SPOOLES/ARPACK/LAPACK/BLAS 以外的库，也未改变任何求解器、积分规则或既有数值库调用；其余矩阵装配、结果计算和静力/模态/屈曲/动力线性代数路径不变。

## 阶段56零自由方程与预载输出的数值实现登记

- 阶段56未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES 与 ARPACK（以及标准 C 库）。零自由方程非线性静力在 `nl_workspace_init` 保留工作区/单元缓存/接触工作区后，`nl_assemble_system` 仅装配内力和历史（自由方程数 0、残差 0），`nl_solve_increment` 直接收敛，不调用 `nl_dense_solve` 或 `ccx_solver_spooles_solve`；线性静力 `free_count==0` 同样跳过 SPOOLES 求解；模态/屈曲零自由方程仍在调用 ARPACK 前明确报错。
- 预载静力结果复用既有静态分析（`ccx_analyze_static`）和 SPOOLES 求解，仅增加结果所有权移交（`CcxEigenResult.preload_result`）与 DAT 打印快照（`CcxPreloadPrintSpec`），不引入新的线性代数或迭代算法；`CcxEigenResult` 释放函数负责释放预载结果。
- 比较脚本：`tests/compare_stage5_examples.py` 新增标准库 Python 反力表读取与比较，`tests/compare_stage4_examples.py` 新增标准库 Python 位移表读取与 `spring4` 双项比较；均未引入 NumPy/SciPy 或其他外部依赖；官方比较容差分别为反力/位移 rel `1e-5`/abs `1e-8`、特征值 rel `1e-4`/abs `1e-10`。自建测试只使用 C 标准库与既有断言框架。

## 阶段57模态存储与模态动力后的数值实现登记

- 阶段57未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES 与 ARPACK 及 C 标准库数学函数。频率特征模态沿用既有 ARPACK 对称广义特征求解，写出前在自由空间按质量矩阵条目做质量归一化 `phi^T M phi=1`；单自由度标量解也由调用方归一化。对 `n<=64` 且请求数量不小于自由方程数的情形，`src/solver/solver_arpack.c` 新增纯 C 稠密求解路径：稀疏条目累加为对称稠密矩阵，B 矩阵 Cholesky 分解 `B=L L^T`，计算 `C=L^{-1} A L^{-T}`，用循环 Jacobi 旋转求对称特征对并排序，最后解 `L^T x=y` 得到满足 `x^T B x=1` 的广义特征向量。该路径只用标量 sqrt/abs/加减乘除、小数组和 O(n^3) 循环，无 LAPACK/BLAS 或其他外部库，ARPACK 路径对更大规模仍保持不变。
- 模态动力时间推进使用 `sqrt/sin/cos/exp` 标量闭式解：无阻尼与欠阻尼线性载荷精确积分、零频刚体多项式积分；载荷投影为整体向量与质量归一化振型的标量点积，反力/能量复用既有 `dyn_global_state_residual` 的单元局部矩阵运算；初始模态坐标由各单元局部一致质量矩阵乘初始整体位移/速度后投影得到。没有矩阵分解、迭代积分器、稀疏求解或新线程；模态动力在 `src/analysis/analysis_modal.c` 中通过 `dyn_store_snapshot` 复用既有快照追加与输出数据结构。
- 振幅时间语义：`CcxAmplitude.total_time` 与 `ccx_model_amplitude_value_time` 仅在同一时间插值循环前增加总时间偏移选择；`dyn_evaluate_load_vector` 使用 `CcxDynamicLoadSet.total_time_offset`，不改变任何矩阵装配或求解算法。
- 官方比较脚本 `tests/compare_modal_dynamic_examples.py` 仅使用 Python 标准库 `math`/`re`/`sys`/`pathlib` 解析 `.dat` 文本并数值比较；自建测试仅使用 C 标准库数学函数和既有断言框架，未引入 NumPy/SciPy 或其他依赖。

## 阶段58稳态谐响应与模态阻尼后的数值实现登记

- 阶段58未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数。稳态频响先复用 `ccx_analyze_eigen` 的既有 SPOOLES/ARPACK 路径求质量归一化存储模态（不新增特征值求解方法）。
- 频响求解为逐频率点 O(模态数) 的标量复数运算：对每阶模态直接计算 `denom=(lambda_i-omega^2)^2+(fric_i*omega)^2` 及实/虚模态坐标 `q_i=(phi_i^T F)/(lambda_i-omega^2+i fric_i omega)`，再 O(模态数×自由度数) 叠加复位移；无矩阵分解、迭代求解或新线程。频率点构造仅用 `sqrt/fabs/pow` 标量与排序（插入排序），无外部库。
- 复反力由各单元既有线性弹性刚度矩阵（`dyn_element_local_matrices` 仅装配刚度）乘复位移并累加，再减谐波外载；未新增单元矩阵例程或数值库调用。输出复应力/应变复用既有线性弹性积分点结果路径。
- 自建测试中的复系数直接解（测试文件内 2/12 自由度求解）和测试复指数计算仅使用 C 标准库 `malloc/free/hypot/atan2/fabs`，不依赖 NumPy/SciPy；稳态 `.dat` 输出解析在测试内本地完成，未新增 Python 依赖或官方比较脚本。

## 阶段59模态动力过阻尼/临界积分与模态质量表的数值实现登记

- 阶段59未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数。模态动力临界阻尼和过阻尼模态在一个时间增量内的线性载荷响应使用标量 `sqrt/exp` 闭式解：临界分支 `exp(-ωh)` 与二次多项式，过阻尼分支 `exp(r1 h)`、`exp(r2 h)`（根 `r1=ω²/r2` 避免大阻尼相消）；载荷增量斜率 `b=(F1-F0)/h`、特解系数和初始模态坐标均为标量计算；无矩阵分解、迭代积分器或新增分配。过阻尼系数非有限或 β 非正、ζ 为负或非有限时返回错误。
- 模态阻尼来源构造 `modal_build_damping` 为 O(模态数 + 区间数) 标量循环，`*MODAL DAMPING` 优先级判断不改变既有 Rayleigh/直接阻尼数值公式；零频模态阈值与阶段57/58一致。
- 参与系数与有效模态质量：在频率 eigensolve 完成后复用已装配的基本自由方程稀疏质量矩阵 `entries_b`，构造 6×free_count 刚体影响向量（平动为单位向量，转动按节点参考坐标 `u=ω×r` 的平动分量），以稀疏矩阵-向量乘 `y=Mx`（重复条目累加）计算 `φ_i^T y`、平方、合计和 `x^T y`；仅使用双精度加法乘法，无新矩阵分解、迭代或外部库；新增 12*free_count + 12*mode_count 规模的临时数组并由既有 `ccx_eigen_result_free` 释放。
- `.dat` 质量表格式化：`format_fortran_e14_7` 通过对数/乘除标量循环把双精度数归一化为 `[0.1,1)` 尾数并用 `llround` 舍入到 7 位，`snprintf` 输出 14 字符 Fortran E14.7 列；`write_dat_eigen_modal_mass` 仅做文本写出，无外部格式化库。
- 测试与验证：自建测试只使用 C 标准库 `exp/sqrt/sin/cos/fabs` 与既有断言框架；未引入 NumPy/SciPy 或修改官方比较脚本；未创建线程。

## 阶段60新增接口的数值实现

- 各向异性热膨胀向量插值、secant 热应变和热应变旋转全部使用本实现内置 `double`/`<math.h>` 计算，不调用旧数值库，也不新增 SPOOLES/ARPACK 以外依赖。
- 热应变旋转按 3x3 对称张量显式三阶矩阵乘（`g_ij = Σ_a,b axes[i,a] axes[j,b] t_ab`），工程剪应变在旋转前后分别除 2 和乘 2，与既有四阶刚度旋转一致，复杂度常数级。

## 阶段61稳态结构阻尼的数值实现登记

- 阶段61未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数。稳态频响仍复用 `ccx_analyze_eigen` 的既有 SPOOLES/ARPACK 特征值路径和质量归一化存储模态，未新增特征值或线性方程组求解方法。
- 结构阻尼在 `analysis_steady.c` 的 `steady_build_damping` 中生成每阶模态附加虚部 `structural_i = eta*lambda_i`（`omega_i<=1e-10` 时置 0；给出 `*MODAL DAMPING` 时 `eta=0`），与既有粘性项 `fric_i*omega` 相加得到 `y=eta*lambda_i+fric_i*omega`；每个频率点逐模态标量计算 `x=lambda_i-omega^2`、`denom=x^2+y^2`、`q_real=F*x/denom`、`q_imag=-F*y/denom`，复杂度为 O(频率点数×模态数)，无新矩阵分解或迭代。复反力与输出仍复用既有单元刚度矩阵、线性结果与文本写出路径。
- 数值保护：检查 `x`、`y` 有限性，`denom` 有限且为正，`q` 实/虚部有限；仅 `y==0` 且 `|x|<=1e-12*(|lambda|+omega^2)` 报无阻尼共振奇异，非零 η 在特征频率处返回有限商。新增比较脚本 `tests/compare_steady_examples.py` 只使用 Python 标准库 `math`、`re`、`sys`、`pathlib`，无 NumPy/SciPy 依赖，未修改既有官方比较脚本容差或逻辑。

## 阶段62温度相关非线性弹簧曲线数值实现登记

- 阶段62未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`isfinite`/`fabs`/`sqrt` 等）。弹簧曲线求值、温度组间插值为本地 `double` 标量运算：`spring_points_eval` 对给定温度组做 O(log N) 二分定位和分段线性插值（内部断点取右侧斜率、端点常值零切线外推）；`ccx_model_spring_curve_eval_temperature` 对温度相关曲线先在首/末温度组或相邻两温度组求值（O(log G) 温度组二分），再按温度比例线性混合力和切线并将结果有限性检查作为错误返回；无矩阵分解、迭代求解或外部插值库。
- 模型保存与温度暂存仅使用标准 `malloc/realloc/calloc/free` 深拷贝温度组及各组 `CcxSpringCurvePoint` 数组，`model.c` 释放路径逐一释放；解析器 `spring_group_append_point` 的数组扩容与容量溢出检查使用 64 位 `size_t`，未使用旧数值库或并行代码。
- 非线性静力温度路径沿用既有工作区 `temperature_total` 与线性 ramp，连接单元局部温度按节点总温度算术平均/单节点取值（O(节点数) 标量循环），传入 `ccx_connection_nonlinear_internal` 后调用同一曲线求值函数；`nl_estimate_stiffness_scale` 复用同一局部温度计算，不引入新的线性求解或迭代方法。
- 测试与验证：自建测试仅使用 C 标准库数学函数和既有断言框架；官方检索确认 `test/spring2.inp` 为唯一含 `*SPRING,NONLINEAR` 的官方输入且无三列温度曲线，未新增官方比较脚本或外部 Python 依赖；保持 SPOOLES/ARPACK 为唯一外部数值库，保持无 OpenMP/pthread。


## 阶段63阻尼器频率表与稳态模态复矩阵求解的数值实现登记

- 阶段63未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数。频率表查询 `ccx_model_dashpot_coefficient_at` 使用 O(N) 线性查找和 `double` 标量分段线性插值及端点常值外推，模型表深拷贝/释放仅用 `malloc/free`；解析器暂存数组扩容使用 `realloc` 与 64 位 `size_t` 溢出检查。
- 稳态阻尼器模态投影在每个阻尼器单元上调用既有局部阻尼矩阵（带频率插值系数）并按整体展开模态振型累加 `C_modal,ij`，复杂度 O(阻尼器单元数×模态数²×单元局部自由度²)，常值阻尼器可在频率循环外预计算一次；无外部库调用。
- 有非零 `C_modal` 时在每个频率点构造 `n×n`（n=模态数）稠密实数/虚数矩阵，用 `src/analysis/analysis_steady.c` 内置部分主元复数高斯消元求解 `A q = f`（复杂度 O(n³)，仅 `hypot/isfinite` 等标准数学函数，无 LAPACK/外部库、无线程）；所有工作数组由分析函数 `malloc/calloc/free` 并随错误清理。无阻尼器/全零模态阻尼矩阵继续使用阶段58/61的 O(模态数) 逐模态标量公式。
- 输出多 `*NODE PRINT` 块请求由分析请求动态数组保存（`realloc/free`），频率表与常值阻尼器测试中的直接复系数求解在测试文件内本地实现（C 标准库 `malloc/hypot`），未新增 Python 依赖；官方比较脚本 `tests/compare_steady_examples.py` 仅使用 Python 标准库 `math`、`re`、`sys`、`pathlib`。

## 阶段64稳态频响复载荷的数值实现登记

- 阶段64未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`hypot`/`isfinite`/`atan2` 等）。`*CLOAD`/`*DLOAD`/`*DSLOAD` 的 `LOAD CASE` 解析、载荷记录 `load_case` 保存与校验均为整数/字符串标量操作，不涉及数值库。
- 稳态复载荷载荷组通过 `dyn_build_load_set_case` 复用既有载荷分组装配（`malloc/calloc/free` 分配振幅组与自由/整体载荷向量），实部与虚部载荷组各构造一次；无虚部载荷时不构造虚部载荷组、不分配虚部载荷/模态力数组，保持既有路径内存与数值行为。频率点循环内按既有 `dyn_evaluate_load_vector` 使用 `ccx_model_amplitude_value_time` 标量插值并按频率缩放实部与虚部载荷，再以既有 `steady_project_forces` 对模态振型做 O(模态数×整体自由度) 投影。
- 无阻尼器标量路径每模态使用标量复数除法（两次乘加与一次除法），有阻尼器路径继续使用阶段63的 `src/analysis/analysis_steady.c` 内置部分主元复数高斯消元 `steady_complex_solve`（O(模态数³)，仅 `hypot/isfinite` 等标准数学函数），其右端扩展为 `f_re+i f_im`；未调用 LAPACK/ARPACK 求解该稠密系统，未增加 LAPACK 等外部库依赖。
- 官方 `beamdy8`/`beamdy9` 比较脚本仅在既有 `tests/compare_steady_examples.py` 中增加 Python 标准库 `math`/`re`/`sys`/`pathlib` 逻辑（逐阶模态符号统一翻转判定与逐值 `math.isclose` 比较），测试中直接复系数方程求解由 `tests/dynamics/test_dynamics_steady_complex_loads.c` 本地 `malloc`/`hypot` 实现，未引入新 Python 第三方库或数值库。


## 阶段65稳态频响指定位移的数值实现登记

- 阶段65未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`isfinite` 等）。指定位移静力特解通过既有 `ccx_solver_spooles_solve` 在自由方程空间求解稀疏线性方程（矩阵条目由 `dyn_assemble_element_matrix` 装配、局部矩阵由 `dyn_element_local_matrices` 给出），不新增求解器或直接调用 LAPACK；静态特解仅在存在稳态边界覆盖时调用一次（与频率无关），无覆盖/全零覆盖不调用求解器且跳过质量/阻尼器静态投影。
- 零阶静态边界场、质量投影 `phi_i^T M u_p` 与阻尼器静态位移投影 `phi_i^T C_dashpot(f)(u_p+u_0)` 均复用既有单元局部矩阵接口并以 `malloc/calloc/free` 管理临时数组；频率相关阻尼器表在每频率循环内按既有 `ccx_model_element_dashpot_coefficient`/`ccx_connection_damping_coefficient` 求值并重算投影。无阻尼器或常值阻尼器时静态投影预计算一次，标量/复数矩阵路径均复用既有 `steady_complex_solve` 与标量复除法。官方比较脚本仅扩展既有 Python 标准库解析/比较分支，未引入第三方库。

## 阶段66稳态频响 FRD 输出与幅值/相位的数值实现登记

- 阶段66未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`atan`/`fabs`/`log10`/`floor`/`snprintf` 等）。新增 `src/output/output_frd_steady.c` 仅做逐频率、逐节点、逐六分量的标量格式化和文本写出；`PDISP` 幅值用 `sqrt(re*re+im*im)`、相位用旧程序标量 `atan(im/re)*180/pi`（`<1e-10` 幅值阈值与 90 度分支）计算，不调用 `atan2` 或外部数学库；`100CL` 频率时间按 `log10`/`floor` 选固定小数位或 `%12.5E`，与旧 FRD 头格式一致。
- 稳态 `*EL FILE E/S` 的实部与虚部结果使用既有 `ccx_analysis_evaluate_linear_results`，内部复用既有单元刚度/积分点结果/节点外推与平均代码（含已有 SPOOLES 无关的线性结果装配，未新增线性代数求解、迭代或矩阵分解）；新增代码仅遍历节点平均数组、交换分量顺序并将三个应变剪分量乘 `0.5`。稳态求解、频率采样、阻尼、复载荷、指定位移与输出文件路径均未改变，未新增求解器或数值库调用。
- 比较脚本 `tests/compare_steady_examples.py` 新增 `beamdy20` 分支与 FRD 解析函数，只使用 Python 标准库 `math`/`re`/`sys`/`pathlib`（无 NumPy/SciPy）；自建测试仅使用 C 标准库数学函数与既有断言框架，未创建线程，保持 SPOOLES/ARPACK 为唯一外部数值库。

## 阶段67稳态频响基础运动的数值实现登记

- 阶段67未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`isfinite` 等）。每个基础运动方向基向量的静力特解复用既有 `ccx_steady_solve_static_particular` 与 `ccx_solver_spooles_solve`（同一自由方程空间稀疏刚度矩阵，按基向量分别求解一次；最多为 1 个阶段65常量覆盖基加 3 个方向基），质量投影复用既有 `ccx_steady_project_mass_vector` 单元局部质量矩阵乘法，常值阻尼器静态投影复用 `ccx_steady_dashpot_displacement_vector`；频率相关阻尼器仍在每个频率点调用一次既有投影函数（输入为线性组合后的静态位移）。未新增求解器、矩阵分解或外部库调用。
- 每频率点系数计算仅为标量振幅求值 `ccx_model_amplitude_value_time`（分段线性 O(N)）与加速度转换 `amplitude/(-omega^2)`；基向量线性组合为 O(基向量数×整体自由度 + 基向量数×模态数) 标量乘加，并对组合后的静态位移/质量投影/阻尼器投影进行有限性检查。内存使用标准 `calloc/malloc/free` 管理，无新线程或 OpenMP/pthread。
- 官方比较脚本仅在既有 `tests/compare_steady_examples.py` 中将 `beamdy10bm` 纳入 `beamdy8/9/10/10dd` 的 `run_beamdy_case` 分支并更新用法文本，未修改 `math`/`re`/`sys`/`pathlib` 之外的依赖或既有容差/逻辑；自建测试中的复数除法/2x2 求解为测试文件内本地标量实现（C 标准库），未引入新 Python 第三方库或数值库。测试与验证保持 SPOOLES/ARPACK 为唯一外部数值库。

## 阶段68模态动力基础运动的数值实现登记

- 阶段68未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`fabs`/`isfinite`/`sin`/`cos`/`exp` 等）。每个模态动力基础运动方向的零阶静态边界场、自由方程静力特解复用阶段65/67的 `ccx_steady_build_static_field` 与 `ccx_steady_solve_static_particular`（自由方程空间稀疏刚度矩阵 SPOOLES 求解，复用同一模态动力自由度映射），质量投影复用 `ccx_steady_project_mass_vector`（单元局部一致质量矩阵按展开模态乘法），新增刚度投影 `modal_base_project_stiffness_vector` 仅复用既有 `dyn_element_local_matrices` 装配的单元局部刚度矩阵并做局部矩阵-向量乘与模态投影，不新增矩阵分解或外部库调用。
- 时间振幅幅值与中心差分导数 `B'(t),B''(t)` 为标量 `ccx_model_amplitude_value_time` 查表线性插值与差商；模态等效基础力、模态精确步进（既有 `modal_integrate_step` 解析闭式）、整体静态场组合与快照峰值检查均为 O(模态数×自由度数) 标量乘加，内存由标准 `calloc/malloc/free` 管理；无基础运动时不构造基础基向量、不分配基础状态数组且完全复用既有模态动力路径与内存布局。`dyn_store_snapshot_global` 仅复用既有 `dyn_evaluate_load_vector` 与 `dyn_global_state_residual` 单元刚度/质量/阻尼装配和能量计算，不增加求解器。
- 官方比较脚本 `tests/compare_modal_dynamic_examples.py` 扩展仅使用 Python 标准库 `math`/`re`/`sys`/`pathlib`（新增特征值、参与系数/有效质量表与位移时间块解析比较），测试代码仅使用 C 标准库数学函数与既有断言框架，未引入新 Python 第三方库或外部数值库；测试与验证保持 SPOOLES/ARPACK 为唯一外部数值库。

## 阶段69接触能量/接触力统计的数值实现登记

- 阶段69未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`atan`/`log`/`exp`/`fabs`/`isfinite` 等）。接触弹簧能量仅进行标量压力规律解析/梯形积分乘以既有从节点代表面积，不新增矩阵求解或积分库调用；线性扩展 law 2 使用实现内解析原函数，表格 law 3 为 O(表格点数) 标量梯形累加；接触力统计为 O(选中状态数) 标量面积加权力、力矩、重心、平均法向与切向力大小的累加，输出格式化使用 `fprintf`/`%13.6E` 标量。
- 数值数据完全存放在既有 `CcxContactNodeState`/`CcxContactStatus` 固定字段中，不新增动态分配；测试文件 `tests/core/test_core_contact_print.c` 与 `tests/contact/test_contact_energy_force.c` 仅使用 C 标准库字符串/文件/数学函数与既有断言框架，未创建线程，保持 SPOOLES/ARPACK 为唯一外部数值库。


## 阶段70稳态频响 PSTRESS 输出的数值实现登记

- 阶段70未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`atan`/`fabs` 等）。`PSTRESS` 幅值/相位在 `src/output/output_frd_steady.c` 中复用阶段66静态 `steady_frd_magnitude_phase` 对每个节点六个应力复分量做标量 `sqrt`/`atan` 运算，相位规则与 `PDISP` 完全相同；不调用 `atan2` 或外部数学库。节点应力数值复用既有 `ccx_analysis_evaluate_linear_results`（线性弹性积分点结果与节点外推/平均，无新增线性代数求解、迭代或矩阵分解）。
- 新增输出仅扩展 `write_frd_steady_file` 的遍历/文本写出：`has_el_file` 纳入 `el_file_phs`，每频率点将 `PSTRESS` 的 12 个分量（6 幅值 + 6 相位）按旧 FRD 列宽用 `write_text`/`%12.5E` 写出两行节点记录；未增加任何数值积分、矩阵运算或动态内存分配（仅使用栈上 6+6 标量数组）。均复用 `FILE*` 文本输出与既有错误返回/生命周期。
- 测试与验证：新增 `tests/core/test_core_steady_phs.c` 与 `tests/dynamics/test_dynamics_steady_phs.c` 仅使用 C 标准库字符串/数学函数与既有断言框架；未新增 Python 依赖或修改官方比较脚本/容差；保持 SPOOLES/ARPACK 为唯一外部数值库，保持无 OpenMP/pthread。

## 阶段71接触总能量与 FRD CELS 的数值实现登记

- 阶段71未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（本阶段无需新增数学函数）。总接触能计算为对过滤后的接触状态 `contact_energy` 做 O(状态数) 标量累加（与逐节点写出相同的 `contact_print_selected` 过滤与错误传播），无数值积分或矩阵求解；DAT 总能量行与标题使用 `fprintf`/`write_text` 的 `%14.7E`/`%13.6E` 标量格式化，与旧程序 `e14.7`/`e13.6` 输出约定对齐。
- FRD `CELS` 块按接触状态数分配临时数组（`malloc/free`，长度 `contact_status_count`），线性查找已记录节点号去重并累加 `contact_energy`，复杂度 O(状态数×唯一节点数)，仅含整数索引与 `double` 标量运算；节点号/状态索引校验与内存失败返回既有错误码，未新增动态模型或结果存储字段。`NSET` 过滤仅做节点集线性成员查询，与既有接触文件 `CONTACT` 块一致；输出仅通过 `write_text`/`%12.5E` 文本写出，不改变网格或其他结果数值路径。
- 测试与验证：新增 `tests/core/test_core_contact_totals_cels.c` 与 `tests/contact/test_contact_output_totals_cels.c` 仅使用 C 标准库字符串/文件/数学函数与既有断言框架；未修改官方比较脚本/容差或引入 Python 第三方库；保持 SPOOLES/ARPACK 为唯一外部数值库，保持无 OpenMP/pthread。


## 阶段72截面统计输出的数值实现登记

- 阶段72未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`fabs`/`isfinite` 等）。截面统计全部在 `src/output/output_section_print.c` 中完成：面形函数（3/4/6/8 节点）与各实体面高斯规则为本地 `double` 标量与常数表计算，按面记录遍历面节点/高斯点做坐标、应力张量插值与面积/力/力矩/重心/平均法向的 `double` 累加，复杂度 O(表面面数×每面高斯点数×面节点数)，无矩阵分解、线性求解、迭代或外部积分库。
- DAT 文本输出使用 `write_text`/`snprintf` 与 `%13.6E`/Fortran E14.7 标量格式化（复用 `output_dat.c` 的 `format_fortran_e14_7`），无新动态数值库；请求数组使用 `realloc/free` 管理，解析器表面校验复用 `ccx_element_type_info` 类型表与模型面记录，无新线程、OpenMP/pthread 或外部 Python 依赖。
- 官方 `beamp` 比较扩展 `tests/compare_solid_examples.py` 仅使用 Python 标准库 `math`、`sys`、`pathlib` 与既有 `parse_frd`，无 NumPy/SciPy；自建测试仅使用 C 标准库字符串/文件/数学函数与既有断言框架。

## 阶段73各向异性平面壳数值实现登记

- 阶段73未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`isfinite`/`fabs` 等）。壳各向异性平面应力矩阵复用 `src/materials/material.c` 的 `ccx_elastic_solid_matrix` 与既有 `material_plane_stress_condense`（3x3 Cholesky 正定校验与 `D_ab-D_a2*D_2b/D_22` 缩聚标量运算，O(27) 常量计算）；横向剪切等效模量仅对 6x6 对角元做标量平均与正性检查；不新增矩阵分解、线性求解、迭代或外部积分库，无新增动态分配或数据结构变化（仅复用既有材料副本解析路径）。
- 壳刚度/质量/几何刚度、静力/模态/屈曲/动力/结果与输出均沿用既有 64 位索引、`double` 标量和 SPOOLES/ARPACK 求解器；新增测试 `tests/structures/test_structures_shell_anisotropic.c` 仅使用 C 标准库 `stdio`/`string`/`math` 与既有断言框架，输出文件读写使用标准 `fopen`/`fgets`/`sscanf`/`strtod`，未修改官方比较脚本或引入 Python 第三方库；保持无 OpenMP/pthread，SPOOLES/ARPACK 为唯一外部数值库。


## 阶段74非简谐周期响应的数值实现登记

- 阶段74未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`fabs`/`sin`/`cos`/`atan`/`floor`/`isfinite` 等）。时间采样 DFT 在 `src/analysis/analysis_steady_nonharmonic.c` 中以本地 O(nfour²) 实数离散傅里叶变换实现（与旧程序 SLATEC `drfftf` 相同排列/归一化：直流、m 阶余弦与负正弦对、偶数长度 Nyquist），不引入 FFTW/FFTPACK 或其他外部数值库；频率列表/阻尼/阻尼器矩阵/模态叠加/刚度内力全部复用既有 `analysis_steady.c` 与 `analysis_steady_boundary.c` 中的 `steady_build_frequency_list`、`steady_build_damping`、`steady_dashpot_modal_matrix`、`steady_complex_solve`、`steady_add_internal_force` 等接口与 SPOOLES/ARPACK 求解器。
- 负载采样对每个时间点调用既有 `dyn_evaluate_load_vector`，逐自由度做 O(nfour²) DFT；边界振幅采样对每个边界基分组做 O(nfour²) DFT；谐波求解规模为 `基础频率数 × nfour` 次模态复响应（标量或既有阻尼器稠密复数消元），时间重构为 O(基础频率数×nfour×整体自由度数) 标量三角/乘加，内存由 `calloc/malloc/free` 管理并做尺寸溢出检查。未新增线程、OpenMP/pthread 或 Python 第三方依赖；官方比较脚本仅使用 Python 标准库 `math`/`re`/`sys`/`pathlib`。


## 阶段75平面壳各向异性热膨胀的数值实现登记

- 阶段75未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数。壳膜热载荷直接在 `src/elements/shell_loads.c` 的 `ccx_shell_thermal_load` 中以现有 3x3 平面应力缩聚矩阵 `dm`、膜应变-位移矩阵 `Bm` 与积分点厚度/雅可比积分 `∫Bm^T dm ε_th t dA`，热应变向量复用 `src/materials/material.c` 的 `ccx_elastic_thermal_strain`/`ccx_elastic_thermal_strain_temperature` 与既有 `*EXPANSION` 六分量插值/端点/`ZERO` 逻辑，不新增求解器或数值积分规则。
- 壳积分点结果在 `src/elements/shell.c` 的 `ccx_shell_integration_results` 中复用原有积分点规则、`shell_strain_matrices`/`shell_plane_stress_matrix` 与 `shell_transform_result` 局部→整体变换，仅增加热应变面内剪分量 `strain[3]` 从机械膜应变扣除；温度相关 `*EXPANSION` 的逐分量 secant 由 `src/analysis/analysis.c` 的 `analysis_resolve_element_material` 调用 `ccx_elastic_thermal_strain_temperature` 得到六分量热应变后按温差归一化存入材料解析副本，复用既有单元平均温度线性插值，不引入新库或额外迭代。
- 性能与内存：无新增动态内存分配、全局状态或线程；每积分点仅增加至多 6 分量热应变向量和 3 分量膜热应变运算，O(n_ip) 复杂度与原壳热载荷/结果一致。官方比较脚本未修改，未引入 Python 第三方依赖。


## 阶段76壳截面材料方向数值实现登记

- 阶段76未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`fabs`/`isfinite` 等）。壳材料方向旋转复用 `src/materials/material.c` 的 `ccx_elastic_matrix_rotate`（6x6/四阶张量 Voigt 展开与对称化/正定校验）与 `ccx_elastic_thermal_strain_rotate`（对称张量热应变旋转），不新增矩阵分解或求解器；壳旋转后平面应力缩聚与 3x3 Cholesky 对称正定校验为 `src/elements/shell.c` 中常量规模标量运算（约 O(6^4+3^3)），无动态分配。
- 新增 `src/elements/shell_orientation.c` 仅做 3x3 正交矩阵构造/校验/查询与热应变包装，无外部积分或线性代数库；`CcxShellGeometry` 增加固定大小 3x3 数组与标志，无内存分配变化；各路径（`build_shell_geometry`、`dyn_build_shell_geometry`、`nlgeom_kinematics.c`）复用既有几何构造流程，复杂度与原壳单元一致。官方比较脚本/Python 依赖未修改，未新增 OpenMP/pthread 或第三方库。
- 测试 `tests/structures/test_structures_shell_orientation.c` 仅使用 C 标准库 `stdio`/`math`/`string` 与既有断言框架，无新增外部库。


## 阶段77壳截面圆柱材料方向数值实现登记

- 阶段77未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`fabs`/`isfinite` 等）。圆柱方向局部基构造与旋转矩阵 `Q=S*M` 为常量 3x3 标量运算（约 O(3^3)），每积分点一次；材料矩阵旋转与热应变旋转复用 `src/materials/material.c` 的 `ccx_elastic_matrix_rotate`/`ccx_elastic_thermal_strain_rotate`，壳平面应力缩聚与 Cholesky 对称正定校验复用 `src/elements/shell.c` 常量规模标量运算，无新增矩阵分解或动态分配。
- `include/shell.h` 的 `CcxShellGeometry` 仅增加固定大小 3 分量轴数组与标志位，内存大小变化为常量、无动态内存分配；`shell_shape_global_point` 由既有形函数与 `node_xy`/`axes`/`origin` 做 O(n_node) 插值得到积分点整体坐标；`ccx_shell_stiffness`/`ccx_shell_thermal_load`/`ccx_shell_integration_results` 在每个积分点多计算一次或两次 3x3 旋转与 6x6 旋转缩聚（每单元积分点数为 1～9 固定小量），总体复杂度仍与既有壳单元积分相当，无全局状态或线程。官方比较脚本/Python 依赖未修改。
- 测试 `tests/structures/test_structures_shell_orientation.c` 仅使用 C 标准库与既有断言框架，无新增外部库。
## 阶段78模态动力时间周期指定位移覆盖数值实现登记

- 阶段78未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`fabs`/`sin`/`cos`/`exp`/`isfinite` 等）。步内 `*BOUNDARY,AMPLITUDE` 覆盖基向量复用 `ccx_steady_build_static_field`、`ccx_steady_solve_static_particular`（自由方程空间 SPOOLES 稀疏刚度求解）、`ccx_steady_project_mass_vector`（单元局部一致质量矩阵投影）与 `modal_base_project_stiffness_vector`（单元局部刚度矩阵乘与模态投影），按振幅曲线索引分组构造 `ub` 线性叠加；不新增矩阵分解、迭代或外部库调用。
- 时间幅值、中心差分导数、模态等效力、静态场叠加与快照复用既有 `ccx_model_amplitude_value_time` 标量查表/差商与 `modal_integrate_step` 解析闭式；超阻尼线性载荷特解修正仅为标量分母运算，无新增数值方法。`CcxModalBaseBasis` 新增 `kind` 字段，无额外数值数组分配（基向量仍复用 `static_total`/`mass_projection`/`stiffness_projection` 三个长度 `global_dof_count`/`mode_count` 的 `double` 数组，由 `calloc/malloc/free` 管理）；无边界覆盖时不构造基向量且路径不变。
- 官方比较脚本 `tests/compare_modal_dynamic_examples.py` 仅使用 Python 标准库 `math`/`re`/`sys`/`pathlib`（新增算例复用特征值、参与系数/有效质量表与位移时间块解析比较）；测试仅使用 C 标准库数学函数与既有断言框架，未新增 Python 第三方库、线程或 OpenMP/pthread，SPOOLES/ARPACK 仍为唯一外部数值库。

## 阶段79绑定接触官方算例比较数值实现登记

- 阶段79未修改生产 C 源码，未引入新的外部数值库、线程或并行计算；绑定计算仍使用既有 SPOOLES 与 C 标准库数学函数。新增 `tests/compare_contact_examples.py`（174 行）仅使用 Python 标准库 `math`、`sys`、`pathlib`：线性扫描 `.dat` 文本识别位移/应力块并跳过标题行，位移 O(节点数×3) 逐分量比较，应力按单元 O(积分点数×6) 求算术平均后比较，`math.isclose` 做 `rel_tol/abs_tol` 判定并统计最大绝对差与显著值最大相对差；无 NumPy/SciPy 或其他第三方依赖。
- `tests/run_official_structures.sh` 仅增加三算例循环调用既有 `ccx_c` 可执行文件与上述脚本，无新编译单元、`Makefile` 未修改，无新动态分配或数据结构变化；官方输入只读运行，输出写入 `tests/output/structures/contact/`。

## 阶段80稳态频响 FRD 过滤数值实现登记

- 阶段80未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库函数。`src/output/output_frd_steady.c` 新增节点/单元过滤掩码构造：节点集合 O(集合成员数×查找节点) 标记掩码，单元集合 O(集合成员数×查找单元 + Σ单元节点数) 合并节点集合并去重，输出遍历模型节点 O(node_count) 过滤；`calloc/free` 分配并释放长度 `node_count` 的字节掩码，过滤集合为空名称时不分配。频率间隔判定为 O(1) 整数取模，`FREQUENCY=0` 直接跳过该请求结果块；线性结果评估仅在单元块需要写出的频率点执行，频率过滤可减少不必要的全场线性结果计算。未修改 SPOOLES/ARPACK 调用、求解算法、容差或输出数值精度，`.frd` 数值格式仍为既有 `%12.5E`。测试仅使用 C 标准库与既有断言框架，无新增 Python 依赖或脚本。

## 阶段81复合层合壳数值实现登记

- 阶段81未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`fabs`/`isfinite` 等）。复合壳每积分点逐层（最多 100 层）复用既有线弹性平面应力缩聚、方向旋转（`ccx_elastic_matrix_rotate`/`ccx_elastic_thermal_strain_rotate`）和 `shell_shear_modulus` 标量计算；层合 A/B/D 为 3x3 常量规模累加，刚度局部装配为 24/48 阶小矩阵既有复杂度乘层数 O(积分点数×层数×3^2)，无新增线性方程组求解器或矩阵分解。
- `CcxShellGeometry` 增加固定大小 100 层描述数组（每层材料指针、厚度、层中心、方向字段约 160 字节，结构约 18 KB，栈上单实例）；层材料温度副本按需在栈上构造，无动态分配；模型 `CcxSection.layers` 动态数组由模型创建/释放（`calloc`/`free`），`model.c` 释放循环清理。复合壳刚度和质量复用既有 `shell_transform_matrix` 整体变换；显式动力一致质量块复用既有 SPOOLES 质量方程求解路径；压力/重力/离心/热载荷与积分点结果复用既有壳积分规则和 `shell_transform_result` 坐标变换。官方比较脚本/Python 依赖未修改。
- 测试 `tests/structures/test_structures_shell_composite.c`（299 行）仅使用 C 标准库与既有断言框架，无新增外部库。

## 阶段82模态动力总量输出数值实现登记

- 阶段82未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数。每个保存快照对所选 ELSET 单元复用 `dyn_element_local_matrices` 形成局部刚度/一致质量矩阵，按 `0.5*u_e^T*K_e*u_e`、`0.5*v_e^T*M_e*v_e` 做 O(n_local²) 标量矩阵-向量乘（局部自由度 ≤120）；体积对三维实体按既有积分规则逐积分点求 `weight*|J|`（C3D20R 8 点），总计算量 O(快照数×所选单元数×局部自由度²)，仅在请求总量时执行，不影响无总量请求的模态动力路径。
- `CcxAnalysisSpec` 新增 4 个整型标志；`CcxStaticResult` 新增 3 个长度 `dynamic_output_count` 的双精度数组（`calloc` 分配、`free` 释放），局部矩阵缓冲以 `CCX_MAX_ELEMENT_DOFS²` 双精度数为界由 `malloc/free` 复用，无全局状态、无新增持久矩阵分解或求解器调用；`SOLVER=ITERATIVE SCALING/CHOLESKY` 仅解析接受，实际线性求解仍由内部既有路径完成。
- 官方比较脚本 `tests/compare_modal_dynamic_examples.py` 仅使用 Python 标准库（新增总量块正则解析与 `math.isclose(rel_tol=1e-4, abs_tol=1e-8)` 比较）；C 测试仅使用标准库与既有断言框架，无新增第三方依赖。

## 阶段83逐单元能量/体积输出数值实现登记

- 阶段83未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库函数。逐单元计算复用阶段82 `modal_snapshot_energy_totals` 的单元循环与 `dyn_element_local_matrices` 局部矩阵（局部自由度 ≤120），在原有 `0.5*u_e^T*K_e*u_e`/`0.5*v_e^T*M_e*v_e` O(n_local²) 标量乘与三维实体体积积分上增加 O(1) 写入逐单元数组，总计算量与阶段82一致；未选中单元仅写 0 不构造矩阵。`TOTALS=ONLY` 不分配逐单元数组，无额外内存开销。
- `CcxStaticResult` 新增 3 个逐单元双精度数组，长度 `element_count * dynamic_output_count`，仅当 `TOTALS=YES` 且请求对应分量时 `calloc` 分配，由 `ccx_static_result_free` `free`；单次快照索引 `snapshot*element_count + element` 为 O(1) 算术；无全局状态、无新增矩阵分解或求解器调用。输出逐单元块按模型单元 O(element_count) 扫描并 O(集合成员数×选中判定) 过滤（小规模模型），行格式 `%10lld %13.6E` 不引入新数值库。
- 测试仅使用 C 标准库与既有断言框架，无新增 Python 依赖或比较脚本修改；官方比较脚本未修改。


## 阶段84分布耦合数值实现登记

- 阶段84未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`fabs`/`isfinite` 等）。分布耦合权重与面面积在 `src/elements/solid_face.c` 共享面形函数/高斯规则基础上做常量规模（每面 1/3/4/9 点）面形函数计算与 3 维叉积，`src/model/model_coupling.c` 做 3x3 对称矩阵的本地 Jacobi 相似变换（最多 64 次扫描、绝对 off-diagonal 阈值 `1e-15*(Σ|diag|+1)`）求特征值与特征向量，未调用 LAPACK/SLATEC/TOMS，不新增矩阵求解器或动态规模线性代数。
- 内存与复杂度：每分布耦合按表面节点数 `n` 分配节点索引 `n*8` 字节、权重 `n*8` 字节、特征向量临时 `n*9*8` 字节、系数 `n*18*8` 字节（`malloc/calloc/free`，错误路径统一释放），系数生成 O(n) 标量运算，参考节点载荷转换 O(n×3×3)；`*CLOAD` 转换仅为普通 `CcxLoad` 数组追加（`reserve_array` 动态扩展），参考节点不进入活动自由度和线性方程组，求解规模与普通节点载荷模型相同。`ccx_model_free` 释放模型拥有的分布耦合数组、节点/权重/系数数组及耦合登记数组；无全局状态、无并列线程。
- 官方比较脚本 `tests/compare_coupling_examples.py`（178 行）仅使用 Python 标准库 `math`/`sys`/`pathlib`，线性扫描文本解析 SECTION PRINT 统计块数值并用 `math.isclose` 做容差判定与最大差统计；C 测试仅使用 C 标准库与既有断言框架，无新增第三方依赖。官方算例只读运行，输出写入 `tests/output/structures/coupling/`。

## 阶段85 Johnson-Cook 数值实现登记

- 阶段85未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`log`/`pow`/`sqrt`/`fabs`/`isfinite`）。新增 `src/materials/material_johnson_cook.c`（474 行，加入 `Makefile` 的 `COMMON_SOURCES`）实现单积分点温度因子、分段 `xstrain`/`dxstrain`/`xrate`/`hard` 解析式、带区间保护的标量 Newton（最多 40 次、相对/绝对残差判据与二分保护）和 6x6 解析一致切线；每次更新为常量规模（6 分量矩阵乘与标量求值）运算，未调用 LAPACK/SLATEC/TOMS，不新增线性求解器或动态规模线性代数。
- 内存与历史：`CcxMaterialHistory` 新增一个 `double plastic_strain_rate` 字段，历史数组仍按 `sizeof(CcxMaterialHistory)` `calloc/free`，提交/回滚为整结构复制；无新增动态分配、无全局状态、无新增模型数组；JC 参数直接存放在 `CcxMaterial` 中（模型释放路径无需额外释放）。`nl_solid_internal` 在 `time_increment==0` 的既有最终结果/初始刚度路径调用 `ccx_material_johnson_cook_recover` 做弹性应力恢复，避免零时间增量进入塑性回映。
- 测试 `tests/material/test_material_johnson_cook.c`（567 行）仅使用 C 标准库与既有断言框架；切线一致性采用 6 分量应力中心差分（步长 `1e-7`）验证解析切线，无新增 Python 依赖或比较脚本修改。

## 阶段86 模态动力自适应/时间点数值实现登记

- 阶段86未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`fabs`/`fmin`/`pow`/`sqrt`/`isfinite`/`exp`/`sin`/`cos` 等）；模态动力精确积分仍复用既有 `modal_integrate_step` 闭式解，步长控制为标量运算（`tmin/tmax` 归一化、时间点二分查找 `modal_timepoint_count_le`、`fextmax` 自由方程载荷差最大值 O(free_count)），未调用 LAPACK/SLATEC/TOMS 或新增线性求解器。
- 新增源文件 `src/analysis/analysis_modal_adaptive.c`（445 行）与内部头 `src/analysis/analysis_modal_internal.h`（64 行）承载自适应/稳态循环与时间点落点；`src/analysis/analysis_timepoints.c`（139 行）实现时间点集合动态数组（`realloc` 倍增容量，`malloc/free` 统一释放，容量溢出检查）；`src/input/input_time_points.c`（229 行）解析 `*TIME POINTS`，`GENERATE` 使用 `double` 比值上限 `1e7` 防止异常内存请求；`include/analysis.h` 的 `CcxAnalysisSpec` 持有 `time_point_sets` 并在 `ccx_analysis_spec_free` 逐个释放 `values` 后释放数组；`analysis_modal_adaptive.c` 在循环中分配两块长度 `free_count` 的载荷差分缓冲，错误路径统一释放。无全局状态、无并列线程。
- 比较脚本 `tests/compare_modal_dynamic_examples.py` 仅使用 Python 标准库 `math`/`re`/`sys`/`pathlib`，新增 `read_displacement_history`/`compare_adaptive_displacements` 解析增量/时间/节点/三分量并做容差统计；测试仅使用 C 标准库与既有断言框架，无新增第三方依赖。

## 阶段87 二维实体材料方向数值实现登记

- 阶段87未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`fabs`/`sqrt`/`isfinite` 等）。新增 `src/elements/solid_orientation.c`（296 行，加入 `Makefile` 的 `COMMON_SOURCES`）承载方向设置、按点方向基、方向兼容检查与完整矩阵旋转辅助；`solid_material_full_matrix` 每积分点调用既有 `ccx_material_elastic_matrix_temperature`（常量/分段线性温度插值）与 `ccx_elastic_matrix_rotate`（6x6 四阶张量旋转，常量规模 3^4 求和与对称化/Cholesky 校验）；`ccx_elastic_matrix_plane_stress_condense`/`ccx_elastic_matrix_plane_stress_ezz` 复用既有 3x3 缩聚与 D_22 检查；`src/elements/solid_geometry.c` 的 `solid_hourglass_accumulate` 对二维减缩单元在中心点做一次形函数求值/坐标插值后调用同一矩阵路径；`solid_point_thermal_strain` 复用 `ccx_elastic_thermal_strain_rotate`（对称张量旋转）；无新增矩阵求解器、动态规模线性代数或第三方依赖。
- 内存与复杂度：方向定义与分布数组沿用既有模型结构，无新增持久数组或内存分配；每单元每积分点增加常量规模 3x3/6x6 标量运算（平面应力缩聚 O(1)），二维减缩沙漏每单元一次中心点计算；模型校验 `ccx_model_validate_solid_orientations` 按元素 O(element_count × 覆盖方向条目 × 集合成员) 整数比较（沿用既有分布查询复杂度），无全局状态、无并存线程。`include/model.h` 新增 `CCX_SOLID_ORIENTATION_TOL=1e-10` 常量与校验接口；`include/material.h` 新增缩聚/εzz 矩阵接口；`Makefile` 加入新源文件和两个新测试源文件。
- 测试 `tests/core/test_core_2d_orientation.c`（119 行）与 `tests/solids/test_solids_2d_orientation.c`（232 行）仅使用 C 标准库与既有断言框架，无新增 Python 依赖或比较脚本；官方脚本/容差未修改。

## 阶段88 二维 Johnson-Cook 与软化塑性数值实现登记

- 阶段88未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`pow`/`log`/`sqrt`/`fabs`/`fmax`/`isfinite` 等）。二维 JC 直接复用三维 `ccx_material_johnson_cook_update` 与 `ccx_material_johnson_cook_recover` 常量规模 6 分量矩阵/标量运算；平面应力外层沿用既有标量 Newton + 对称区间二分的嵌套求解，JC 容差系数调整为 `1e-9`（其他材料保持 `1e-15`），切线仍按 `D_ij-D_i2 D_2j/D_22` 缩聚并对称化，`D_22` 过小时面内中心差分；无新增矩阵分解或动态规模线性代数。
- 软化塑性：材料曲线插值/外推为 O(点数) 标量分段循环；J2 各向同性返回映射在 `[0,q_trial/(3G)]` 上最多 100 次二分（软化时做一次上界残差检查并在必要时改用 `q_trial/(3G)` 上界），解析切线分母 `3G+H` 失效时执行 12 次材料求值（6 分量中心差分，步长 `1e-7*max|strain|`）并对称化；随动/混合硬化残差每次调用现有 `material_hardening_value`（对 `*CYCLIC HARDENING` 多一次温度/分段插值），上界残差为正时做最多 64 段扫描后至多 100 次二分，失败明确报错；无新增内存分配、无全局状态、无并列线程。
- 测试 `tests/material/test_material_stage88.c`（344 行）仅使用 C 标准库与既有断言框架；软化切线一致性采用 6 分量应力中心差分（步长 `1e-7`）验证解析/中心差分切线，二维 JC 解析用标量二分参考，无新增 Python 依赖或比较脚本修改。

## 阶段89 线性扰动输入与实体二阶切线数值实现登记

- 阶段89未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`fabs`/`isfinite` 等）。`ccx_solid_initial_displacement_stiffness` 在每个积分点按常量规模做 3x3 位移梯度/变形梯度累加、每局部自由度 3x3 对称 `B_F` 构造与 6x6 材料矩阵乘（`B_F^T D B_F - B_0^T D B_0`），局部矩阵规模为每单元 `dof_count×dof_count`（最大 C3D20 为 `60×60`），计算复杂度 `O(point_count × dof_count² × 6)`，使用栈上固定数组 `b_vectors/b_reference/db_vectors/db_reference`（各 `CCX_MAX_ELEMENT_DOFS×6`）不新增动态分配；与既有 `ccx_solid_geometric_stiffness` 共享积分规则、形函数与材料矩阵路径，无新增线性求解器或第三方依赖。
- 输入状态 `CcxAnalysisSpec.perturbation` 为单个 `int`，无持久内存分配；`include/element.h` 新增公开函数声明，`src/elements/solid_stiffness.c` 实现，`src/analysis/analysis_eigen.c` 仅在 `spec->perturbation` 三维实体预载路径调用；其他元素类别沿用既有初始应力几何刚度函数。测试仅使用 C 标准库与既有断言框架，无新增 Python 依赖。
- 官方比较脚本 `tests/compare_stage4_examples.py`（157 行）与 `tests/compare_modal_dynamic_examples.py`（709 行）仅使用 Python 标准库 `math`/`re`/`sys`/`pathlib`，新增分支沿用既有数值解析与 `math.isclose` 容差判定；`tests/run_official_eigen.sh`/`run_official_dynamics.sh` 仅追加只读官方算例循环项，未修改既有容差或旧目录文件。

## 阶段90 分布耦合完整化数值实现登记

- 阶段90未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sqrt`/`fabs`/`isfinite`/`sin`/`cos` 等）。方向变换在 `src/model/model_coupling.c` 中用常量规模 3x3 向量/矩阵运算（圆柱方向投影、归一化、叉积；矩形方向复制存储的正交基），`ccx_model_expand_distributing_load` 对每个参考载荷做一次方向基查询与 3x3 投影，再复用既有系数分配循环；无新增求解器或动态规模线性代数。
- 独立分布耦合解析在 `src/input/input_coupling.c` 中使用解析器内动态数组（容量倍增、溢出检查、错误路径统一释放）：数据项保存原始字段，解析结束后按节点号/节点集展开为节点索引/权重数组并检查重复，逐项生成 `node_count+1` 项方程（常数规模每方程），调用既有 `ccx_model_add_equation` 保存；`DCOUP3D` 类型表项为常量表新增一行，不引入新数值算法。前向节点单元在 `src/input/input_mesh.c` 用延迟数组记录，解析结束后调用既有 `ccx_model_add_element_typed` 建立。
- `*NODE PRINT,TOTALS` 仅对所选节点做三次双精度累加与有限性检查，使用既有 `format_fortran_e14_7` 格式化总计标题时间；`write_dat_reaction_total` 复用 `printed_node_count`/`printed_node_at` 与文件写出函数，无新增第三方依赖。测试仅使用 C 标准库与既有断言框架；新增比较脚本 `tests/compare_dcoup_examples.py` 仅使用 Python 标准库 `math`/`sys`/`pathlib`，解析数值块沿用 `math.isclose` rel `1e-4`/abs `1e-6`；`tests/run_official_structures.sh` 仅追加只读官方算例循环项，不修改旧目录或既有脚本容差。

## 阶段91 热应变 FRD 输出数值实现登记

- 阶段91未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数；热应变与机械应变均为既有积分点热应变结果的常量规模六分量减法与节点外推/平均，无新增矩阵求解或迭代算法。
- 内存与复杂度：`CcxSolidPointResult` 增加 6 个 double 的 `mechanical_strain`（恒定栈/数组开销，不引入动态分配）；`CcxStaticResult` 增加 `element_mechanical_strain` 与 `nodal_mechanical_strain` 两个与既有总应变同规模的动态数组（长度分别为 `6*总积分点数` 与 `6*node_count`），由既有 `ccx_static_result_free` 释放；线性结果收集在实体分支对机械应变额外执行一次 `ccx_solid_extrapolate_to_nodes`，壳分支额外一次积分平均，梁/桁架做 6 分量减法与节点累加，复杂度与既有总应变路径同阶。
- 输入修改：`CcxPendingSection` 增加梁截面延迟字段（固定大小数组/标量），复用解析器既有延迟数组扩容/释放逻辑；`parse_elset_data` 集合名引用按被引用集合成员数做线性复制与重复检查；无新增状态文件或全局数据；测试仅使用 C 标准库与既有断言框架，新增比较逻辑仅使用 Python 标准库 `math`/`pathlib`/`sys`。
## 阶段92 多步约束移除数值实现登记

- 阶段92未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库函数（`toupper`/`isspace`/`strcmp`/`memcpy`/`free` 等）；方程移除与快照深拷贝为线性扫描和数组压缩（O(方程数×项数)），不新增矩阵求解或动态规模线性代数，所有索引计数继续使用 64 位整数、字节数使用 `size_t`。
- 内存与所有权：`CcxAnalysisSpec` 新增 `preload_equations`（深拷贝的 `CcxMpcEquation` 数组及每方程 `terms` 数组）与 `preload_equation_count`，由 `ccx_model_copy_equations` 在打开第二分析步时分配，`ccx_analysis_spec_free` 调用 `ccx_model_free_equation_snapshot` 逐个释放；`ccx_analysis_apply_preload_equations` 仅把预载模型副本的方程指针/数量/容量指向快照，不转移所有权；`ccx_model_remove_equation_dof` 释放命中方程项数组并顺序前移压缩数组，`ccx_model_remove_all_equations` 释放全部项数组并清零计数，模型释放路径按当前 `equation_count` 释放无重复释放；错误路径不保留部分分配。
- 输入与测试：新增 `src/input/input_equation.c`（287 行，加入 `Makefile`）承载普通方程与 REMOVE 解析，`src/input/input_load.c` 相应迁出 101 行并缩减至 1299 行；`src/model/model_contact.c` 增至 1165 行；测试仅使用 C 标准库与既有断言框架，无新增 Python 依赖或官方比较脚本修改。

## 阶段93 多步模态动力数值实现登记

- 阶段93未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库函数（`malloc`/`realloc`/`free`/`memcpy`/`sqrt`/`fabs`/`isfinite` 等）；模态精确积分与自适应循环复用既有 `ccx_modal_integrate_step`、`ccx_modal_run_variable_loop`，多步仅按步调用同一模态积分并保持 q/v 数组，复杂度与单步同阶。
- 内存与所有权：`CcxAnalysisSpec` 新增 `has_previous_modal_dynamic` 与 `CcxModalDynamicStep previous_modal_dynamic`，保存标量配置/输出请求及深拷贝的 `modal_damping_ranges`、`loads`、`dloads` 数组，`ccx_analysis_spec_free` 按标记释放；`CcxAnalysisSpec` 新增 `modal_damping_ranges` 计数在新步复位但数组容量复用。`CcxStaticResult` 新增 `dynamic_step_numbers`（逐快照 `int` 数组，`ccx_static_result_free` 释放），由 `modal_annotate_snapshots` 在每步结果追加后 `realloc` 并写步号/累计时间；模态动力外层额外分配 `q/v/omega` 长度 `mode_count`，各步工作数组与系统在 `modal_run_step` 内分配释放，错误路径 `ccx_static_result_free`/`ccx_eigen_result_free` 回收结果与模态。无全局状态、无持久临时文件。
- 输出与比较：`output_dynamic.c`/`output_frd.c` 新增按快照步号选择有效请求副本与每步最终增量的线性扫描辅助（O(快照数)），`output.c` 的 `.sta` 按步号与前一模态步时长换算局部时间；`tests/compare_modal_dynamic_examples.py`（858 行）仅使用 Python 标准库 `math`/`re`/`sys`/`pathlib`，新增 `read_step_displacement_blocks`/`compare_step_displacements` 线性文本扫描与重复节点行合并，沿用既有 `math.isclose` 容差，无新增第三方依赖。

## 阶段94 多步边界替换数值实现登记

- 阶段94未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库函数（`malloc`/`memcpy`/`free`/`strlen`/`snprintf` 等）；`*BOUNDARY,OP` 解析为常数规模选项扫描（最多 16 个选项），`OP=NEW` 约束清除为释放固定数组并清零计数/容量，随后按既有 `ccx_model_add_constraint` 线性查找/合并，不新增矩阵求解或迭代算法，索引计数继续使用 64 位整数、字节数使用 `size_t`。
- 内存与所有权：`CcxAnalysisSpec` 新增 `preload_constraints`（深拷贝的 `CcxConstraint` 数组）、`preload_constraint_count`、`preload_constraint_capacity`，由 `ccx_model_copy_constraints` 在 `snapshot_preload` 中分配（含 `SIZE_MAX` 溢出检查），`ccx_analysis_spec_free` 调用 `ccx_model_free_constraint_snapshot` 释放；`ccx_analysis_apply_preload_constraints` 仅将预载模型副本的约束指针/数量/容量指向快照而不转移所有权；`ccx_model_clear_constraints` 释放模型当前约束数组并清零，模型释放路径无重复释放；错误路径不保留部分分配。
- 输入与测试：`src/input/input_load.c` 增至 1432 行（新增 `parse_boundary_op`、`reject_load_op_option` 与 `handle_boundary` 扩展），`src/model/model_load.c` 增至 1040 行，`src/input/input_step.c` 增至 1384 行，`src/analysis/analysis.c` 增至 1786 行；测试仅使用 C 标准库与既有断言框架，无新增 Python 依赖、官方比较脚本或比较容差修改。

## 阶段95 二维8节点减缩积分实体数值实现登记

- 阶段95未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库数学函数（`sin`/`cos`/`sqrt`/`fabs`/`isfinite` 等）；新增类型复用既有 `quad4_rule_points`（2x2 四点，权重 1）与 `quad8_rule_points`/`quad8_full_rule`（3x3 Gauss）常量积分表，无新数值算法或动态规模矩阵求解；所有索引/计数使用 64 位整数，数组长度/字节数使用 `size_t`。
- 内存与所有权：未新增动态数组或持久状态；结果积分点数量来自类型表 4 与既有 `ccx_solid_quadrature`，外推沿用既有临时数组分配/释放路径；显式集中质量对角缩放复用既有 `local_mass`/`system.lumped_global` 数组，不新增分配；`*SURFACE` 二维线边记录复用既有 `CcxSurfaceFace` 定长节点数组（`CCX_MAX_ELEMENT_NODES`）。
- 测试/脚本：新增测试仅使用 C 标准库与既有断言框架；`tests/compare_solid_examples.py` 仅增加参考无位移块时跳过位移比较的条件，仍仅使用 Python 标准库 `math`/`sys`/`pathlib` 与既有 `math.isclose` 容差，不新增第三方依赖；`tests/run_official_solids.sh` 仅追加 `planestress`/`planestress2` 只读循环项。

## 阶段96 二维实体节点厚度数值实现登记

- 阶段96未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库函数（`fabs`/`isfinite`/`snprintf`/`memcpy` 等）；节点厚度插值为每积分点 O(节点数) 的形函数加权求和，压力边为 O(边节点数) 的线形函数加权求和，体积/质量/载荷/结果积分逐点复用既有高斯规则与矩阵运算，不新增线性代数算法或动态规模求解；索引/计数继续使用 64 位整数，字节数使用 `size_t`。
- 模型/几何数据：`CcxSolidGeometry` 新增标量 `variable_thickness` 与定长数组 `node_thickness[CCX_MAX_ELEMENT_NODES]`（无动态分配）；`CcxSection.nodal_thickness` 复用既有定长标志；未新增模型动态数组；厚度设置函数逐节点校验正有限并在均匀时退化为常厚度，积分点插值厚度非正/非有限时返回 `CCX_ERR_MODEL`，不静默继续。
- 输入/测试：修改 `src/input/input_internal.h` 的 `CcxPendingSection.nodal_thickness` 与解析器 `section_nodal_thickness` 标量，复用既有延迟截面数组分配/释放；`src/input/input_section.c`/`input.c`/`src/model/model_section.c` 仅新增线性校验/分支；新增测试仅使用 C 标准库与既有断言框架；`tests/compare_solid_examples.py` 新增 `compare_plane_frd_displacement` 仅使用标准库 `math`/`pathlib`/`sys` 与既有 `aggregate_plane_nodes`/`compare_number_lists`，不新增第三方依赖；`tests/run_official_solids.sh` 仅追加 `planestress4` 只读循环项。

## 阶段97 机械应变输出与官方算例数值实现登记

- 阶段97未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库函数（`fabs`/`isfinite`/`snprintf`/`memcpy`/`free` 等）；`*EL PRINT,ME` 仅逐单元积分点线性扫描输出结果数组，非线性静力机械应变在既有积分/结果循环内同步写入，无新增线性求解；`*EL FILE,ME` 复用既有节点平均机械应变与 FRD 写出；超弹性默认体积系数在解析阶段 O(阶数) 计算 `(0.1/um)^i`；索引/计数保持 64 位整数、字节数使用 `size_t`。
- 内存与所有权：`CcxAnalysisSpec`/`CcxPreloadPrintSpec`/`CcxModalDynamicStep` 仅新增整型 `el_print_me`/`el_file_me`，无动态分配；非线性静力 `nl_prepare_result` 新增 `element_mechanical_strain`（长度 `6*总积分点数`）与 `nodal_mechanical_strain`（长度 `6*节点数`），由既有 `ccx_static_result_free` 释放；`write_dat_mechanical_strain` 在数组为空时返回 `CCX_ERR_MODEL`，不产生临时输出缓冲；`analysis_eigen` 质量阈值常数改为 `1e-30` 相对最大质量。
- 输入/测试：`src/input/input_output.c`、`input.c`、`input_material.c`、`input_step.c`、`output_dat.c`、`output_frd.c`、`output_dynamic.c`、`output_steady.c`、`analysis_*.c` 与 `nlgeom_results.c` 修改；新增 `tests/core/test_core_stage97.c`（378 行），修改现有 core/material/nlgeom 测试与 `tests/compare_solid_examples.py`（758 行）；新增 `tests/compare_beamfsh1_examples.py`（220 行，仅 Python 标准库 `math`/`re`/`sys`/`pathlib` 与 `math.isclose`）；`tests/run_official_solids.sh`/`run_official_structures.sh`/`run_official_dynamics.sh` 追加只读算例；不新增第三方依赖。

## 阶段98 静力能量与 P?NP 压力边界数值实现登记

- 阶段98未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库函数（`fabs`/`isfinite`/`snprintf`/`memcpy`/`calloc`/`free` 等）；新增 `ccx_solid_integration_weights` 复用既有 `ccx_solid_shape_evaluate` 与 `solid_integration_measure` 逐积分点 O(积分点) 计算参考体积权重，能量密度为每积分点 6 分量点积与标量加减，ELSE/EVOL 为逐单元积分点加权和，无新增矩阵求解/迭代算法；索引计数继续 64 位整数，字节数使用 `size_t`。
- C3D20 温度近似：新增 `solid_c3d20_temperature_weights[27][20]` 定长静态常量表（`solid_data.c`，540 个 `double`）及 `solid_point_temperature_values` 行和归一化（每点 20 次乘加与一次除法），无动态分配；`solid_point_temperature` 签名增加积分点序号并同步更新刚度、热载荷、结果调用点；刚度/载荷/结果积分循环不变。
- 内存与所有权：`CcxStaticResult` 新增 `element_energy_density`（长度总积分点数）、`element_internal_energy`/`element_volume`（长度 `element_count`），在线性静力分配、`ccx_analysis_evaluate_linear_results`、非线性 `nl_prepare_result` 中与既有结果数组一同分配，`ccx_static_result_free` 释放；`CcxDistributedLoad` 新增 64 位整型 `pressure_node_index`（无动态分配），`CcxAnalysisSpec`/`CcxPreloadPrintSpec` 新增整型能量输出字段；`ccx_model_constraint_value` 为线性扫描约束数组，`ccx_analysis_build_active_mask` 为线性扫描压力节点引用。
- 输入/测试：新增 `tests/core/test_core_stage98.c`（311 行）与 `tests/solids/test_solids_stage98.c`（335 行）；`tests/compare_solid_examples.py`（813 行）新增标准库文本块解析/比较，仍只用 Python 标准库 `math`/`pathlib`/`sys` 与既有 `math.isclose` 容差，不新增第三方依赖；`tests/run_official_solids.sh` 循环追加 `beam20t`/`beamd2`。

## 阶段99 随动压力数值实现登记

- 阶段99未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库函数（`fabs`/`sin`/`sqrt`/`isfinite`/`memset` 等）；随动压力残差与解析载荷切线均在既有面/边高斯积分循环内逐点 O(面节点数^2) 计算，切线复用既有 `workspace->local_k` 与稀疏条目散射路径，无新增线性求解器或迭代算法；三维稠密路径使用完整非对称切线（`nl_dense_solve`），SPOOLES 路径对称化后求解；索引/计数保持 64 位整数，矩阵偏移与字节数使用 `size_t`。
- 内存与所有权：未新增工作区动态数组或持久状态；`CcxSolidGeometry` 仍提供参考坐标与节点厚度，当前坐标在 `solid_loads.c` 内按当前位移临时展开到定长栈数组（`current[8][3]`、形状/法向导数数组）；压力切线由 `ccx_solid_pressure_load_follower` 写入调用方提供的 `local_k` 缓冲区，载荷装配与切线装配复用既有 `workspace->u_global`/`local_u`/`local_f`/`local_k`；未修改材料历史、接触或结果数组分配。
- 测试/脚本：新增 `tests/solids/test_solids_follower_pressure.c`（316 行）与 `tests/nlgeom/test_nlgeom_follower_pressure.c`（119 行）仅使用既有测试框架/标准库；更新既有 nlgeom 压力检查使用当前节点位移计算当前投影/面积；`tests/compare_solid_examples.py` 仅为 `beamnh` 增加位移相对容差条目，仍仅用 Python 标准库 `math`/`sys`/`pathlib` 与 `math.isclose`；`tests/run_official_solids.sh` 追加 `beamnh` 只读循环项；不新增第三方依赖。

## 阶段100 二维接触数值库与实现约定

- 未引入新的外部数值库、线程或并行计算，仍只使用 SPOOLES、ARPACK 与 C 标准库（`sqrt`/`fabs`/`isfinite`/`calloc`/`free` 等）；二维接触几何在 `contact_geometry.c` 内使用 2/3 点 Gauss 积分、1D Newton 线投影（最多 24 次迭代/候选点）和 `2πr` 常数；接触律、组装和求解复用既有 3x3 局部切线、节点/主面局部自由度数组与稀疏/稠密求解路径，无新迭代算法。
- 索引与内存：节点/单元/接触计数保持 64 位整数，字节数和数组偏移使用 `size_t`；新增 `CcxContactPairCache.dimension2/axisymmetric` 标志；二维线边积分与从节点面积计算只使用调用方缓存的 `slave_areas` 数组，不新增工作区持久数组；`contact_surface_planar_dimension` 置于新增 `src/contact/contact_geometry_dim.c`（156 行），避免单源超过约 1500 行。
- 测试：新增 `tests/contact/test_contact_2d.c`（646 行）仅使用既有接触测试框架与标准库，无第三方依赖；未新增脚本或修改官方比较脚本。

## 阶段101 数值库与并行限制记录

- 本阶段未引入任何新的外部数值库、线程、OpenMP 或 pthread；薄膜线性/几何非线性刚度、质量、载荷、Green-Lagrange 应变与切线、热应变和结果旋转均为本地 C 实现。
- 线性静力仍通过既有 SPOOLES 适配层求解（固定自由方程数）；几何非线性静力沿用既有自由方程 ≤800 稠密高斯消元与 SPOOLES 稀疏路径，新增仅为薄膜单元局部内力/切线（含 `1e-12*max|diag|` 切线正则）及线搜索尝试次数 60。索引与计数使用 64 位整数、实数使用 double、内存字节数使用 size_t；无并行或线程创建。

## 阶段102 壳随动压力数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`fabs`/`isfinite`/`memset`/`sin`/`cos`/`sqrt` 等）；壳随动压力残差与解析切线在既有壳积分规则内逐积分点 O(节点数²) 计算，复用 `workspace->local_u`/`local_f`/`local_k` 与既有稀疏条目散射路径，无新增矩阵求解器或迭代算法；稠密自由方程 ≤800 使用完整非对称切线，SPOOLES 路径复用既有切线对称化 `(K+K^T)/2`。
- 内存与所有权：未新增持久动态数组；`ccx_shell_pressure_load_follower` 在栈上使用定长 `current[CCX_MAX_ELEMENT_NODES][3]`、形函数/自然导数数组与 3 向量临时数组，载荷/切线写入调用方缓冲区；切线在调用方 `local_k` 中归零后装配。索引/计数保持 64 位整数，实数 double，矩阵/数组偏移与字节数使用 `size_t`。
- 测试与接口：`src/elements/shell.c` 新增自然坐标形函数包装 `shell_shape_natural`，`src/elements/shell_internal.h` 增加声明；新增 `tests/structures/test_structures_shell_follower.c`（309 行）与 `tests/nlgeom/test_nlgeom_shell_follower.c`（289 行）仅使用既有测试框架与标准库，无第三方依赖；未修改官方比较脚本或新增脚本。

## 阶段103 温度相关密度与官方批次数值登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库数学/文本函数。`*DENSITY` 温度插值为 O(数据点数) 标量线性查找/插值，密度数据点数组使用既有 `reserve_array` 动态扩容并由模型释放；特征值温度场为长度等于节点数的 `double` 临时数组（调用结束释放），实体质量按积分点复用既有形状/温度插值路径；静力/动力学载荷解析复用既有材料温度解析函数，无新增线性代数或积分算法。
- FRD CELS 节点顺序辅助：`write_frd_contact_cels` 在原有节点去重/求和数组外新增长度不超过接触状态数的临时节点列表、输出顺序数组与已输出标志数组（`malloc`/`calloc`/`free`，成功与失败路径均释放），按接触对索引降序和同对节点号降序做去重插入排序（O(状态数²) 最坏，接触状态数很小），不改变数值累加或文件写出格式。
- 索引与计数保持 64 位整数、实数 double、字节数 `size_t`；新增测试仅使用标准库与既有测试框架，无第三方依赖。

## 阶段104 数值库与实现登记

- 未引入任何新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库。解析修改仅涉及既有输入状态机（延迟截面队列复用、二维厚度可选分支、`*FREQUENCY` 数据行原始逗号字段扫描），无新增数值算法或持久动态数组。
- 测试/脚本：`tests/compare_solid_examples.py` 新增 forces 块解析、特征值表比较与 FRD 直接节点比较均仅使用 Python 标准库（`math`/`sys`/`pathlib`）；`tests/run_official_solids.sh` 仅在既有循环追加 12 个算例；新增 `tests/core/test_core_stage104.c`（86 行）仅使用既有测试框架与标准库。索引/计数保持 64 位整数、实数 double、字节数 `size_t`。

## 阶段105 二维 NLGEOM 接触数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`sqrt`/`fabs`/`isfinite`/`malloc`/`free`/`memcpy` 等）。接触几何仍用 2/3 节点线边 Gauss 积分和 1D Newton 投影；二维 NLGEOM 切线在 `src/contact/contact.c` 用中心差分数值微分（每个从节点对每个局部 x/y 自由度做 ± 扰动评估，最多 `2*2*4=16` 次额外接触律评估），计算量随从节点局部节点数线性增加，不新增线性求解器或迭代算法。
- 内存与所有权：`CcxContactWorkspace` 新增 `double *u_scratch` 位移暂存数组，按 `model->node_count*6` 在首次需要二维 NLGEOM 接触切线时惰性分配，在 `ccx_contact_workspace_free` 释放；扰动评估恢复基准位移与试验状态；`slave_areas` 在 `contact_compute_slave_areas_internal` 中复用/清零并按当前构型刷新，无额外持久数组；索引和计数使用 64 位整数、实数 double、字节数 `size_t`。
- 测试：新增 `tests/contact/test_contact_2d_nlgeom.c`（370 行）仅使用既有接触测试框架与 C 标准库，无第三方依赖；未修改官方比较脚本或新增第三方依赖。

## 阶段106 二维接触与材料非线性组合数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`fabs`/`fmin`/`isfinite`/`sqrt`/`pow`/`log`/`snprintf` 等）。实现仅调整 `src/analysis/nlgeom.c` 的二维接触/材料非线性入口校验与 `nlgeom_solid.c` 文档注释，沿用既有二维材料更新、接触律、装配、历史提交/回滚、稀疏/稠密求解与输出路径，未新增数值算法或持久动态数组。
- 测试：新增 `tests/contact/test_contact_2d_material.c`（340 行）仅使用既有接触测试框架（含 `run_contact_case`、`expect_analysis_error`、`dat_contact_lookup`、`frd_contact_row`、`ccx_output_write_results`）与 C 标准库，无第三方依赖；索引/计数保持 64 位整数、实数 double、字节数 `size_t`；未修改官方比较脚本或新增第三方依赖。

## 阶段107 静力能量输出数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`fabs`/`isfinite`/`calloc`/`free`/`memset` 等）。新增 `src/analysis/analysis_energy.c`（101 行）与内部头 `src/analysis/static_energy.h`（20 行）只含标量能量密度计算、类别判定与壳积分点厚度权重循环（逐积分点调用既有 `ccx_shell_thickness_at`），无新增数值算法、矩阵求解器或动态库。
- 内存与所有权：`CcxStaticResult` 新增 `nodal_energy_density`，在 `analysis_static.c`、`ccx_analysis_evaluate_linear_results`、`nl_prepare_result` 中按 `node_count` 分配并由 `ccx_static_result_free` 释放；能量/体积/节点能量均写入既有 `element_energy_density`/`element_internal_energy`/`element_volume`/新增节点数组，不新增持久工作数组，线性与非线性结果收集继续使用栈上固定积分点/节点暂存数组。索引与计数使用 64 位整数、实数 double、字节数 `size_t`。
- 测试：新增 `tests/core/test_core_stage107.c`（155 行）与 `tests/structures/test_structures_stage107.c`（224 行）仅使用既有测试框架与 C 标准库，无第三方依赖；官方脚本与既有比较容差未修改。


## 阶段108 预紧截面数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`sqrt`/`fabs`/`isfinite`/`calloc`/`malloc`/`realloc`/`free`/`memset`/`snprintf` 等）。预紧面法向/测度使用既有实体面高斯规则 `ccx_solid_face_rule`/`ccx_solid_face_shape` 与本地 2/3 节点线形函数/1D 高斯点（1/2/3 点），无新数值库算法。
- 预紧依赖方程块求解：新增 `src/analysis/analysis_pretension_mpc.c`（220 行）实现 `analysis_resolve_dependency_system_general`，对模型依赖方程构造 `n x 2n` 增广矩阵（按行最大系数归一化）作带部分主元选取的 Gauss-Jordan 消元求逆，计算依赖自由度相对自由方程与固定指定值的常数偏移及展开系数；时间复杂度 O(n³)、内存 O(n²)，n 为模型 MPI 方程数（本阶段预紧截面规模下较小）；非预紧模型保持原递归消元与既有非零+MPC 拒绝规则。新增 `analysis_expansion_add` 跨文件辅助在 `analysis_internal.h` 声明，无重复符号。
- 内存与所有权：`CcxPretensionSection` 的 `copy_original`/`copy_nodes` 数组由模型拥有并在 `ccx_model_free` 释放；新增 `CcxStaticResult.internal_forces` 在 `analysis_static.c` 分配并由 `ccx_static_result_free` 释放；温度同步复用既有节点初始温度与 `CcxAnalysisSpec.temperatures` 数组；求解新增 `constant` 数组按 `6*node_count` 分配释放；索引/计数 64 位整数、实数 double、字节数 `size_t`。
- 测试/脚本：新增 `tests/core/test_core_pretension.c`（225 行）、`tests/structures/test_structures_pretension.c`（225 行）与 `tests/compare_pretension_examples.py`（184 行）均仅使用既有测试框架/Python 标准库；官方脚本仅新增独立 pret 循环，未修改既有比较容差。

## 阶段109 梁预紧与多节点打印数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`sqrt`/`fabs`/`isfinite`/`malloc`/`realloc`/`free`/`memcpy`/`memset`/`snprintf` 等）。梁预紧复用阶段108 `analysis_resolve_dependency_system_general` 的整体依赖块 Gauss-Jordan 消元，无新增矩阵求解器或迭代算法；圆整/归一化与依赖分量排序为固定 3 分量 O(1) 操作。
- 内存与所有权：`CcxPretensionSection` 新增梁预紧元数据字段（无额外动态数组），梁预紧 `copy_original`/`copy_nodes` 保持 NULL；`CcxAnalysisSpec` 新增 `node_print_requests` 动态数组与容量字段，由 `ccx_analysis_spec_add_node_print_request` 按需扩容，`ccx_analysis_spec_free` 释放，第二分析步复位计数；`CcxElement.removed` 为标量标志。索引/计数 64 位整数、实数 double、字节数 `size_t` 保持。
- 测试/脚本：新增 `tests/core/test_core_pretension_beam.c`（207 行）、`tests/structures/test_structures_pretension_beam.c`（204 行），扩展 `tests/compare_pretension_examples.py`（284 行，Python 标准库），均无第三方依赖；官方脚本仅将 `pret3` 加入既有 pret 循环，未修改既有比较容差。

## 阶段110 局部方向运动耦合数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`sqrt`/`fabs`/`isfinite`/`memset`/`snprintf` 等）。新实现只含方向基向量归一化/叉积、1～3 阶局部行矩阵列主元选择、2x2/3x3 行列式与伴随矩阵（`coupling_cofactor3` 与显式闭式公式），全部为固定维数 O(1) 运算，无新增矩阵求解器或迭代算法；线性静力非零指定位移复用既有依赖自由度展开、常数偏移 RHS 与位移重构，无新增数值库调用。
- 内存与所有权：新增函数只在栈上使用固定 3x3/9 项局部数组，方程项由既有 `ccx_model_add_equation` 分配并由模型释放，不新增模型动态数组或公共结构体字段；索引/计数保持 64 位整数与 `size_t`，实数保持 double。
- 测试/脚本：新增 `tests/core/test_core_stage110.c`（222 行）、`tests/structures/test_structures_stage110.c`（408 行），扩展 `tests/compare_coupling_examples.py`（185 行，仅 Python 标准库）并在 `tests/run_official_structures.sh` 追加 `coupling3`/`cyl`；无第三方依赖，既有比较容差未修改。

## 阶段111 三维实体面面接触数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`sqrt`/`fabs`/`isfinite`/`malloc`/`realloc`/`free`/`calloc`/`memset`/`snprintf` 等）。新增 `src/contact/contact_surface.c`（749 行）仅使用固定 7 点三角形 Gauss 常数数组、三维向量点积/叉积、形函数插值、最近投影（复用 `contact_project_surface`）、法向压力规律（复用 `contact_normal_law_values`）与 Coulomb 摩擦标量/3x3 局部切线运算，无新矩阵求解器或迭代算法；接触方程仍由既有全局 Newton/线搜索/回退与 SPOOLES/ARPACK 求解。
- 内存与所有权：`CcxContactPairCache` 新增 `surface_to_surface`/`patches`/`patch_count`，积分片数组由 `contact_surface.c` 用 `realloc` 增长、在 `ccx_contact_workspace_free` 释放；`CcxContactStatus` 新增积分片标量与 8 节点/8 权重固定数组由既有结果结构 calloc/free 管理；`CcxContactPair` 新增 ADJUST 标量/节点集名称（定长）；索引/计数 64 位整数、实数 double、字节数 `size_t`。
- 输出与脚本：`tests/compare_contact_examples.py`（Python 标准库）新增数值块解析与面面官方比较；测试仅使用既有 C 测试框架与标准库，无第三方依赖。

## 阶段112 二维面面接触数值库与实现约定

- 未新增外部数值库依赖：构建仍仅使用 SPOOLES 与 ARPACK（`-lgfortran -lpthread -lm`）；二维线边一维 Gauss 点和权重为内置常量，二维形函数/导数复用 `contact_geometry.c` 的 `contact_face_shape(line=1)` 封装 `contact_surface_line_shape`；主面投影复用现有线边 Newton 最近点迭代。
- 二维面面接触积分片面积由 `weight_factor * dl/dr * 厚度或2*pi*r` 解析计算（平面厚度来自 `CcxSection.area` 或 `nodal_thickness` 形函数插值，轴对称半径由形函数插值当前/参考坐标）；接触律与能量复用 `contact_normal_law_values`/`contact_normal_energy_density`；非线性求解仍用既有全局 SPOOLES 稀疏/稠密路径、线搜索、增量回退与历史提交/回滚。
- 二维面面切向采用与 3D 面面相同的材料+摩擦解析切线（对称化按既有 `symmetric_tangent`），未使用新的数值微分；既有二维节点面 NLGEOM 数值一致切线路径不变；二维线边 Gauss 规则与 `contact_2d_edge_integrate` 一致（2节点2点、3节点3点）。
- 输出/验证脚本未引入新 Python 依赖，`compare_contact_examples.py` 逻辑与容差未变更；仅 `run_official_structures.sh` 增加 `plate` 调用。

## 阶段113 二维几何非线性热弹性数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`sqrt`/`fabs`/`isfinite`/`atan`/`log`/`memcpy`/`memset`/`snprintf` 等）。新增二维热弹性机械应变仅使用 `W=F-H` 的 3x3 矩阵乘法、平面应力解析缩聚（`sqrt(1+2E_m,zz)`）与既有积分点材料温度插值，无新矩阵求解器或迭代算法；接触收敛改进仅为增量首残差标量尺度，不改变线性求解器。
- 内存与所有权：未新增动态数组或公共结构体字段；热弹性机械应变/热应变均为积分点栈上固定 6/9 分量数组；接触面面积分片与既有接触工作区所有权不变；索引/计数保持 64 位整数、实数 double、字节数 `size_t`。
- 测试/脚本：新增 `tests/nlgeom/test_nlgeom_2d_thermal.c`（391 行）与 `tests/contact/test_contact_2d_thermal.c`（142 行），仅使用既有测试框架与标准库；`tests/compare_contact_examples.py` 新增 `CASE_TOLERANCES` 字典覆盖仅用于 `ring1`（位移 rel `5e-4`、应力 rel `5e-3`/abs `0.2`/显著阈值 `1.0`），既有默认容差与比较算法不变；`run_official_structures.sh` 仅将 `ring1`/`ring2` 加入面面接触循环，无第三方依赖。

## 阶段114 组合黏塑性数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`sqrt`/`pow`/`fabs`/`isfinite`/`fmax`/`fmin`/`memset`/`snprintf` 等）。新增 `src/materials/material_viscoplastic.c`（510 行）仅含弹性试探、偏量/等效应力计算、残差函数求值、140 次二分标量求根（含区间按需扩展）、径向流动更新和 6 分量中心差分切线，无新增矩阵求解器或迭代算法；`*VISCO,CETOL` 复用既有全局 Newton/线搜索/回退和增量循环，指标为标量最大值扫描。
- 内存与所有权：未新增动态工作数组；`CcxAnalysisSpec` 新增 `has_visco`、`visco_cetol` 与定长 `visco_solver[CCX_NAME_MAX]` 字段；材料历史沿用既有 `CcxMaterialHistory` 字段（组合黏塑性镜像写入 `creep_strain`/`equivalent_creep_strain`，`plastic_strain_rate` 记录等效流动率），试验/提交历史数组仍由既有工作区分配释放；索引/计数 64 位整数、实数 double、字节数 `size_t`。
- 测试/脚本：新增 `tests/core/test_core_stage114.c`、`tests/material/test_material_stage114.c`、`tests/nlgeom/test_nlgeom_stage114.c` 与 `tests/compare_visco_examples.py`（Python 标准库），仅使用既有测试框架和标准库，无第三方依赖；既有比较脚本与容差未修改。

## 阶段115 C3D8I 数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库（`sqrt`/`fabs`/`isfinite`/`fmax`/`fmin`/`memset`/`snprintf`/`strtol`/`atoi` 等）。C3D8I 复用既有 8 点高斯积分、`invert_3x3` 雅可比逆、实体刚度/质量/载荷/结果外推/静力/模态/屈曲/总拉格朗日非线性装配与求解器；大变形 Green 应变改用位移梯度 `H` 显式公式避免 `F^T F-I` 数值抵消，中心雅可比逆用于气泡导数变换。
- 内存与所有权：`CcxNode` 新增 `internal` 标记，内部节点由 `ccx_model_expand_incompatible_nodes` 在输入解析末追加到模型节点数组（节点数组由模型统一 realloc/free，内部节点不加入任何集合）；`CcxNlWorkspace` 新增 `has_c3d8i`；`ccx_model_output_node_count`/`ccx_model_has_c3d8i` 为只读查询；`CcxEigenResult.mode_results` 每阶模态结果新增反力/内力数组由既有 `ccx_static_result_free` 释放，`ccx_analysis_evaluate_linear_results` 同时填充反力/内力数组；索引/计数 64 位整数、实数 double、字节数 `size_t`。
- 测试/脚本：新增 4 个测试源 `tests/core/test_core_stage115.c`、`tests/solids/test_solids_stage115.c`、`tests/eigen/test_eigen_stage115.c`、`tests/nlgeom/test_nlgeom_stage115.c`；新增/修改 Python 比较仅使用标准库（`compare_stage4_examples.py` 增加 `dloadlinIf` 分支、`compare_solid_examples.py` 增加 `dloadlinI` forces/total force/应力比较），无第三方依赖，既有容差与比较算法未改。

## 阶段116 三维接触从节点面积数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只用 SPOOLES、ARPACK 与 C 标准库（新增使用 `qsort`/`realloc`/`free`/`memset`、`sqrt`/`fabs`/`isfinite`），无新迭代求解器或矩阵分解。`src/contact/contact_area.c`（448 行）用动态面记录数组收集三维实体单元面，按排序角节点键 `qsort` 后按出现次数奇偶消去内部共享面，使用既有面形函数/Gauss 积分（`contact_face_area_geometry`）与 `contact_surface_face_shape` 计算面和局部 Jacobian；实数 double、索引/计数 64 位整数、字节数 `size_t`。
- 面积缓存与更新：`CcxContactPairCache.slave_areas` 仍由接触工作区拥有；三维小应变在工作区构建时一次计算参考面积，三维 NLGEOM 在每次装配经 `contact_refresh_slave_areas` 重新计算（与既有二维刷新共用入口，面面接触跳过）；主面回退在 `contact_evaluate_node_law` 中按当前投影点计算并仅写入试验/提交接触状态与局部力/切线/能量，不新增全局矩阵；试验状态回滚继续使用既有状态数组。
- 测试/脚本：新增 `tests/contact/test_contact_stage116.c`；`tests/compare_contact_examples.py` 新增 forces 块解析与比较（仅 Python 标准库），无第三方依赖，既有位移/应力容差不变；`tests/run_official_structures.sh` 加入 contact1/contact3/contact6。

## 阶段117 NLGEOM 预载扰动频率/模态动力数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只用 SPOOLES、ARPACK 与 C 标准库（`memset`/`memcpy`/`snprintf`、`sqrt`/`fabs`/`isfinite` 等）。新增 `src/analysis/analysis_eigen_preload.c`（136 行）复用既有 NLGEOM 单元缓存与 `nl_element_internal` 计算预载切线，不新增求解器或迭代算法；特征值与模态动力仍全部经既有 ARPACK/SPOOLES 和模态叠加路径。
- 内存与所有权：新增切线辅助使用固定长度栈上 `local_u/local_f/local_k/local_change/local_total` 数组（最大 `CCX_MAX_ELEMENT_DOFS=60`），仅缓存 `local_stiffness` 按需分配并在返回前释放；`CcxAnalysisSpec` 新增 `frequency_perturbation`/`previous_frequency_perturbation`/`preload_nlgeom`/预载静态控制与 `preload_step_max_increments` 定长字段，不新增动态所有权；索引/计数保持 64 位整数、实数 double、字节数 `size_t`。
- 测试/脚本：新增 3 个测试源（`tests/core/test_core_stage117.c`、`tests/eigen/test_eigen_stage117.c`、`tests/dynamics/test_dynamics_stage117.c`），修改的两个 Python 比较脚本仅扩展现有分支（`compare_modal_dynamic_examples.py` 增加 `beamdynamic2` 预载分支，`compare_stage4_examples.py` 增加 `spring3` 分支），使用标准库，无第三方依赖，既有比较算法与容差未改。

## 阶段118 二维/轴对称绑定数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只用 SPOOLES、ARPACK 与 C 标准库（`sqrt`/`fabs`/`isfinite`/`memset`/`calloc`/`free`/`snprintf` 等）。二维绑定复用既有接触投影与二维线边形函数、既有绑定罚函数装配（仅将分量循环限制为 x/y 两个平动自由度）；二维 TIED 接触对复用既有 `contact_build_tie_cache`；无新矩阵求解器或迭代算法。
- 内存与所有权：`CcxTieCache` 新增 `dimension2`/`axisymmetric` 标量标志，锚点数组仍由绑定缓存拥有并在工作区释放；`contact_build_tie_cache` 现在检查从/主面维数与平面/轴对称一致性后填充缓存，不新增动态数组类型；索引/计数仍为 64 位整数、实数 double、字节数 `size_t`。无自由外载指定位移模型的力尺度下限扩展到仅有绑定的工作区（`tie_count>0`），不改变求解器接口。
- 测试/脚本：新增 `tests/contact/test_contact_2d_tie.c`（252 行，仅标准库与既有测试框架），未修改 Python 比较脚本、官方运行脚本或既有容差；无第三方依赖。

## 阶段119 预紧组合与边界空字段数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只用 SPOOLES、ARPACK 与 C 标准库（`malloc`/`calloc`/`realloc`/`free`/`memset`/`memcpy`/`snprintf`/`strchr`/`isspace`/`fabs`/`isfinite` 等）。非线性预紧通用依赖块消元沿用线性预紧的整体 Gauss-Jordan 算法（行归一化、列主元、增广逆矩阵），新增固定自由度系数列表用于每次装配重构常数偏移；接触/绑定装配继续复用既有小应变非线性静力切线/残差投影，无新迭代求解器或外部依赖。
- 内存与所有权：`NlDofExpansion` 新增 `fixed_terms/fixed_count/fixed_capacity` 由工作区统一释放；`*CONTACT PRINT` 节点集字段 `contact_print_nset` 为定长 `CCX_NAME_MAX` 字符数组，随 `CcxAnalysisSpec`/预载快照/模态步结构复制与复位，不新增动态所有权；索引/计数保持 64 位整数、实数 double、字节数 `size_t`。
- 测试/脚本：新增 `tests/core/test_core_stage119.c`（150 行）与 `tests/contact/test_contact_stage119.c`（245 行），仅标准库与既有测试框架；未修改 Python 比较脚本、官方运行脚本或既有容差；无第三方依赖。

## 阶段120 动力多块与过滤 FRD 数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只用 SPOOLES、ARPACK 与 C 标准库（新增使用 `qsort`、`malloc`/`calloc`/`realloc`/`free`、`fabs`/`snprintf`/`memcpy`/`memset`）。多 TIMEPOINTS 合并使用 `qsort` 升序排序去重，节点过滤使用 `calloc` 掩码；FRD 节点外推能量复用既有线性结果外推路径，未新增求解器或迭代算法。
- 内存与所有权：`CcxAnalysisSpec`/`CcxModalDynamicStep`/`CcxPreloadPrintSpec` 新增的节点打印请求数组由分析请求拥有，预载和前一模态动力步在打开下一分析步时 `malloc+memcpy` 深拷贝，`ccx_analysis_spec_free` 释放，快照失败路径释放已分配数组；`el_file_nset` 为定长 `CCX_NAME_MAX` 字段随结构复制复位；新 `CcxFrdNodeSelection` 掩码在每次 FRD 输出构建并按返回路径释放；索引/计数保持 64 位整数、实数 double、字节数 `size_t`。多 TIMEPOINTS 合并当前单次最多接受 64 个引用集合，超出明确报错。
- 测试/脚本：新增 `tests/core/test_core_stage120.c`（198 行）、`tests/dynamics/test_dynamics_stage120.c`（330 行）及 `tests/compare_stage120_dynamics.py`（239 行，仅 Python 标准库），无第三方依赖；既有比较脚本算法与容差未改。

## 阶段121 模态动力阻尼器数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只用 SPOOLES、ARPACK 与 C 标准库（新增使用 `malloc`/`calloc`/`free`、`memset`、`sqrt`/`fabs`/`ldexp`/`isfinite`/`fmax` 等）。新增 `src/analysis/analysis_modal_dashpot.c`（464 行）实现连接阻尼器模态投影、常/线性输入增广状态矩阵指数（缩放平方 24 项泰勒级数，含 2N+2 阶稠密矩阵乘与平方）及加速度回代，无外部数值库、无新迭代求解器或并行。
- 内存与所有权：`ccx_modal_dashpot_matrix` 接收调用者分配的 `mode_count^2` 投影矩阵并清零累加；耦合积分每次增量临时分配 `(2N+2)^2` 状态/指数矩阵、状态向量与 `N^2` 对角阻尼矩阵，并在全部返回路径释放；`CcxModalLoopContext` 新增只读 `c_modal` 指针与 `has_c_modal` 标志，分析步工作数组由 `modal_run_step` 分配并在清理路径释放；索引/计数 64 位整数、实数 double、字节数 `size_t`，尺寸溢出与非有限矩阵/结果明确报错。
- 测试/脚本：新增 `tests/core/test_core_stage121.c`（95 行）与 `tests/dynamics/test_dynamics_stage121.c`（406 行），仅使用标准库与既有测试框架；未修改 Python 比较脚本、官方运行脚本或既有容差；无第三方依赖。

## 阶段122 隐式动力数值实现登记

- 新增 `ccx_solid_mass_implicit`（C3D20R 27 点、C3D4 4 点、C3D8R/二维减缩完全积分）与 `ccx_solid_stiffness_implicit`（对应完全积分刚度，不含减缩沙漏），由 `dyn_element_local_matrices` 的 `implicit_solid_mass`/`full_solid_stiffness` 选项接入。普通 `ccx_solid_mass`/`ccx_solid_stiffness` 调用路径与结果不变。
- `CcxDynamicSystem` 新增 `initial_stiffness` 条目数组与 `implicit_solid_mass` 标志；隐式动力初始加速度组合 `M + scal1*K_full`（`scal1=beta*(dt_in/10)^2*(1+alpha)`）后经既有 SPOOLES 对称稀疏求解器求解，仍只使用 SPOOLES（特征值路径 ARPACK 未改）；C 标准库与 double 索引/计数字段保持，未引入线程/OpenMP/pthread 或其他外部数值库。
- `DIRECT=NO` 步长增长为标量时间步控制，无额外矩阵分解；`DIRECT`/`DIRECT=YES` 固定步长路径与显式中心差分路径保持原实现。

## 阶段123 节点局部坐标变换数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只用 SPOOLES、ARPACK 与 C 标准库（新增使用 `sqrt`、`fabs`、`isfinite`、`snprintf`、`malloc/realloc/free` 等）。新增 `src/model/model_transform.c`（389 行，变换定义/校验/局部基与向量旋转）、`src/input/input_transform.c`（113 行，`*TRANSFORM` 解析）、`src/analysis/analysis_transform.c`（327 行，`T^T K T` 块旋转与兼容性/活动自由度校验）；线性静力继续经既有 SPOOLES 求解，频率/屈曲经既有 ARPACK，无新求解器或迭代算法。
- 内存与所有权：模型新增 `CcxTransform *transforms` 数组由 `ccx_model_free` 释放，节点新增 `transform_index`（缺省 -1）；输入解析缓冲区为解析器定长字段；单元矩阵旋转使用栈上 20×9/6 小数组，不新增动态矩阵；索引/计数为 64 位整数、实数 double、字节数 `size_t`。
- 测试/脚本：新增 `tests/core/test_core_stage123.c`（156 行）与 `tests/solids/test_solids_stage123.c`（276 行），仅使用标准库与既有测试框架；修改 `tests/compare_solid_examples.py` 仅增加局部行尾 `L` 标记忽略与 `beamprot` forces 分支，无第三方依赖，既有容差未改。

## 阶段124 复合壳逐层结果数值与内存登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库（`calloc/free`、`memset`、`sqrt/fabs/isfinite/snprintf` 等）。`ccx_shell_result_point_count` 与 `shell_composite_integration_results` 仅做固定规模（≤9 面内×2×100 层）小数组运算，无新求解器或矩阵分解；DAT/FRD 输出复用既有文件与格式化路径。
- 内存与所有权：`CcxStaticResult` 新增的局部结果/层元数据数组仅在模型含复合壳截面时分配（`ccx_model_has_composite_shell_section`），按总积分点数 `alloc_ip` 分配并由 `ccx_static_result_free` 统一释放；`analysis_collect_linear_results` 在复合壳单点多于 27 时按需分配临时 `shell_point_heap`/`shell_weight_heap` 并在所有返回路径释放；索引/计数使用既有 64 位/`size_t` 约定，实数 double。新增测试仅用标准库与既有断言框架；未修改官方脚本/容差。

## 阶段125 S6 壳积分修复数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库。新增静态 6 点三角积分表 `shell_tri6_points`（6 个 double 自然坐标/权重）与钻孔基函数装配，S6 刚度和质量继续使用既有栈上小矩阵（最大 120×120 元素矩阵数组）和既有 SPOOLES/ARPACK 求解路径，无新迭代器或矩阵分解。
- 索引/计数保持 64 位整数、实数 double、字节数 `size_t`；新增测试文件仅使用标准库与既有测试框架（含测试内局部 Jacobi 特征值统计用于秩/正定性断言），未修改 Python 比较脚本、官方运行脚本或既有容差。

## 阶段126 各向异性塑性数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库。新增 `src/materials/material_anisotropic_plastic.c` 仅使用固定 5x5 Cholesky 分解、标量二分/倍增定界、6x6 矩阵乘加与 `sqrt/fabs/fmax/isfinite` 等标准库函数；无新通用求解器或迭代线性求解器。
- 内存与所有权：`CcxStaticResult` 新增 `element_state_variables`（20×总积分点数）与 `nodal_state_variables`（20×节点数），仅在请求 `*EL FILE,SDV` 时由非线性结果准备阶段分配并由 `ccx_static_result_free` 释放；测试中无动态大矩阵；索引/计数 64 位整数、实数 double、字节数 `size_t`。新增测试/脚本仅用标准库与既有测试框架，未引入第三方依赖。

## 阶段127 各向异性蠕变数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库。`src/materials/material_anisotropic_plastic.c` 扩展沿用固定 5x5 Cholesky 分解、标量倍增定界二分、`pow/sqrt/fabs/fmax/isfinite` 等标准库函数，无新通用求解器或迭代线性求解器。
- 内存与所有权：蠕变历史复用 `CcxMaterialHistory` 现有字段，不新增动态数组；时间积分/结果提交路径的 `CcxNlWorkspace`、`CcxStaticResult` 分配保持不变；索引/计数保持 64 位整数、实数 double、字节数 `size_t`。新增测试与 Python 比较脚本仅用标准库与既有测试框架，未引入第三方依赖。

## 阶段128 接触/绑定频率线性化数值实现登记

- 新增 `src/analysis/analysis_eigen_contact.c`（562 行）复用既有接触工作区、接触切线装配回调与拟线性 NL 单元缓存，在特征值装配稀疏数组上按 `free_index`/`CcxDofExpansion` 投影接触/绑定切线，绑定罚刚度尺度按零位移 `max diag(K_elem)` 估算；未引入新外部数值库、线程或 OpenMP/pthread，仍仅使用 SPOOLES、ARPACK 与 C 标准库。
- 内存与所有权：`CcxEigenResult` 新增可选 `prior_frequency` 指针（三步序列第一步频率结果，`ccx_eigen_result_free` 递归释放）；`CcxAnalysisSpec` 新增 `initial_frequency_constraints` 约束快照（`ccx_model_copy_constraints`/`ccx_model_free_constraint_snapshot` 管理）与线搜索参数数组；接触工作区新增 `tied_patch`/`use_committed_stick_state` 标志；索引和计数 64 位、实数 double、字节数 `size_t`；Python 比较脚本仅用标准库。

## 阶段129 梁截面力数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库。`ccx_beam_section_forces` 复用既有梁刚度矩阵乘位移、梁局部轴旋转与截面偏移逆变换，无新增通用求解器；线性结果收集沿用既有 Gauss/节点平均流程。
- 内存与所有权：`CcxStaticResult` 新增可选 `nodal_section_forces`（6×节点数，仅请求 `SECTION FORCES+S` 时由 `analysis_collect_linear_results` 分配，节点聚合使用临时 `section_weights` 并在函数末尾释放，结果由 `ccx_static_result_free` 释放）；索引/计数保持 64 位整数、实数 double、字节数 `size_t`；新增 Python 比较脚本仅用标准库。

## 阶段130 接触阻尼与隐式动力接触数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍只使用 SPOOLES、ARPACK 与 C 标准库。`src/analysis/dynamics_contact.c` 复用既有接触工作区 `ccx_contact_workspace_build`/`ccx_contact_assemble`/`ccx_contact_project_point` 的矩阵与状态结果，通过新增 `dyn_assemble_entry` 和既有 `dyn_dof_terms`/`dyn_append_entry` 将接触刚度与阻尼条目按 `free_index`/`expansions` 展开到自由方程稀疏条目数组，再沿用既有 `dyn_combine_entries` 与 SPOOLES 隐式时间积分；无新求解器或迭代器。
- 内存与所有权：`CcxSurfaceInteraction` 仅新增 3 个标量字段；`dynamics_contact.c` 临时分配零位移向量并在返回前释放，接触工作区由既有释放函数管理；索引/计数保持 64 位整数、实数 double、字节数 `size_t`；新增 Python 比较脚本仅用标准库，未引入第三方依赖。

## 阶段131 接触对模型变更数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库。模型变更仅通过新增 `ccx_analysis_spec_append_contact_change`/`ccx_analysis_spec_clear_contact_changes` 动态增长/复位记录数组，并在 `ccx_eigen_assemble_contact_tangent` 中调用 `ccx_contact_workspace_set_pair_disabled` 设置既有接触工作区禁用标志，复用既有接触切线装配与稀疏条目投影；无新求解器、迭代器或外部依赖。
- 内存与所有权：`CcxAnalysisSpec` 新增接触对变更数组（容量动态翻倍、`ccx_analysis_spec_free` 释放并清零）；接触工作区接触对/绑定缓存新增标量禁用标志与绑定缓存索引，仍由既有 `ccx_contact_workspace_free` 管理；索引/计数保持 64 位整数、实数 double、字节数 `size_t`；新增 Python 逻辑仅复用既有比较脚本标准库。

## 阶段132 GAPUNI 数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库。新增 `src/analysis/nlgeom_gap.c`（117 行）仅使用 `atan`/`fabs`/`isfinite` 与既有 NLGEOM 装配/稀疏求解框架，提供解析一致切线而非数值差分；新增 `src/model/model_gap.c`（103 行）与 `src/input/input_gap.c`（96 行）仅做参数/集合校验与字段解析，复用 `ccx_parse_double` 与既有逗号空字段切分；无新通用求解器或迭代线性求解器。
- 内存与所有权：`CcxElement` 仅增加标量/3 分量字段，不新增动态数组；`CcxNlElementCache` 复用既有局部数组与自由度映射；索引/计数保持 64 位整数、实数 double、字节数 `size_t`；新增 Python 仅扩展既有比较脚本标准库逻辑。

## 阶段133 Mohr-Coulomb 数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库（`math.h`）。新增 `src/materials/material_mohr_coulomb.c`（1062 行）仅使用循环 Jacobi 3x3 特征分解、主应力空间解析返回映射/解析一致切线及 `sqrt/sin/atan2` 等标准数学函数，无通用数值求解器依赖；求解器增量控制复用既有 NLGEOM 装配/稀疏求解框架。
- 内存与所有权：`CcxMaterial` 新增 `mohr_points` 动态数组由 `ccx_model_free` 释放；`CcxMaterialHistory` 新增标量字段 `mohr_previous_equivalent_plastic_strain`（零初始化，增加每积分点 8 字节）；索引/计数保持 64 位整数、实数 double、字节数 `size_t`；`tests/compare_solid_examples.py` 仅复用既有标准库解析逻辑。

## 阶段134 两步线性静力数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库。新增 `src/input/input_change_section.c`（171 行）仅做选项/集合/材料校验与请求追加，复用既有解析与模型查找接口；`src/analysis/analysis.c` 的两步求解复用既有 `ccx_analyze_static` 两次调用（第一步快照模型浅副本、第二步带材料修改的模型副本），无新求解器或迭代器；`src/output/output.c` 的两步输出复用既有 DAT/FRD 写出函数并新增 FRD 块/STA 两步辅助函数。
- 内存与所有权：`CcxAnalysisSpec` 新增 `solid_section_changes` 动态数组由 `ccx_analysis_spec_free` 释放；`CcxPreloadPrintSpec` 仅扩展标量与定长字符串字段（多个 `*NODE PRINT` 请求仍沿用原有深拷贝）；第二静力步模型副本的 `elements`/`sections` 临时数组求解后释放，复制截面时清空 `layers` 所有权避免重复释放，原模型保持拥有全部原始内存；索引/计数保持 64 位整数、实数 double、字节数 `size_t`；新增 Python 比较脚本仅使用标准库。

## 阶段135 NEWTON 引力体力数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库（`math.h`）。新增 `src/analysis/dynamics_newton.c`（430 行）仅使用 `sqrt/isfinite/fabs`、既有实体几何形函数积分 `ccx_solid_volume_centroid`/`ccx_solid_body_load` 和既有稀疏动力学装配/求解框架；新增 `src/input/input_physical.c`（116 行）只做选项规范化与数值/位置校验，复用 `ccx_parse_double`；`src/elements/solid_geometry.c` 的体积/质心函数复用 `solid_load_quadrature` 与 `solid_integration_measure`，无新求解器、迭代器或数值库。
- 内存与所有权：`CcxModel` 仅新增标量字段 `newton_gravity_defined`/`newton_gravity`，无需额外释放；`CcxParserState` 新增两个标量 `dload_amplitude_given`/`dload_load_case_given`；`CcxNewtonCache`/`CcxNewtonBody` 动态数组在每次载荷求值后由 `dyn_newton_cache_free` 释放，隐式动力工作数组（`u_eval`/`global_u`/`newton_ref`/`newton_cur`）随 `dyn_run_implicit` 清理，快照残差临时数组随 `dyn_store_snapshot` 清理；索引/计数保持 64 位整数、实数 double、字节数 `size_t`。

## 阶段136 NLGEOM 有限转动刚性体数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库（`math.h` 的 `sin/cos/sqrt/fabs/isfinite`）。`nl_rigid_rotation_derivative` 在 `nlgeom_kinematics.c` 中仅用标量三角函数与小转角泰勒展开计算 3x3 转动矩阵及 3x3x3 导数；`nl_rigid_update_dependents`、结果广义力投影和 `ccx_analysis_validate_rigid_nlgeom` 仅使用既有 NLGEOM 装配/展开/稀疏求解框架与模型遍历，无新求解器、迭代器或外部依赖；新增比较逻辑仅在 `tests/compare_solid_examples.py` 复用既有标准库解析函数。
- 内存与所有权：`CcxNlWorkspace` 仅新增标量标志 `has_rigid_body`，不新增动态数组；从节点展开系数每次复用 `NlDofExpansion.terms` 并由既有 `nl_expansion_add` 按需扩容、由 `nl_workspace_free` 释放；其余生产代码未新增堆分配；索引/计数保持 64 位整数、实数 double、字节数 `size_t`。

## 阶段137 初始塑性应变数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库（`math.h` 的 `isfinite`）。新增 `src/model/model_initial_strain.c`（251 行）实现模型记录动态数组按需 realloc、覆盖/查询/稠密提取与剪应变换算；`src/input/input_initial_strain.c`（197 行）仅做选项/字段/数值/位置校验与请求追加；`src/elements/solid_loads.c` 新增特征应变等效节点载荷复用既有形函数、`solid_integration_measure`、`solid_material_matrix`、`build_b_matrix`，`src/elements/solid_results.c` 复用既有积分点结果路径增加机械应变扣除，无新求解器或迭代器；比较脚本 `tests/compare_initial_strain_examples.py`（130 行）仅使用 Python 标准库。
- 内存与所有权：`CcxModel.initial_plastic_strains` 动态数组由 `ccx_model_free` 释放；`CcxAnalysisSpec.initial_strain_increases` 动态数组由 `ccx_analysis_spec_free` 释放；两步第二静力步模型副本深拷贝初始应变记录、按增量累加后由 `ccx_analyze_static_two_step` 释放临时数组，不共享/不重复释放原模型与第一步数据；索引/计数 64 位整数、实数 double、字节数 `size_t`，测试临时文件均在 `build/` 或工作目录由清理步骤移除。

## 阶段138 稳态热传导数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库（`math.h` 的 `sqrt/isfinite/fabs`）。新增 `src/analysis/heat.c`（1095 行）复用 SPOOLES 对称稀疏求解 `ccx_solver_spooles_solve`、既有实体几何/形函数/积分规则 `ccx_solid_quadrature`/`ccx_solid_shape_evaluate`、面形函数/高斯规则 `ccx_solid_face_shape`/`ccx_solid_face_rule` 与面节点映射 `ccx_model_element_face_nodes`，自行装配导热稀疏条目与自由温度方程；新增 `src/input/input_heat.c`（701 行）仅做关键字/选项/字段/集合/表面校验与热记录追加；`src/model/model_heat.c`（98 行）保存导热系数与物理常数；`src/output/output_heat.c`（255 行）仅按格式写 DAT 块与复用既有 FRD 网格/STA/CVG 写出；无新求解器、迭代器或数值库。
- 内存与所有权：`CcxAnalysisSpec` 新增 `thermal_boundaries/thermal_dfluxes/thermal_cfluxes/thermal_films` 四个动态数组，容量按需 realloc，由 `ccx_analysis_spec_clear_thermal` 在 `ccx_analysis_spec_free` 与新 `*STEP` 初始化时释放并清零；`CcxHeatResult` 的 `temperatures/heat_generation/element_fluxes/element_ip_offset/element_ip_count` 由 `ccx_heat_result_free` 释放；`ccx_analyze_heat` 临时工作数组（自由度映射、固定温度、载荷、稀疏条目、RHS、解、残差）在成功/失败路径统一释放；`CcxMaterial` 仅新增标量 `conductivity_defined/conductivity`，`CcxModel` 仅新增标量物理常数字段，无需额外释放；新增 Python 比较脚本仅使用标准库；索引/计数 64 位整数、实数 double、字节数 `size_t`。

- 阶段139未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库（`math.h` 的 `pow` 等）。新增 `src/analysis/heat_data.c`（297 行，热结果/热边界与面载荷/辐射记录管理，从 `src/analysis/heat.c` 拆分以避免单文件过大）与 `src/analysis/heat.c`（1306 行，二维/轴对称热装配与辐射 Newton 迭代）；辐射 Newton 每轮复用 `ccx_solver_spooles_solve` 求解对称稀疏线性方程组，稀疏条目重复项仍由既有求解器合并；二维/轴对称体积权重直接使用既有实体几何/形函数 `ccx_solid_quadrature`/`ccx_solid_shape_evaluate`、`ccx_solid_shape_thickness` 与 `ccx_element_type_is_axisymmetric`，不新增几何库。`CcxAnalysisSpec` 新增 `thermal_radiates` 动态数组并随 `ccx_analysis_spec_clear_thermal` 释放，`CcxMaterial` 仅新增标量 `specific_heat_defined/specific_heat`；辐射 Newton 临时数组（自由温度、残差、增量右端、解、切线条目）在成功/失败路径统一释放；索引/计数仍为 64 位整数、实数 double、字节数 `size_t`；比较脚本仅使用 Python 标准库。

## 阶段140 `*MPC` 几何约束数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库（`math.h` 的 `sqrt/fabs/isfinite`）。新增 `src/model/model_mpc.c`（110 行，定义/方程登记与重复依赖检查）、`src/input/input_mpc.c`（662 行，关键字/选项/位置/标签/节点与 NSET 展开/几何退化校验/初始线性化方程生成，仅做标量几何与解析公式）、`src/analysis/nlgeom_mpc.c`（558 行，当前构型依赖值精确求解与解析一阶切线展开累加）；`nlgeom_mpc.c` 复用既有 `NlDofExpansion`/`free_index`/`fixed`/`u_global` 装配框架与自由方程投影，无新线性求解器、迭代器或数值库；比较仅修改 `tests/compare_solid_examples.py` 使用标准库。
- 内存与所有权：`CcxModel` 新增 `CcxMpcDefinition` 动态数组（每个定义拥有 `node_indices` 副本，由 `ccx_model_free` 释放）；`CcxMpcEquation` 仅新增标量字段 `mpc_kind/mpc_group/mpc_target_node`（方程项数组既有所有权不变，拷贝/移除/清空保持字段一致）；`CcxParserState` 新增 `mpc_nodes` 动态数组由 `mpc_parser_reset` 在块结束和解析清理路径释放，采用按需 `realloc` 与重复检查；`nl_mpc_update_dependents` 复用工作区 `expansions` 既有 `NlDofExpansion.terms` 扩容机制，无新增工作区堆数组；索引/计数 64 位整数、实数 double、字节数 `size_t`。

## 阶段141 MEANROT 与 FIELD 控制数值实现登记

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用 SPOOLES、ARPACK 与 C 标准库（`math.h` 的 `sqrt/fabs/isfinite/asin`）。未新增生产 `.c` 文件：`input_mpc.c` 增加 MEANROT 三重复/线性化解析，`input_controls.c` 增加 FIELD 解析，`analysis.c` 扩展 `ccx_analysis_validate_mpc`，`nlgeom_mpc.c` 增加 `nl_mpc_meanrot_eval`/`mpc_eval_meanrot` 解析残差/梯度与内部 Newton 消元，`analysis_static.c`/`nlgeom_results.c` 增加固定转轴广义反力；无新线性求解器或外部库，比较仅修改 Python 标准库脚本。
- 内存与所有权：`CcxMpcDefinition` 新增标量 `axis_node_index`，MEANROT 定义复用 `node_indices` 副本（由 `ccx_model_free` 释放），新增登记 API 在失败路径释放已分配节点数组；`nl_mpc_meanrot_eval`/`mpc_eval_meanrot` 的 `c9`/`u_cloud`/`grad` 与结果反力计算用临时堆数组均按路径释放并检查分配失败；`CcxAnalysisSpec` 新增标量 `controls_field_defined` 与固定长度 `controls_field[8]`，无动态所有权；索引/计数 64 位整数、实数 double、字节数 `size_t`。

## 阶段142 数值库

- 本阶段未引入新的外部数值库；T2D2/T3D3 刚度、形函数、积分与结果计算均使用标准 C 数学库 `math.h` 的 `sqrt`/`pow`/`fabs` 与双精度浮点，求解仍复用既有 SPOOLES（大系统）与 ARPACK（特征值）路径；T3D3 小模型非线性仍走既有稠密高斯消元及新增仅作用于线性求解矩阵对角线的数值正则化回退，未增加线程/OpenMP/pthread 依赖。

## 阶段143 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用既有 SPOOLES 稀疏对称求解器与 C 标准库 `math.h`（`sqrt/fabs/isfinite`）。新增生产源 `src/analysis/heat_transient.c`（1144 行）与内部头 `src/analysis/heat_internal.h`（35 行），比较脚本扩展仅使用 Python 标准库。
- 内存与所有权：`CcxHeatResult` 新增 `transient/increment_count` 与 `increment_times/increment_temperatures/increment_heat_generation/increment_element_fluxes`，由 `ccx_heat_result_free` 统一释放并清零；`CcxAnalysisSpec` 新增标量 `step_amplitude` 无动态所有权；瞬态求解临时稀疏条目、时间表、节点向量、对角检查数组、方程向量与历史数组在成功/错误路径统一释放，分配失败检查 `SIZE_MAX` 溢出；索引/计数 64 位整数、实数 double、字节数 `size_t`。

## 阶段144 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用既有 SPOOLES 稀疏对称求解器与 C 标准库 `math.h`（`sqrt/fabs/isfinite`）；无新增生产 `.c` 文件（仅修改既有热/输入源文件），比较脚本修改仅使用 Python 标准库。
- 内存与所有权：`CcxThermalFilm` 新增标量 `forced` 与 `ambient_node_index`，`CcxAnalysisSpec` 新增标量 `thermal_network`，无新增动态所有权；强制薄膜记录与普通记录复用既有 `thermal_films` 数组容量管理/释放路径；瞬态载荷组装仅新增只读节点温度指针参数，不引入临时堆分配；索引/计数 64 位整数、实数 double、字节数 `size_t`。

## 阶段145 数值库说明

- 本阶段未新增外部数值库：两步几何非线性静力与 `*MPC,DIST` 全部复用现有 SPOOLES 稀疏/稠密线性求解与既有 ARPACK 接口（未新增调用），DIST 激活/自由工作区切换、Newton 迭代与结果快照均为新 C11 代码，仅依赖标准数学库 `libm`；未引入线程/OpenMP 或其它数值库。

## 阶段146 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用既有 SPOOLES/ARPACK 与 C 标准库（`math.h`/`stdlib.h`/`string.h`）；元素移除后活动自由度约简、单元状态推演与两步输出模型构建均为新 C11 代码，比较脚本仅使用 Python 标准库。
- 内存与所有权：`CcxAnalysisSpec` 新增当前步与预载快照 `CcxElementChange` 数组（由 `ccx_analysis_spec_free` 释放，快照在打开第二分析步时分配/替换）；解析器状态新增标量 `model_change_element`/`model_change_action`；`ccx_analysis_element_change_states` 返回由调用方 `free` 的 `2*element_count` 字节活动状态数组；`ccx_analysis_create_step_model` 分配单元/节点副本及临时节点使用掩码并在错误路径释放，`ccx_analysis_destroy_step_model` 只释放副本不释放共享模型数组；两步求解与输出调用的临时数组在所有成功/错误路径释放；索引/计数 64 位整数、实数 double、字节数 `size_t`。

## 阶段147 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；三步求解、应力-free 初始应变计算与输出均复用既有 SPOOLES/ARPACK 与 C 标准库（`math.h`/`stdlib.h`/`string.h`）；比较脚本仅使用 Python 标准库。
- 内存与所有权：`CcxAnalysisSpec` 新增第二分析步快照载荷/分布载荷/温度数组、方程深拷贝、约束数组、`CcxPreloadPrintSpec second_print`（含深拷贝节点打印请求）与 `second_element_changes` 数组，均由 `ccx_analysis_spec_free` 释放；`NlInitialStrainMap` 拥有每单元积分点偏移/数量与 `6*total_points` 初始应变数组，由 `nl_initial_strain_map_free` 释放，错误路径统一清理；`CcxNlWorkspace` 新增 `initial_strain` 数组（`6*state_count`）由 `nl_workspace_free` 释放，实体单元缓存以只读指针引用对应切片；三步求解临时单元/节点副本、载荷基线、规定位移起点、位移向量与状态数组在成功/错误路径释放；索引/计数 64 位整数、实数 double、字节数 `size_t`。

## 阶段148 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；四/五步求解、残余应变、分布载荷起点与多步输出均复用既有 SPOOLES/ARPACK 与 C 标准库（`math.h`/`stdlib.h`/`string.h`），比较脚本仅使用 Python 标准库；新增生产源 `src/analysis/nlgeom_multi_step.c`（550 行）与 `src/output/output_nlgeom_multi_step.c`（218 行）。
- 内存与所有权：`CcxConstraint` 新增标量 `fixed_mask`；`CcxAnalysisSpec` 新增两个 `CcxNlgeomStepSnapshot`，其载荷/分布载荷/温度/方程深拷贝/约束/打印请求节点数组/元素变更数组由 `ccx_analysis_spec_free` 统一释放并清零；`NlInitialStrainMap` 与工作区初始应变数组继续按既有所有权释放；`NlWorkspace` 新增只读 `dload_baseline` 指针，基线数组由调用方在步间分配并释放；多步求解临时单元数组、载荷/分布载荷/指定位移起点数组、活动状态数组与 `resolved_constraints` 副本在成功/错误路径释放；多步输出临时模型/单元/节点数组、状态数组在 `cleanup` 统一销毁；索引/计数 64 位整数、实数 double、字节数 `size_t`。

## 阶段149 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；初始应力等效载荷、应力结果叠加、单步校验与解析均使用既有 SPOOLES 稀疏求解与 C 标准库（`math.h`/`stdlib.h`/`string.h`/`ctype.h`），比较脚本仅使用 Python 标准库；新增生产源 `src/model/model_initial_stress.c`（226 行）与 `src/input/input_initial_stress.c`（91 行）。
- 内存与所有权：`CcxModel` 新增 `initial_stresses` 动态数组（`CcxInitialStress`）及 `initial_stress_count/capacity/defined`，由 `ccx_model_set_initial_stress` 按需 `realloc` 扩展并在 `ccx_model_free` 释放；定位/稠密提取接口只读模型、不引入额外堆内存；初始应力阵列在静力装配与结果收集中使用栈上 `27*6` double 临时数组；`ccx_solid_initial_stress_load` 与 `ccx_solid_integration_results_initial_stress` 不持有动态所有权；索引/计数 64 位整数、实数 double、字节数 `size_t`，容量扩展检查 `SIZE_MAX` 溢出。
- 阶段150 未新增外部数值库（仅沿用 SPOOLES/ARPACK）；新增 `src/analysis/contact_change.c`（186 行）按步深拷贝相互作用及表格点并顺序应用变更，`src/contact/contact_state.c`（189 行）分配/复制/释放跨步接触状态存储，`src/input/input_contact_change.c`（248 行）管理解析器接触变更暂存及表格点；`CcxAnalysisSpec.contact_behavior_changes` 及每记录 `tabular_points` 在 `ccx_analysis_spec_free` 释放，`CcxContactStateStore` 由调用步驱动释放，解析器暂存在错误/结束清理；`contact_fill_result`、快照结果与步骤模型浅拷贝所有权遵循既有约定；索引/计数 64 位整数、实数 double、字节数 `size_t`，`realloc` 扩容检查 `SIZE_MAX` 溢出；新增 Python 比较脚本仅使用标准库，单文件 270 行。

## 阶段151 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用既有 SPOOLES/ARPACK 与 C 标准库（`math.h`/`stdlib.h`/`string.h`）；比较脚本仅使用 Python 标准库。
- 内存与所有权：`CcxAnalysisSpec` 新增接触对模型变更快照数组 `preload_contact_pair_changes`/`second_contact_pair_changes` 与 `CcxNlgeomStepSnapshot.contact_pair_changes`/count，均由 `ccx_analysis_spec_free` 释放；工作区新增 `temperature_start` 数组由 `nl_workspace_free` 释放，多步求解新增 `pair_disabled`/`pair_ramp`/`temperature_state` 临时数组在成功/错误路径释放；接触缓存新增 `slave_ramp_start_gap` 由 `ccx_contact_workspace_free` 释放，`CcxContactPatch.ramp_start_gap` 随积分片数组管理；`CcxPreloadPrintSpec`/`CcxAnalysisSpec` 新增 `node_file_explicit` 标量；所有索引/计数 64 位整数、实数 double、字节数 `size_t`，`realloc` 扩容检查 `SIZE_MAX` 溢出。
- 比较脚本扩展保持仅标准库，单文件仍低于既有规模限制。


## 阶段152 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用既有 SPOOLES/ARPACK 与 C 标准库（`math.h`/`stdlib.h`/`string.h`）；新增 `tests/compare_stage152_examples.py`（378 行）与扩展 `tests/compare_modal_dynamic_examples.py` 均仅使用 Python 标准库。
- 内存与所有权：本阶段仅修改解析状态判断与标量默认值处理（空 `*EL FILE` 跳过分量检查、`*DYNAMIC` 零最小/最大增量默认值、`*NODE FILE,GLOBAL` 选项校验），未新增动态分配或修改既有所有权/释放路径；索引/计数仍为 64 位整数、实数 double、字节数 `size_t`。

## 阶段153 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；间隙导热接触装配复用既有接触几何/面积/投影与 SPOOLES 对称求解及 C 标准库（`math.h`/`stdlib.h`/`string.h`）；比较脚本仅使用 Python 标准库。
- 内存与所有权：`CcxSurfaceInteraction` 新增 `gap_conductance_groups` 动态数组（每组含 `points` 数组），由 `model_gap_conductance.c` 按需 `realloc` 扩展并在 `ccx_model_free` 逐温度组释放数据点及组数组；间隙导热热刚度条目通过 `ccx_heat_contact_entries` 临时分配，稳态/瞬态装配后由分析清理路径释放，接触工作区由 `ccx_contact_workspace_build`/`ccx_contact_workspace_free` 管理；瞬态/稳态临时接触条目数组、内部节点固定掩码均按既有清理路径释放；索引/计数 64 位整数、实数 double、字节数 `size_t`，容量扩展检查 `SIZE_MAX` 溢出。


## 阶段154 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；仍仅使用既有 SPOOLES/ARPACK 与 C 标准库（`math.h`/`stdlib.h`/`string.h`/`ctype.h`/`limits.h`）；新增 `tests/compare_stage154_examples.py`（220 行）仅使用 Python 标准库。
- 内存与所有权：未新增动态容器；`CcxAnalysisSpec` 新增两个标量字段 `static_solver[CCX_NAME_MAX]` 与 `amplitude_time_offset`，随既有分析请求初始化/复制/清零生命周期管理，不引入释放路径；振幅及载荷快照继续沿用既有 `CcxLoad`/`CcxDistributedLoad` 结构中的 `amplitude_index`；多步接触打印输出辅助仅使用栈上临时数组，不分配堆内存；索引/计数保持 64 位整数、实数 double、字节数 `size_t`。

## 阶段155 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；耦合求解复用既有 SPOOLES 对称求解器、接触几何/投影/面积/状态模块与 C 标准库（`math.h`/`stdlib.h`/`string.h`/`ctype.h`/`inttypes.h`），比较脚本仅使用 Python 标准库；新增 `src/analysis/coupled.c`（1355 行）、`src/analysis/coupled_thermal.c`（576 行）、`src/analysis/coupled_internal.h`（48 行）、`src/output/output_coupled.c`（375 行），全部低于 1500 行。
- 内存与所有权：`CcxCoupledResult` 新增增量历史、接触历史/状态与最终数组由 `ccx_coupled_result_init/free` 管理；热自由度映射 `fixed/fixed_value/free_index` 由 `coupled_build_thermal_map/coupled_free_thermal_map` 释放；每增量接触活动冻结数组 `frozen_active` 由 `CcxContactPairCache` 生命周期/`coupled_clear_contact_freeze` 释放；机械 HHT 迭代的组合矩阵 `combined` 每次重新分配前释放旧数组并在 `cleanup` 释放最终数组（ASan 验证无泄漏）；一致质量/热阻条目数组由装配函数清理；索引/计数 64 位整数、实数 double、字节数 `size_t`。

## 阶段156 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；稳态导热与机械求解复用既有 SPOOLES、接触/几何/热集成模块及 C 标准库（`math.h`/`stdlib.h`/`string.h`/`stdio.h`）；比较脚本仅使用 Python 标准库；新增 `src/analysis/coupled_steady.c`（770 行）低于 1500 行，未新增源文件拼接。
- 内存与所有权：`CcxCoupledSteadyResult` 的增量时间、增量温度（增量优先长度 `increment_count*node_count`）与增量 `CcxStaticResult` 数组由 `ccx_coupled_steady_result_init/free` 统一释放；混合第一静力步结果嵌入 `first_step` 随同一释放函数清理；每个增量 `CcxStaticResult` 在成功移动入数组前由失败分支释放；稳态求解临时热矩阵条目、右端/解向量、温度记录数组、6 自由度位移向量与热自由度映射均在 `cleanup` 释放；几何非线性工作区由 `nl_workspace_free` 释放；输出温度记录数组按增量分配释放；索引/计数 64 位整数、实数 double、字节数 `size_t`。

## 阶段157 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；新增 `src/analysis/dynamics_nlgeom.c`（1474 行）仅使用既有 SPOOLES 对称求解器（选择性质量缩放质量方程）、`nlgeom_solid.c` 公共三维实体几何非线性内力与实体几何/面形函数/质量矩阵接口、既有 `CcxDynamicSystem` 自由度映射/载荷组，以及 C 标准库（`math.h`/`stdlib.h`/`string.h`/`stdio.h`）；比较脚本仅使用 Python 标准库。
- 内存与所有权：`NlExplicitContext` 的单元缓存（含 `local_stiffness` 释放路径）、自由方程质量对角/质量矩阵条目、全局/局部位移与内力数组、预测/残差/阻尼/新旧载荷内力数组均在 `dyn_run_explicit_nlgeom` 的 `cleanup` 或阶段结束释放；`ccx_solid_mass_explicit` 复用既有质量矩阵积分临时分配约定；`ccx_model_add_element_to_set` 幂等跳过重复成员不改变集合数组所有权；索引/计数保持 64 位整数、实数 double、字节数 `size_t`，未使用源文件拼接或 `#include "*.c"`。

## 阶段158 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；新增 `src/analysis/dynamics_massless.c`（1416 行）与 `src/analysis/dynamics_massless_validate.c`（213 行）仅使用既有 `nlgeom_solid.c`/实体/接触投影接口、`nl_explicit_*` 公共稳定步与波速函数、`dyn_*` 动态系统/载荷/快照设施及 C 标准库（`math.h`/`stdlib.h`/`string.h`/`stdio.h`）；接触凝聚与一致质量约化采用自实现稠密选主元 LU 分解（小规模 `Kbb`/`Mii`，未引入外部数值库）；比较脚本仅使用 Python 标准库。
- 内存与所有权：`MasslessContext` 的接触对从节点/自由度映射、`Wb`、`Kbb`/`Mii` 及其 LU/主元、工作向量、单元缓存（含 `local_stiffness` 释放）与临时切线条目均在 `massless_context_free`/`cleanup` 释放；`massless_contact_step` 的活动集/影响矩阵临时数组在成功与错误路径释放；输出层 `output_frd.c` 动力 NODE FILE 过滤的 `CcxFrdNodeSelection` 通过 `ccx_frd_selection_free` 在所有返回路径释放；索引/计数 64 位整数、实数 double、字节数 `size_t`，未使用 `#include "*.c"` 拼接源文件。

## 阶段159 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；新增 `src/analysis/dynamics_penalty.c` 仅使用既有 `ccx_contact_*` 接触工作区/投影/状态、`ccx_solid_*` 几何/质量/内力、`nl_explicit_*` 波速/稳定步、`dyn_*` 系统/载荷/快照设施及 C 标准库；单位置稠密 `mass`/接触刚度缩放与逐元素能量使用已有数组；比较脚本仅用 Python 标准库。
- 内存与所有权：`PenaltyExplicitContext` 的单元缓存、集中质量/一致质量矩阵、接触工作区、快照/能量数组、载荷合并临时数组均在 `cleanup`/结果释放路径释放；`CcxContactTypeChange` 数组由分析请求清理函数释放；混合输出中临时叠加能量数组在使用后释放；索引/计数 64 位整数，实数 double，字节数 `size_t`，未使用 `#include "*.c"`。

## 阶段160 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；未修改生产代码或内存分配路径；新增 `tests/compare_stage160_examples.py`（284 行）仅使用 Python 标准库（`math`/`re`/`sys`/`pathlib`），逐行读取 DAT 文本并按块解析，不引入第三方依赖；索引/计数保持 Python 整数，数值比较使用双精度浮点。

## 阶段161 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；`src/output/output_frd.c` 仅在写出阶段对双精度剪应变乘以 `0.5` 并保持固定列宽格式，无新增动态内存分配或并行路径；新增 `tests/compare_stage161_examples.py`（461 行）仅使用 Python 标准库（`math`/`re`/`sys`/`pathlib`），DAT/FRD 解析使用 Python 整数索引与双精度浮点比较，不引入第三方依赖；新增 C 测试仅使用既有 `stdio`/`stdlib`/`string`/`math` 与公共模型/求解/输出接口，检查计数使用 `SOLID_CHECK`/`SOLID_REQUIRE` 宏与 `int` 计数，无新增内存所有权路径。


## 阶段162 数值库与内存

- 未引入新的外部数值库、线程、OpenMP 或 pthread；`src/solver/solver_arpack.c` 继续仅使用既有 ARPACK 2.1 对称例程（新增屈曲 MODE=4 反向通信路径）与 SPOOLES 求解入口，无新增库依赖；`ccx_solver_arpack_buckling` 使用 `size_t` 复制/分配邻接条目并检查 `size_t` 溢出，新增反幂迭代数组在全部成功/失败路径释放；修改 `include/solver.h` 与 `src/analysis/analysis_eigen.c` 仅增加接口声明和分支调用。
- 新增 `tests/compare_stage162_examples.py`（336 行）仅使用 Python 标准库（`math`/`re`/`sys`/`pathlib`），索引为 Python 整数、数值为双精度浮点；新增 C 测试 `tests/eigen/test_eigen_stage162.c`（115 行）仅使用既有测试宏与 `solver.h` 公共接口，无新增内存所有权或线程路径。

## 阶段163 数值库与并行约束

- 未新增任何外部数值库；三维 MORTAR 接触矩阵装配、对偶质量矩阵求逆与高斯积分均为纯 C 实现，仅既有 SPOOLES（稀疏/大规模线性求解）与 ARPACK（模态/屈曲）保持链接；未使用线程、OpenMP 或 pthread；C11 编译通过 `-Wall -Wextra -Wpedantic -Werror`，索引/计数使用 64 位整数、实数使用 double、字节数使用 size_t。
