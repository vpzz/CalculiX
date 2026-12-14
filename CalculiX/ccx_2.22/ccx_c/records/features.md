# 阶段1至阶段6功能与模块对应表

## 已实现功能

| 功能 | 新模块 | 主要接口 | 验证 |
| --- | --- | --- | --- |
| 模型、节点、单元、集合、材料、截面、约束和集中载荷 | `src/model.c`、`include/model.h` | `ccx_model_add_*`、`ccx_model_find_*` | 单杆、实体载荷、错误输入测试 |
| 单元与桁架单元类型表及静态属性 | `src/element_types.c`、`include/element_types.h` | `ccx_element_type_info`、`ccx_element_type_from_name` | 全部已支持类型测试、官方算例 |
| T3D2 桁架几何、刚度、轴向应力和应力张量 | `src/element.c`、`include/element.h` | `ccx_truss_*` | 刚度、刚体、单杆、两杆、官方 truss |
| 二维三角形、四边形和三维四面体、六面体等参单元 | `src/solid.c`、`include/element.h` | `ccx_solid_geometry_init`、`ccx_solid_stiffness`、`ccx_solid_integration_results` | 常应变、刚体位移/转动、官方平面和三维算例 |
| 二次三角形、二次四边形、二次四面体和二次六面体 | `src/solid.c` | 形状函数、完全积分和最小二乘节点外推 | CPE8、C3D10 官方算例及全部类型单元测试 |
| 六节点和十五节点楔形实体 `C3D6`、`C3D15` | `src/solid.c`、`src/element_types.c` | `ccx_solid_*` 楔形形状函数、积分、压力、体力、热载荷和节点外推 | 楔形形状函数、压力/体力/热载荷、C3D15 均压计算 |
| 两节点和三节点梁 `B31`、`B32` | `src/beam.c`、`include/beam.h` | `ccx_beam_geometry`、`ccx_beam_stiffness`、`ccx_beam_distributed_load`、`ccx_beam_gravity_load`、`ccx_beam_axial_results` | 梁刚度对称/刚体测试、B31 弯扭轴解析解、B32 弯曲、官方 b31 |
| 矩形和圆形梁截面 | `src/model.c`、`src/input.c` | `*BEAM SECTION`、`ccx_model_add_beam_section` | B31/B32 算例和错误截面测试 |
| 三角形、四边形、二次三角形、二次四边形平壳 `S3/S4/S4R/S6/S8/S8R` | `src/shell.c`、`include/shell.h` | `ccx_shell_geometry_init`、`ccx_shell_stiffness`、`ccx_shell_pressure_load`、`ccx_shell_gravity_load`、`ccx_shell_integration_results` | 六种壳刚度对称/刚体/常膜能量测试、S4 拉伸、压力、弯曲基线 |
| 等厚度壳截面 | `src/model.c`、`src/input.c` | `*SHELL SECTION`、`ccx_model_add_shell_section` | S4 拉伸、压力和弯曲算例 |
| 线性弹簧 `SPRINGA/SPRING1/SPRING2` 与阻尼器 `DASHPOTA/DASHPOT1/DASHPOT2` | `src/connection.c`、`include/connection.h` | `ccx_connection_stiffness`、`*SPRING`、`*DASHPOT` 解析 | 弹簧解析位移、阻尼器静态零刚度测试 |
| 齐次线性多点约束 `*EQUATION` | `src/input.c`、`src/model.c`、`src/analysis.c` | `ccx_model_add_equation`、依赖自由度消元 | 两杆约束求解测试、循环/缺失检查 |
| 运动耦合 `*COUPLING`、`*KINEMATIC` 与单元面 `*SURFACE` | `src/input.c`、`src/model.c`、`src/analysis.c` | `ccx_model_add_surface`、`ccx_model_element_face_nodes`、运动耦合方程生成 | C3D8 表面耦合刚体关系测试 |
| 位移压力 `P1..P6`、壳压力 `P`、梁分布载荷 `P1/P2`、重力 `GRAV` | `src/solid.c`、`src/beam.c`、`src/shell.c`、`src/analysis.c`、`src/input.c` | `*DLOAD` 解析与单元等效节点力 | 实体/壳/梁载荷平衡测试 |
| 集中力和固定约束扩展到自由度 1 到 6 | `src/model.c`、`src/input.c`、`src/analysis.c` | `*CLOAD`、`*BOUNDARY`、`CcxLoad` | 梁扭转、壳弯曲、耦合参考节点测试 |
| 全局 6 自由度装配、多点约束自由度消元与反应投影 | `src/analysis.c` | `ccx_analyze_static` | 桁架/实体回归、多点约束、运动耦合、梁壳求解 |
| 积分点应力与应变输出、梁轴向应力和壳中面膜应力 | `src/analysis.c`、`src/output.c` | `CcxStaticResult`、`.dat`、`.frd` | 阶段1-3 文件检查与官方参考比较 |
| FRD 网格输出覆盖实体、楔形、梁、壳单元类型 | `src/output.c` | `write_frd_mesh` | 既有比较脚本回归、官方 b31 |
| 输入数值支持 CalculiX 的 `D/d` 指数形式 | `src/common.c` | `ccx_parse_double` | 官方 b31 的 `1.d0` 输入 |
| SPOOLES 稀疏对称方程组适配 | `src/solver_spooles.c`、`include/solver.h` | `ccx_solver_spooles_solve` | 桁架、平面、三维、梁、壳、弹簧静力求解 |
| 一致质量矩阵 | `src/element.c`、`src/solid.c`、`src/beam.c`、`src/shell.c`、`include/*.h` | `ccx_truss_mass`、`ccx_solid_mass`、`ccx_beam_mass`、`ccx_shell_mass` | 单元质量总量、桁架解析频率、B31 悬臂模态、官方 beam8f |
| 初始应力几何刚度 | `src/element.c`、`src/solid.c`、`src/beam.c`、`src/shell.c`、`include/*.h` | `ccx_*_geometric_stiffness` | 桁架符号、实体/壳几何刚度对称性、B31 屈曲解析解、官方 beam8b |
| ARPACK 对称广义特征值适配 | `src/solver_arpack.c`、`include/solver.h` | `ccx_solver_arpack_generalized` | 桁架多阶模态、B31 模态与屈曲、官方 beam8f/beam8b |
| 线性模态分析 | `src/analysis.c`、`src/input.c` | `*FREQUENCY`、`ccx_analyze_eigen` | 一自由度解析频率、四节点桁架链、官方 beam8f |
| 线性屈曲分析 | `src/analysis.c`、`src/input.c` | `*BUCKLE`、`ccx_analyze_eigen` | B31 悬臂屈曲解析解、官方 beam8b 前两阶 |
| 静力预载与后续模态/屈曲步 | `src/input.c`、`src/analysis.c` | 两步解析、预载载荷/温度快照、切向刚度 | 预载屈曲因子按比例下降、拉伸预载提高频率 |
| 模态/屈曲结果文件 | `src/output.c`、`include/output.h` | `ccx_output_write_eigen_results` | `.dat` 特征值/屈曲表、可选 `.frd` 振型、`.sta`、`.cvg` |
| 几何非线性静力输入 | `src/input.c`、`include/analysis.h` | `*STEP,NLGEOM`、`*STATIC` 可选数据行、`CcxAnalysisSpec.nlgeom` 和增量控制字段 | `test_nlgeom` 解析、错误和增量测试 |
| 三维实体几何非线性 | `src/nlgeom.c` | `nl_solid_internal`，总拉格朗日 Green-Lagrange 应变、第二 Piola-Kirchhoff 应力、材料切线和几何切线 | 小载荷与线性一致、大变形收敛和反力平衡测试 |
| 桁架几何非线性 | `src/nlgeom.c` | `nl_truss_internal`，按当前长度计算 Green-Lagrange 应变、轴力和一致切线 | 单轴大变形精确解、小载荷线性一致测试 |
| 梁几何非线性 | `src/nlgeom.c` | `nl_beam_local_deformation`、`nl_beam_current_local_stiffness`、`nl_beam_internal`，共旋局部坐标、当前弦长弯曲刚度和数值切线 | B31/B32 小载荷线性一致、B31 大转动平衡测试 |
| 壳几何非线性 | `src/nlgeom.c` | `nl_shell_local_deformation`、`nl_shell_internal`，按当前几何建立共旋局部坐标和数值切线 | S4 小载荷线性一致、大变形和反力平衡测试 |
| 弹簧几何非线性 | `src/nlgeom.c` | `nl_connection_internal`，SPRINGA 按当前长度计算轴向力，SPRING1/2 保持固定方向线性刚度 | SPRINGA 大位移精确解、SPRING1 固定方向位移测试 |
| 几何非线性载荷增量和平衡迭代 | `src/nlgeom.c` | `nl_run_load_steps`、`nl_solve_increment`、`nl_line_search`、`nl_dense_solve` | 自适应增量、Newton 残差和切线矩阵测试 |
| 几何非线性结果 | `src/nlgeom.c`、`include/analysis.h` | `ccx_analyze_geometric_static`、`CcxStaticResult.is_nonlinear/increment_count/iteration_count/final_load_factor` | 位移、反力、积分点应力应变、结果文件和最终残差检查 |
| 积分点材料状态与提交/回滚 | `include/material_nl.h`、`src/material_nl.c`、`src/nlgeom.c` | `CcxMaterialHistory`、`CcxMaterialPointResult`、`ccx_material_history_init`、`nl_commit_trial_history` | J2 加载/卸载/再加载材料点测试、立方体循环加载测试 |
| J2 各向同性硬化塑性 | `include/material_nl.h`、`src/material_nl.c`、`include/model.h`、`src/model.c`、`src/input.c` | `*PLASTIC`、`ccx_model_add_plastic_point`、`ccx_material_yield_stress`、`ccx_material_solid_update` | 屈服曲线、单轴加载/卸载/再加载、一致切线、小应变和 NLGEOM 立方体 |
| 可压缩 Neo-Hooke 超弹性 | `include/material_nl.h`、`src/material_nl.c`、`include/model.h`、`src/model.c`、`src/input.c` | `*HYPERELASTIC,NEO HOOKE`、`ccx_neo_hooke_stress_tangent` | 单位变形切线极限、有限变形立方体、旧程序基线 |
| 载荷振幅与加载历史 | `include/model.h`、`src/model.c`、`src/input.c`、`src/nlgeom.c` | `*AMPLITUDE`、`ccx_model_amplitude_value`、`*CLOAD/AMPLITUDE`、`*DLOAD/AMPLITUDE` | 加载、卸载、再加载立方体测试；振幅插值和错误输入 |
| 材料非线性增量静力 | `src/analysis.c`、`src/nlgeom.c` | 自动进入增量求解、`CcxStaticResult.is_material_nonlinear`、`element_plastic_strain`、`element_equivalent_plastic_strain` | J2 小应变/大变形立方体、Neo-Hooke 立方体、结果文件 |

## 阶段6暂不支持与限制

- 材料非线性只支持三维实体单元（C3D4、C3D8、C3D10、C3D20、C3D6、C3D15）；桁架、梁、壳、二维实体和连接单元不支持 `*PLASTIC` 或 `*HYPERELASTIC`，命中时明确报错。
- 塑性只实现 `*PLASTIC,HARDENING=ISOTROPIC` 的非软化分段线性屈服曲线；不支持 `HARDENING=KINEMATIC/COMBINED/USER/JOHNSON COOK`、`*CYCLIC HARDENING`、温度相关数据、负硬化斜率和非单调数据。第一个数据点的等效塑性应变必须为 0，超过最后一点的曲线按最后一段斜率线性外推。
- 小应变塑性（无 `NLGEOM`）只在所有单元均为三维实体时启用，采用小应变运动学；与桁架、梁、壳、弹簧或二维实体混用会明确报错。未启用 `NLGEOM` 的材料非线性路径不装配几何刚度。
- 启用 `NLGEOM` 的 J2 塑性采用总拉格朗日 Green-Lagrange 应变与第二 Piola-Kirchhoff 应力下的加法弹塑性分解；屈服判断在第二 Piola-Kirchhoff 应力空间进行，不等同于 CalculiX 的乘法有限应变塑性或基于 Cauchy 应力的屈服条件。大变形结果可能与官方程序明显不同；适合小到中等应变的单轴/多轴塑性验证。
- 超弹性只支持 `*HYPERELASTIC,NEO HOOKE`，参数 C10>0、D1>0，应变能为 `C10*(I1_bar-3)+(1/D1)*(J-1)^2`；不支持不可压缩/混合单元、D1=0、Ogden、Mooney-Rivlin、Arruda-Boyce、多项式、Yeoh 或其他超弹性模型。超弹性必须与 `*STEP,NLGEOM` 一起使用。
- 材料非线性静力仍不支持温度载荷、`*TEMPERATURE`、`*EQUATION`、`*COUPLING`/`*KINEMATIC`、非零指定位移、接触、绑定、预载后接材料非线性、模态/屈曲或第二分析步；材料非线性模型用于模态/屈曲会明确报错。
- `*AMPLITUDE` 必须位于 `*STEP` 之前，只支持 `TIME=STEP TIME` 或 `TIME=TOTAL TIME`（当前单步下等价）；载荷在给定的时间-比例点之间线性插值，超出首/末数据点时取端点值。振幅仅用于几何/材料非线性增量静力，线性静力和模态/屈曲明确拒绝；增量目标时间被限制在振幅转折点，转折点不会被跳过。
- J2 一致切线为解析切线，包含流动方向和工程剪应变度量；Neo-Hooke 材料切线由第二 Piola-Kirchhoff 应力对 Green-Lagrange 工程应变的中心差分求得并对称化，每个积分点每次切线装配额外计算 12 次应力。
- 塑性/超弹性最终结果写入 `.dat`、`.frd`、`.sta`、`.cvg`，但只输出最终收敛状态；`CcxStaticResult` 提供积分点工程塑性应变和等效塑性应变数组，尚未增加 `*EL PRINT`/`*EL FILE` 的 `SDV`/`PEEQ` 文本输出。
- 几何非线性既有限制继续有效：二维实体、多点约束、运动耦合、温度载荷、非零指定位移、参考构型死载荷、梁/壳数值切线和结果输出限制不变。
- 阶段5记录中“材料非线性尚未实现”的限制已由阶段6补充；接触仍未实现。

## 阶段5暂不支持与限制

- 只支持单个几何非线性静力分析步；几何非线性静力步后暂不支持模态、屈曲、预载或第二个分析步。
- 几何非线性静力暂不支持二维实体单元（CPS/CPE）、`*EQUATION`、`*COUPLING`/`*KINEMATIC`、非零指定位移和温度载荷；只支持固定零位移和集中/分布机械载荷。
- 所有无振幅机械载荷按参考构型装配为死载荷，增量过程中按时间比例线性缩放；带 `*AMPLITUDE` 的载荷按振幅曲线缩放；压力不随当前表面法向和面积更新，重力不按当前体积更新。
- 阶段5几何非线性路径中三维线弹性实体采用 St. Venant-Kirchhoff 总拉格朗日格式，积分点输出为 Cauchy 应力和工程 Green-Lagrange 应变；该格式适合有限转动和中等应变。阶段6在同一几何框架中补充了总拉格朗日 J2 塑性和 Neo-Hooke 超弹性，但未实现乘法有限应变塑性。
- 梁、壳和桁架使用共旋或当前构型运动学：梁/壳局部本构仍为小应变线弹性，梁弯曲刚度按当前弦长计算、轴向刚度按参考长度缩放；未计入梁轴向有限应变强化、截面翘曲和壳厚度方向几何非线性。
- 梁/壳切线由中心差分得到；自由方程数不超过 800 时用稠密非对称高斯消元保留非对称切线，超过 800 时回退到对称化切线和 SPOOLES。大自由度数下的共旋梁/壳切线不是完整非对称切线，收敛速度会受影响。
- 弹簧/阻尼器方向、非线性弹簧和接触仍未实现；材料非线性在阶段6仅补充三维实体。SPRING1/SPRING2 在几何非线性步中保持固定方向线性关系，DASHPOT 静态贡献零刚度。
- 几何非线性结果只写出最终收敛状态，`.sta`/`.cvg` 仍写单个汇总条目，尚未输出逐增量历史；模态/屈曲输出限制和阶段3梁壳应力输出限制继续有效。
- 单元类型 `*STATIC,DIRECT` 尚未支持；`*STATIC` 只接受一行最多四个增量控制字段。

## 阶段4暂不支持与限制

- 当前最多解析两个分析步，只支持“静力预载步 + 一个后续分析步”，或单个静力、模态、屈曲步；不支持两个以上分析步、在模态/屈曲后继续分析。
- 频率步不接受新增 `*CLOAD`/`*DLOAD`；屈曲步要求当前步存在参考载荷，且参考载荷是线性增量载荷。静力预载应力保留在切向刚度中，屈曲因子乘以屈曲步参考载荷。
- 特征值求解采用零位移反迭代 `OP=A^{-1}B`。方程数大于 1 时 ARPACK 最多返回自由方程数减 1 个特征值；单方程模型直接求标量比值。
- `*FREQUENCY` 的频率上下界按 `cycles/time` 过滤已求得模态，实际输出数量可能少于请求数量；`*BUCKLE` 的第二个数据字段作为 ARPACK 相对容差。
- 模态/屈曲步尚未支持 `*NODE PRINT`、`*EL PRINT` 分量打印以及 `*EL FILE` 单元应力/应变输出；只支持 `*NODE FILE` 的节点位移振型输出。空分量打印块配合 `FREQUENCY=0` 可表示为关闭打印。
- B31 质量矩阵使用 Euler-Bernoulli 弯曲一致质量、线性轴/扭质量和极惯性矩扭转惯量，未计入弯曲转动惯量；B32 使用二次 Lagrange 一致质量并计入局部截面转动惯量。
- 梁几何刚度只考虑轴力对横向挠度的贡献，B31 采用 Hermitian 形函数、B32 采用二次形函数导数；壳几何刚度只考虑面内预应力对法向挠度的贡献，不包含弯曲预应力和钻转几何刚度。模态/屈曲尚未与旧程序逐项核对同一高阶离散模态。
- 模态/屈曲步只使用线弹性刚度、固定零位移和 `*EQUATION`/运动耦合消元；不支持非齐次边界、材料非线性、接触、阻尼矩阵、温度相关材料、频响和瞬态动力学。

## 阶段3暂不支持

- 梁截面 `PIPE`、`BOX`、`GENERAL`、椭圆非圆截面的精确扭转常数、梁截面偏移 `OFFSET1/2`、节点厚度 `NODAL THICKNESS`、`ORIENTATION` 和 `B31R/B32R`。
- 曲线 `B32` 梁、变截面梁和梁温度载荷。
- 非平面壳、壳截面偏移 `OFFSET`、复合材料壳、节点厚度 `NODAL THICKNESS`、壳 `ORIENTATION`、壳温度载荷和 `S4R` 减缩积分沙漏控制；`S4R` 当前采用 2x2 积分，`S8R` 采用 2x2 积分。
- 非线性弹簧、弹簧/阻尼器方向 `ORIENTATION`、`*DASHPOT` 频率/温度相关系数和动力学中的阻尼贡献；阻尼器在线性静力中只校验定义并贡献零刚度。
- `*EQUATION,REMOVE`、`*EQUATION,REMOVE ALL`、非齐次约束、`*DISTRIBUTING`、`*DISTRIBUTING COUPLING`、`*RIGID BODY`、耦合方向 `ORIENTATION` 和耦合自由度 4 到 6。
- 非零指定位移；`*BOUNDARY` 只接受固定零位移，支持自由度 1 到 6。
- 梁/壳/连接单元上的温度载荷；温度载荷仍只用于实体单元。
- 梁截面弯曲/剪切应力分布输出、壳弯曲应力和厚度方向应力输出；梁当前输出中点轴向应力，壳当前输出中面各面内积分点的膜应力与膜应变。
- 节点转角写入 `.dat`/`.frd`；转角保存在 `CcxStaticResult.rotations` 和 `reaction_moments` 中，文本文件仍只输出三个平移分量。
- 阶段2未纳入的其余功能（如温度相关材料、非零平面偏移、离心力、非均匀压力、接触、绑定、动力学和频响等）仍以本文件后续阶段的登记为准。

遇到未列出的关键字、选项、单元类型、截面类型、载荷类别或自由度时，解析器或模型校验返回错误并停止，不忽略后继续计算。
