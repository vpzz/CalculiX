# 阶段1至阶段9功能与模块对应表（含阶段10至阶段41扩展）

阶段1至阶段9各会话完成报告中的限制已合并去重到 `records/limitations.md`；本文件保留按功能模块和阶段的原始登记。

阶段26为纯目录结构重构：原 `src/*.c` 路径现按职责分布于 `src/core/`、`src/input/`、`src/model/`、`src/elements/`、`src/materials/`、`src/contact/`、`src/analysis/`、`src/output/`、`src/solver/` 子目录，模块内部辅助函数声明在 `src/<模块>/<模块>_internal.h`。功能、公开接口、数值算法和测试结果均不变；下表历史条目中的旧路径按 `records/layout.md` 的对应关系理解。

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
| 非线性弹簧 `*SPRING,NONLINEAR`（SPRINGA/SPRING1/SPRING2） | `src/model/model_spring.c`、`src/elements/connection.c`、`src/analysis/nlgeom_solid.c`、`src/input/input_section.c` | `ccx_model_set_spring_nonlinear`、`ccx_model_spring_curve_eval`、`ccx_model_validate_spring_curves`、`ccx_connection_nonlinear_internal`、`nl_connection_internal`；曲线按位移分段线性插值、端点常值零切线外推、压缩侧负位移和负力支持，SPRINGA 含当前构型几何切线，SPRING1/2 固定指定自由度 | 解析正反例、曲线求值、SPRINGA/1/2 解析、线/实体/桁架混用、多增量/振幅/线搜索/路径拒绝、官方 `spring2` |
| 几何非线性载荷增量和平衡迭代 | `src/nlgeom.c` | `nl_run_load_steps`、`nl_solve_increment`、`nl_line_search`、`nl_dense_solve` | 自适应增量、Newton 残差和切线矩阵测试 |
| 几何非线性结果 | `src/nlgeom.c`、`include/analysis.h` | `ccx_analyze_geometric_static`、`CcxStaticResult.is_nonlinear/increment_count/iteration_count/final_load_factor` | 位移、反力、积分点应力应变、结果文件和最终残差检查 |
| 积分点材料状态与提交/回滚 | `include/material_nl.h`、`src/material_nl.c`、`src/nlgeom.c` | `CcxMaterialHistory`、`CcxMaterialPointResult`、`ccx_material_history_init`、`nl_commit_trial_history` | J2 加载/卸载/再加载材料点测试、立方体循环加载测试 |
| J2 各向同性硬化塑性 | `include/material_nl.h`、`src/material_nl.c`、`include/model.h`、`src/model.c`、`src/input.c` | `*PLASTIC`、`ccx_model_add_plastic_point`、`ccx_material_yield_stress`、`ccx_material_solid_update` | 屈服曲线、单轴加载/卸载/再加载、一致切线、小应变和 NLGEOM 立方体 |
| 可压缩 Neo-Hooke 超弹性 | `include/material_nl.h`、`src/material_nl.c`、`include/model.h`、`src/model.c`、`src/input.c` | `*HYPERELASTIC,NEO HOOKE`、`ccx_neo_hooke_stress_tangent` | 单位变形切线极限、有限变形立方体、旧程序基线 |
| 载荷振幅与加载历史 | `include/model.h`、`src/model.c`、`src/input.c`、`src/nlgeom.c` | `*AMPLITUDE`、`ccx_model_amplitude_value`、`*CLOAD/AMPLITUDE`、`*DLOAD/AMPLITUDE` | 加载、卸载、再加载立方体测试；振幅插值和错误输入 |
| 材料非线性增量静力 | `src/analysis.c`、`src/nlgeom.c` | 自动进入增量求解、`CcxStaticResult.is_material_nonlinear`、`element_plastic_strain`、`element_equivalent_plastic_strain` | J2 小应变/大变形立方体、Neo-Hooke 立方体、结果文件 |
| 单元面与节点面展开 | `include/model.h`、`src/model.c`、`src/input.c` | `CcxSurface`、`CcxSurfaceFace`、`*SURFACE,TYPE=ELEMENT/NODE`、`ccx_model_add_surface_face` | 接触/绑定输入解析、耦合和接触模块测试 |
| 接触对与相互作用解析 | `include/model.h`、`src/model.c`、`src/input.c` | `*CONTACT PAIR`、`*SURFACE INTERACTION`、`*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR`、`*FRICTION` | 阶段7输入解析和错误输入测试 |
| 接触搜索与间隙 | `include/contact.h`、`src/contact.c` | `ccx_contact_project_point`、`contact_closest_face_candidate`、三角形/四边形线性与二次面投影 | 投影、间隙、法向、权重测试 |
| 节点到主面罚接触 | `include/contact.h`、`src/contact.c`、`src/nlgeom.c` | `ccx_contact_evaluate_node`、`ccx_contact_assemble`、法向压力-过盈公式、从节点面积加权 | 单节点公式、双立方体压力/位移/反力测试 |
| 库仑摩擦与接触状态 | `src/contact.c`、`src/nlgeom.c` | `CcxContactNodeState`、粘着/滑动返回、切向应力上限、滑移和增量提交/回滚 | 单节点摩擦状态序列、粘着摩擦双立方体测试 |
| 绑定约束 | `src/contact.c`、`src/nlgeom.c` | `*TIE`、`CcxTieAnchor`、投影权重罚函数绑定、`CcxContactWorkspace.tie_stiffness` | 绑定双立方体位移连续性和反力测试 |
| 接触/绑定非线性静力 | `src/analysis.c`、`src/nlgeom.c` | 自动进入增量求解、`CcxStaticResult.is_contact_nonlinear`、接触状态数组和 `.dat` 状态表 | 接触+NLGEOM、接触+NLGEOM+J2 塑性测试 |
| 隐式结构动力学 | `src/dynamics.c`、`include/dynamics.h`、`include/analysis.h` | `*DYNAMIC`、`ALPHA`、`DIRECT`、`ccx_analyze_dynamic`、HHT-α 时间积分 | 单自由度阶跃响应、Rayleigh 阻尼、初始位移/速度、斜坡振幅、静力预载后动力、官方 dyncube |
| 显式结构动力学 | `src/dynamics.c`、`src/connection.c` | `*DYNAMIC,EXPLICIT`、集中质量行和、Gershgorin 稳定步长估算、速度 Verlet/中心差分 | 单自由度显式自由振动、稳定步长截断、官方 dyncubeexp |
| 全局 Rayleigh 阻尼与阻尼器 | `include/analysis.h`、`src/input.c`、`src/dynamics.c`、`src/connection.c` | `*DAMPING,ALPHA/BETA`、`C=alpha*M+beta*K`、`ccx_connection_damping`、DASHPOTA/DASHPOT1/DASHPOT2 阻尼矩阵 | 质量/刚度比例阻尼解析解、DASHPOT1 阻尼测试 |
| 动力初始条件 | `include/analysis.h`、`src/input.c`、`src/dynamics.c` | `*INITIAL CONDITIONS,TYPE=DISPLACEMENT/VELOCITY`、节点/节点集展开、自由度和多点约束一致性检查 | 初始位移自由振动、初始速度自由振动与错误输入测试 |
| 时间载荷与振幅 | `src/input.c`、`src/dynamics.c` | 动力步 `*CLOAD`/`*DLOAD` 常值或按 `*AMPLITUDE` 分析步时间求值 | 线性斜坡振幅解析解测试 |
| 静力预载后接动力步 | `src/input.c`、`src/analysis.c`、`src/dynamics.c` | 一个线性静力预载步后接一个动力步，预载位移作为动力初始位移 | 单自由度预载自由振动解析解测试 |
| 动力学时间步与稳定控制 | `src/input.c`、`src/dynamics.c` | `*STEP,INC`、`*DYNAMIC` 数据行、显式临界步长和 `0.8` 安全系数 | 隐式固定步长、显式稳定界与步长截断测试 |
| 动力学结果与输出 | `include/analysis.h`、`src/dynamics.c`、`src/output.c` | `CcxStaticResult` 动态快照、步骤/时间/位移/速度/加速度/动态残差/能量数组、`.frd` 的 DISP/VELO/FORC/ENER、`.dat` 的 U/V/RF、`.sta` 快照摘要 | 动态输出文件检查、官方 dyncube/dyncubeexp |

## 阶段10扩展功能（阶段9之后）

以下功能在阶段9总体验证之后新增，当前有效限制以 `records/limitations.md` 的阶段10节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 非零指定位移及边界振幅 | `include/model.h` 的 `CcxConstraint.prescribed/amplitude_index`、`ccx_model_add_constraint`；`src/input.c` 的 `*BOUNDARY,AMPLITUDE`；`src/analysis.c` 线性静力指定值右端项；`src/nlgeom.c` 非线性增量指定位移 | 线性桁架非零边界、非线性链式桁架精确位移/反力、边界振幅缩放、动态/模态拒绝和错误输入测试 |
| 非线性静力温度载荷 | `src/nlgeom.c` 的工作区温度目标/温差数组、`nl_solid_internal` 热应变扣除；`src/input.c` 保持既有 `*TEMPERATURE` | 自由热膨胀三维实体精确解、热应力/反力近零、超弹性和非实体单元拒绝测试 |
| `*STATIC,DIRECT`、静态 `*STEP,INC` 和增量历史 | `CcxAnalysisSpec.static_direct`、`nl_run_load_steps` 固定增量/增量上限；`CcxStaticResult.history_*`；`src/output.c` 的逐增量 `.sta`/`.cvg` | 固定增量 4 个增量历史、增量上限失败与恰好到达上限成功、`.sta`/`.cvg` 文件检查 |
| 非线性静力齐次多点约束/运动耦合 | `src/nlgeom.c` 的 `NlDofExpansion`、依赖自由度消元、外力/内力/切线/接触投影 | 非线性桁架多点约束精确平衡方程、反力平衡和残差测试 |
| `PIPE`/`BOX` 梁截面与 `B31R`/`B32R` | `include/beam_section.h`、`src/beam_section.c`、`src/beam.c`、`src/model.c`、`src/input.c`、`src/element_types.c`；`src/beam.c` 修正 B32 旋转惯量数组越界 | PIPE/BOX 截面单元测试、B31/B32/B31R/B32R Timoshenko 解析位移、非法截面错误、官方 `simplebeampipe1/2/3` 比较 |
| `C3D20R` 减缩积分六面体 | `include/element_types.h`、`src/element_types.c`、`src/solid.c` 的 2x2x2 积分规则和三线性外推基；`src/output.c` FRD 类型映射 | 形状函数/刚体/常应变/压力/重力/热/外推模块测试、单轴拉伸和混合常应变测试 |
| 扩展超弹性模型 | `include/hyperelastic.h`、`src/hyperelastic.c`；`src/model.c` 的 `ccx_model_set_hyperelastic`；`src/material_nl.c` 和 `src/input.c` | Neo-Hooke/Mooney-Rivlin/Yeoh/Arruda-Boyce 能量-应力一致性、初始模量、转动客观性、切线对称、解析/小载荷立方体测试；一阶多项式别名和非法参数测试 |
| `HARD`/`EXPONENTIAL` 压力-过盈与 `*TIE,ADJUST=YES` | `include/model.h` 的相互作用/绑定字段、`src/model.c`、`src/input.c`、`src/contact.c`；`include/contact.h` 的 `CcxTieAnchor.offset` 和法向规律参数 | HARD 50E 线性罚刚度测试、指数压力-过盈曲线测试、非法数据行/参数测试、ADJUST=YES 初始间隙闭合测试和解析测试 |
| 线性静力桁架/梁/壳温度载荷 | `src/element.c` 的 `ccx_truss_thermal_load`、`src/beam.c` 的 `ccx_beam_thermal_load`、`src/shell.c` 的 `ccx_shell_thermal_load` 和结果热应变扣除；`src/analysis.c` 热载荷分派 | 桁架/B31/B32/S4 自由热膨胀精确解和应力零测试 |
| `*EL PRINT,PEEQ` 输出 | `CcxAnalysisSpec.el_print_peeq`、`src/input.c`、`src/output.c` 的 `write_dat_peeq` | 塑性立方体 PEEQ 解析和 DAT 块测试 |
| B32 质量矩阵修复 | `src/beam.c` 把 B32 局部旋转质量临时数组从 3 项改为 4 项 | B32/B32R 模态回归和官方 pipe 频率比较 |

## 阶段11材料非线性扩展

以下功能在阶段10之后新增，当前有效限制以 `records/limitations.md` 的阶段10/11节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| J2 随动和混合硬化 | `include/model.h` 的 `CcxPlasticHardening`、`CcxMaterial.plastic_hardening`；`src/model.c` 的 `ccx_model_set_plastic_hardening`；`src/material_nl.c` 的 `material_j2_evaluate_hardening`、`material_j2_update_hardening`；`include/material_nl.h` 的 `CcxMaterialHistory.back_stress` | 单轴循环加载解析状态、KINEMATIC 和 COMBINED 应力/背应力/塑性应变/累计塑性应变、切线对称和中心差分一致性、立方体整体求解测试 |
| `*CYCLIC HARDENING` 各向同性曲线 | `include/model.h` 的 `cyclic_points` 和 `ccx_model_add_cyclic_point`；`src/input.c` 的 `BLOCK_CYCLIC_HARDENING`、`handle_cyclic_hardening`、`parse_cyclic_data` | 混合硬化解析、缺失/重复/非混合硬化/温度依赖/软化曲线错误测试 |
| 含随动/混合硬化的输入解析与错误边界 | `src/input.c` 的 `*PLASTIC,HARDENING=ISOTROPIC/KINEMATIC/COMBINED` 解析与 `USER`/`JOHNSON COOK` 拒绝；`src/analysis.c` 的混合硬化曲线完整性校验 | 关键字解析测试、错误输入测试、立方体随动反向加载和混合单调加载 |
| 高阶多项式和减缩多项式超弹性 | `include/hyperelastic.h` 的 `CcxHyperelasticModel`、`CcxHyperelasticParameters.order/poly_c/d`；`src/hyperelastic.c` 的 `hyperelastic_poly_derivatives`、通用能量/应力路径；`src/model.c` 的 `ccx_model_set_hyperelastic_polynomial`；`src/input.c` 的多行数据累计解析；`src/material_nl.c` 的超弹性参数映射 | 能量-应力一致性、小应变剪切模量、体积响应、转动客观性、切线对称与差分、N=2/3 能量、N=1 与 Mooney/Neo-Hooke 等价、N=3 两行输入及错误测试 |
| Ogden 超弹性 | `include/hyperelastic.h` 的 `CCX_HYPERELASTIC_OGDEN`、`order/ogden_mu/ogden_alpha/d`；`src/hyperelastic.c` 的 `hyperelastic_eigen_symmetric`、`hyperelastic_ogden_kinematics`、`hyperelastic_ogden_stress`；`src/model.c` 的 `ccx_model_set_hyperelastic_ogden`；`src/input.c` 的 `OGDEN,N=1..3` 解析 | Ogden N=1/2/3 能量-应力一致性、α=2 与 Neo-Hooke 等价、小应变剪切模量 `Σμ_i`、转动客观性、切线一致性、参数与阶数错误测试 |
| 超弹性多行输入与高阶别名校验 | `src/input.c` 的 `CcxParserState.hyperelastic_order/required/pending_count/pending` 和 `parse_hyperelastic_data`；`src/model.c` 的 N=1 映射保持 | N=4/N=0 拒绝、温度依赖字段拒绝、数据不足拒绝、N=3 Ogden/多项式两行解析测试 |

## 阶段12单点减缩积分与沙漏控制

以下功能在阶段11之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段13节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| `CPS4R`、`CPE4R`、`C3D8R` 单点减缩积分单元 | `include/element_types.h`、`src/element_types.c` 新增类型表项；`src/solid.c` 的 `quad1_rule_points`、`hex1_rule_points` 和 `ccx_solid_quadrature` 分派；`src/output.c` 的 FRD 类型映射 | 类型名称/节点数/自由度/积分点数、单点自然坐标与权重、形状函数与刚体模态、常应变、压力、体力、热载荷、节点外推模块测试；C3D8R 压力输入和 CPS4R/CPE4R 单轴输入整体测试 |
| 正交沙漏模态与稳定刚度 | `src/solid.c` 的 `solid_hourglass_modes`、`solid_hourglass_shear_modulus`、`solid_hourglass_accumulate`、`ccx_solid_hourglass_stiffness`；`include/element.h` 声明 | 沙漏刚度对称、非零、对刚体平移/转动和常应变场零作用、畸变几何仍保持正交、沙漏模态正稳定能量、与剪切模量成正比、完全积分单元零沙漏刚度、超弹性初始剪切模量回退测试 |
| 减缩单元质量、体力与热载荷一致性 | `src/solid.c` 的 `solid_load_quadrature` 对减缩单元质量和体力采用完全积分；热载荷沿用减缩积分；单积分点结果节点外推为常值 | 新增类型的质量/体力/热模块测试；C3D8R 热一致性、CPS4R/CPE4R 单轴端到端测试 |
| 非线性路径中的 C3D8R 沙漏力与切线 | `src/nlgeom.c` 的 `nl_solid_internal` 在参考几何上装配 `K_hg*u` 到内力和切线 | C3D8R 小载荷 NLGEOM 与线性静力一致、大变形收敛与反力平衡；C3D8R 单轴立方体 J2 塑性（单积分点应力/塑性应变）和 Neo-Hooke 超弹性整体测试 |

## 阶段13轴对称实体单元

以下功能在阶段12之后新增，当前有效限制以 `records/limitations.md` 的阶段10/11/12/13节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| `CAX3`、`CAX4`、`CAX6`、`CAX8` 轴对称实体单元 | `include/element_types.h` 的类型枚举与 `ccx_element_type_is_axisymmetric`；`src/element_types.c` 类型表项（二维、每节点 2 自由度）；`src/output.c` 的 FRD 类型映射 | 类型名称/节点数/自由度/积分点数、`CAX3` 采用 3 点积分、四种类型形状函数单位分解、导数零和性质与正雅可比模块测试；四种类型自由热膨胀整体输入求解 |
| 轴对称几何、刚度、质量与载荷 | `src/solid.c` 的 `solid_integration_measure`、`solid_material_matrix`、`build_b_matrix` 环向应变项 `N/r`；刚度/热载荷/结果采用三维各向同性矩阵；质量、体力、热载荷和压力按 `2*pi*r` 积分 | 常应变场应变能、积分点应变/应力解析检查；环向应变与 3D 本构矩阵测试；压力/体力/质量合力解析检查；自由热膨胀应力零且 `K*u_free=F_th` 一致性检查 |
| 轴对称压力载荷与结果 | `src/solid.c` 的 `ccx_solid_pressure_load` 边积分乘 `2*pi*r`；`ccx_solid_integration_results` 跳过平面应力 `zz` 覆盖并输出径向/轴向/环向分量 | 底边、内边压力合力解析检查；厚壁圆筒内压 `CAX4` 和 `CAX8` 整体位移与 Lamé 平面应力解比较（2%/0.5% 容差） |
| 轴对称初始应力几何刚度 | `src/solid.c` 的 `ccx_solid_geometric_stiffness` 采用柱坐标梯度，径向位移分量含 `N/r` 梯度，轴向位移分量不含环向梯度 | 环向应力几何刚度对称、径向块正定且轴向块零；轴向应力几何刚度径向块与轴向块相等；测试覆盖 `CAX3/CAX4/CAX6/CAX8` |
| 轴对称截面与输入边界 | `src/input.c` 的 `section_data_optional`：轴对称 `*SOLID SECTION` 厚度行可省略（默认 1），存在时校验为正且被忽略；超过一行明确报错 | 四种类型无厚度行自由热膨胀整体输入；圆筒输入带厚度行；`CAX4R` 未支持类型报错；负积分半径刚度计算报错 |

## 阶段14 Norton 蠕变材料

以下功能在阶段13之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段14节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| Norton 时间硬化蠕变材料 `*CREEP,LAW=NORTON` | `include/model.h` 的 `CcxMaterial.creep_defined/creep_a/creep_n/creep_m`；`src/model.c` 的 `ccx_model_set_creep`；`src/input.c` 的 `BLOCK_CREEP`、`handle_creep`、`parse_creep_data` | 关键字 `LAW=NORTON`、省略 `m` 默认 0、参数保存、重复/位置/温度依赖/非法系数/多行/缺数据/`LAW=USER` 错误输入，以及 `*CREEP` 与 `*PLASTIC`/`*HYPERELASTIC` 组合拒绝测试 |
| 蠕变积分点状态与向后欧拉径向回映 | `include/material_nl.h` 的 `CcxMaterialHistory.creep_strain/equivalent_creep_strain` 和 `ccx_material_solid_update_step`；`src/material_nl.c` 的 `material_norton_creep_evaluate`、`material_norton_creep_update` | 常应力单轴材料点 `m=0` 与 `m=1` 解析/向后欧拉递推应力、蠕变应变、等效蠕变应变、体积不可压缩、`A*sigma^n*t` 一致性、切线对称有限和零时间增量弹性测试 |
| 蠕变增量静力整体求解 | `src/nlgeom.c` 工作区 `committed_time`、增量时间增量传入 `nl_solid_internal` 和材料更新、材料非线性判定包含 `*CREEP` | 单轴立方体 `A=1e-3,n=1,m=0` 与 `A=1e-4,n=2,m=1` 的固定增量位移、横向收缩、反力、积分点应力和总应变解析检查；非三维实体蠕变明确报错 |

## 阶段15接触扩展：TIED 压力-过盈与 CLEARANCE 初始间隙

以下功能在阶段14之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段15节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| `*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED` | `include/model.h` 的 `CcxSurfaceInteraction.behavior_tied`；`src/model.c` 的 `ccx_model_set_surface_behavior_tied`；`src/input.c` 的 TIED 解析与数据行拒绝；`include/contact.h` 的 `CcxContactPairCache.tied`；`src/contact.c` 的 `contact_build_tie_cache` 和 TIED 接触对绑定锚点生成；`src/nlgeom.c` 的 TIED 罚刚度尺度检测 | 解析与标志保存、数据行拒绝、与 `*FRICTION`/`*CLEARANCE` 组合拒绝；双立方体 TIED 接触两侧位移连续性、顶部压缩解析值和反力平衡测试 |
| `*CLEARANCE` 初始间隙调整 | `include/model.h` 的 `CcxContactPair.clearance_defined/clearance`；`src/model.c` 的 `ccx_model_set_contact_clearance`；`src/input.c` 的 `handle_clearance`；`src/contact.c` 的逐从节点初始间隙偏移 `slave_gap_shift` 和 `contact_evaluate_node_law` 的间隙偏移 | `MASTER/SLAVE/VALUE` 解析和模型保存、缺选项/非数值/未知面/主从面不匹配/重复定义错误；位移控制双立方体 0.1 初始间隙下界面位移、压力和反力解析值检查 |

## 阶段16温度相关材料参数与输入扩展

以下功能在阶段15之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段16节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 温度相关 `*ELASTIC` 数据 | `include/model.h` 的 `CcxElasticPoint` 和 `CcxMaterial.elastic_points/elastic_point_count/elastic_temperature_dependent`；`src/model.c` 的 `ccx_model_add_elastic_point`；`src/input.c` 的 `parse_elastic_data` 多行温度解析 | 多行 `E,nu,温度` 解析、严格递增温度和重复关键字校验、混用常值/温度相关行拒绝、非法 E/ν/温度错误 |
| 温度相关 `*EXPANSION` 数据 | `include/model.h` 的 `CcxExpansionPoint` 和 `CcxMaterial.expansion_points/expansion_point_count/expansion_temperature_dependent`；`src/model.c` 的 `ccx_model_add_expansion_point`；`src/input.c` 的 `parse_expansion_data` | 多行 `alpha,温度` 和 `ZERO` 一致性、混用和重复定义拒绝，热应变 secant 公式验证 |
| 温度插值与材料解析 | `src/material.c` 的 `ccx_material_elastic_properties`、`ccx_material_expansion_coefficient`、`ccx_material_resolve_temperature`、`ccx_elastic_solid_matrix_temperature`、`ccx_elastic_axial_temperature`、`ccx_elastic_thermal_strain_temperature` | 端点截断与中点线性插值、解析副本字段、常值热应变退化、secant 热应变含 `ZERO` 参考温度 |
| 实体单元温度相关刚度与载荷 | `include/element.h` 的 `CcxSolidGeometry.node_temperature/temperature_defined` 和 `ccx_solid_geometry_set_temperature`；`src/solid.c` 的 `solid_point_temperature`、逐积分点 `solid_material_matrix`、热载荷/结果平面应力修正和沙漏温度解析 | 100 度时温度相关刚度等于 E=500、ν=0.25 常值刚度；热载荷与常值等效热载荷一致；自由热膨胀积分点应力为零 |
| 线性静力/模态/动力温度解析 | `src/analysis.c` 的 `analysis_set_solid_temperature`、`analysis_resolve_element_material` 与温度总数组；`src/dynamics.c` 的 `dyn_resolve_material` 与实体初始温度设置 | 线性静力固体自由/约束热膨胀解析解、桁架/B31/B31R/B32/B32R/壳温度相关刚度与热膨胀、初始温度模态特征值、初始温度动力响应 |
| 非线性静力温度解析 | `src/nlgeom.c` 工作区 `temperature_total`、单元缓存 `resolved_material`、`nl_solid_internal`/`nl_element_internal` 总温度参数、逐积分点材料解析与 C3D8R 沙漏温度 | 非线性自由热膨胀 Green-Lagrange 精确解、初始温度 100 下温度相关 E 与常值 E=500 拉伸结果一致、C3D8R 减缩单元一致 |
| `*HEADING` 与集合 `GENERATE` 输入 | `src/input.c` 的 `BLOCK_HEADING`/`parse_heading_data`/`handle_heading` 和 `parse_nset_data`/`parse_elset_data` 的 `set_generate` 分支 | 官方 `beamt4` 使用 `*HEADING` 和 `*NSET/ELSET,GENERATE`；自建正反向生成范围/增量/步后标题错误测试 |
| 官方 `beamt4` 温度相关材料比较 | `tests/run_official_solids.sh` 增加 `beamt4`，复用 `tests/compare_solid_examples.py` | C3D20R 悬臂梁非均匀温度场位移和单元平均应力与官方参考一致 |

## 阶段17温度相关塑性/循环硬化/蠕变曲线

以下功能在阶段16之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段17节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 温度相关 `*PLASTIC` 数据 | `include/model.h` 的 `CcxPlasticPoint.temperature`、`CcxMaterial.plastic_temperature_dependent`；`src/model.c` 的 `ccx_model_add_plastic_point_temperature`；`src/input.c` 的 `parse_plastic_data` 三字段解析 | 多温度段 `屈服应力,等效塑性应变,温度` 解析与字段保存、混用常值/温度行、温度非递增、每个温度段首点应变非零和超过三字段错误测试 |
| 温度相关 `*CYCLIC HARDENING` 数据 | `CcxMaterial.cyclic_temperature_dependent`；`src/model.c` 的 `ccx_model_add_cyclic_point_temperature`；`src/input.c` 的 `parse_cyclic_data` 三字段解析 | 混合硬化材料温度相关循环曲线解析、混用和温度非递增错误测试，温度相关混合硬化材料点验证 |
| 温度相关 `*CREEP` 数据 | `CcxCreepPoint` 和 `CcxMaterial.creep_points/creep_point_count/creep_temperature_dependent`；`src/model.c` 的 `ccx_model_add_creep_point`；`src/input.c` 的 `parse_creep_data` 四字段解析 | 多行 `A,n,m,温度` 解析、单温度点、混用带温度/无温度行、温度非递增、非正 A 错误测试 |
| 温度插值材料求值 | `src/material.c` 的 `ccx_material_creep_properties` 和 `ccx_material_resolve_temperature` 的温度标志、解析温度与蠕变参数解析；`src/material_nl.c` 的 `material_curve_block_value`、`material_curve_value_temperature`、`material_hardening_value` | 塑性/循环曲线不同温度段不同应变离散时按段求值后温度线性插值、端点截断、未解析温度报错；蠕变 A/n/m 分别温度插值、端点截断；材料点单轴塑性/混合硬化/蠕变解析解验证 |
| 非线性静力积分点温度接入 | `src/nlgeom.c` 既有逐积分点 `point_material` 温度解析路径与 `ccx_material_solid_update_step` 衔接 | 初始温度 100 的塑性立方体、`*TEMPERATURE` 加载到 100 度的塑性立方体、初始温度 100 的蠕变立方体整体位移、反力、应力和塑性/蠕变历史验证 |
| 温度相关材料解析与输入错误边界 | `src/model.c`、`src/input.c`、`src/material.c`、`src/material_nl.c` | 温度相关曲线只允许单调温度分段、段内非软化和首点零应变、常值与温度行不可混用；未按温度解析的塑性/蠕变材料点求值明确报错 |

## 阶段18离心体力载荷与 `*EL PRINT,CENT`

以下功能在阶段17之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段18节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| `*DLOAD` 数据行 `CENTRIF` 解析与模型记录 | `include/model.h` 的 `CCX_DLOAD_CENTRIF` 和 `CcxDistributedLoad.omega_squared/center/axis`；`src/model.c` 的 `ccx_model_add_centrifugal`；`src/input.c` 的 `parse_dload_data`、`apply_dload_to_element` | 单元号/集合形式、`*DLOAD,AMPLITUDE`、ω² 正性/非有限、轴向零向量、字段缺/多、未知单元/集合、缺密度、弹簧/阻尼器拒绝、重复 CENTRIF、平面轴不平行 z、CAX 轴不平行 y 和轴上点 x 非零错误测试 |
| 实体单元离心体力 | `src/solid.c` 的 `ccx_solid_centrifugal_load`；`include/element.h` 声明 | 三维/平面/轴对称及减缩单元合力、绕轴零力矩、轴对称径向 `2*pi*r` 体积分、密度/ω²/轴限制错误测试；CPS4/CPE4/CAX4/CAX8 整体解析解 |
| 桁架、梁和壳离心体力 | `src/element.c` 的 `ccx_truss_centrifugal_load`；`src/beam.c` 的 `ccx_beam_centrifugal_load`；`src/shell.c` 的 `ccx_shell_centrifugal_load`；`include/shell.h` 的 `CcxShellGeometry.origin` | 桁架形函数一致节点力、B31/B32 轴线和壳中面面积分合力、零绕轴力矩、壳局部到整体变换、旋转桁架/悬臂梁/壳条带解析与平衡测试 |
| 分析路径 | `src/analysis.c` 线性静力装配与模型校验、`src/nlgeom.c` 非线性静力外载装配、`src/dynamics.c` 动力限制、`src/analysis.c` 频率/屈曲入口 | 线性静力、静力预载后频率（离心预载提高频率）、非线性静力小载荷与线性一致、死载荷按分析步时间/振幅缩放、动力步 CENTRIF 明确报错、频率步沿用不接受新载荷错误 |
| `*EL PRINT,CENT` 输出 | `include/analysis.h` 的 `el_print_cent`；`src/input.c` 的 `parse_el_print_data` 和 `*EL FILE` CENT 拒绝；`src/output.c` 的 `write_dat_centrifugal` | `S,CENT` 同时输出、应力块之后输出离心力块、无离心载荷单元输出 0、ELSET 过滤、模态/屈曲打印拒绝；官方 `achtelc` 比较 |
| 官方 `achtelc` 算例 | `tests/run_official_solids.sh` 新增 `achtelc`；`tests/compare_solid_examples.py` 解析并比较离心力 ω² 块 | C3D20R、NSET/ELSET GENERATE、DENSITY、`*DLOAD,CENTRIF`、`*EL PRINT,S,CENT`；位移、单元平均应力和离心力块与 `achtelc.dat.ref` 一致 |

## 阶段19轴对称减缩积分单元 `CAX4R`/`CAX8R`

以下功能在阶段18之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段19节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| `CAX4R`、`CAX8R` 单元类型 | `include/element_types.h` 枚举；`src/element_types.c` 类型表项和 `ccx_element_type_is_axisymmetric`；`src/output.c` FRD 二维类型码 | 类型名称解析、节点数 4/8、二维每节点 2 自由度、轴对称标识、FRD 映射、形状函数单位分解/导数零和/正雅可比测试 |
| 轴对称减缩积分与刚度 | `src/solid.c` 的 `ccx_solid_quadrature`：`CAX4R` 原点单点积分（权重 4），`CAX8R` 2x2 高斯积分（4 点权重 1）；沿用轴对称 `2*pi*r*det(J)` 测度、环向 `N_i/r` 应变项和三维各向同性材料矩阵 | 积分点坐标与权重和、刚度对称、刚体平移/转动零力、常应变场应变能与三维本构应力、积分点结果、负半径错误测试 |
| `CAX4R` 轴对称沙漏稳定 | `src/solid.c` 的 `solid_hourglass_accumulate`/`solid_hourglass_modes`：引入 `CAX4R` 单点减缩识别，按 `2*pi*r` 体积测度积分，径向分量包含环向沙漏应变 `u_r/r` 的贡献，系数 0.01 与剪切模量缩放；`CAX8R` 不设置沙漏项 | 沙漏刚度对称、非零、对刚体平移/常应变线性场零作用、畸变几何正交性、径向能量大于轴向以确认环向项参与、随剪切模量缩放、`CAX8R` 零沙漏矩阵测试 |
| 质量、体力、热载荷与积分规则 | `src/solid.c` 的 `solid_load_quadrature` 为 `CAX4R` 返回 2x2、为 `CAX8R` 返回 3x3 完全积分规则（质量与 GRAV/CENTRIF 使用）；热载荷沿用减缩积分规则 | 畸变几何质量总量、重力合力、离心力合力与完全积分解析积分值比较；自由热膨胀场下内部力与减缩积分热载荷一致 |
| 积分点结果外推 | `src/solid.c` 的 `extrapolation_basis_family` 为 `CAX8R` 选用 4 项双线性基，`CAX4R` 单点结果常值外推 | `CAX8R` 常数场、双线性场 8 节点外推；`CAX4R` 单点常值外推测试 |
| 分析路径与整体算例 | 既有轴对称线性静力、自由热膨胀、压力、GRAV/CENTRIF、温度、约束和非零指定位移路径自动覆盖新类型；模态与动力通过既有实体质量/刚度路径接入 | `CAX4R`/`CAX8R` 厚壁圆筒内压与 Lamé 解、旋转厚壁圆筒离心解析解、自由热膨胀、均匀轴向非零指定位移解析应力、`*SOLID SECTION` 厚度行正反例；单自由度模态特征值与 `K_ii/M_ii`、单自由度阶跃动力响应与解析解；二维几何非线性仍明确拒绝 |
| 官方 `axial` 算例 | `tests/run_official_solids.sh` 新增 `axial`；`tests/compare_solid_examples.py` 增加按算例容差（位移 rel 2e-2/abs 1e-6，应力平均 rel 1e-2/abs 5e-3） | `CAX8R`、`CENTRIF`、`*SOLID SECTION` 厚度行 `1.57d0`；位移最大相对差约 1.0%、单元平均应力最大相对差约 0.46%，2 项比较通过 |

## 阶段20结果输出扩展

以下功能在阶段19之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段20节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 节点转角 `ROT` 解析与输出 | `include/analysis.h` 的 `node_print_rot`、`node_file_rot`；`src/input.c` 的 `parse_node_print_data`/`parse_node_file_data` 与 `*STEP` 复位；`src/output.c` 的 `write_dat_rotation_values`、`write_frd_rotation_values`、`write_frd_file`、`write_dat_file` | 解析标志与第二分析步复位；B31 扭转 `TL/(GJ)`、B31 悬臂端转角 `FL^2/(2EI)`、S4 壳刚体转角 DAT/FRD 解析值；几何非线性梁 ROT 输出；动力实体/梁/壳快照 ROT 与快照转角自由度一致；模态/屈曲步非空 ROT 请求拒绝 |
| 节点温度 `NT` 输出 | `include/analysis.h` 的 `node_print_nt`；`src/input.c` 的 `parse_node_print_data`（`*NODE FILE,NT` 明确拒绝、动态步 `*NODE PRINT,NT` 解析拒绝）；`src/output.c` 的 `write_dat_temperature`、`node_total_temperature` | 初始温度 20、`*TEMPERATURE` 覆盖 100、`*NSET,GENERATE` 集合展开、NSET 过滤后的 DAT 数值检查；几何非线性静力温度覆盖 DAT 输出；动力步 NT 拒绝测试 |
| `*EL FILE,PEEQ` FRD 标量输出 | `include/analysis.h` 的 `el_file_peeq`、`CcxStaticResult.nodal_equivalent_plastic_strain`；`src/input.c` 的 `parse_el_file_data` 和块结束校验；`src/nlgeom.c` 的 `nl_prepare_result`/`nl_collect_element_results` 节点外推；`src/output.c` 的 `write_frd_pe`、`write_frd_file` | 塑性立方体节点/积分点等效塑性应变 0.06 与 FRD `PE` 块逐节点一致；线性立方体 `PE` 块为零；官方块头 `-4  PE          1    1` / `-5  PE          1    1    0    0`；`*EL FILE,SDV` 明确拒绝；动力/模态步 PEEQ 拒绝 |
| 动力步线性弹性 `S`/`E` 输出 | `src/analysis.c` 的 `analysis_collect_linear_results` 抽取与公开入口 `ccx_analysis_evaluate_linear_results`；`include/analysis.h` 声明；`src/dynamics.c` 解除动力 S/E 拒绝、`dyn_output_stride` 纳入单元输出频率；`src/output.c` 的 `write_dat_dynamic_file`、`write_frd_dynamic_file` | 单自由度桁架隐式/显式解析应力/应变（E=1000、单位长度）DAT/FRD 检查；实体、B31 梁、S4 壳动力快照 S/E 与同一节点位移全约束静力结果逐积分点/节点一致，且 DAT/FRD 输出值与静力结果一致；动力 ELSET 过滤和块标题集合名；动力 PEEQ/CENT 拒绝测试 |

## 阶段9总体验证与接口清理

- 删除未使用公开接口 `ccx_model_add_element`、`ccx_model_add_section` 和 `ccx_model_constrained`；把仅在文件内部使用的 `ccx_beam_local_to_global`、`ccx_shell_local_to_global`、`ccx_contact_workspace_init` 改为静态函数并移出公共头文件。
- `*STEP,INC` 只允许用于 `*DYNAMIC` 分析步；用于 `*STATIC`、`*FREQUENCY` 或 `*BUCKLE` 时在解析阶段明确报错。`*NODE FILE`、`*EL FILE`、`*NODE PRINT`、`*EL PRINT` 的 `FREQUENCY` 限制在 `0` 到 `INT_MAX`，超出范围明确报错。
- 模态和屈曲分析在分配特征值工作数组前把请求模态数限制到实际自由方程数以内；ARPACK 仍把方程数大于 1 时的请求数限制到自由方程数减 1，避免超大请求引起无效的大规模分配或整数范围问题。
- 删除动力学入口中未使用的求解信息和工作数组变量，未改变时间积分方程、阻尼、初始条件和结果文件内容。
- 新增 `tests/check_phase9_integration.py` 并接入 `make test`，覆盖命令行错误输入无结果文件遗留、静态和动力 `.dat`/`.frd`/`.sta` 结果一致性、重复运行结果逐字节一致。
- 阶段9未新增物理功能，阶段8及此前各阶段的已知限制继续按本文件后续章节有效。

## 阶段8暂不支持与限制

- 阶段8只支持线性弹性结构动力学；动力步中带 `*STEP,NLGEOM`、`*PLASTIC`、`*HYPERELASTIC`、接触对、绑定约束或 `*TEMPERATURE` 时在动力学入口明确报错。
- 只支持单个动力分析步，或一个线性静力预载步后接一个动力步；动力步后不能继续第二个分析步。未实现模态叠加动力、模态动力、稳态/谐响应、频响、谱分析、复特征值和屈曲后动力。
- 隐式动力学采用 HHT-α/Newmark 固定目标步长，末端自动压缩最后一步命中总时间；没有基于平衡残差的自动增量回退或自适应步长控制。`DIRECT` 将步长固定为初始增量，末端不足一个步长时仍压缩命中总时间。
- 显式动力学默认采用行和集中质量和速度 Verlet/中心差分；要求多点约束变换后的集中质量保持对角，存在跨自由自由度质量耦合时明确报错。阶段24对含非零偏移梁的模型改用 `G^T diag(D_c) G` 块集中质量和逐增量 SPOOLES 质量方程求解，非偏移模型仍走既有对角质量路径。显式阻尼使用半步速度，精度低于隐式路径；不支持质量缩放、单元特征长度自动稳定步长、能量平衡检查和自适应稳定步长。
- 显式稳定步长用自由刚度矩阵的 Gershgorin 行和界除以自由对角质量估算 `omega_max`，并乘安全系数 `0.8`；该界偏保守，可能产生较多增量。刚度全为零的刚体模型使用用户步长；没有自动选择用户步长时使用 `period/1000`。
- `*DAMPING` 只支持位于 `*STEP` 之前的全局 `ALPHA`/`BETA` Rayleigh 阻尼；`STRUCTURAL`、材料相关阻尼、接触阻尼、模态阻尼和频变阻尼尚未实现。
- 初始条件仅支持节点或节点集的 `TYPE=DISPLACEMENT`/`TYPE=VELOCITY` 数据行，自由度 1 到 6；固定自由度必须为零，不活动自由度和多点约束一致性会被检查。静力预载步后不允许再给出非零初始位移。
- 动力步载荷没有振幅时在整个动力步保持全额常值（不作静力式时间比例斜坡）；带振幅时按振幅曲线在分析步时间处求值。压力、重力和接触几何不随时间更新。
- 动力学输出支持 `*NODE FILE` 的 `U`、`V`、`RF` 和 `*EL FILE` 的 `ENER`，以及 `*NODE PRINT` 的 `U`、`V`、`RF`；动力步中的 `S`、`E` 输出明确报错。`ENER` 为单元应变能 `0.5*u^T*K*u` 在单元节点间的均分结果，不等同于官方程序的单元内能/能量密度语义。
- 动力学结果快照保存位移、速度、加速度、整体动态残差和可选节点应变能；`CcxStaticResult` 的最终节点位移、转角、反力和反力矩来自末快照，应力/应变数组在动力路径为空。
- 弹簧和阻尼器单元本身无质量，所连接的自由方程必须由实体、桁架、梁或壳单元提供非零质量；缺少质量的动力自由方程明确报错。动力路径不包含材料/接触状态历史，也不支持非线性动力。

## 阶段7暂不支持与限制

- 接触只实现 `*CONTACT PAIR,TYPE=NODE TO SURFACE` 的节点到主面罚函数法；不支持 `TYPE=SURFACE TO SURFACE`、`MORTAR`、`MASSLESS`、`TIED` 压力-过盈接触、`*MODEL CHANGE`、`*CLEARANCE`、`*CONTACT PRINT`、`*CONTACT FILE` 和自适应接触控制。面面接触、实体面-面绑定和接触单元形式均未纳入。
- `*SURFACE BEHAVIOR` 只接受显式的 `PRESSURE-OVERCLOSURE=LINEAR`，数据行只允许一个正法向罚刚度字段；压强-过盈关系为 `p = -k_n g`（仅 `g<0` 时激活），不支持 `HARD`、`EXPONENTIAL`、`TIED`、默认硬接触和第二个张拉截断参数。`*FRICTION` 数据行支持摩擦系数和可选切向罚刚度，未实现防滑衰减、温度/压力相关摩擦、接触阻尼和切向松弛。
- 接触主面只支持实体或壳单元展开得到的 3、4、6、8 节点面；节点面从面按与主面相对一侧的相邻单元面面积（按面节点均分）确定代表面积，找不到时按主面总面积在从节点间均分。高度不规则网格上的从节点面积是近似分配，不是 CalculiX 的精确从面积积分。
- 接触几何在 `*STEP,NLGEOM` 下按当前构型搜索并允许有限滑动；未启用 `NLGEOM` 的接触或绑定只支持三维实体单元，并使用参考主面法向和参考面内投影的小滑动几何。接触主面与从面不能相同；任意二维实体面、梁面、非平面壳精确几何和接触表面偏移尚未验证或实现。
- `*TIE` 只支持平动自由度罚函数绑定和 `ADJUST=NO`，不支持 `ADJUST=YES`、循环对称绑定、转动自由度绑定、用户给定绑定罚刚度和基于面的精确多点约束消元。绑定罚刚度取结构初始切线最大对角值的 `1e4` 倍，可能影响病态条件。
- 接触/绑定模型只支持单个增量静力分析步；步后不能接模态、屈曲或第二分析步。模态/屈曲明确拒绝带接触或绑定的模型；线弹性静力遇到接触/绑定会自动进入增量非线性求解。
- 接触与几何/材料非线性组合路径允许接触+NLGEOM+J2 塑性，阶段7自建测试覆盖该组合；超弹性+接触、二维实体/壳接触、面面接触、滑移全模型位移控制算例和接触能量输出尚未单独验证。
- 阶段5/6的其余限制继续有效：非线性静力不支持温度载荷、`*EQUATION`、`*COUPLING`/`*KINEMATIC`、非零指定位移、重启和非线性后接模态/屈曲。接触状态结果目前只在 `CcxStaticResult` 和 `.dat` 状态表中给出，尚无 `*CONTACT PRINT/FILE` 等兼容输出。

## 阶段6暂不支持与限制

- 材料非线性只支持三维实体单元（C3D4、C3D8、C3D10、C3D20、C3D6、C3D15）；桁架、梁、壳、二维实体和连接单元不支持 `*PLASTIC` 或 `*HYPERELASTIC`，命中时明确报错。
- 塑性只实现 `*PLASTIC,HARDENING=ISOTROPIC` 的非软化分段线性屈服曲线；不支持 `HARDENING=KINEMATIC/COMBINED/USER/JOHNSON COOK`、`*CYCLIC HARDENING`、温度相关数据、负硬化斜率和非单调数据。第一个数据点的等效塑性应变必须为 0，超过最后一点的曲线按最后一段斜率线性外推。
- 小应变塑性（无 `NLGEOM`）只在所有单元均为三维实体时启用，采用小应变运动学；与桁架、梁、壳、弹簧或二维实体混用会明确报错。未启用 `NLGEOM` 的材料非线性路径不装配几何刚度。
- 启用 `NLGEOM` 的 J2 塑性采用总拉格朗日 Green-Lagrange 应变与第二 Piola-Kirchhoff 应力下的加法弹塑性分解；屈服判断在第二 Piola-Kirchhoff 应力空间进行，不等同于 CalculiX 的乘法有限应变塑性或基于 Cauchy 应力的屈服条件。大变形结果可能与官方程序明显不同；适合小到中等应变的单轴/多轴塑性验证。
- 超弹性只支持 `*HYPERELASTIC,NEO HOOKE`，参数 C10>0、D1>0，应变能为 `C10*(I1_bar-3)+(1/D1)*(J-1)^2`；不支持不可压缩/混合单元、D1=0、Ogden、Mooney-Rivlin、Arruda-Boyce、多项式、Yeoh 或其他超弹性模型。超弹性必须与 `*STEP,NLGEOM` 一起使用。
- 材料非线性静力仍不支持温度载荷、`*TEMPERATURE`、`*EQUATION`、`*COUPLING`/`*KINEMATIC`、非零指定位移、预载后接材料非线性、模态/屈曲或第二分析步；材料非线性模型用于模态/屈曲会明确报错。阶段7已加入接触和绑定，接触+NLGEOM+J2 塑性组合通过自建测试，超弹性+接触尚未单独测试。
- `*AMPLITUDE` 必须位于 `*STEP` 之前，只支持 `TIME=STEP TIME` 或 `TIME=TOTAL TIME`（当前单步下等价）；载荷在给定的时间-比例点之间线性插值，超出首/末数据点时取端点值。振幅仅用于几何/材料非线性增量静力，线性静力和模态/屈曲明确拒绝；增量目标时间被限制在振幅转折点，转折点不会被跳过。
- J2 一致切线为解析切线，包含流动方向和工程剪应变度量；Neo-Hooke 材料切线由第二 Piola-Kirchhoff 应力对 Green-Lagrange 工程应变的中心差分求得并对称化，每个积分点每次切线装配额外计算 12 次应力。
- 塑性/超弹性最终结果写入 `.dat`、`.frd`、`.sta`、`.cvg`，但只输出最终收敛状态；`CcxStaticResult` 提供积分点工程塑性应变和等效塑性应变数组，尚未增加 `*EL PRINT`/`*EL FILE` 的 `SDV`/`PEEQ` 文本输出。
- 几何非线性既有限制继续有效：二维实体、多点约束、运动耦合、温度载荷、非零指定位移、参考构型死载荷、梁/壳数值切线和结果输出限制不变。
- 阶段5记录中“材料非线性尚未实现”的限制已由阶段6补充；接触与绑定在阶段7按上述受限范围实现。

## 阶段5暂不支持与限制

- 只支持单个几何非线性静力分析步；几何非线性静力步后暂不支持模态、屈曲、预载或第二个分析步。
- 几何非线性静力暂不支持二维实体单元（CPS/CPE）、`*EQUATION`、`*COUPLING`/`*KINEMATIC`、非零指定位移和温度载荷；只支持固定零位移和集中/分布机械载荷。
- 所有无振幅机械载荷按参考构型装配为死载荷，增量过程中按时间比例线性缩放；带 `*AMPLITUDE` 的载荷按振幅曲线缩放；压力不随当前表面法向和面积更新，重力不按当前体积更新。
- 阶段5几何非线性路径中三维线弹性实体采用 St. Venant-Kirchhoff 总拉格朗日格式，积分点输出为 Cauchy 应力和工程 Green-Lagrange 应变；该格式适合有限转动和中等应变。阶段6在同一几何框架中补充了总拉格朗日 J2 塑性和 Neo-Hooke 超弹性，但未实现乘法有限应变塑性。
- 梁、壳和桁架使用共旋或当前构型运动学：梁/壳局部本构仍为小应变线弹性，梁弯曲刚度按当前弦长计算、轴向刚度按参考长度缩放；未计入梁轴向有限应变强化、截面翘曲和壳厚度方向几何非线性。
- 梁/壳切线由中心差分得到；自由方程数不超过 800 时用稠密非对称高斯消元保留非对称切线，超过 800 时回退到对称化切线和 SPOOLES。大自由度数下的共旋梁/壳切线不是完整非对称切线，收敛速度会受影响。
- 弹簧/阻尼器方向和非线性弹簧在阶段5尚未实现（接触与绑定已在阶段7按受限范围加入）；材料非线性在阶段6仅补充三维实体。SPRING1/SPRING2 在几何非线性步中保持固定方向线性关系，DASHPOT 静态贡献零刚度。非线性弹簧已由阶段55实现，当前范围与限制见阶段55节及 `records/limitations.md`。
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
- 非线性弹簧已由阶段55实现；弹簧/阻尼器方向 `ORIENTATION`、`*DASHPOT` 频率/温度相关系数和动力学中的弹簧/阻尼器刚度贡献仍未实现；阻尼器在线性静力中只校验定义并贡献零刚度。

## 阶段55非线性弹簧 `*SPRING,NONLINEAR`（最近一次验证）

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 输入解析与模型曲线 | `include/model.h` 新增 `CcxSpringCurvePoint`/`CcxSpringCurve`、`CcxElement.spring_nonlinear/spring_curve_index`、`CcxModel.spring_curves/count/capacity` 及模型曲线接口；新建 `src/model/model_spring.c`（334 行）实现 `ccx_model_set_spring_nonlinear`、`ccx_model_validate_spring_curves`、`ccx_model_has_nonlinear_spring`、`ccx_model_spring_curve_eval` 并加入 `Makefile`；`src/model/model.c` 释放曲线并在单元初始化中清零非线性标志/曲线索引；`src/input/input_internal.h`/`input_section.c`/`input.c` 扩展 `*SPRING` 解析（`NONLINEAR` 无值选项、SPRING1/2 整数自由度行、多行 `力,位移` 点对暂存、块结束时创建曲线和关联单元、解析末曲线校验） | 输入数据列顺序按旧程序 `springs.f`/`plcopy.f` 核实为 `力,位移`（第一列弹簧力、第二列相对位移/伸长）；至少 2 点，力和位移有限，位移严格递增（拒绝重复/递减），力可负可非单调，第三列温度曲线明确报未支持；SPRINGA/SPRING1/SPRING2 均支持；未知选项、`NONLINEAR=值`、缺 ELSET、不存在/空/非弹簧 ELSET、混合弹簧类型、线性刚度混用、重复定义、步内出现、缺数据/字段数错误、非有限数明确报错；线性弹簧解析/刚度行为不变；模型释放曲线、校验关联与索引 |
| 物理与求解路径 | `src/elements/connection.c` 新增 `ccx_connection_nonlinear_internal` 并在 `ccx_connection_stiffness` 中拒绝非线性弹簧按线性刚度调用；`src/analysis/nlgeom_solid.c` 的 `nl_connection_internal` 分派非线性曲线弹簧；`src/analysis/nlgeom_kinematics.c`/`nlgeom_internal.h` 在单元缓存保存模型指针；`src/analysis/analysis.c` 校验曲线；`analysis_static.c`/`analysis_eigen.c`/`dynamics.c`/`input_step.c` 明确拒绝线性静力、模态/屈曲、隐式/显式动力和第二分析步中的非线性弹簧 | 曲线按位移分段线性插值，内部断点取右侧斜率（与旧程序 `ident` 一致），低于首点保持首点力且切线为零，大于等于末点保持末点力且切线为零（端点常值外推）；压缩侧负位移按曲线（低于首点为负力/零切线）处理；SPRINGA 使用当前长度减参考长度的伸长、当前方向轴力及一致切线 `xk n⊗n + (fk/L)(I-n⊗n)`；SPRING1 作用于单节点指定全局自由度 `u_dof`，SPRING2 按 `u1_dof1-u2_dof2` 并输出等值反向节点力；接入既有几何/材料/接触非线性静力增量 Newton、线搜索、回退、振幅转折点、`*STATIC,DIRECT`、`*STEP,INC`、MPC 与结果/反力输出，弹簧不进入实体/梁壳积分点结果数组；支持与线性弹簧、桁架、实体混用（材料非线性小应变无 NLGEOM 的既有“只支持实体单元”规则保持，组合需按既有规则启用 NLGEOM）；不支持温度相关曲线、`ORIENTATION`/方向随变形更新、弹簧质量、线性静力/模态/屈曲/动力路径 |
| 官方 `spring2` 比较 | `tests/run_official_nlgeom.sh` 算例循环加入 `spring2`；`tests/compare_stage5_examples.py` 增加 `spring2` 标签并复用位移比较（rel `1e-5`/abs `1e-8`） | PASS；官方曲线 `0.,0.`/`10.,1.`/`100.,20.` 在载荷 11 下节点 2 x 位移为 `1.211111E+00`，本实现输出同为 `1.211111E+00`（解析值 `1+19/90=1.211111111...`，与参考 7 位舍入值最大绝对差约 `1.11e-7`、相对差约 `9.17e-8`）；官方算例 33→34 个、脚本实际 PASS 比较 64→65 项、`make test` 总 PASS 行 68→69；评估未加入 `spring7`（全自由度固定无非零自由方程且参考输出 RF，当前非线性求解器要求至少一个自由方程）和 `spring4`（两步静力+频率且空 `*NODE PRINT` 块当前解析拒绝），保持既有范围 |
| 自建测试与计数 | 新增 `tests/core/test_core_spring_nonlinear.c`、`tests/nlgeom/test_nlgeom_spring_nonlinear.c`、`tests/structures/test_structures_spring_nonlinear.c`、`tests/eigen/test_eigen_spring_nonlinear.c`、`tests/dynamics/test_dynamics_spring_nonlinear.c` 并加入 `Makefile`；覆盖解析正反例/曲线保存与求值/插值/断点/端点/压缩侧、SPRINGA/1/2 内力和切线（含中心差分核对）、SPRINGA 官方曲线/压缩侧/末点力/超载错误、SPRING1/SPRING2 指定自由度解析、线性弹簧串联/桁架并联/实体等效/材料非线性路径、`*STATIC,DIRECT` 四增量、`*STEP,INC` 上限、振幅转折点、强硬化线搜索、路径拒绝和输出文件 | 自建断言实际合计 41326→41464 项（+138：`test_core` 902→977、`test_structures` 11693→11696、`test_eigen` 1855→1857、`test_nlgeom` 6351→6407、`test_dynamics` 962→964；`test_solids` 10168、`test_material` 6313、`test_contact` 493、`test_beam_section` 78、`test_hyperelastic` 2511 不变）；全部既有自建测试、官方算例 34 个 65 项 PASS、阶段9集成检查 4 组回归通过 |
- `*EQUATION,REMOVE`、`*EQUATION,REMOVE ALL`、非齐次约束、`*DISTRIBUTING`、`*DISTRIBUTING COUPLING`、耦合方向 `ORIENTATION` 和耦合自由度 4 到 6（`*RIGID BODY` 的线性小变形形式已由阶段27支持，见阶段27条目；非线性组合仍不支持）。
- 非零指定位移；`*BOUNDARY` 只接受固定零位移，支持自由度 1 到 6。
- 梁/壳/连接单元上的温度载荷；温度载荷仍只用于实体单元。
- 梁截面弯曲/剪切应力分布输出、壳弯曲应力和厚度方向应力输出；梁当前输出中点轴向应力，壳当前输出中面各面内积分点的膜应力与膜应变。
- 节点转角写入 `.dat`/`.frd`；转角保存在 `CcxStaticResult.rotations` 和 `reaction_moments` 中，文本文件仍只输出三个平移分量。
- 阶段2未纳入的其余功能（如温度相关材料、非零平面偏移、离心力、非均匀压力、接触、绑定、动力学和频响等）仍以本文件后续阶段的登记为准。

遇到未列出的关键字、选项、单元类型、截面类型、载荷类别或自由度时，解析器或模型校验返回错误并停止，不忽略后继续计算。


## 阶段21壳节点厚度扩展

| 功能 | 新模块 | 主要接口 | 验证 |
| --- | --- | --- | --- |
| `*NODAL THICKNESS` 输入与模型节点厚度 | `include/model.h` 的 `CcxNode.nodal_thickness`/`nodal_thickness_defined`；`src/model.c` 的 `ccx_model_set_nodal_thickness`、`ccx_model_get_nodal_thickness`、`ccx_model_element_nodal_thickness`、`ccx_model_validate_nodal_thickness_sections`；`src/input.c` 的 `*NODAL THICKNESS` 块解析 | 支持节点号和节点集展开、多行、厚度正且有限、重复节点和未知引用报错、步内出现/空数据/未知选项拒绝、梁节点厚度多值格式拒绝；解析与字段保存测试 |
| `*SHELL SECTION,NODAL THICKNESS` | `include/model.h` 的 `CcxSection.nodal_thickness`；`src/model.c` 的 `ccx_model_add_shell_section_nodal`；`src/input.c` 的 `handle_shell_section`/`parse_shell_section_data` | 无值布尔选项，仍要求正的名义厚度行并保存标志；解析末要求截面内每个壳单元全部节点都已定义节点厚度；`*BEAM SECTION,NODAL THICKNESS` 明确拒绝；接触/绑定与壳节点厚度组合在解析末拒绝 |
| 壳逐节点厚度几何与局部厚度插值 | `include/shell.h` 的 `CcxShellGeometry.variable_thickness`/`node_thickness`、`ccx_shell_geometry_init_nodal`、`ccx_shell_thickness_at`；`src/shell.c` 的 `shell_shape_thickness` | 全部节点厚度相同时退化为统一厚度（等厚路径数值不变），否则积分点按 `t(ξ,η)=ΣN_i t_i` 插值；全部壳类型 S3/S4/S4R/S6/S8/S8R 覆盖 |
| 壳局部厚度刚度、质量、载荷与结果 | `src/shell.c` 的 `ccx_shell_stiffness`、`ccx_shell_mass`、`ccx_shell_geometric_stiffness`、`ccx_shell_gravity_load`、`ccx_shell_centrifugal_load`、`ccx_shell_thermal_load` | 膜/钻转/剪切/重力/离心/热/几何刚度按局部 `t`，弯曲刚度和转动惯量按局部 `t³/12`，压力仍只按面积积分，膜应力/应变结果定义不变；六种壳等厚等价、变厚度解析插值/解析能量/合力测试 |
| 壳分析路径接入 | `src/analysis.c`、`src/dynamics.c`、`src/nlgeom.c` 的壳几何构造分支 | 线性静力、模态、屈曲、动力和几何非线性静力壳均读取逐节点厚度；整体条带膜位移、自由热膨胀、离心/压力平衡、NLGEOM 小载荷一致性和模态/动力一致性测试 |
| 官方 `shell1lin` 比较 | `tests/compare_shell_examples.py`、`tests/run_official_structures.sh` | 比较 `.dat` 位移和单元平均应力 2 项；位移按绝对值处理壳法向/压力符号约定并采用算例容差，应力平均按算例容差；当前 19 个官方算例、44 项比较通过 |

## 阶段22表面分布压力载荷扩展

| 功能 | 新模块 | 主要接口 | 验证 |
| --- | --- | --- | --- |
| `*DSLOAD` 输入解析 | `src/input.c` 的 `BLOCK_DSLOAD`、`handle_dsload`、`parse_dsload_data` | 与 `*DLOAD` 相同的步内允许位置和 `AMPLITUDE` 选项；数据行恰为 `表面名,P,压力值`，标签 P 大小写不敏感，其他标签明确报未支持，字段/压力/表面/节点面/空面/未知选项和错误位置均报错 | 阶段22 `test_core` 正例（单元面、集合表面、多面表面、振幅关联）与错误边界测试 |
| 表面压力展开与添加 | `src/model.c` 的 `ccx_model_add_surface_pressure`、`include/model.h` 声明 | 按 `*SURFACE,TYPE=ELEMENT` 面记录逐单元生成实体/壳压力结果；实体用 `CCX_DLOAD_PRESSURE`，壳用 `CCX_DLOAD_SHELL_PRESSURE`，面 1/2 方向约定和 `face` 字段保存；重叠表面/重复载荷累加，振幅索引写入；不支持类别和空面列表明确报错 | `test_core` 字段/数量检查、`test_solids` C3D8/C3D20R、`test_structures` C3D15/S4/S8 合力与等价 DLOAD 测试 |
| 分析路径复用 | `src/analysis.c`、`src/nlgeom.c`、`src/dynamics.c`（复用既有分布载荷记录和装配路径） | 线性静力、静力预载、屈曲参考载荷、几何非线性参考构型死载荷/时间/振幅缩放、动力常值/振幅均自动覆盖；不新增载荷类型分支 | `test_solids` 线性解析、`test_structures` 线性、`test_nlgeom` 小载荷/振幅、`test_eigen` 预载/屈曲、`test_dynamics` 常值/振幅与 DLOAD 等价测试 |
| 官方 `beamd3` 比较 | `tests/run_official_solids.sh`、`tests/compare_solid_examples.py` | 只读运行官方 `beamd3`（C3D20R 梁、`*SURFACE` 的 `LAST,S2`、`*DSLOAD` `SUR1,P,-1.`），比较 `.dat` 位移和单元平均应力；沿用默认紧容差 rel 1e-4/abs 1e-8（位移）和 rel 1e-4/abs 5e-3（应力平均） | 当前 20 个官方算例、46 项比较通过；`beamd3` 位移最大相对差 0 量级，单元平均应力最大相对差约 `9.5e-6` |

## 阶段23壳截面偏移扩展

以下功能在阶段22之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段23节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| `*SHELL SECTION,OFFSET=value` 输入与模型保存 | `src/input.c` 的 `handle_shell_section`/`parse_shell_section_data`、`CcxParserState.section_offset`；`include/model.h` 的 `CcxSection.offset`；`src/model.c` 的 `ccx_model_add_shell_section_nodal_offset`（旧 `_nodal`/`_shell_section` 作为零偏移包装） | 接受任意有限数值（默认 0，正/负/零），非数值/非有限、未知选项明确报错；非零 `OFFSET` + `NODAL THICKNESS` 在解析/模型/几何阶段拒绝；`*SOLID SECTION` 非零 `OFFSET` 仍拒绝；`*BEAM SECTION` 的 `OFFSET` 选项仍按未知选项拒绝 |
| 壳几何偏移与运动学变换 | `include/shell.h` 的 `CcxShellGeometry.offset`、`ccx_shell_geometry_init_offset`、`ccx_shell_geometry_init_nodal_offset`；`src/shell.c` 的 `shell_mid_offset`、`shell_apply_offset_matrix`、`shell_apply_offset_load`、`shell_mid_displacement` | 中面相对参考面沿局部正法向偏移 `e=offset*thickness`；每节点局部变换 `u_m=u+eθ_y`、`v_m=v-eθ_x`，其余自由度不变；刚度 `K=T^T K0 T`、质量 `M=T^T M0 T`、中面载荷 `f=T^T f0`，积分点膜应变按中面位移计算；六种壳 S3/S4/S4R/S6/S8/S8R 全部覆盖 |
| 壳载荷与结果偏移化 | `src/shell.c` 的 `ccx_shell_stiffness`、`ccx_shell_mass`、`ccx_shell_geometric_stiffness`、`ccx_shell_gravity_load`、`ccx_shell_centrifugal_load`、`ccx_shell_thermal_load`、`ccx_shell_pressure_load`、`ccx_shell_integration_results` | 重力/离心/热载荷在壳中面积分后按 `T^T` 变换为参考面广义力并产生力矩；离心积分点取中面偏移位置；压力按平壳中面法向载荷处理（法向力对平面壳不产生偏移力矩）；纯弯曲中面膜应变/应力为零，未补偿参考面转动时膜应变为 `e*曲率` |
| 分析路径接入与组合限制 | `src/analysis.c`、`src/dynamics.c`、`src/nlgeom.c` 壳几何构造传入 `section->offset`；`src/input.c` 解析末接触/绑定与偏移组合拒绝；`src/nlgeom.c` 的 `model_has_shell_offset` 在几何/材料/接触非线性入口拒绝偏移壳 | 线性静力、静力预载、模态、屈曲、隐式/显式动力、线性温度、`GRAV`、`CENTRIF`、`*DLOAD P` 和 `*DSLOAD P` 路径支持；几何/材料/接触非线性与偏移组合明确报错；接触/绑定 + 偏移在解析末明确报错；零偏移路径与既有实现数值一致 |
| 测试覆盖 | `tests/test_core.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_dynamics.c`、`tests/test_nlgeom.c` | `test_core` 343 项（+30）、`test_structures` 9301 项（+779）、`test_eigen` 1322 项（+26）、`test_nlgeom` 269 项（+2）、`test_dynamics` 277 项（+12），合计 20707 项（+849）；覆盖解析错误边界、全壳类型变换等价/对称/正定刚体零力、质量惯量与平行轴项、载荷力/力矩解析与 `G^T` 关系、偏心轴载弯曲解析与正负偏移对称/比例、横向载荷中面位移等价、自由热膨胀零应力、压力/DSLOAD/离心/重力平衡、纯弯曲零膜应变、模态/屈曲一致性和动力响应一致性 |


## 阶段24梁截面偏移扩展

以下功能在阶段23之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段24节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| `*BEAM SECTION,OFFSET1/OFFSET2` 输入与模型保存 | `src/input.c` 的 `handle_beam_section`、`CcxParserState.beam_offset1/2`；`include/model.h` 的 `CcxSection.beam_offset1/2`；`src/model.c` 的 `ccx_model_add_beam_section_offset`（旧 `ccx_model_add_beam_section` 为零偏移包装） | 接受任意有限数值（默认 0，正/负/零）；非数值/非有限、未知选项明确报错；`*BEAM SECTION,OFFSET` 仍按未知选项拒绝；PIPE/BOX 非零偏移在输入和模型阶段拒绝，零偏移保持支持；与 `NODAL THICKNESS` 组合仍明确拒绝 |
| 梁重心偏移与运动学变换 | `src/beam.c` 的 `beam_centroid_offset`、`beam_apply_offset_matrix`、`beam_apply_offset_load`；`include/beam.h` 的 `ccx_beam_distributed_load_section` | 按旧程序展开约定 `r_c=(0,-OFFSET1*d1,-OFFSET2*d2)`；局部自由度 `(u_t,u_1,u_2,θ_t,θ_1,θ_2)` 下 `u_c=u_ref+θ×r_c`；`K/K_geo` 执行 `T^T K0 T`、`M` 执行 `T^T M0 T`，零偏移直接跳过；B31/B32/B31R/B32R 与 RECT/CIRC 全覆盖 |
| 梁载荷与轴向结果偏移化 | `src/beam.c` 的 `ccx_beam_stiffness`、`ccx_beam_mass`、`ccx_beam_geometric_stiffness`、`ccx_beam_distributed_load_section`、`ccx_beam_gravity_load`、`ccx_beam_centrifugal_load`、`ccx_beam_thermal_load`、`ccx_beam_axial_results` | 分布载荷 P1/P2、重力、热载荷在重心轴形成广义力后按 `T^T` 变换并产生节点力矩；离心积分点位置计入 `r_c`；轴向结果按重心轴向位移计算；零偏移与旧接口数值一致 |
| 分析路径、显式质量与组合限制 | `src/analysis.c`、`src/dynamics.c`、`src/nlgeom.c`、`src/input.c`；`src/dynamics.c` 的 `model_has_beam_offset`、`dyn_build_explicit_mass`/`dyn_beam_offset_transform`；`src/nlgeom.c` 的 `model_has_beam_offset` | 线性静力、静力预载、模态、屈曲、隐式/显式动力、线性温度、`GRAV`、`CENTRIF`、`*DLOAD P1/P2` 支持偏移；显式动力对偏移梁按 `G^T diag(D_c) G` 构造块集中质量并逐增量用 SPOOLES 求解质量方程（非偏移显式路径不变）；几何/材料/接触非线性与偏移组合明确报错；接触/绑定 + 偏移在解析末拒绝 |
| 测试覆盖 | `tests/test_core.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_nlgeom.c`、`tests/test_dynamics.c` | `test_core` 389 项（+46）、`test_structures` 9888 项（+587）、`test_eigen` 1358 项（+36）、`test_nlgeom` 271 项（+2）、`test_dynamics` 295 项（+18），合计 21396 项（+689）；覆盖解析错误边界、全梁类型变换等价/刚体/质量惯量、四类载荷解析与 `G^T`、偏心弯曲解析与正负偏移对称/比例、纯弯曲零重心轴向应变、自由热膨胀零应力、重力/离心平衡、模态/屈曲/预载一致性和隐式/显式动力一致性 |

## 阶段25非线性静力非实体温度载荷扩展

以下功能在阶段24之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段25节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 非实体单元平均温度与温度相关材料更新 | `src/nlgeom.c` 的 `CcxNlElementCache` 新增 `base_material`、`average_initial_temperature`、`material_temperature`、`material_temperature_valid`；新增 `nl_update_element_temperature_material` | 按单元平均总温度更新温度相关 `*ELASTIC`/`*EXPANSION`（B32/B32R 使用 (1,4,1)/6 权重，其余算术平均），膨胀系数转换为平均温度区间 secant 等效系数；壳在材料温度变化后重建参考局部刚度，梁/桁架内力实时使用当前材料；常材料路径与初始温度解析保持原行为 |
| 桁架非线性热应变与切线 | `src/nlgeom.c` 的 `nl_truss_internal`、结果收集 | 机械 Green-Lagrange 应变扣除两节点平均热应变，`S=E*(e_GL-alpha_eff*ΔT)`，解析切线含当前第二 Piola-Kirchhoff 应力；自由热膨胀精确解 `λ=sqrt(1+2*alpha_eff*ΔT)`，约束热应力 `-E*alpha_eff*ΔT` |
| 梁非线性热应变与内力 | `src/nlgeom.c` 的 `nl_beam_force_only`、`nl_numerical_tangent`、`nl_beam_internal`、结果收集 | 共旋局部小应变中扣除加权平均温差热应变，仅轴向项；局部热轴力 `N=E*A*alpha_eff*ΔT` 一致节点力（B31 两端、B32 两端加中点零），按当前共旋轴变换并进入数值切线；自由膨胀端部位移 `alpha_eff*ΔT*L0`，约束轴向应力 `-E*alpha_eff*ΔT` |
| 壳非线性膜热应变与内力 | `src/nlgeom.c` 的 `nl_shell_force_only`、`nl_shell_internal`、结果收集；复用 `ccx_shell_thermal_load`/`ccx_shell_global_to_local` | 局部膜内力扣除积分点形函数插值温差乘单元平均 secant 系数的各向同性膜热应变，弯曲/横向剪切不含热应变，S4R/S8R 积分规则和钻转稳定保持既有；自由膨胀面内均匀，约束双轴热应力 `-E*alpha_eff*ΔT/(1-ν)` |
| 分析路径与组合限制 | `src/nlgeom.c` 的 `nl_validate_geometry`、`nl_assemble_system`、`nl_collect_element_results` | 非线性静力温度扩展到桁架 T3D2、B31/B32/B31R/B32R 和 S3/S4/S4R/S6/S8/S8R；`*TEMPERATURE` ramp、`*STATIC,DIRECT`、`*STEP,INC`、线搜索/回退/收敛提交沿用；温度+机械/离心/重力/压力/分布载荷组合；超弹性温度、二维/轴对称、连接单元、非实体材料非线性以及非实体温度+接触/绑定明确拒绝；三维实体逐积分点温度路径不变 |
| 测试覆盖 | `tests/test_nlgeom.c` | `test_nlgeom` 271 增至 692 项（+421），合计 21396 增至 21817 项；覆盖解析/错误边界、自由/约束热膨胀、温度相关平均温度与 B32 权重、小载荷线性/非线性一致性、DIRECT 大温差多增量历史、温度相关 E 刚度变化、节点厚度壳和组合限制；阶段25未新增官方算例，既有 20 个官方算例、46 项比较全部回归通过 |

## 阶段27线性刚性体约束扩展

以下功能在阶段26目录重构之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段27节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| `*RIGID BODY` 输入解析与模型保存 | `src/input/input_rigid.c` 的 `handle_rigid_body`；`src/input/input_internal.h` 声明；`src/input/input.c` 关键字分派和解析末组合校验；`include/model.h` 的 `CcxRigidBody` 和 `CcxModel.rigid_bodies/rigid_body_count/rigid_body_capacity`；`src/model/model_rigid.c` 的 `ccx_model_add_rigid_body` | 必须位于 `*STEP` 前，只接受并强制要求 `NSET`、`REF NODE`、`ROT NODE`；`ELSET` 明确报未支持，未知选项/缺项/非整数节点号/未知节点或集合/空集合/数据行/步内出现/重复依赖自由度明确报错；支持多块、节点集展开、集合内 REF/ROT 节点按旧语义跳过、REF 与 ROT 相同节点；记录由模型拥有并在 `ccx_model_free` 释放 |
| 线性刚性体 MPC 方程生成 | `src/model/model_rigid.c` 的 `ccx_model_add_rigid_body`；`include/model.h` 声明 | 对每个非 REF/ROT 从节点生成 `u_j(node)-u_j(ref)-Σ_k c_jk q_k=0`，`r=x_node-x_ref`、`c q=r×q`（反对称系数矩阵 `[[0,-r_z,r_y],[r_z,0,-r_x],[-r_y,r_x,0]]`），`q` 为 ROT NODE 1～3 自由度；REF 坐标为转动中心、ROT 坐标不进入系数；方程追加到既有 `CcxModel.equations`，依赖自由度重复检查并支持既有链式消元 |
| 自由度类别与组合校验 | `src/model/model_rigid.c` 的 `ccx_model_validate_rigid_bodies`；`src/input/input.c` 解析末组合校验；`src/analysis/analysis.c` 的 `ccx_analysis_validate_model`；`src/analysis/analysis_static.c`、`analysis_eigen.c`、`dynamics.c`、`nlgeom.c` 入口拒绝 | 从节点必须为仅含三个平移自由度的三维实体/三维桁架节点；梁、壳、二维/轴对称实体节点和使用 4～6 自由度的弹簧/阻尼器节点明确报错；`*STEP,NLGEOM`、材料非线性、接触/绑定、模态、屈曲、动力及线性静力预载后续分析明确报错；非零指定位移与 MPC 既有组合拒绝规则继续生效 |
| 线性静力路径接入 | 复用 `src/analysis/analysis.c` 的 `ccx_analysis_build_active_mask`/`ccx_model_has_nonzero_constraint` 和 `analysis_static.c` 的依赖自由度递归消元、载荷/温度投影与反力恢复；`src/analysis/analysis_results.c` 的结果恢复 | REF/ROT 主自由度即使没有单元连接也通过方程项进入活动掩码；`*CLOAD`（REF/ROT 节点）、`*DLOAD` 压力/重力/离心、温度和 `*EQUATION` 链均按既有装配经展开系数投影；NSET 节点位移/反力按消元恢复，固定支座反力与力矩满足平衡，ROT 节点 1～3 自由度按广义转角/广义力矩解释 |
| 测试覆盖 | `tests/test_structures.c` 新增刚性体输入/方程与整体测试、`tests/compare_rigidbody_examples.py`、`tests/run_official_solids.sh` | `test_structures` 由 9888 增至 10015 项（+127），合计 21817 增至 21944 项；覆盖解析正例/错误边界、方程系数与刚体位移场、REF 转动中心、重复/冲突/非法组合、双桁架解析（力矩、REF 集中力、温度、链式方程、非零边界拒绝、方程冲突）、C3D8 立方体顶面刚性体力矩与重力、反力/力矩平衡及官方 `beamprb` 逐节点位移比较（1 项，最大相对差 `1.025e-6`、最大绝对差 `1.000e-10`）；当前 21 个官方算例、47 项比较通过 |

## 阶段28结果输出补全扩展

以下功能在阶段27之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段28节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| `*NODE FILE,NT` 解析与复位 | `include/analysis.h` 的 `CcxAnalysisSpec.node_file_nt`；`src/input/input_output.c` 的 `parse_node_file_data`；`src/input/input.c` 的 `BLOCK_NODE_FILE` 输出项校验；`src/input/input_step.c` 的新分析步标志复位 | `*NODE FILE` 接受 `NT` 并与 `U`、`ROT`、`V`、`RF` 共存，未知分量继续报错；新分析步复位 `node_file_nt`；模态/屈曲步在 `src/analysis/analysis_eigen.c` 沿用非空 FRD 输出拒绝规则 |
| 静态/非线性 FRD 温度标量块 | `src/output/output_frd.c` 的 `write_frd_ndtemperature`；`src/output/output_dat.c` 的 `output_node_total_temperature`；`src/output/output_internal.h` 声明 | 线性静力和非线性静力写出 `-4  NDTEMP      1    1` / `-5  NDTEMP      1    1    0    0` 标量块，节点值为初始温度加当前步 `*TEMPERATURE` 覆盖值（与 `*NODE PRINT,NT` 一致）；无温度场输出初始温度或零且仍写出块；输出顺序为 `DISP`、`ROT`、`NDTEMP`、`STRESS`、`TOSTRAIN`、`PE`、`FORC` |
| 动力 `*NODE FILE,NT` 与 `*NODE PRINT,NT` | `src/output/output_frd.c` 的 `write_frd_dynamic_file`；`src/output/output_dynamic.c` 的 `write_dat_dynamic_file`；`src/analysis/dynamics.c` 移除动力 NT 拒绝；`src/analysis/dynamics_state.c` 的 `dyn_output_stride` 纳入节点温度输出 | 隐式/显式动力按节点文件/节点打印频率在每个输出快照写出 NDTEMP 块和 `temperatures` DAT 块，值取模型节点初始温度（与动力刚度按初始温度解析一致）；线性静力预载含温度时预载温度只影响预载分析，动力阶段仍按节点初始温度输出并在 records 说明；节点打印 `NSET` 过滤沿用 `write_dat_temperature` |
| 动力 `*EL PRINT,PEEQ` 与 `*EL FILE,PEEQ` | `src/output/output_dynamic.c` 的 `write_dat_peeq` 调用；`src/output/output_frd.c` 的 `write_frd_pe` 支持无结果数组时零块；`src/analysis/dynamics.c` 移除动力 PEEQ 拒绝；`src/analysis/dynamics_state.c` 的 `dyn_output_stride` 纳入单元 PEEQ 输出 | 动力仅线性弹性、无塑性/材料历史，`.frd` 每个单元文件输出快照写出零 `PE` 块，`.dat` 按单元打印频率和 ELSET 过滤写出零 `equivalent plastic strain` 块；`CENT` 动力仍明确拒绝，`SDV` 仍明确报错；模态/屈曲步拒绝新增判断沿用既有规则 |
| 测试覆盖 | `tests/test_core.c`、`tests/test_eigen.c`、`tests/test_nlgeom.c`、`tests/test_dynamics.c` | `test_core` 389 增至 407（+18）、`test_eigen` 1358 增至 1360（+2）、`test_nlgeom` 692 增至 695（+3）、`test_dynamics` 295 增至 332（+37），合计 21944 增至 22004 项（+60）；覆盖静态初始/覆盖/默认零值 NDTEMP、非线性目标温度 NDTEMP、模态/屈曲拒绝、未知分量错误、隐式/显式动力 NT 值与多快照及 NSET 过滤、动力 PEEQ 多快照/频率/ELSET 零块及 CENT/SDV 拒绝；阶段28未新增官方算例，既有 21 个官方算例、47 项比较全部回归通过 |

## 阶段29二维平面应变与轴对称小应变 J2 塑性扩展

以下功能在阶段28之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段29节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 二维实体类型与校验扩展 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_material_supported`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry`；`src/analysis/nlgeom_internal.h` 声明 | 允许 `CPE3/CPE4/CPE6/CPE8` 和 `CAX3/CAX4/CAX6/CAX8` 的 `*PLASTIC`（各向同性/随动/混合、`*CYCLIC HARDENING`、温度相关曲线）；`*STEP,NLGEOM` 二维仍以“二维实体”报错；`CPS*`、`CPE4R`/`CAX4R`/`CAX8R` 等二维减缩单元材料非线性明确报错；二维 `*HYPERELASTIC`、二维 `*CREEP` 明确报错；二维接触/绑定仍明确报错；`nl_solid_internal` 入口再次拒绝非支持二维类型 |
| 二维应变构造与 B 矩阵 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_measure_2d`、`nl_solid_b_matrix_2d`、`nl_solid_internal` | 平面应变构造 `[εxx,εyy,0,γxy,0,0]` 应变并按厚度积分；轴对称构造 `[εrr,εyy(轴向),εrr(环向),γr z,0,0]`（环向 `N_i/r` 填入径向自由度）并按 `rule_weight*detJ*2*pi*r` 积分，积分点半径必须为正且有限；二维实体调用既有三维 `ccx_material_solid_update_step` 完成 J2 更新 |
| 二维内力、切线与测度装配 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal`；复用 `src/analysis/nlgeom_assembly.c` 的二维自由度映射和增量/线搜索框架 | `f_j += Σ_k B[k][j] σ_k * weight`、`K_ij += Σ_k B[k][i] D_kl B[l][j] * weight`；平面应变仅平面内 B 行/3x3 子块参与内力切线但完整计算并输出 σzz，轴对称含环向项和 `2*pi*r` 权重；`*STATIC,DIRECT`、`*STEP,INC`、振幅、收敛/回退和材料历史提交/回滚沿用既有框架 |
| 二维温度、热应变、历史与结果输出 | `src/analysis/nlgeom_solid.c` 的逐积分点温度解析与 `ccx_elastic_thermal_strain_temperature` 调用；`src/analysis/nlgeom.c`、`nlgeom_results.c` 的历史/结果路径；`src/output/output_*.c` 既有输出 | 初始温度和 `*TEMPERATURE` ramp 按积分点总温度解析温度相关 `*ELASTIC`/`*EXPANSION`/`*PLASTIC`/`*CYCLIC HARDENING`，热应变从机械应变扣除（平面应变 `εzz=0` 与轴对称环向同理）；材料历史按二维积分点数 `state_offset` 正确提交/回滚；积分点应力/应变/塑性应变/PEEQ、节点外推/平均、`.dat`/`.frd`、`ROT`/`NT`、`*NODE PRINT`/`*EL FILE` 覆盖二维实体 |
| 测试与官方算例 | `tests/test_material.c` 新增 `test_2d_plastic_element_types`、`test_plane_strain_plastic_cycle_and_output`、`test_plane_strain_vs_3d_cyclic`、`test_axisymmetric_plastic_uniaxial_and_hoop`、`test_2d_plastic_temperature`、`test_2d_plastic_rejections`、`test_2d_plastic_linear_regression` | `test_material` 由 1476 增至 2557 项（+1081），自建断言合计由 22004 增至 23085 项；覆盖全部 8 种二维实体正例与材料点一致性、平面应变条带加载-卸载-再加载/卸载残余/切线/输出、与三维同构循环路径的随动/混合硬化对比、轴对称单轴拉伸/压缩与 `2*pi*sigma_theta` 环向反力、初始温度/温度 ramp 与重放、二维错误边界及线性/未屈服非线性回归；阶段29未新增官方算例，保持 21 个官方算例、47 项比较全部回归通过；阶段9集成检查 4 组通过 |

## 阶段30平面应力实体小应变 J2 塑性扩展

以下功能在阶段29之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段30节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 平面应力类型与校验扩展 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_material_supported`（加入 `CPS3/CPS4/CPS6/CPS8`）、局部 `nl_solid_plane_stress_type`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 错误消息 | 完全积分 `CPS3/CPS4/CPS6/CPS8` 的 `*PLASTIC`（各向同性/随动/混合、`*CYCLIC HARDENING`、温度相关曲线/温度 ramp）通过；`CPS4R`/`CPE4R`/`CAX4R`/`CAX8R` 等二维减缩单元、二维 `*HYPERELASTIC`/`*CREEP`、二维 `*STEP,NLGEOM`、二维接触/绑定明确报错；`CPE*`/`CAX*` 阶段29路径回归不变 |
| 平面应力 J2 更新与缩聚切线 | `include/material_nl.h` 新增 `ccx_material_plane_stress_update`；新增 `src/materials/material_plane_stress.c`（加入 `Makefile`）实现 `material_plane_stress_evaluate`、`material_plane_stress_root` 和公开平面应力更新函数；`src/materials/material_nl.c` 的 `material_j2_evaluate_hardening` 二分回映容差由 `1e-14` 收紧到 `1e-16` | 输入机械平面内应变 `[εxx,εyy,γxy]` 与已提交历史，嵌套既有三维材料更新，以弹性横向收缩初值做带步长限制 Newton（失败时对称区间二分）求机械面外应变使 `σzz=0`；输出 `stress[2]=stress[4]=stress[5]=0`，历史取根处更新结果；面内 3x3 切线由 `D_ij - D_i2 D_2j/D_22` 缩聚并对称化（`D_22` 过小时退化为面内中心差分），其余切线条目为零 |
| 平面应力单元装配、温度、历史和输出 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 平面应力分支；复用二维 B 矩阵/积分测度、`ccx_material_resolve_temperature`、`ccx_elastic_thermal_strain_temperature`、历史提交/回滚、`ccx_solid_extrapolate_to_nodes` 及 `.dat`/`.frd` 输出 | 仅使用二维 B 矩阵平面内行装配内力和缩聚切线，体积权重为 `rule_weight*detJ*厚度`；积分点输出六分量中 `σzz=0`，`εzz=机械面外应变+热应变`（与线性平面应力弹性约定一致）；各向同性热应变从机械应变扣除，温度相关 `*ELASTIC`/`*EXPANSION`/`*PLASTIC`/`*CYCLIC HARDENING` 逐积分点解析；`trial_history`/增量提交、节点外推/平均、`PEEQ`、`ROT`/`NT` 输出沿用阶段29 |
| 测试与官方算例 | `tests/test_material.c` 新增 `test_plane_stress_element_types`、`test_plane_stress_material_points`、`test_plane_stress_cycle_and_output`、`test_plane_stress_temperature`，扩展 `test_2d_plastic_rejections` | `test_material` 由 2557 增至 3387 项（+830），自建断言合计由 23085 增至 23915 项；覆盖全部 4 种 CPS 类型正例、随动/混合/循环硬化、温度相关/初温/温度 ramp、等双轴/多轴剪切、加载-卸载-再加载、反向循环与三维更新一致性、缩聚切线对称和中心差分、CPS4/CPS8 整体解析循环、CPS3/CPS6 一致性、自由热膨胀、DAT/FRD/PEEQ/ROT/NT/节点外推和错误边界；阶段30未新增官方算例，保持 21 个官方算例、47 项比较、阶段9集成检查 4 组全部回归通过 |

## 阶段31二维减缩积分实体小应变 J2 塑性扩展

以下功能在阶段30之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段31节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 二维减缩类型与校验扩展 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_material_supported`（加入 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`）、`nl_solid_plane_stress_type`（加入 `CPS4R`）、局部 `nl_solid_reduced_2d_hourglass_type`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 错误消息 | `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R` 的 `*PLASTIC`（各向同性/随动/混合、`*CYCLIC HARDENING`、温度相关曲线、初始温度和 `*TEMPERATURE` ramp）通过；二维 `*STEP,NLGEOM`、二维 `*HYPERELASTIC`/`*CREEP`、二维接触/绑定仍明确报错；阶段29/30 完全积分二维/三维塑性路径不变 |
| 减缩积分、非线性沙漏内力与切线 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 复用 `ccx_solid_quadrature`/`ccx_solid_hourglass_stiffness`；新增单点二维类型判定 `nl_solid_reduced_2d_hourglass_type` | `CPS4R`/`CPE4R`/`CAX4R` 使用原点单点积分（权重 4）并在单点本构后按参考构型累加 `K_hg*u` 内力和常切线 `K_hg`（与线性静力刚度一致；CAX4R 含环向 `u_r/r` 项和 `2*pi*r` 测度；温度相关材料按节点平均温度解析剪切模量）；`CAX8R` 使用 2x2 四点积分且不设沙漏项；受力 `CPS4R` 走阶段30平面应力缩聚更新，`CPE4R` 按平面应变 B 行和厚度测度，`CAX4R`/`CAX8R` 按轴对称 B 行和 `2*pi*r` 测度 |
| 历史、温度与结果输出 | `src/analysis/nlgeom.c`、`nlgeom_results.c` 的既有历史/积分点结果路径；`src/elements/solid_results.c` 既有外推；`src/output/output_*.c` 既有输出 | 材料历史按实际积分点数（`CPS4R`/`CPE4R`/`CAX4R` 1 点，`CAX8R` 4 点）分配并提交/回滚；温度按积分点总温度解析温度相关 `*ELASTIC`/`*EXPANSION`/`*PLASTIC`/`*CYCLIC HARDENING` 并扣除热应变；积分点结果按实际点数输出，单点常值外推、`CAX8R` 四点双线性基外推，`.dat`/`.frd`、`PEEQ`、`ROT`/`NT` 沿用既有路径；线弹性减缩二维单元刚度/质量/载荷/结果不变 |
| 测试与官方算例 | `tests/test_material.c` 新增 `test_2d_reduced_plastic_element_types`、`test_2d_reduced_hourglass`、`test_2d_reduced_cycle_and_output`、`test_2d_reduced_axisym_and_cylinder`、`test_2d_reduced_temperature`，更新 `test_2d_plastic_rejections` | `test_material` 由 3387 增至 4446 项（+1059），自建断言合计由 23915 增至 24974 项；覆盖四种类型×三种硬化的正例、积分点数量与材料点一致性、减缩/完全积分均匀应变场一致、沙漏对称/零作用/正稳定能量/CAX4R 环向项、线性与高屈服非线性路径含沙漏载荷结果一致、组合载荷塑性、畸变网格与阶跃位移收敛、CPS4R/CPE4R 循环与输出、CAX4R/CAX8R 单轴/环向/厚壁圆筒塑性对比与 CAX8R 外推、初温与温度 ramp/重放/输出及错误边界；阶段31未新增官方算例，保持 21 个官方算例、47 项比较和阶段9集成检查 4 组全部回归通过 |

## 阶段32二维实体 Norton 蠕变扩展

以下功能在阶段31之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段32节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 二维蠕变类型与校验扩展 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 移除二维 `*CREEP` 拒绝分支；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 移除二维蠕变拒绝并同步材料非线性单元类别错误消息；`src/materials/material_plane_stress.c` 移除平面应力 `*CREEP` 拒绝分支 | 全部 16 种二维实体（平面应变 `CPE3/CPE4/CPE4R/CPE6/CPE8`、平面应力 `CPS3/CPS4/CPS4R/CPS6/CPS8`、轴对称 `CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R`）支持 `*CREEP,LAW=NORTON` 小应变材料非线性静力；二维 `*STEP,NLGEOM`、二维 `*HYPERELASTIC`、二维接触/绑定、`*CREEP` 与 `*PLASTIC`/`*HYPERELASTIC` 组合仍明确拒绝；三维蠕变和二维 J2 塑性路径保持回归 |
| 二维本构更新与平面应力面外应变 | 复用 `src/materials/material_nl.c` 的 `ccx_material_solid_update_step`/Norton 更新；`src/materials/material_plane_stress.c` 的 `ccx_material_plane_stress_update`、`material_plane_stress_root` | 平面应变按 `[εxx,εyy,0,γxy,0,0]`、轴对称按 `[εrr,εyy(轴向),εθθ,γr z,0,0]` 调用三维 Norton 更新；平面应力把机械平面内应变、已提交历史和增量时间/分析步时间传入嵌套标量 Newton+二分求解 φ(εzz)=0，机械面外应变满足 σzz=0，蠕变历史含 `creep_strain`/`equivalent_creep_strain`，缩聚 3x3 一致切线；支持 m=0、m>0、零/负时间增量退化、弹性/蠕变状态和温度相关 A/n/m 插值 |
| 单元装配、测度、温度、历史与结果 | `src/analysis/nlgeom_solid.c` 的二维 B 矩阵/积分测度/平面应力分支；`src/analysis/nlgeom.c`、`nlgeom_results.c` 的既有温度、历史与结果路径；`src/elements/solid_results.c` 既有外推；`src/output/output_*.c` 既有输出 | 沿用二维 B 行、厚度或 `2*pi*r` 体积权重、面内切线缩聚；平面应变/轴对称使用完整六分量材料更新，平面应力输出 `σzz=0` 且 `εzz=机械面外应变+热应变`；温度按积分点总温度解析温度相关 `*CREEP`/`*ELASTIC`/`*EXPANSION` 并以 secant 形式扣除热应变；历史按 `ccx_solid_quadrature` 实际积分点数分配并提交/回滚；单点减缩 `CPS4R`/`CPE4R`/`CAX4R` 沿用参考构型沙漏内力和常切线（CAX4R 含环向项），`CAX8R` 2x2 无沙漏；积分点应力/应变、节点外推、`.dat`/`.frd`、`PEEQ`（保持零）、`ROT`/`NT` 沿用既有约定 |
| 测试与官方算例 | `tests/test_material.c` 新增 `test_2d_creep_element_types`、`test_2d_creep_constant_load`、`test_2d_creep_plane_strain_fixed_lateral`、`test_2d_creep_material_points`、`test_2d_creep_time_increments`、`test_2d_creep_temperature`、`test_2d_creep_axisym_cylinder`、`test_2d_creep_reduced_hourglass`、`test_2d_creep_rejections`，并更新 `test_2d_plastic_rejections` | `test_material` 由 4446 增至 5978 项（+1532），自建断言合计由 24974 增至 26506 项；覆盖全部 16 种二维实体 m=0/n=2+m=1 常轴力解析与位移/反力/外推、平面应变自由横向与固定横向解析、平面应力面外应变、平面应力材料点递推/退化/切线中心差分、温度相关初温与温度 ramp 重放、自由热膨胀 secant 热应变、固定增量/自适应时间传递、厚壁圆筒 CAX4R-CAX4 和 CAX8R-CAX8 对比、CAX8R 外推、减缩沙漏弹性对照与有限蠕变、组合/几何非线性/接触拒绝及三维回归；阶段32未新增官方算例（官方二维蠕变算例依赖未支持组合/多步/正交弹性等），保持 21 个官方算例、47 项比较和阶段9集成检查 4 组全部回归通过 |

## 阶段33二维平面应变与轴对称完全积分实体几何非线性静力扩展

以下功能在阶段32之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段34节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 二维大变形类型与校验扩展 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_nlgeom_supported`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry`；`src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 入口校验 | `*STEP,NLGEOM` 线弹性仅支持完全积分平面应变 `CPE3/CPE4/CPE6/CPE8` 和轴对称 `CAX3/CAX4/CAX6/CAX8`；平面应力 `CPS3/CPS4/CPS6/CPS8`、二维减缩单元（`CPE4R`/`CPS4R`/`CAX4R`/`CAX8R`）、二维 NLGEOM 与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`/温度载荷/接触/绑定组合均明确报错 |
| 二维 StVK 几何非线性内核 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 二维大变形分支；复用 `nl_solid_measure_2d`、三维材料更新与既有增量框架 | 总拉格朗日 Green-Lagrange 应变和第二 Piola-Kirchhoff 应力；平面应变 `Fzz=1`、`Ezz=0` 和面内剪切；轴对称当前半径 `r_cur=ΣN_i(r_i+u_ri)`、`λθ=r_cur/r_ref`、`Eθθ=0.5(λθ²-1)`、参考构型 `2*pi*r_ref` 体积权重，参考/当前半径正性检查；材料切线加几何切线（轴对称含 `Sθθ*N_a*N_b/R²` 环向项），变形后 Cauchy 应力 `F*S*F^T/J`；复用既有增量 Newton、线搜索、增量回退、`*STATIC,DIRECT`、`*STEP,INC`、振幅、参考构型死压力/重力/离心、齐次 MPC/非零指定位移和 `.dat`/`.frd`/`.sta`/`.cvg` 输出路径 |
| 测试与官方算例 | `tests/test_nlgeom.c` 新增 `test_2d_nlgeom_element_types`、`test_2d_nlgeom_rejections`、`test_2d_nlgeom_plane_strain_analytical`、`test_2d_nlgeom_axisymmetric_analytical`、`test_2d_nlgeom_objectivity`、`check_2d_nlgeom_internal_tangent`、`test_2d_nlgeom_tangent_energy`、`test_2d_nlgeom_geometry_errors`、`test_2d_nlgeom_loads_and_increments`、`test_2d_nlgeom_results_output`、`build_2d_axisym_cylinder_input`、`test_2d_nlgeom_thick_cylinder_and_cutback`、`test_2d_nlgeom_mpc`，并更新 `test_nlgeom_errors` | `test_nlgeom` 由 695 增至 1165 项（+470），自建断言合计由 26506 增至 26976 项；覆盖 8 种单元正例与错误边界/组合拒绝、小载荷与线性静力一致、平面应变双轴/单轴和轴对称均匀拉伸解析、刚体有限转动/轴向平移客观性、材料与几何切线对称/中心差分一致及 `f·u` 能量共轭、积分点 Green-Lagrange 应变与 Cauchy 应力及节点外推/DAT/FRD 输出、压力/重力/离心/振幅/DIRECT/多增量/切回/线搜索、厚壁圆筒网格收敛、齐次 MPC 及非零指定位移组合拒绝；阶段33未新增官方自动算例，保持 21 个官方算例、47 项比较和阶段9集成检查 4 组全部回归通过 |
| 官方算例说明 | 官方 `test/` 中 `ax6.inp`（CAX6、纯线弹性 `*STEP,NLGEOM`、`*CLOAD`）经手工试算与参考位移最大绝对差约 `2e-9`，可作后续自动比较候选，本阶段按要求未纳入；`axiplane.inp` 含平面应力 `CPS8`，`ring*.inp`/`plate.inp` 含接触、温度或减缩单元等未支持组合，均未纳入 | 保持 21 个官方算例、47 项比较；阶段33未新增官方自动算例 |

## 阶段34平面应力完全积分实体几何非线性及官方 ax6 自动比较扩展

以下功能在阶段33之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段34节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 平面应力大变形类型与校验扩展 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_nlgeom_supported` 加入 `CPS3/CPS4/CPS6/CPS8`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 与 `nl_solid_internal` 入口错误消息同步 | `*STEP,NLGEOM` 线弹性支持完全积分平面应变、平面应力和轴对称共 12 种二维单元；`CPS4R` 等二维减缩单元、二维 NLGEOM 与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`/温度/接触/绑定组合仍明确拒绝 |
| 平面应力 StVK 内核与输出 | `src/analysis/nlgeom_solid.c` 新增局部 `nl_solid_plane_stress_stvk`（由 `Szz=0` 求 `Ezz` 和 `λz=sqrt(1+2Ezz)`，校验 `1+2Ezz>0`）与 `nl_solid_plane_stress_tangent`（`D_ab-D_a2 D_2b/D_22` 缩聚），并接入 `nl_solid_internal` 的二维大变形分支 | 面内 2x2 变形梯度、面内及面外 Green-Lagrange 应变、第二 Piola 应力、缩聚平面内材料切线加面内几何切线；`F=[[F_in,0],[0,λz]]` 的 `J=det(F_in)*λz` 正性检查；积分点 Cauchy 应力 `F*S*F^T/J` 且 `σzz≈0`；节点外推/平均、`.dat`/`.frd`/`.sta`/`.cvg` 沿用既有路径 |
| 测试扩展 | `tests/test_nlgeom.c` 新增 `nl_2d_cps_type_names/nl_2d_cps_meshes/nl_2d_cps_block_mesh_text`、`test_2d_nlgeom_plane_stress_types`、`test_2d_nlgeom_plane_stress_analytical`、`test_2d_nlgeom_plane_stress_loads_and_increments`、`test_2d_nlgeom_plane_stress_results_output`；扩展 `test_2d_nlgeom_rejections`（CPS 材料/温度/接触绑定拒绝）、`test_2d_nlgeom_objectivity`（CPE4/CPS4）、`test_2d_nlgeom_tangent_energy`（CPS4 切线/能量）、`test_2d_nlgeom_geometry_errors`（CPS4 `1+2Ezz<=0` 与行列式非正）并移除旧平面应力拒绝断言 | `test_nlgeom` 由 1165 增至 1399 项（+234），自建断言合计由 26976 增至 27210 项；覆盖 `CPS3/CPS4/CPS6/CPS8` 小载荷线性一致性、双轴/单轴有限变形解析与 `Szz=0`/`σzz≈0`、`λz` 解析、Cauchy 应力与反力、刚体转动客观性、切线对称/中心差分/能量共轭、压力/重力/离心死载荷、振幅/`*STATIC,DIRECT`/多增量/回退与线搜索、积分点和节点外推与 DAT/FRD/STA/CVG 输出、CPS4 材料/温度/接触绑定和 `CPS4R` 拒绝，以及阶段33 `CPE/CAX` 回归 |
| 官方 `ax6` 自动比较 | `tests/run_official_solids.sh` 在官方实体算例循环中加入 `ax6`；`tests/compare_solid_examples.py` 新增 `ax6` 算例容差（位移 rel 5e-4/abs 1e-8，应力平均 rel 5e-3/abs 5e-4），未修改既有算例容差或比较逻辑 | 官方 `ax6`（CAX6、线弹性 `*STEP,NLGEOM`、`*CLOAD`、`*NODE PRINT,U`、`*EL PRINT,S`）`.dat` 位移与单元平均应力 2 项比较通过；实测位移最大绝对差约 `2.0e-9`、严格最大相对差约 `2.1e-4`（小分量），应力平均最大绝对差约 `5.3e-5`、严格最大相对差约 `3.0e-2`（小分量），显著应力分量最大相对差约 `1.5e-3`；官方算例由 21 个/47 项增至 22 个/49 项 |

## 阶段35二维减缩积分实体几何非线性扩展

以下功能在阶段34之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段35节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 二维减缩类型与校验扩展 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_nlgeom_supported` 加入 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 与 `nl_solid_internal` 入口错误消息同步 | `*STEP,NLGEOM` 线弹性支持平面应变 `CPE3/CPE4/CPE4R/CPE6/CPE8`、平面应力 `CPS3/CPS4/CPS4R/CPS6/CPS8` 和轴对称 `CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R` 共 16 种二维实体；二维减缩几何非线性与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`/温度载荷/接触/绑定组合仍明确拒绝 |
| 减缩积分 StVK 与参考构型沙漏 | 复用 `nl_solid_internal` 的二维总拉格朗日 StVK 分支、`nl_solid_plane_stress_stvk`/`nl_solid_plane_stress_tangent` 和单点沙漏累加块；沙漏刚度取自既有 `ccx_solid_hourglass_stiffness` | `CPS4R`/`CPE4R`/`CAX4R` 使用原点单点权重 4，`CAX8R` 使用 2x2 四点权重 1；单点单元非线性内力加 `K_hg*u`、切线加 `K_hg`，与线性静力刚度一致，对刚体/常应变场零作用，CAX4R 含 `u_r/r` 环向项与 `2*pi*r` 测度，`CAX8R` 不设沙漏项；平面应变 `Ezz=0`、平面应力 `Szz=0`/`λz`、轴对称环向伸长约定沿用阶段33/34；积分点输出按实际点数（1/1/1/4），单点常值外推、CAX8R 四点双线性外推 |
| 测试扩展 | `tests/test_nlgeom.c` 新增 `replace_substring_copy`、`build_2d_nl_case_text`、`check_2d_reduced_zero_tangent`、`check_2d_reduced_hourglass_force`、`check_2d_reduced_tangent`、`build_2d_axisym_patch_input`、`build_2d_axisym_cylinder_cax8_input`、`test_2d_reduced_nlgeom_types`、`test_2d_reduced_nlgeom_hourglass`、`test_2d_reduced_nlgeom_analytical`、`test_2d_reduced_nlgeom_loads_increments`、`test_2d_reduced_nlgeom_cylinder`、`test_2d_reduced_nlgeom_results_output`；更新 `test_nlgeom_errors`、`test_2d_nlgeom_rejections` 和 `test_2d_nlgeom_objectivity` | `test_nlgeom` 由 1399 增至 2457 项（+1058），自建断言合计由 27210 增至 28268 项；覆盖四种类型小载荷线性一致与积分点数、沙漏刚度零位移切线一致/对称/中心差分/纯沙漏内力/刚体与常应变零作用/CAX4R 环向项/CAX8R 无沙漏、线性与非线性含沙漏路径一致、畸变网格非均匀加载收敛、CPE4R/CPS4R 双轴与单轴解析、CAX4R/CAX8R 均匀拉伸解析、压力振幅/`*STATIC,DIRECT`/`*STEP,INC`/重力/离心、CPS4R 大压缩回退、CPE4R 齐次 MPC、CAX4R/CAX8R 厚壁圆筒内压与完全积分对比、单点/四点外推和 `.dat`/`.frd`/`.sta`/`.cvg` 输出、CPS4R/CPE4R 有限刚体转动客观性、二维减缩与材料/温度/接触绑定组合拒绝 |
| 官方算例说明 | 阶段35未新增官方自动算例 | 官方 `test/` 中仅 `bolt.inp` 同时含 `NLGEOM` 与 `CAX8R`，但还依赖 `CPS8R`、接触对、`*TEMPERATURE` 和预紧等未支持组合；其余官方算例无二维减缩单元几何非线性独立输入。保持 22 个官方算例、49 项比较和阶段9集成检查 4 组全部回归通过 |

## 阶段36截面偏移组合扩展

以下功能在阶段35之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段36节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| PIPE/BOX 梁截面非零 `OFFSET1/OFFSET2` | `src/elements/beam.c` 的 `beam_centroid_offset`（按截面形状统一计算 `r1,r2`），移除 `src/input/input_section.c` 与 `src/model/model_section.c` 的 PIPE/BOX 非零偏移拒绝；`src/analysis/dynamics_system.c` 的 `dyn_beam_offset_transform` 改为调用 `beam_centroid_offset` 并返回错误码 | RECT/CIRC 使用 `d1,d2`（CIRC 两直径），PIPE 使用外径 `d1=d2=2*R`（`R` 为外半径），BOX 使用外尺寸 `d1=a,d2=b`；重心 `r_c=(0,-OFFSET1*d1,-OFFSET2*d2)`；`K/M/K_geo=T^T(·)T`、载荷 `T^T`、重心轴向结果与阶段24梁偏移框架一致；零偏移不变；非有限/未知选项/梁节点厚度/接触绑定组合错误边界保持 |
| 壳非零 `OFFSET` 与 `NODAL THICKNESS` 组合 | 移除 `src/input/input_section.c`、`src/model/model_section.c`、`src/elements/shell.c` 的 OFFSET + 节点厚度拒绝；`src/elements/shell.c` 的 `shell_strain_matrices`、`ccx_shell_stiffness`、`ccx_shell_mass`、`ccx_shell_geometric_stiffness`、`ccx_shell_integration_results`、`ccx_shell_centrifugal_load` 等改为积分点局部 `t(ξ)`、`e(ξ)=offset*t(ξ)` 直接积分；`src/elements/shell_loads.c` 的重力/离心/热/压力载荷 | 变厚度壳 `u_m=u+eθy`、`v_m=v-eθx`，膜应变及钻转偏移矩阵按乘积法则包含 `de/dx`、`de/dy` 项；弯曲/横向剪切约定不变；质量含 `ρt`、`ρt³/12`、`ρt e` 耦合和 `ρt e²` 平行轴项；重力/离心产生偏移力矩，离心位置计 `e(ξ)e3`，热载荷按含偏移膜矩阵积分，压力仍按平壳中面法向载荷且不产生偏移力矩；结果仍输出中面膜应力/总膜应变；均匀节点厚度偏移退化为阶段23，零偏移退化为阶段21 |
| 壳组合分析路径与显式动力质量 | `src/analysis/analysis.c`、`src/analysis/dynamics_system.c` 既有壳几何构造传入 `offset` 与节点厚度；`src/analysis/dynamics.c` 新增 `ccx_dynamics_model_has_shell_offset` 联合偏移质量路径，`src/analysis/dynamics_state.c` 对含非零壳偏移的单元使用局部一致质量块装配 | 线性静力、线性静力预载、模态、屈曲、隐式/显式动力、线性温度、`GRAV`、`CENTRIF`、`*DLOAD P`、`*DSLOAD P` 路径一致；存在非零壳偏移时显式动力经 SPOOLES 求解一致质量方程，零偏移保持既有对角质量路径；几何/材料/接触非线性与壳偏移组合及接触/绑定与壳偏移/节点厚度组合仍明确拒绝 |
| 测试与官方算例 | `tests/test_core.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_dynamics.c`、`tests/test_nlgeom.c`（阶段36新增/更新函数见 `records/tests.md`） | 自建断言由 28268 增至 29771（`test_core` 407→427、`test_structures` 10015→11357、`test_eigen` 1360→1432、`test_dynamics` 332→398、`test_nlgeom` 2457→2460，其余不变）；覆盖解析字段/错误、全梁类型与 RECT/CIRC/PIPE/BOX 变换等价/刚体/质量/载荷/纯弯结果、PIPE/BOX 偏心轴载/温度/重力/离心整体、模态/屈曲/隐式与显式动力一致性，全壳型均匀节点厚度偏移等价、变厚度偏移 `de/dx` 解析能量与结果、质量/平行轴、载荷力/力矩、整体热膨胀/重力/离心/压力/DSLOAD，以及非线性组合拒绝；阶段36未新增官方算例，保持 22 个官方算例、49 项比较和阶段9集成检查 4 组全部回归通过 |

## 阶段37二维完全积分超弹性扩展

以下功能在阶段36之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段37节为准。

| 功能 | 新模块/接口 | 验证 |
| --- | --- | --- |
| 二维完全积分超弹性类型与校验 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_hyperelastic_supported`；`src/analysis/nlgeom.c` 的 `model_has_plastic_or_creep` 与 `nl_validate_geometry`；`src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 入口校验 | 完全积分平面应变 `CPE3/CPE4/CPE6/CPE8`、平面应力 `CPS3/CPS4/CPS6/CPS8` 和轴对称 `CAX3/CAX4/CAX6/CAX8` 支持 `*STEP,NLGEOM` + 全部现有可压缩 `*HYPERELASTIC` 模型（Neo-Hooke/Mooney-Rivlin/Yeoh/Arruda-Boyce/Ogden N=1..3/POLYNOMIAL N=1..3/REDUCED POLYNOMIAL N=1..3）；二维减缩积分 `CPS4R/CPE4R/CAX4R/CAX8R` 超弹性、二维超弹性与 `*PLASTIC`/`*CREEP` 材料共存、温度场、接触/绑定均明确报错；未启用 `*STEP,NLGEOM`、`D_i=0`、温度依赖数据、`N>3` 等既有拒绝保持；三维/非实体原有超弹性路径不变 |
| 二维超弹性变形梯度与平面应力 λz | `include/material_nl.h`、`src/materials/material_nl.c` 新增 `ccx_material_hyperelastic_stress`；`src/analysis/nlgeom_solid.c` 新增局部 `nl_solid_hyperelastic_szz`、`nl_solid_plane_stress_hyperelastic_solve` 并复用 `nl_solid_plane_stress_tangent` | 平面应变取面内 2x2 变形梯度与 `Fzz=1`；轴对称取 `r_cur=ΣN_i(r_i+u_ri)`、`Fzz=λθ=r_cur/r_ref`；均由 3D `C=F^T F` 调用既有超弹性应力和材料切线；平面应力以 `1/det(F_in)` 为初值按倍增/减半扩展区间并用二分法求解 `Szz(λz)=0`，检查区间、`λz>0`、有限与收敛，失败明确报错；面内应力用完整切线按 `D_ab-D_a2 D_2b/D_22` 缩聚，与二维几何刚度组成总切线；积分点输出 Green-Lagrange 应变（平面应力含 `Ezz=0.5(λz²-1)`）和 Cauchy 应力 `F*S*F^T/J`（`σzz≈0`），节点外推与 `.dat`/`.frd`/`.sta`/`.cvg` 沿用既有路径 |
| 二维超弹性单元装配与载荷 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 二维大变形分支和既有装配/外推路径；`src/analysis/nlgeom.c` 增量、线搜索、回退、载荷与输出路径 | 沿用二维 B 矩阵、参考构型厚度或 `2*pi*r` 测度、面内材料加几何切线（轴对称含环向项）；压力/重力/离心死载荷、振幅、`*STATIC,DIRECT`、多增量、`*STEP,INC` 上限、自动增量回退、齐次 MPC/非零指定位移和结果输出复用既有框架 |
| 测试与官方算例 | `tests/test_nlgeom.c` 新增阶段37测试函数（详细列表见 `records/tests.md`）并更新 `test_2d_nlgeom_rejections` | 覆盖 12 种类型正例与小应变线弹性等效、全部现有超弹性模型及 N=1..3（CPE4/CPS4/CAX4）、二维与同构 C3D8 的应变/应力/节点力/切线子块及能量一致、平面应变双轴/单轴/简单剪切解析、平面应力单轴多伸长解析与厚度收缩、轴对称均匀拉伸解析、有限刚体转动客观性、切线对称/中心差分/能量共轭、12 种类型大变形规定位移、压力/重力/离心/振幅/增量上限/回退与结果输出、错误边界；`test_nlgeom` 2460→4250 项（+1790），自建断言合计 29771→31561 项；阶段37未新增官方算例（官方 `test/` 中 `beamnh.inp`/`beamog.inp` 为三维 C3D20R 超弹性，其余无二维超弹性独立算例），保持 22 个官方算例、49 项比较和阶段9集成检查 4 组全部回归通过 |

## 阶段38二维减缩积分超弹性扩展

以下功能在阶段37之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段38节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 二维减缩超弹性类型与校验 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_hyperelastic_supported`、`nl_solid_internal`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` | `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R` 支持 `*STEP,NLGEOM` + 全部现有可压缩超弹性模型（Neo-Hooke/Mooney-Rivlin/Yeoh/Arruda-Boyce/Ogden N=1..3/POLYNOMIAL N=1..3/REDUCED POLYNOMIAL N=1..3，`D_i>0`）；移除二维减缩超弹性拒绝分支；二维超弹性与 `*PLASTIC`/`*CREEP` 材料共存、温度、接触/绑定、未启用 `NLGEOM`、`D_i=0`/温度依赖/N>3 仍明确拒绝 |
| 减缩积分与超弹性沙漏 | `src/analysis/nlgeom_solid.c` 的 `nl_solid_internal` 单点沙漏累加块；`src/elements/solid_geometry.c` 的 `solid_hourglass_shear_modulus` | 沿用 `ccx_solid_quadrature` 减缩规则（单点权重 4，`CAX8R` 2x2 四点权重 1）；`CPS4R`/`CPE4R`/`CAX4R` 单点本构后按参考构型累加 `K_hg*u`/`K_hg`（`ccx_solid_hourglass_stiffness`，平面厚度、CAX4R 环向 `u_r/r` 与 `2*pi*r` 测度），与线性/StVK/J2 路径沙漏一致；`CAX8R` 2x2 无沙漏项；超弹性沙漏剪切模量取各模型初始剪切模量，修正多项式模型 6/7 从 `hyperelastic_poly_c` 读取 C10/C01，避免高阶/减缩多项式剪切模量为零 |
| 二维超弹性内核沿用 | `src/analysis/nlgeom_solid.c` 的阶段37平面应变/轴对称/平面应力路径 | 平面应变 `Fzz=1`、轴对称 `Fzz=λθ`、平面应力 `Szz=0` 二分厚度伸长 `λz` 与面内切线缩聚；积分点输出 Green-Lagrange 应变（平面应力含 `Ezz`）和 Cauchy 应力（`σzz≈0`）；死载荷、振幅、`*STATIC,DIRECT`、多增量、`*STEP,INC`、线搜索/回退、齐次 MPC 与输出复用既有框架 |
| 结果输出 | 复用 `ccx_solid_extrapolate_to_nodes`、`src/analysis/nlgeom_results.c`、`src/output/*` | 积分点数量 1/1/1/4；单点常值外推、`CAX8R` 四点双线性外推；`.dat`/`.frd`/`.sta`/`.cvg`、增量历史、PEEQ（零）、`ROT`/`NT` 沿用既有路径 |
| 测试与官方算例 | `tests/test_nlgeom.c`（阶段38新增 9 个测试函数与 2 个辅助；更新 `test_2d_nlgeom_rejections`） | 覆盖四类型正例/小载荷等效、全部 13 组超弹性模型、均匀场与完全积分一致、零切线/K_hg 一致、纯沙漏/刚体/常应变/切线对称与中心差分、畸变网格、CPE4R 平面应变双轴/单轴/剪切解析、CPS4R 平面应力单轴解析、CAX4R/CAX8R 均匀拉伸解析、CAX4R/CAX8R 厚壁圆筒大变形压力与完全积分对比、压力振幅/INC/DIRECT/重力/离心/大压缩回退、单点/四点输出与增量历史、错误边界；`test_nlgeom` 4250→6102 项（+1852），自建断言合计 31561→33413 项；阶段38未新增官方算例（无仅依赖已支持组合的二维减缩超弹性独立输入），保持 22 个官方算例、49 项比较和阶段9集成检查 4 组全部回归通过 |

## 阶段39线性刚性体约束 ELSET 与模态/屈曲/动力扩展

以下功能在阶段38之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段41节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| `ELSET` 单元集展开 | `src/input/input_rigid.c` 的 `handle_rigid_body`、新增局部 `rigid_body_expand_elset`；`src/model/model_rigid.c`、`include/model.h` 的集合名称注释 | `*RIGID BODY` 现支持 `NSET` 或 `ELSET` 二选一，同时给出或都未给出、未知集合、空集合、步内出现、缺 REF/ROT、非整数节点号、未知选项均明确报错；`ELSET` 仅允许三维实体单元（桁架、梁、壳、二维实体等明确报错），展开集合内单元全部节点，按节点数组索引去重，跳过 REF NODE 与 ROT NODE；`NSET` 原有展开、跳过 REF/ROT、REF=ROT 和重复依赖检查行为保持不变；记录保存定义所用集合名称 |
| 多刚性体与冲突 | 复用 `ccx_model_add_rigid_body`、`ccx_model_validate_rigid_bodies` 与 `resolve_dependent_dof` | 支持多个不同从节点/REF/ROT 的 `*RIGID BODY` 块和 ELSET/NSET 混用；从节点自由度与已有刚性体或 `*EQUATION`/`*KINEMATIC` 方程依赖冲突、重复依赖、循环依赖、依赖自由度被固定等按既有规则明确报错；`ELSET` 与 `*EQUATION` 冲突和两个重叠 ELSET 刚性体块报错已测试；REF=ROT 与集合内 REF/ROT 跳过语义保持 |
| 模态/屈曲与静力预载 | `src/input/input.c` 解析末校验、`src/analysis/analysis.c`、`src/analysis/analysis_static.c`、`src/analysis/analysis_eigen.c`、`src/analysis/nlgeom.c` | 移除模态/屈曲/预载组合的刚性体专用拒绝；线性小转动 MPC 经既有活动自由度掩码、依赖自由度消元和 `assemble_element_stiffness` 变换装配刚度、一致质量、几何刚度与阻尼；直接频率/屈曲和线性静力预载后频率/屈曲均支持（预载位移/应力/预应力传递、参考载荷几何刚度）；`ELSET` 与等价 `NSET` 模态一致；NLGEOM、材料非线性（塑性/超弹性/蠕变）、接触/绑定组合仍明确拒绝；屈曲几何刚度矩阵零对角自由度的情形在 `analysis_eigen.c` 中按 `1e-12*max|diag|` 对角正则化以稳定小秩几何刚度的 ARPACK 求解（物理有限屈曲因子不变） |
| 隐式/显式动力学 | `src/analysis/dynamics.c` | 隐式 HHT-α 支持实体节点线性刚性体：质量矩阵、阻尼（Rayleigh/阻尼器）、载荷向量、初始条件/预载初始位移和输出均经既有展开变换装配；显式动力因对角集中质量与多点约束产生非对角耦合而明确拒绝；预载后隐式动力与双自由度广义转角动力测试通过 |
| 结果与输出 | 复用 `src/output/output_dat.c`、`output_frd.c`、`output_dynamic.c`、`analysis_results.c` | 模态/屈曲振型与动力快照继续按既有 `DISP` 输出，ROT NODE 的 1～3 自由度广义转角在 `U`/`DISP` 中写出；实体刚性体模型 `ROT` 输出按物理转动自由度（零）输出且 `ROT`/`NT` 打印块包含从节点和主节点；动力 `NT` 取节点初始温度并覆盖 REF/ROT 主节点；模态/屈曲仍只支持位移振型 FRD 输出和无新增 DAT 分量打印 |
| 测试与官方算例 | `tests/test_structures.c`（新增 `test_rigid_body_elset`，扩展 `test_rigid_body_input_and_equations`）、`tests/test_eigen.c`（新增 `test_rigid_body_eigen`）、`tests/test_dynamics.c`（新增 `test_rigid_body_dynamics`） | 覆盖 ELSET 解析/展开/去重/跳过 REF-ROT/多块/重叠冲突/混用单元/与方程冲突/与等价 NSET 静力一致；解析模态特征值 150、预载后 135、双桁架屈曲 10、弹簧稳定模型屈曲 21/13、拉应力预载后屈曲 5500/2600、ELSET/NSET 模态一致；隐式自由振动与预载响应解析、双自由度预载广义转角响应、ROT/NT 输出和显式拒绝；自建断言合计 33413→33642（`test_structures` 11357→11495、`test_eigen` 1432→1465、`test_dynamics` 398→456，其余不变）；阶段39未新增官方自动算例（官方 `beamrb`/`beamrb2` 依赖 NLGEOM 大转动），保持 22 个官方算例、49 项比较与阶段9集成检查 4 组全部回归通过 |

## 阶段40接触压力-过盈律扩展（TABULAR 与 LINEAR 第二/第三字段）

以下功能在阶段39之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段41节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| LINEAR 数据行 1～3 字段解析 | `src/input/input_contact.c` 的 `parse_surface_behavior_data`；`include/model.h` 的 `CcxSurfaceInteraction.linear_tension/linear_c0/linear_extended`；`src/model/model_contact.c` 新增 `ccx_model_set_surface_behavior_linear_fields`（旧 `ccx_model_set_surface_behavior_linear` 为单字段包装） | 第一字段正法向刚度 K；可选第二字段大间隙张拉值 sigma_inf 和第三字段 c0 系数，均须为正有限数；缺省值 sigma_inf=K/70000、c0=1e-3；仅第一字段时 `linear_extended=0` 并保持阶段7双线性律，给出任一扩展字段时 `linear_extended=1`；字段数超过 3、非正/非有限、缺失数据行明确报错 |
| TABULAR 解析与模型存储 | `handle_surface_behavior`、`parse_surface_behavior_data`、`BLOCK_SURFACE_BEHAVIOR` 块结束校验；`include/model.h` 新增 `CcxContactTabularPoint` 和 `CcxSurfaceInteraction.behavior_tabular/tabular_points/tabular_count/tabular_capacity`；`src/model/model_contact.c` 新增 `ccx_model_set_surface_behavior_tabular`、`ccx_model_add_surface_tabular_point`；`src/model/model.c` 释放表格数组 | 每行“压力,过盈”两有限数；至少 2 点；过盈量严格递增且间隔 `>1e-10`；允许负过盈和负压力；表格由模型拥有并在同一相互作用所有接触对共享；同一相互作用重复定义 `*SURFACE BEHAVIOR`、未知选项/取值、空数据、字段数错误、TIED+数据行或 TIED/TABULAR 组合明确报错 |
| 接触压力-过盈律扩展 | `include/contact.h` 的 `CcxContactPairCache.pressure_law`（0 线性既有、1 指数、2 线性扩展、3 表格）及 `linear_tension/linear_c0/linear_epsilon/tabular_points/tabular_count`；`src/contact/contact.c` 的 `ccx_contact_workspace_build`、`contact_evaluate_node_law`、`ccx_contact_assemble`、`ccx_contact_evaluate_node` | 线性扩展：`d=-g`、`epsilon=sigma_inf*pi/K`、`p=K*d*(0.5+atan(d/epsilon)/pi)`、切线 `dp/dd=K*(f+d/(pi*epsilon*(1+(d/epsilon)^2)))`、激活阈值 `g<=c0*sqrt(slave_area)`；表格：按“压力,过盈”表对 `d=-g` 分段线性插值、区间外端点常值且零切线、激活阈值固定 `1e-3*sqrt(slave_area)`；两者接触力/切线按面积和主面形函数装配，与摩擦容量 `mu*|p|`、CLEARANCE 有效间隙、增量状态提交/回滚和切线对称化路径一致；单字段 LINEAR 行为不变 |
| 摩擦与缺省切向刚度 | `ccx_contact_workspace_build` 中 `friction_stiffness` 缺省分支 | 非表格行为保持“切向刚度缺省取法向刚度”；TABULAR 无名义法向刚度时按旧程序取首个弹性材料弹性模量的一半，无弹性材料且启用摩擦时明确报错 |
| 自建测试 | `tests/test_contact.c` 新增 8 个测试函数及接触装配回调/工作区辅助；见 `records/tests.md` | `test_contact` 由 241 增至 379 项（+138），自建断言合计 33642→33780；覆盖 LINEAR 单/两/三字段解析正例与错误、退化与旧行为回归、TABULAR 多点表/字段顺序/点数/严格递增/非有限/重复定义/未知选项/TIED 组合错误、单节点解析压力/切线/端点外推/激活/张拉、双立方体 TABULAR 非线性段/线性等效/摩擦缺省刚度/CLEARANCE/NLGEOM/加载-卸载、LINEAR 扩展字段压缩/张拉/摩擦整分析及各向组合，以及阶段7至阶段39接触与绑定回归；阶段40未新增官方自动算例，保持 22 个官方算例、49 项比较、阶段9集成检查 4 组 |


## 阶段41接触结果输出扩展（`*CONTACT FILE`、`*CONTACT PRINT` 与 FRD CONTACT 块）

以下功能在阶段40之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段41节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 接触局部切向基 | `include/contact.h` 的 `CcxContactProjection.tangent1/tangent2`、`CcxContactNodeState.tangent1/tangent2`、`CcxContactStatus.tangent1/tangent2`；`src/contact/contact_geometry.c` 新增局部 `contact_tangent_basis`；`src/contact/contact.c` 的 `contact_evaluate_node_law`、`ccx_contact_fill_result` | 由主面投影自然切向 `tangent_r/tangent_s` 和朝外单位法向构造单位正交右旋基：优先自然 `r` 切向，去法向分量后归一化，退化时依次回退到自然 `s` 切向和与法向最不平行的整体坐标轴，`tangent2 = normal × tangent1`；每次投影写入试验状态并在提交/回滚中随整结构拷贝保持一致；不改变压力/切向应力/间隙/滑移和接触力/切线装配数值 |
| 局部切向应力与相对滑移分量 | `CcxContactNodeState.local_traction[2]`/`local_relative[2]`、`CcxContactStatus.local_traction[2]`/`local_relative[2]`/`relative_displacement[3]`；`contact_evaluate_node_law` | `local_traction[a]=traction·tangent_{a+1}`（物理切向接触应力的局部投影），`local_relative[a]=relative_displacement·tangent_{a+1}`（相对接触位移的局部切向分量，对应旧程序 CDIS/CSLIP1-2 语义，不是累计滑移标量 `slip`）；激活和分离分支均计算，分离时 `local_traction=0` 而局部相对位移按当前投影保留；`ccx_contact_fill_result` 全部复制到 `CcxContactStatus` |
| `*CONTACT PRINT` 解析 | `src/input/input_output.c` 新增 `handle_contact_print`/`parse_contact_print_data`；`include/analysis.h` 新增 `contact_print_cdis/cstr/frequency/slave/master`；`src/input/input_internal.h` 新增 `BLOCK_CONTACT_PRINT`/`contact_print_seen`；`src/input/input.c` 块结束/数据分派/解析末校验；`src/input/input_step.c` 步复位；`src/analysis/analysis.c` 默认频率初始化 | 仅允许位于未结束的静力分析步；支持 `FREQUENCY=`（0～`INT_MAX`）、`SLAVE=面名`、`MASTER=面名`；分量支持 `CDIS`/`CDISP` 与 `CSTR`/`CSTRESS`；`CELS`/`CNUM`/`CF`/`CFN`/`CFS` 明确报未实现；重复定义、未知选项/分量、未知面、缺失分量行（频率非零）、非法频率、步外/动力/频率/屈曲和无 `*CONTACT PAIR` 明确报错；`FREQUENCY=0` 允许省略分量行并关闭输出 |
| `*CONTACT PRINT` DAT 输出 | `src/output/output_dat.c` 新增局部 `contact_print_selected`、`write_dat_contact_print`；`write_dat_file` 步长头条件与调用 | 保留既有 `contact status` 状态表；在其后按请求追加旧程序标题 `relative contact displacement (slave node,normal,tang1,tang2) for all contact elements and time ...`（CDIS：节点号、间隙/法向相对位移、局部切向相对位移）与 `contact stress (slave node,press,tang1,tang2) for all contact elements and time ...`（CSTR：节点号、压力、局部切向接触应力），行格式 `%10节点号 %13.6E %13.6E %13.6E`；按 `SLAVE`/`MASTER` 面名匹配过滤接触对（不区分大小写），不匹配时保留标题无数据行；非激活节点输出间隙和局部相对位移且压力/剪切为零；仅非线性静力最终状态写出 |
| `*CONTACT FILE` 解析 | `src/input/input_output.c` 新增 `handle_contact_file`/`parse_contact_file_data`；`include/analysis.h` 新增 `contact_file_cdisp/cstress/frequency/nset`；`src/input/input_internal.h` 新增 `BLOCK_CONTACT_FILE`/`contact_file_seen`；`src/input/input.c` 分派与校验；`src/input/input_step.c` 复位 | 仅允许位于未结束的静力分析步；支持 `FREQUENCY=`（0～`INT_MAX`）、`OUTPUT=3D`、`NSET=节点集名`；分量支持 `CDISP`/`CDIS` 与 `CSTRESS`/`CSTR`；`CELS` 与未知分量明确报未实现；重复定义、未知选项/分量/集合、非法频率、非 3D OUTPUT、缺失分量行（频率非零）、步外/动力/频率/屈曲和无 `*CONTACT PAIR` 明确报错；`FREQUENCY=0` 关闭输出 |
| `*CONTACT FILE` FRD 输出 | `src/output/output_frd.c` 新增局部 `write_frd_contact`；`write_frd_file` 步长头条件与调用 | 写出旧程序格式 ` -4  CONTACT     6    1` 及 ` -5  COPEN/CSLIP1/CSLIP2/CPRESS/CSHEAR1/CSHEAR2` 六个标量分量声明，数据行 ` -1%10节点号` + 6 个 `%12.5E`（`gap`、`local_relative[0/1]`、`pressure`、`local_traction[0/1]`）；按 `CcxContactStatus` 顺序输出全部普通接触从节点，TIED 无状态不输出，分离节点仍输出且压力/剪切为零；`NSET` 按节点号过滤；块位于既有节点/力学结果块之后，仅非线性静力最终状态写出，模态/屈曲/动力不输出 |
| 自建测试 | `tests/test_contact.c` 新增 5 个 FRD/DAT 接触输出解析查找辅助、`expect_contact_output_error` 与 4 个测试函数，并扩展 `test_contact_projection_and_friction` | 覆盖两类关键字解析正例/别名/`FREQUENCY=0`/步复位与全部错误边界；无摩擦双立方体 DAT/FRD 六分量和标题；未接触从节点 13 的间隙/零应力输出及 NSET/SLAVE/MASTER 匹配与不匹配过滤；位移控制摩擦滑动状态（`stick=0`、非零 `slip`）的局部切向基、局部切向应力/相对位移投影一致性和 DAT/FRD 输出；`test_contact` 379→493 项（+114），自建断言合计 33780→33894；阶段41未新增官方自动算例（官方接触输出算例依赖面面接触/NLGEOM/多分析步/CELS 等未支持组合），保持 22 个官方算例、49 项比较与阶段9集成检查 4 组 |


## 阶段42动力离心死载荷扩展（`*DLOAD,CENTRIF` 动力支持与动力 `*EL PRINT,CENT`）

以下功能在阶段41之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段42节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 输入解析与动力校验 | `src/input/input_load.c` 的 `parse_dload_data`；`src/analysis/dynamics.c` 的 `ccx_analyze_dynamic` | 移除 `*DLOAD,CENTRIF` 的 `has_dynamic` 解析拒绝和动力学入口整类拒绝；保留 9 字段、ω² 正有限、轴归一化/长度阈值、平面轴平行 z、轴对称轴平行 y 且轴上点 x=0、材料正密度、同一单元唯一 CENTRIF、仅实体/桁架/梁/壳、`*DLOAD,AMPLITUDE` 关联及 `*EL FILE,CENT` 拒绝。动力入口仍按既有顺序拒绝 `NLGEOM`、`*PLASTIC`/`*HYPERELASTIC`、接触/绑定、温度载荷、非零指定位移和显式动力+刚性体；模态/屈曲规则不变 |
| 动力载荷装配 | `src/analysis/dynamics_system.c` 的 `dyn_build_dload_local`；`dyn_build_load_set` | 新增 `CCX_DLOAD_CENTRIF` 分支，按单元类别调用 `ccx_truss_centrifugal_load`、`ccx_beam_centrifugal_load`、`ccx_shell_centrifugal_load`、`ccx_solid_centrifugal_load`；沿用参考构型积分、材料 `*DENSITY`、平面/轴对称/减缩规则、梁偏移与壳偏移/节点厚度几何；等效节点力/力矩与静力装配共用单元函数。随既有载荷组机制：无振幅进入常值组（整个动力步保持满额），带振幅按 `amplitude_index` 分组并在分析步时间求值 |
| 隐式/显式时间积分接入 | `src/analysis/dynamics.c`、`src/analysis/dynamics_system.c`、`src/analysis/dynamics_state.c`；`src/output/output_dynamic.c`、`src/output/output_dat.c`、`src/output/output_internal.h` | 初始加速度（`t=0` 载荷经一致质量求解）、隐式 HHT-α 每步 `t_{n+1}` 右端、显式中心差分每步 `t+h` 右端及快照反力/能量均使用同一离心载荷组；动力 `*EL PRINT,CENT` 解除拒绝并纳入 `dyn_output_stride` 与 `el_print` 判断，按单元打印频率/ELSET 过滤在每个快照写出输入 ω²（不按时间/振幅缩放，时间取快照时刻）；`write_dat_centrifugal` 增加时间参数并供静态/动力共用；`*EL FILE,CENT` 仍解析报错 |
| 自建测试 | `tests/test_dynamics.c` 新增 `read_dat_last_centrifugal`、`compare_centrifugal_static_dynamic` 及 `test_dynamics_centrifugal_parser`、`test_dynamics_centrifugal_truss_response`、`test_dynamics_centrifugal_element_loads`、`test_dynamics_centrifugal_output`，更新 `test_dynamic_output_parser_errors` | 覆盖隐式/显式动力 CENTRIF 解析正例、AMPLITUDE 关联、ω²/轴/字段/重复/密度/平面/轴对称/连接单元错误、`NLGEOM`/`*PLASTIC`/非零边界组合拒绝；单自由度桁架隐式常值阶跃解析位移/速度/反力/应变能、振幅斜坡与等价 CLOAD 一致性、初始位移/速度叠加、阻尼一致性、静力离心预载后自由振动、显式与 CLOAD 一致性及首步初始加速度；C3D8/C3D8R/CAX4/CAX4R/偏移 B32/偏移 S4 动力与静力反力/力矩逐节点一致及解析合力/力矩；动力 CENT 块 20 快照频率、输入 ω² 不缩放、S/E 快照数值与 S/E/ROT/NT/ENER 共存；`test_dynamics` 456→743 项（+287），自建断言合计 33894→34181 |
| 官方算例与验证 | 阶段42未新增官方自动算例（官方旋转/离心动力算例依赖未支持的旋转系、多分析步、接触或材料组合），保持 22 个官方算例、49 项比较；阶段9集成检查 4 组全部通过 | 干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、随后恢复普通干净构建并再次完整 `make test` 全部通过 |


## 阶段43模态与屈曲步结果输出扩展（`*NODE PRINT`/`*NODE FILE` 的 U/ROT 与 `*EL PRINT`/`*EL FILE` 的 S/E 按模态输出）

以下功能在阶段42之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段43节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 模态/屈曲输出请求判定 | `src/analysis/analysis_eigen.c` 替换原非空打印/文件请求整类拒绝：仅拒绝 `*NODE PRINT` 的 `NT`/`RF`/`V`、`*EL PRINT` 的 `PEEQ`/`CENT`、`*NODE FILE` 的 `NT`/`RF`/`V`、`*EL FILE` 的 `PEEQ`/`ENER`，错误消息说明仅支持 `*NODE PRINT`/`*NODE FILE` 的 `U`、`ROT` 与 `*EL PRINT`/`*EL FILE` 的 `S`、`E`；`*EL FILE,NOE` 接受（FRD 始终写出节点平均结果，标志不改变输出） | 模态/屈曲步允许 `U`/`ROT`/`S`/`E` 非空输出请求；`*NODE PRINT`/`*EL PRINT` 空块 + `FREQUENCY=0` 仍可关闭；`*NODE FILE`/`*EL FILE` 仍需至少一个分量行（既有 `finish_block` 规则），`FREQUENCY=0` 关闭逐模态块；第二分析步开始复位全部输出分量、频率和集合过滤 |
| 模态输出频率约定 | `src/output/output.c` 新增 `eigen_mode_output_due`；`write_dat_eigen_mode`、`write_frd_eigen_mode` 按 `node_print_frequency`/`el_print_frequency`（打印）和 `node_file_frequency`/`el_file_frequency`（文件）选择模态 | 模态或屈曲步的 `FREQUENCY=n` 表示从第 1 阶起每 n 阶输出一次（模态号 1、1+n、1+2n、…），`n=0` 关闭对应逐模态输出；输出频率与 `*FREQUENCY` 数据行的特征值数量/频率上下界过滤相互独立；特征值/屈曲因子表始终完整写出 |
| 按模态 S/E 计算 | `include/analysis.h` 的 `CcxEigenResult` 新增 `CcxStaticResult *mode_results`；`src/analysis/analysis_eigen.c` 新增 `eigen_mode_results_requested` 与 `evaluate_eigen_mode_results`，在 `ccx_analyze_eigen` 求得振型后按需对每个模态调用既有 `ccx_analysis_evaluate_linear_results(model, spec, mode_shape, …)`；`src/analysis/analysis_results.c` 的 `ccx_eigen_result_free` 按模态释放 | 振型向量按整体 6 自由度布局直接作为位移输入复用线性静力单元结果逻辑（实体/平面/轴对称/桁架/梁/壳及既有温度相关材料初始温度解析），不做额外归一化或相位调整；仅当 S/E 打印或文件输出请求且对应频率 ≥1 时计算，否则 `mode_results` 为 NULL，既有仅 U 振型输出路径不变；失败释放全部已分配模态结果 |
| DAT 模态块输出 | `src/output/output_dat.c` 重构 `write_dat_rotation_values` 和新增局部 `format_output_time_label`、`write_dat_dof3_block`、`write_dat_stress_labeled`、`write_dat_strain_labeled`、`write_dat_eigen_mode_header`、`eigen_mode_label`；新增公开接口 `write_dat_eigen_mode`；`src/output/output.c` 的 `ccx_output_write_eigen_results` 在特征值表后逐模态调用 | 每个选中模态先写 `M O D E <n>  EIGENVALUE <λ>  FREQUENCY <f>`（模态）或 `M O D E <n>  BUCKLING FACTOR <λ>`（屈曲）标题，再按 U、ROT、E、S 顺序写块；块标题保留既有 `displacements/rotations/strains/stresses ... for set <SET> and time <t>` 前缀，模态步后缀改为 `and mode <n>, eigenvalue <λ>, frequency <f>` 或 `and mode <n>, buckling factor <λ>`；NSET/ELSET、FREQUENCY 过滤与标签格式均保持静态路径输出文本逐字不变 |
| FRD 模态块输出 | `src/output/output_frd.c` 新增局部 `write_frd_eigen_step_header`、`write_frd_eigen_displacement` 与公开接口 `write_frd_eigen_mode`；`src/output/output.c` 移除旧静态 `write_frd_mode_displacement` 并逐模态调用；`src/output/output_internal.h` 声明 `eigen_mode_output_due`、`write_dat_eigen_mode`、`write_frd_eigen_mode` | 每个选中模态写含 `1PSTEP`/`1PGM`/`1PGK`（特征值）/`1PHID`/`1PSUBC`/`1PMODE`（模态号）和 `100CL`（模态标识：模态为频率、屈曲为屈曲因子，尾部 `MODAL`）的步长头，再按请求写 `DISP`（既有振型格式与数值不变）、`ROT`、`STRESS`、`TOSTRAIN`（节点平均结果来自 `mode_results`）；节点与单元文件输出可各自按频率选择模态，公共模态只写一个步长头；未请求任何节点/单元文件输出时 FRD 仅网格与 `9999` |
| 自建测试 | `tests/test_eigen.c` 新增 12 个文本解析/比较辅助（`eigen_read_text`、`eigen_count_text`、`eigen_close`、`eigen_dat_rows_start`、`eigen_dat_row_pointer`、`eigen_dat_block_rows`、`eigen_dat_node_row`、`eigen_dat_element_row`、`eigen_frd_row_pointer`、`eigen_frd_node_row`、`eigen_frd_mode_numbers`、`eigen_expect_error`）与 `test_eigen_output_parser`、`test_eigen_output_numerical`、`test_eigen_output_blocks`；更新 `test_eigen_errors` 的输出拒绝表 | 覆盖解析正例/空块/步复位/错误边界、单自由度桁架 U/ROT/S/E 解析值、梁多模态 FREQUENCY 与 ELSET/NSET 过滤、屈曲模态 U/S/E、模态 S/E 与同一向量作静力位移时线性单元结果逐项一致、DAT/FRD 块顺序/标题/数量/数值；`test_eigen` 1465→1596 项（+131），自建断言合计 34181→34309；阶段43未新增官方自动算例（`beam8f`/`beam8b` 仅用 `FREQUENCY=0` 空块，特征值表和振型 FRD 回归通过），保持 22 个官方算例、49 项比较与阶段9集成检查 4 组 |


## 阶段44 `*RIGID BODY` 梁/壳转动从节点扩展

以下功能在阶段43之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段44节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 从节点自由度分类与校验 | `src/model/model_rigid.c` 新增局部 `rigid_body_node_dof_mask`；`ccx_model_add_rigid_body`、`ccx_model_validate_rigid_bodies` 调用 | 按单元连接确定节点自由度掩码：三维实体、桁架及无单元连接节点为 3 个平移自由度（保持既有语义）；梁/壳（B31/B32/B31R/B32R、S3/S4/S4R/S6/S8/S8R 等全部 BEAM/SHELL 类型）为 6 自由度；梁/壳与三维实体/桁架混合节点按 6 自由度支持；梁/壳节点同时连接带转动自由度弹簧/阻尼器时按 6 自由度支持；二维实体/轴对称节点和仅由带转动自由度弹簧/阻尼器支持的节点明确报 `CCX_ERR_UNSUPPORTED` |
| 转动自由度约束方程 | `src/model/model_rigid.c` 的 `ccx_model_add_rigid_body` | 对每个从节点生成其活动自由度的方程：平移仍为 `u_j(node)-u_j(ref)-(q×r)_j=0`（`r=x_node-x_ref`、`q` 为 ROT NODE 1～3 自由度）；梁/壳节点再生成转动方程 `θ_j(node)-q_j=0`（`j=0,1,2`，从节点整体自由度 4～6，`θ` 为绕整体 x、y、z 轴的物理转角）；仅平移节点只生成 3 个平移方程，梁/壳节点生成 6 个方程；方程首项为从节点自由度，系数 1，ROT 项系数 -1；依赖自由度冲突检查覆盖全部 6 个自由度；生成失败回滚已追加方程 |
| `ELSET` 展开 | `src/input/input_rigid.c` 的 `rigid_body_expand_elset` | `ELSET` 允许三维实体、BEAM 和 SHELL 单元（可混合），展开单元全部节点按索引去重并跳过 REF/ROT；桁架、二维实体和连接单元等仍明确报错；`NSET` 行为不变 |
| 分析路径接入 | 复用 `src/analysis/analysis.c` 活动自由度掩码、`analysis_static.c`/`analysis_eigen.c`/`dynamics_system.c` 的依赖自由度消元与 `T^T(·)T` 投影 | 线性静力、模态、屈曲、隐式动力及线性静力预载后续路径直接使用新增转动方程；梁/壳一致质量（含转动惯量）、刚度、几何刚度、阻尼、载荷、温度、反力恢复和结果输出均经既有 MPC 展开处理；显式动力、`NLGEOM`/大转动、材料非线性、接触/绑定、非零指定位移组合及自动 REF/ROT 生成继续明确拒绝 |
| 结果输出约定 | 复用 `src/analysis/analysis_results.c`、`src/output/output_dat.c`/`output_frd.c` | 梁/壳从节点的 `CcxStaticResult.rotations` 和 `ROT` 输出等于广义转角 `q`；`U`/`DISP` 为 `u_ref+q×r`；REF/ROT 节点结果语义保持（ROT 节点 1～3 为广义转角/广义力矩）；静力/模态/屈曲/隐式动力输出路径不变 |
| 自建测试 | `tests/test_core.c` 新增 `test_rigid_body_rotational_parser`；`tests/test_structures.c` 新增 `rigid_equation_for_dof`、`rigid_result_zero_stress`、`test_rigid_body_rotational_input`、`test_rigid_body_rotational_overall`；`tests/test_eigen.c` 新增 `parse_beam_rigid_case`、`run_beam_rigid_case`、`test_rigid_body_rotational_eigen`；`tests/test_dynamics.c` 新增 `test_rigid_body_rotational_dynamics` | 覆盖梁 B31/B31R/B32/B32R 与壳 S4/S8R 解析及 ELSET 展开/去重/跳过 REF/ROT、混合实体+梁/壳、弹簧转动节点和二维实体拒绝、转动依赖冲突/重叠/循环依赖；梁端刚性体 Timoshenko 弯曲解析位移/转角/反力/力矩、B32 弯曲、梁/壳纯刚体转动零应变零内力、S4/S8R 膜解析应力、混合实体+梁纯刚体转动；梁端刚性体模态/屈曲/预载与普通梁一致及振型方程、壳纯刚体转动模态解析 `ω²=k/(ρt∫y²dA+ρt³A/12)`、壳单角刚性体模态/预载等价；梁轴向和壳刚体转动预载自由振动解析响应及显式动力拒绝；测试计数 `test_core` 427→432、`test_structures` 11495→11570、`test_eigen` 1596→1647、`test_dynamics` 743→752，自建断言实际合计 34452 项 |
| 官方算例与验证 | 阶段44未新增官方自动算例（`beamrb`/`beamrb2` 依赖 NLGEOM 大转动，`beamprb` 已覆盖实体刚性体） | 保持 22 个官方算例、49 项比较和阶段9集成检查 4 组全部回归通过；干净构建 `make test`、ASan/UBSan 完整测试及恢复普通干净构建后再次完整测试通过 |


## 阶段45泡沫超弹性 `*HYPERFOAM`（N=1..3）与官方 `beamhf` 比较

以下功能在阶段44之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段45节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| `*HYPERFOAM` 解析 | `src/input/input_material.c` 新增 `handle_hyperfoam`、`parse_hyperfoam_data`；`src/input/input_internal.h` 新增 `BLOCK_HYPERFOAM`、阶数/待累计字段状态和声明；`src/input/input.c` 增加关键字分派、数据行分派、块结束校验、材料上下文和活动材料保持 | 关键字必须位于 `*STEP` 前且在 `*MATERIAL` 属性块内；仅接受 `N=1/2/3`（缺省 1），未知选项、重复 `N`、N 非整数/0/4、步内出现、无 `*MATERIAL`、重复定义、与 `*ELASTIC`/`*HYPERELASTIC`/`*PLASTIC`/`*CREEP` 组合均明确报错；数据顺序与旧程序一致：N=1 为 `μ1,α1,ν1`，N=2 为 `μ1,α1,μ2,α2,ν1,ν2`，N=3 两行为第一行 `μ1,α1,μ2,α2,μ3,α3,ν1,ν2` 加第二行 `ν3`；字段不足、多余字段/温度列明确报错 |
| 模型存储与校验 | `include/model.h` 新增 `hyperfoam_defined/hyperfoam_order/hyperfoam_mu/hyperfoam_alpha/hyperfoam_nu/hyperfoam_beta`，`hyperelastic_model=8` 标记泡沫模型；`src/model/model_material.c` 新增 `ccx_model_set_hyperfoam` | 校验 μ、α、ν 有限、α_i 非零、ν_i∈(-1,0.5)、β_i=ν_i/(1-2ν_i) 有限、初始剪切模量 `Σμ_i>0`、初始体积模量 `Σ2μ_i(1/3+β_i)>0`；未使用的高阶项清零；设置 `hyperelastic_defined=1` 和 `hyperfoam_defined=1`，并与 `*ELASTIC`/`*PLASTIC`/`*CREEP`/其他超弹性互斥 |
| 泡沫本构 | `include/hyperelastic.h` 新增 `CCX_HYPERELASTIC_HYPERFOAM` 和 `foam_mu/foam_alpha/foam_nu`；`src/materials/hyperelastic.c` 新增泡沫参数校验、β 和体积项辅助、主伸长特征分解、能量与应力实现；`src/materials/material_nl.c` 参数分派新增模型 8；`src/elements/solid_geometry.c` 沙漏剪切模量新增模型 8（`Σμ_i`） | 应变能 `U=Σ(2μ_i/α_i²)[Σ_j λ_j^{α_i}-3+(J^{-α_iβ_i}-1)/β_i]`，`β_i=0` 时体积项取极限 `-α_i ln J` 并用 `expm1` 避免相消；第二 Piola-Kirchhoff 应力 `S=Σ(2μ_i/α_i)[Σ_j λ_j^{α_i-2} n_j n_j^T - J^{-α_iβ_i} C^{-1}]`；切线沿用既有中心差分并对称化；支持 3D 实体及阶段37/38全部二维完全/减缩积分实体，二维沿用平面应变/平面应力/轴对称统一约定；必须启用 `*STEP,NLGEOM`，温度、与塑性/蠕变/接触/绑定组合、非实体单元和不可压缩 `ν=0.5` 明确报错 |
| 官方 `beamhf` 比较 | `tests/run_official_solids.sh` 在实体循环加入 `beamhf`；`tests/compare_solid_examples.py` 复用既有 `.dat` 位移和单元平均应力逻辑，未修改既有算例容差 | 官方 `beamhf`（C3D20R、`*HYPERFOAM,N=2`、`*STEP,NLGEOM,INC=100`、`*STATIC`、`*CLOAD`、`*NODE PRINT U`、`*EL PRINT S`）自动比较通过：位移最大绝对差约 `6.2e-6`、显著分量最大相对差约 `2.78e-5`；单元平均应力最大绝对差约 `3.01e-7`、显著分量最大相对差约 `3.01e-5`，均在默认容差内；官方算例由 22 个/49 项比较增至 23 个/51 项比较 |
| 自建测试 | `tests/test_hyperelastic.c` 新增泡沫 N=1/2/3 参数样本、初始剪切模量样本、非法参数检查及 `test_hyperfoam_reference_and_moduli`；`tests/test_material.c` 新增 `test_hyperfoam_parser_and_combinations`，并在 `test_hyperelastic_cube` 的其他超弹性材料表加入 N=2 泡沫材料；`tests/test_nlgeom.c` 的二维超弹性材料表加入 N=2 泡沫材料并新增 `test_hyperfoam_solid_overall` 及泡沫减缩零切线/沙漏一致性检查 | 覆盖 N 缺省/1/2/3 解析与参数保存、N=3 两行、字段/温度/N/选项/位置/重复/材料组合/α、ν、初始模量、非有限数错误；N=1..3 能量-应力中心差分、小应变剪切/体积模量、对角主伸长手册公式、转动客观性、切线对称/中心差分、身份切线、压缩稳定性；C3D8/C3D8R/C3D20R 单轴拉伸/压缩、`*DSLOAD` 压力、`GRAV`、`CENTRIF`、振幅、`*STATIC,DIRECT`/`*STEP,INC`、增量历史、大压缩回退、`.dat`/`.frd`/`.sta`/`.cvg` 输出；二维全部完全/减缩实体模型表、小应变等效、与 3D 一致、减缩与完全积分均匀场一致、沙漏一致性、解析与厚壁圆筒；未启用 NLGEOM、非实体单元拒绝 |
| 测试计数与验证 | 阶段45 自建断言实际合计 35657 项（`test_core` 432、`test_solids` 5796、`test_structures` 11570、`test_eigen` 1647、`test_nlgeom` 6336、`test_material` 6042、`test_contact` 493、`test_dynamics` 752、`test_beam_section` 78、`test_hyperelastic` 2511） | 相对阶段44 的 34452 项增加 1205 项（`test_hyperelastic` 1604→2511、`test_nlgeom` 6102→6336、`test_material` 5978→6042，其余不变）；官方算例 23 个/51 项比较与阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过 |


## 阶段46 `*KINEMATIC` 转动自由度 4～6 扩展

以下功能在阶段45之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段46节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 输入解析 | `src/input/input_internal.h` 的 `kinematic_dofs[6]`；`src/input/input_load.c` 的 `parse_kinematic_data`、`handle_kinematic` | `*KINEMATIC` 数据行自由度范围扩展为 1～6，要求 `1≤起始≤终止≤6`；空数据、非整数、越界、逆序和同一耦合内重复自由度范围明确报错；同一耦合可用多行不重叠范围组成仅平移 1～3、仅转动 4～6 或平移+转动；`*COUPLING` 选项、缺项、未知节点/面、缺少/重复 `*KINEMATIC` 规则保持；`*COUPLING` 的 `ORIENTATION` 仍按未知选项拒绝 |
| 表面节点转动自由度校验 | `src/input/input.c` 的 `kinematic_node_has_rotation` 与 `BLOCK_KINEMATIC` 结束校验 | 请求 4～6 时校验每个非参考表面节点至少连接一个梁或壳单元（B31/B32/B31R/B32R、S3/S4/S4R/S6/S8/S8R 等 6 自由度节点）；实体、二维/轴对称实体、桁架、仅连接单元或带转动自由度弹簧/阻尼器的节点及无单元连接节点明确报错；混合表面含任一不支持节点时在生成任何方程前整体拒绝，错误信息带节点号 |
| 转动耦合方程生成 | `src/input/input.c` 的 `BLOCK_KINEMATIC` 方程生成 | 对每个非参考表面节点按所选自由度生成方程：平移 1～3 保持既有 `u_j(node)-u_j(ref)-Σ_k c_jk θ_k(ref)=0`（`r=x_node-x_ref`，`c q=r×q`，符号与旧程序 `rigidmpc.f` 和现有约束一致）；转动 4～6 生成 `θ_j(node)-θ_j(ref)=0`，无位置交叉项；同时选择平移与转动时两类方程共同构成参考点处小转动刚体运动。旧程序 `couplings.f` 仅允许自由度 1～3 且无转动耦合方程可沿用，故按阶段44刚性体转动方程同一约定固化。参考节点无单元连接时其转动自由度由既有 `ccx_analysis_build_active_mask` 通过方程项激活，刚度/质量/阻尼/几何刚度/载荷继续经既有 MPC 消元与投影 |
| 分析路径与结果 | 复用 `src/analysis/analysis_static.c`、`analysis_eigen.c`、`dynamics_system.c`、`dynamics_state.c`、`nlgeom*.c` 的既有 MPC 消元与投影 | 线性静力、模态、屈曲、隐式动力、线性静力预载后接模态/动力、非线性齐次 MPC 路径支持转动耦合；B32/壳单项目转动耦合显式动力可用（集中质量保持对角），B31 显式因既有集中质量缺少转动分量返回“缺少集中质量”明确错误，组合耦合带非零偏移 `r≠0` 的显式动力按既有非对角质量检查报错；静力 `ROT` DAT/FRD 与模态 `ROT` 块均写出表面节点与参考节点相等的转角；参考节点广义转角/反力矩及表面节点反力按既有路径恢复 |
| 自建测试 | `tests/test_core.c` 新增 `test_kinematic_rotational_parser`；`tests/test_structures.c` 新增 `test_kinematic_rotational_input_and_equations`、`test_kinematic_rotational_overall` 与 `kinematic_result_max_difference`；`tests/test_eigen.c` 新增 `test_kinematic_rotational_eigen`；`tests/test_dynamics.c` 新增 `test_kinematic_rotational_dynamics` 与差值辅助；`tests/test_nlgeom.c` 新增 `test_kinematic_rotational_nonlinear` 与差值辅助 | 覆盖自由度 4～6/4～6、1～6、单自由度与多行组合解析；错误边界 0/7/逆序/非整数/缺数据/无耦合/缺 KINEMATIC/未知选项/ORIENTATION/重复范围/参考节点不存在或为 0/转动用于实体/混合表面/重复耦合/固定冲突/循环依赖/刚性体冲突；B31/B32/B31R/B32R 与 S3/S4/S4R/S6/S8/S8R 方程数量/系数；B31/B32 纯转动扭转与直接端部力矩等价、S4/S8R 转动耦合与直接节点力矩等价、组合 1～6 耦合参考点偏移位置项与直接等效载荷一致、全节点耦合刚体转动零应变；模态/屈曲频率/振型、模态 ROT DAT/FRD 块、静力预载模态与预载隐式动力、隐式 B31 与显式 S4/B32 动力响应、B31 显式质量报错、非线性小载荷与线性一致及方程关系；自建断言实际合计 35863 项（`test_core` 490、`test_solids` 5796、`test_structures` 11643、`test_eigen` 1682、`test_nlgeom` 6351、`test_material` 6042、`test_contact` 493、`test_dynamics` 777、`test_beam_section` 78、`test_hyperelastic` 2511） |
| 官方算例与验证 | 未新增官方自动算例：官方 `coupling1/2/3/cyl/hinge` 均包含未实现的 `*SECTION PRINT`，其中 `coupling3`/`cyl` 另含耦合 `ORIENTATION`，`hinge` 为大转动 `NLGEOM`，且均为 C3D20R 三维实体表面（无转动自由度）；其余官方算例无转动耦合独立输入 | 保持 23 个官方算例、51 项比较与阶段9集成检查 4 组全部回归通过；干净构建 `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 通过 |


## 阶段47点质量单元 `MASS` 与 `*MASS`

以下功能在阶段46之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段47节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 单元类型与模型 | `include/element_types.h` 新增 `CCX_ELEMENT_MASS` 和 `CCX_CATEGORY_MASS`；`src/elements/element_types.c` 新增 `MASS` 类型表项（单节点、3 平移自由度、0 积分点、0 载荷面）；`include/model.h` 的 `CcxElement` 新增 `mass_defined`、`mass_value`；`src/model/model.c` 初始化；`src/model/model_section.c` 新增 `ccx_model_set_mass` | `*ELEMENT,TYPE=MASS,ELSET=...` 每单元 1 个节点，沿用既有 *ELEMENT 数据续行、节点存在和重复定义校验；`*MASS,ELSET=...` 只接受一个正有限质量值，先完整校验集合存在/非空、全部成员为 MASS 单元、不重复赋值再写入；未定义质量在解析末校验拒绝；点质量不需要材料、截面或密度，`*SOLID SECTION` 误用于 MASS 集合明确拒绝；不同 ELSET 的 *MASS 块可赋不同质量值 |
| 点质量模块 | 新增 `include/mass.h`、`src/elements/mass.c`（加入 `Makefile` 的 `COMMON_SOURCES`）：`ccx_mass_local_mass`、`ccx_mass_gravity_load`、`ccx_mass_centrifugal_load` | 局部质量矩阵为 3x3 对角 `m`（仅平移，无转动惯量）；重力载荷 `m*g*n_i`；离心载荷 `m*ω²*r_perp`（`r_perp` 为节点相对旋转轴参考点的垂向向量）；均校验 MASS 定义与质量正有限，二维/轴对称节点的非活跃分量由调用方按活动自由度掩码清零 |
| 载荷与活动自由度 | `src/model/model_load.c` 的 `ccx_model_add_gravity`/`ccx_model_add_centrifugal` 允许 MASS；`src/analysis/analysis.c` 的 `mass_node_geometry_class`、模型校验和 `ccx_analysis_build_active_mask`；`src/analysis/analysis_static.c` 与 `src/analysis/dynamics_system.c` 的 GRAV/CENTRIF 装配 | MASS 只支持 GRAV 与 CENTRIF（压力等其他载荷标签/记录明确拒绝）；GRAV/CENTRIF 不要求材料密度；离心轴对连接平面实体的节点保持平行 z 轴、对连接轴对称实体的节点保持平行 y 轴且轴上点 x=0；仅连接 MASS 的节点激活 3 个平移自由度，连接平面实体且无三维/桁架/梁/壳的节点只激活面内 2 个平移自由度；轴离开局部轴/平面时明确报错 |
| 静力/模态/屈曲 | `src/analysis/analysis_static.c`、`analysis_eigen.c`、`analysis_results.c`、`nlgeom.c` | 静力中 MASS 刚度为零，只通过 GRAV/CENTRIF/集中力/边界参与，反力与合力由既有装配/恢复路径正确给出；模态中 MASS 对角质量按既有自由方程/MPC 展开装配，与弹簧/梁/桁架刚度组合给出解析/一致频率，质量矩阵/特征值/振型路径与既有单元一致；屈曲中 MASS 不贡献刚度/几何刚度；温度载荷循环跳过 MASS（无热膨胀），非线性静力（NLGEOM/材料非线性/接触/绑定）明确拒绝 MASS 而不静默忽略；结果收集跳过 MASS，`element_ip_count=0` 且不产生积分点块 |
| 动力学 | `src/analysis/dynamics_system.c` 的 `dyn_element_local_matrices`/`dyn_build_dload_local`/`dyn_build_load_set`，`src/analysis/dynamics_state.c` 的既有集中质量/能量路径 | 隐式一致质量与显式集中质量均包含 MASS 平移对角质量；GRAV/CENTRIF 进入既有动力载荷分组/振幅/初始加速度/每步右端力/反力/能量/快照；*EQUATION 等 MPC 质量与载荷经既有投影进入自由方程；显式对角质量和隐式响应与解析解一致，MASS 单元能量为零且不破坏既有输出；显式/隐式路径对二维/轴对称节点按活动自由度清零非活跃载荷分量 |
| 结果与输出 | 复用 `src/output/output_dat.c`/`output_frd.c`/`output_dynamic.c` | MASS 无积分点，不输出应变/应力/CENT 单元行；`*EL PRINT`/`*EL FILE` 请求集合含 MASS 时仅跳过 MASS 行且不破坏其他单元结果；节点 `U/V/RF/ROT/NT` 和 FRD 输出正常；FRD 网格不写 MASS 几何单元；`*NODE PRINT` 在官方 mass1/mass3 中正常写出 |
| 官方算例比较 | `tests/run_official_solids.sh` 加入 `mass1`、`mass3` 复用 `compare_solid_examples.py`；`tests/run_official_eigen.sh` 加入 `mass2`，`compare_stage4_examples.py` 新增 `mass2` 十阶模态分支；`compare_solid_examples.py` 为 `mass3` 增加 CAX8R 轴对称容差 | `mass1` 位移节点 100 y 分量与官方一致 `8.778365e-02`，全分量最大绝对差约 `9.0e-15`；`mass2` 十阶特征值最大相对差约 `1.5e-7`；`mass3` 位移最大绝对差约 `8.1e-8`、显著分量最大相对差约 `5.4e-3`（小分量）主位移分量相对差约 `5.8e-5`，单元平均应力最大绝对差约 `7.2e-3`、最大相对差约 `3.1e-4`，均通过新增容差。官方算例由 23 个增至 26 个；脚本文本 PASS 比较行由 46 项增至 50 项（新增 mass1 1 项、mass2 1 项、mass3 2 项；此前记录“51 项比较”与实际 PASS 行存在既有 5 项口径差，详见 `records/tests.md`） |
| 自建测试 | `tests/test_core.c` 新增 `test_mass_parser`；`tests/test_solids.c` 新增 `test_mass_solid_input`；`tests/test_structures.c` 新增 `test_mass_static_overall`；`tests/test_eigen.c` 新增 `test_mass_eigen`；`tests/test_dynamics.c` 新增 `test_mass_dynamics` | 覆盖 `*ELEMENT,TYPE=MASS`/`*MASS` 解析正反例（单/多 MASS、ELSET、质量值、未知/空/非正/非有限/字段数/重复/未知选项/步内/缺 *MASS/误用截面等）和类型表/节点数/自由度/活动掩码；弹簧+质量重力/离心解析位移/反力、二维/轴对称节点活动自由度与等效集中力一致、C3D8+MASS 反力平衡与积分点布局、*EQUATION 质量投影、NLGEOM 拒绝；模态单自由度/双自由度弹簧-质量链/B31 端部质量解析与无刚度拒绝；动力隐式阶跃/预载自由振动、显式初始加速度/初始速度自由振动、反力、DAT/FRD 输出、MPC 质量投影；自建断言实际合计 36012 项（`test_core` 547、`test_solids` 5802、`test_structures` 11693、`test_eigen` 1698、`test_nlgeom` 6351、`test_material` 6042、`test_contact` 493、`test_dynamics` 797、`test_beam_section` 78、`test_hyperelastic` 2511），相对阶段46 增加 149 项 |
| 测试计数与验证 | 阶段47 自建断言合计 36012 项（构成见上），官方算例 26 个、脚本文本 PASS 比较 50 项（新增 4 项；旧口径说明见 `records/tests.md`），阶段9集成检查 4 组 | 干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过；未创建提交或推送 |


## 阶段48各向异性/正交各向异性线弹性（3D 实体）与官方 `aniso` 比较

以下功能在阶段47之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段48节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 输入解析 | `include/model.h` 新增 `CcxElasticType` 与 `CcxMaterial.elastic_type/elastic_matrix[36]`；`src/input/input_internal.h` 新增 `elastic_type/elastic_required/elastic_pending_count/elastic_pending[21]`；`src/input/input_material.c` 的 `handle_elastic`/`parse_elastic_data`；`src/input/input.c` 的 `BLOCK_ELASTIC` 结束校验 | `*ELASTIC,TYPE=ISO/ISOTROPIC` 保持既有 `E,nu` 常值/温度相关行；新增 `TYPE=ANISOTROPIC`（别名 `ANISO`，21 个常数）和 `TYPE=ORTHO/ORTHOTROPIC`（9 个常数）；常数按单行或多行（官方 `aniso` 为 8+8+5 三行）累计，达到总数后一次写入模型；字段不足、超过总数（含温度列）、非数值/非有限、非对称/非正定（构造校验）明确报错；`TYPE=ENGINEERING CONSTANTS` 明确报错，未知 `TYPE` 明确报错；`*ORIENTATION` 仍按未支持关键字报错 |
| 常数顺序与矩阵组装 | `src/model/model_material.c` 的 `ccx_model_set_elastic_anisotropic`/`ccx_model_set_elastic_orthotropic`；`include/material.h` 的 `ccx_elastic_matrix_validate`；`src/materials/material.c` | 与旧程序 `elastics.f`/`anisotropic.f`/`linel.f` 核对：21 常数顺序为 `D1111,D1122,D2222,D1133,D2233,D3333,D1112,D2212,D3312,D1212,D1113,D2213,D3313,D1213,D1313,D1123,D2223,D3323,D1223,D1323,D2323`（注意 `D1212` 位于第 10 项，随后是 `D1113`、`D1213`、`D1313`，与手册标准顺序一致）；9 正交常数顺序为 `D1111,D1122,D2222,D1133,D2233,D3333,D1212,D1313,D2323`，正应力-剪应力耦合项为零；矩阵按 xx、yy、zz、xy、xz、yz Voigt 顺序和工程剪应变存放，不另乘 2；设置时校验有限、对称（相对容差 1e-12）和正定（Cholesky，主元阈值 1e-12×最大对角元），失败返回明确错误；成功后清零 `young/poisson`；各向同性 `E,nu` 路径不变 |
| 材料组合限制 | `src/model/model_material.c` 的 `ccx_model_add_plastic_point_temperature`/`ccx_model_set_plastic_hardening`/`ccx_model_add_creep_point`/`ccx_model_set_expansion`/`ccx_model_add_expansion_point`；`src/input/input_material.c` 的 `handle_plastic`/`handle_creep`/`handle_expansion`/`handle_elastic`；`src/input/input.c` 的 `validate_final_state` | 各向异性/正交各向异性线弹性与 `*PLASTIC`、`*CREEP`、`*HYPERELASTIC`/`*HYPERFOAM`、`*EXPANSION` 组合在解析/模型接口明确报错；重复 `*ELASTIC` 报重复定义；与 `*TEMPERATURE` 或非零初始温度组合在解析末明确报错；与接触/绑定组合在解析末报错；用于二维实体/轴对称/桁架/梁/壳单元时在解析末明确报“只支持三维实体单元” |
| 本构与单元路径 | `src/elements/solid_geometry.c` 的 `solid_material_matrix`/`solid_hourglass_shear_modulus`；复用 `ccx_elastic_solid_matrix`/`ccx_elastic_solid_matrix_temperature`、`ccx_solid_stiffness`、`ccx_solid_integration_results`、`ccx_solid_mass`、`ccx_solid_body_load`、`ccx_solid_centrifugal_load` | 全部三维实体 `C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R` 的刚度与积分点应力使用已存 6x6 矩阵；二维/轴对称在 `solid_material_matrix` 明确拒绝；`C3D8R` 沙漏稳定剪切模量取 `(D1212+D1313+D2323)/3`（各向同性退化时等于 `E/[2(1+ν)]`），`C3D20R` 无沙漏项；质量/重力/离心只依赖密度与几何，各向异性材料可用；热载荷路径在温差非零时明确拒绝；线性静力、静力预载、模态、屈曲、隐式/显式动力均经既有实体刚度路径使用各向异性 D 矩阵；`NLGEOM`/材料非线性/接触/绑定静力入口明确拒绝各向异性材料 |
| 温度与材料非线性拒绝 | `src/materials/material.c` 的 `ccx_material_elastic_properties`/`ccx_elastic_axial`/`ccx_elastic_solid_matrix`/`ccx_elastic_thermal_strain`/`ccx_elastic_thermal_strain_temperature`；`src/analysis/analysis.c` 的 `ccx_analysis_validate_model`；`src/analysis/nlgeom.c` 的 `nl_validate_geometry` | 各向异性材料不能通过各向同性参数接口查询；`ccx_elastic_solid_matrix` 在二维/平面应变调用时明确拒绝；热应变路径对非零温差明确拒绝；分析校验拒绝各向异性与非零初始温度/温度载荷/接触绑定组合及非三维实体；`nl_validate_geometry` 明确拒绝各向异性与几何非线性/材料非线性/接触绑定静力组合 |
| 官方 `aniso` 比较 | `tests/run_official_solids.sh` 在实体算例循环加入 `aniso`；复用 `tests/compare_solid_examples.py` 既有 `.dat` 位移和单元平均应力比较，未修改既有容差/逻辑 | 官方 `aniso`（C3D20R 悬臂梁、`*ELASTIC,TYPE=ANISOTROPIC` 21 常数三行、`*CLOAD`、`*NODE PRINT U`、`*EL PRINT S`）位移和单元平均应力 2 项全部 PASS；按 `.dat` 比较值与 `aniso.dat.ref` 逐值一致（解析最大绝对/相对差均为 0，输出数值到 7 位有效数字与参考文本一致）；官方算例 26→27 个、脚本实际 PASS 比较 50→52 项 |
| 自建测试 | `tests/test_core.c` 新增 `test_anisotropic_elastic_parser`；`tests/test_solids.c` 新增 `create_anisotropic_test_geometry`、`test_anisotropic_elastic_elements`、`test_anisotropic_element_results`、`test_anisotropic_solid_loads_and_rejections`、`test_anisotropic_static_inputs`；`tests/test_material.c` 新增 `test_anisotropic_elastic_materials`；`tests/test_eigen.c` 新增 `test_anisotropic_eigen`；`tests/test_dynamics.c` 新增 `dynamic_disp_difference`、`test_anisotropic_dynamics` | 覆盖 21/9 常数正例（单行、分行、旧格式 8+1、别名）、映射/对称性、各向同性等价退化、非正定/非对称/非有限/字段不足或多余/未知 TYPE/ENGINEERING CONSTANTS 错误、与塑性/蠕变/超弹性/热膨胀/温度/初始温度/接触绑定/二维/轴对称/桁架/梁/壳组合拒绝；全部 8 种三维实体刚度与各向同性退化一致、刚体平移零力、C3D8R 沙漏等效剪切模量及缩放；含正剪耦合矩阵下全部类型常应变积分点应力/应变与直接 D 矩阵乘积一致；各向异性单轴拉伸/简单剪切解析位移/应力/反力、正交各向异性同一算例一致、NLGEOM 拒绝；质量/重力/离心载荷路径与热载荷拒绝；模态退化频率一致、刚度加倍特征值加倍、各向异性预载模态与各向同性一致且预载改变频率、屈曲因子一致；隐式/显式动力退化与刚度加倍分别与 E=1000/2000 各向同性一致；自建断言实际合计 36380 项（`test_core` 642、`test_solids` 6000、`test_structures` 11693、`test_eigen` 1720、`test_nlgeom` 6351、`test_material` 6082、`test_contact` 493、`test_dynamics` 810、`test_beam_section` 78、`test_hyperelastic` 2511），相对阶段47 增加 368 项 |
| 测试计数与验证 | 阶段48 自建断言合计 36380 项（构成见上），官方算例 27 个、脚本实际 PASS 比较 52 项，阶段9集成检查 4 组 | 干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过；未创建提交或推送 |


## 阶段49矩形材料方向 `*ORIENTATION` 与各向异性/正交各向异性温度数据（含官方 `beampo1/2/3` 比较）

以下功能在阶段48之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段49节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 材料方向输入与模型 | `include/model.h` 新增 `CcxOrientation`（名称、坐标系、原始六数、旋转轴/角度、行主序 3x3 方向余弦）和 `CcxModel.orientations/count/capacity`；`src/model/model_section.c` 新增 `ccx_model_add_orientation`（计算 `e1` 归一化、`e2` 去投影后归一化、`e3=e1×e2`，可选绕局部轴 Rodrigues 旋转；拒绝重复/零向量/平行向量/非法旋转）、`src/model/model.c` 新增 `ccx_model_find_orientation`；`src/input/input_internal.h` 新增 `BLOCK_ORIENTATION` 与状态、`src/input/input_section.c` 新增 `handle_orientation`/`parse_orientation_data`；`src/input/input.c` 关键字分派和块结束校验 | 支持 `*ORIENTATION,NAME=...,SYSTEM=RECTANGULAR`（默认矩形）及位于 `*STEP` 前；数据第一行六数按旧程序意义解析（局部 1 轴向量、局部 1-2 平面向量），可选第二行 `轴1-3,角度(度)` 绕局部轴旋转；未知选项、缺 NAME、重复名称、缺数据、字段数错误、非有限数、退化/平行轴、旋转轴越界、多行数据、圆柱坐标系 `SYSTEM=CYLINDRICAL` 均明确报错；多个方向名称独立保存 |
| 截面方向引用 | `include/model.h` 的 `CcxSection.orientation_index`；`src/model/model_section.c` 新增 `ccx_model_add_section_oriented`（旧 `ccx_model_add_section_full` 作 `-1` 包装）；`src/input/input_section.c` 的 `handle_solid_section`/`parse_section_data` 和 `src/input/input.c` 的 `BLOCK_SOLID_SECTION` 结束路径 | `*SOLID SECTION` 新增 `ORIENTATION=名称`，名称必须已由 `*ORIENTATION` 定义；方向索引保存在截面并随单元选择；未定义方向、在 `*STEP` 后定义、方向用于二维/轴对称/桁架或非实体截面明确报错；梁、壳截面仍不接受 `ORIENTATION`（未知选项报错）；各向同性材料可带方向但不改变结果；未给方向时保持既有全局材料轴行为 |
| 方向变换与本构 | `include/material.h` 新增 `ccx_elastic_matrix_rotate`/`ccx_material_elastic_matrix_temperature`；`src/materials/material.c` 按四阶张量 `C_global(i,j,k,l)=A(i,a)A(j,b)A(k,c)A(l,d)C_local(a,b,c,d)` 旋转 6x6 矩阵（Voigt `xx,yy,zz,xy,xz,yz`、工程剪应变），旋转后重校验对称正定；`include/element.h`/`src/elements/solid_geometry.c` 的 `CcxSolidGeometry.material_rotation[9]/material_rotation_defined`、`ccx_solid_geometry_set_orientation`、`solid_material_matrix`、`solid_hourglass_accumulate`；`src/analysis/analysis.c` 的 `build_solid_geometry` 和 `src/analysis/dynamics_system.c` 的 `dyn_build_solid_geometry` 按截面方向设置几何方向 | 三维实体刚度、积分点应力/应变、反力、质量/重力/离心和沙漏路径使用整体坐标旋转后的 D 矩阵；各向同性路径跳过旋转保持逐位不变；`C3D8R` 沙漏等效剪切模量对旋转后矩阵取三个剪切对角均值；线性静力、静力预载、模态、屈曲、隐式/显式动力均使用变换后矩阵；二维/轴对称各向异性、`NLGEOM`、材料非线性、接触/绑定等既有拒绝保持 |
| 温度相关各向异性数据 | `include/model.h` 新增 `CcxElasticMatrixPoint` 与 `CcxMaterial.elastic_matrix_points/count/capacity`；`src/model/model_elastic.c` 新增 `ccx_model_add_elastic_anisotropic_point`/`ccx_model_add_elastic_orthotropic_point`（每点构造 6x6 并校验对称正定、温度严格递增、禁止常值/温度混用和类型混用）；`src/input/input_material.c` 的 `parse_elastic_data` 支持每组常数末尾附温度列及多温度点（旧格式 ORTHO 8+1、ANISO 8+8+5；无温度常数路径保持）；`src/materials/material.c` 的 `ccx_material_elastic_matrix_temperature` 按温度分段线性插值并在区间外取端点值、插值后校验正定；`ccx_material_resolve_temperature` 对各向异性更新解析副本矩阵 | `*ELASTIC,TYPE=ORTHO/ORTHOTROPIC/ANISOTROPIC` 支持单温度点（如 `beampo` 的 294.）和多温度点；温度必须严格递增，常值行与温度行不可混用，字段不足/多余/非数值/非有限/非正定明确报错；节点/积分点温度、模态与动力初始温度均按温度插值矩阵求值；非零初始温度现允许用于温度相关各向异性刚度，`*TEMPERATURE` 温度载荷仍明确拒绝（非零温差热应变路径报错）；`*EXPANSION`、塑性、蠕变、超弹性、泡沫、接触绑定等组合拒绝保持 |
| 官方 `beampo1/2/3` 比较 | `tests/run_official_solids.sh` 加入 `beampo1`、`beampo2`、`beampo3`；`tests/compare_solid_examples.py` 新增官方局部应力行尾方向标签解析、从官方输入读取矩形 `*ORIENTATION` 的方向矩阵并把官方局部应力参考值旋转到整体坐标后比较（既有算例容差/逻辑不变） | `beampo1`（ORTHO 9 常数+294. 温度点、无方向）、`beampo2`（同材料+`*ORIENTATION` 全局应力输出）、`beampo3`（同方向、官方局部应力输出）各 2 项 PASS；位移最大绝对差 `beampo1` 约 `4.4e-14`、`beampo2/3` 约 `4.7e-14`；单元平均应力最大绝对差 `beampo1` 约 `1.25e-8`、显著分量最大相对差约 `6.2e-8`，`beampo2` 和旋转到整体坐标后的 `beampo3` 均为 0；官方算例 27→30 个、脚本实际 PASS 比较 52→58 项 |
| 自建测试 | `tests/test_core.c` 新增 `test_orientation_and_anisotropic_temperature_parser`；`tests/test_material.c` 新增 `test_anisotropic_temperature_and_orientation`；`tests/test_solids.c` 新增 `build_orientation_probe_material`、`test_orientation_solid_elements`、`test_orientation_static_inputs`；`tests/test_eigen.c` 新增 `test_orientation_anisotropic_eigen`；`tests/test_dynamics.c` 新增 `test_orientation_anisotropic_dynamics` | 覆盖方向解析正反例/旋转/多方向/未定义/非三维实体、温度数据多温度/旧格式/插值/端点/混合/非递增/非正定、旋转 90 度性质交换/任意方向双旋转还原/各向同性不变、实体单元（C3D8/C3D8R/C3D20/C3D20R）方向刚度对比、温度相关矩阵方向组合、静力/预载/模态/屈曲/隐式显式动力方向一致性、各向同性不变和温度载荷拒绝；自建断言实际合计 36631 项（`test_core` 724、`test_solids` 6116、`test_structures` 11693、`test_eigen` 1730、`test_nlgeom` 6351、`test_material` 6119、`test_contact` 493、`test_dynamics` 816、`test_beam_section` 78、`test_hyperelastic` 2511），相对阶段48 增加 251 项 |
| 测试计数与验证 | 阶段49 自建断言合计 36631 项（构成见上），官方算例 30 个、脚本实际 PASS 比较 58 项，阶段9集成检查 4 组 | 干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过；未创建提交或推送 |


## 阶段50 `*DISTRIBUTION` 分布方向与 `beampo4/5/6` 官方比较

以下功能在阶段49之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段50节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 分布方向模型 | `include/model.h` 新增 `CcxDistributionEntry`（单元集覆盖方向）、`CcxDistribution`（名称、默认方向原始六数与正交基、覆盖方向数组）和 `CcxModel.distributions/count/capacity`；`CcxOrientation` 新增 `distribution_index`；`src/model/model.c` 释放分布数组和覆盖数组并新增 `ccx_model_find_distribution`；`src/model/model_section.c` 新增 `orientation_build_axes` 共享正交化/旋转辅助，以及 `ccx_model_add_distribution`、`ccx_model_add_distribution_default`、`ccx_model_add_distribution_override`、`ccx_model_validate_distributions`、`ccx_model_add_orientation_distribution`、`ccx_model_orientation_axes_for_element` | 默认方向行无单元集前缀（官方 `,1.,0.,0.,0.,1.,0.`）给六个方向数；后续 `ELSET,六个方向数` 为单元集覆盖方向；每个方向行按矩形 `*ORIENTATION` 同一规则正交化并拒绝非有限/退化/平行轴；重复分布名、重复默认行、默认行非首行、重复覆盖单元集、缺失默认方向、字段数错误均明确报错；单元集是否存在/非空在输入结束时统一校验（支持官方 `beampo4/5` 中 ELSET 定义位于分布之后） |
| 分布方向解析 | `src/input/input_internal.h` 新增 `BLOCK_DISTRIBUTION`、`active_distribution`/`distribution_has_default` 状态与声明；`src/input/input_section.c` 新增 `handle_distribution`/`parse_distribution_data`；`src/input/input.c` 增加关键字/数据行分派、块结束校验和解析末分布校验 | `*DISTRIBUTION,NAME=名称` 必须位于 `*STEP` 前；只支持 `NAME` 选项，缺 NAME/重复名/未知选项（含 `LOCATION`、`TABLE`）/步内出现/空数据/首行非默认/重复默认/重复覆盖单元集/字段数/非有限/退化/平行/未知单元集/退化覆盖均明确报错；一个输入可含多个分布，每个分布含默认方向与任意个单元集覆盖方向 |
| 分布引用方向与逐单元查询 | `src/input/input_section.c` 的 `parse_orientation_data`/`handle_orientation` 扩展第一行单字段非数值文本为分布名称；`src/input/input.c` 的 `BLOCK_ORIENTATION` 调用 `ccx_model_add_orientation_distribution`；`ccx_model_orientation_axes_for_element` 按单元选择有效正交基 | `*ORIENTATION,NAME=OR` 数据行可为六个方向数或单个分布名称；分布引用允许可选第二行 `轴,角度` 并作用于选中方向；未知分布名、字段混合、纯数值单字段、分布引用多字段、额外数据行、重复方向名、圆柱系统均明确报错；逐单元选择按覆盖行输入顺序检查单元是否属于对应单元集，最后一个命中的覆盖行优先，均未命中用默认方向；该规则按旧程序 `distributions.f`/`orientations.f`/`solidsections.f` 的按行覆盖顺序固化 |
| 单元与分析路径 | `src/analysis/analysis.c` 的 `build_solid_geometry` 与 `src/analysis/dynamics_system.c` 的 `dyn_build_solid_geometry` 改为按单元查询有效方向并设置 `CcxSolidGeometry.material_rotation` | 三维实体各向异性/正交各向异性在每个单元按有效方向旋转 6x6 矩阵，各积分点共用单元常量方向；支持温度相关矩阵；覆盖 C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R、线性静力、预载、模态、屈曲、隐式/显式动力和 C3D8R 沙漏；输出保持整体坐标；保持阶段49各向同性方向不变和各向异性非零初始温度支持；二维/轴对称/梁壳/桁架方向、各向异性温度载荷/热膨胀/塑性/蠕变/超弹性/接触/绑定/NLGEOM 等既有拒绝保持 |
| 前向单元集引用与 `COORD` 输出 | `src/input/input_section.c` 的 `handle_solid_section`/`append_pending_section`/`resolve_pending_sections`；`include/analysis.h` 新增 `el_print_coord`；`src/input/input_output.c` 支持 `*EL PRINT,COORD`；`src/output/output_dat.c` 新增 `write_dat_coordinates` 并接入静态/非线性最终结果与动力快照，`src/output/output_dynamic.c`/`src/analysis/dynamics_state.c` 纳入快照频率 | `beampo5` 的 `*SOLID SECTION` 引用稍后定义的 E3/E4 时先记录延迟截面并在全部输入读完后解析（仅支持无需数据行的三维实体截面）；`*EL PRINT` 新增 `COORD` 分量，按参考构型节点坐标与积分点形状函数输出 `global coordinates (elem, integ.pnt.,x,y,z)` 块，仅支持三维实体单元，模态/屈曲步明确拒绝；该分量是官方 `beampo4/5` 输入 `*EL PRINT S,COORD` 所需的最小补齐，不改变既有 S/E/PEEQ/CENT 输出 |
| 官方 `beampo4/5/6` 比较 | `tests/run_official_solids.sh` 实体循环加入 `beampo4`、`beampo5`、`beampo6`；复用 `tests/compare_solid_examples.py` 既有 `.dat` 位移和单元平均应力比较，未修改脚本逻辑/容差 | 三算例各 2 项 PASS；实测位移最大绝对差 `beampo4` 约 `9.88e-14`、`beampo5` 约 `1.00e-13`、`beampo6` 约 `5.21e-14`（显著分量最大相对差 0）；单元平均应力最大绝对差 `beampo4` 约 `1.25e-9`（显著分量最大相对差约 `7.4e-7`），`beampo5/6` 最大绝对/相对差均 0；官方算例 30→33 个、脚本实际 PASS 比较 58→64 项 |
| 自建测试 | `tests/test_core.c` 新增 `test_distribution_parser`、`test_coord_output`（`test_core` 724→796）；`tests/test_solids.c` 新增 `distribution_result_difference`、`test_distribution_static_inputs`、`test_distribution_all_solid_types`（`test_solids` 6116→6201）；`tests/test_eigen.c` 新增 `test_distribution_eigen`（`test_eigen` 1730→1740）；`tests/test_dynamics.c` 新增 `test_distribution_dynamics`（`test_dynamics` 816→822） | 覆盖分布解析正反例（默认/覆盖/多分布/多方向/前向 ELSET/重复/未知/错误默认/退化/平行/非有限/非三维拒绝）、分布引用与旋转、逐单元选择与最后覆盖优先、与直接方向截面静力逐量一致（位移/转角/反力/积分点应力应变/节点平均应力）、均匀分布与旋转分布一致、温度相关矩阵组合、全部 8 种三维实体旋转刚度一致、模态与预载后模态一致、隐式/显式动力一致、`COORD` 解析与积分点坐标块数值；自建断言合计 36631→36804 项（+173） |
| 测试计数与验证 | 阶段50 自建断言合计 36804 项（`test_core` 796、`test_solids` 6201、`test_structures` 11693、`test_eigen` 1740、`test_nlgeom` 6351、`test_material` 6119、`test_contact` 493、`test_dynamics` 822、`test_beam_section` 78、`test_hyperelastic` 2511），官方算例 33 个、脚本实际 PASS 比较 64 项，阶段9集成检查 4 组 | 干净构建 `make clean` + `make test`、ASan/UBSan 完整 `make test`、恢复普通干净构建后再次完整 `make test` 全部通过；未创建提交或推送 |

## 阶段51 `*ELASTIC,TYPE=ENGINEERING CONSTANTS` 工程常数各向异性线弹性

以下功能在阶段50之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段51节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 工程常数输入与模型 | `include/model.h` 新增 `CCX_ELASTIC_ENGINEERING` 枚举及 `ccx_model_set_elastic_engineering`/`ccx_model_add_elastic_engineering_point` 声明；`src/model/model_elastic.c` 新增 `model_engineering_matrix`（9 个工程常数到 6x6 刚度矩阵转换与正定校验）及两个公开设置/温度点接口；`src/input/input_material.c` 的 `handle_elastic`/`parse_elastic_data` 支持 `TYPE=ENGINEERING CONSTANTS`（别名 `ENGINEERINGCONSTANTS`）并新增 `input_elastic_type_name`/`elastic_store_constants`/`elastic_store_point`；`src/input/input.c` 的 `BLOCK_ELASTIC` 结束校验使用类型名称辅助 | 数据顺序 `E1,E2,E3,nu12,nu13,nu23,G12,G13,G23`；旧程序 8+1 两行格式（第二行 `G23[,温度]`）和单行 9 常数/9 常数+温度列格式均可；温度列为每组常数最后一个常数后的额外字段，支持单行/多行与多温度点，温度严格递增、禁止常值与温度相关混用、禁止不同弹性类型温度点混用；字段不足/多余、非数值/非有限、`E1/E2/E3<=0`、`G12/G13/G23<=0`、泊松比破坏柔度矩阵正定、转换后矩阵非对称正定、重复定义、未知 TYPE 明确报错；材料类型保存为 `CCX_ELASTIC_ENGINEERING`，`young/poisson` 清零 |
| 物理与矩阵转换 | `src/model/model_elastic.c` 的 `model_engineering_matrix` | 按旧程序 `elastics.f` 约定计算 `nu21=nu12*E2/E1`、`nu31=nu13*E3/E1`、`nu32=nu23*E3/E2`、`delta=1-nu12*nu21-nu23*nu32-nu31*nu13-2*nu21*nu32*nu13`、`gamma=1/delta`；刚度项 `D1111=E1(1-nu23nu32)gamma`、`D1122=E1(nu21+nu31nu23)gamma`、`D2222=E2(1-nu13nu31)gamma`、`D1133=E1(nu31+nu21nu32)gamma`、`D2233=E2(nu32+nu12nu31)gamma`、`D3333=E3(1-nu12nu21)gamma`，剪切对角为 `G12,G13,G23`，无正应力-剪应力耦合；Voigt 顺序 `xx,yy,zz,xy,xz,yz`，剪应变为工程剪应变；等价于 6x6 柔度矩阵求逆，等价于 `TYPE=ORTHO` 9 个刚度常数 `D1111,D1122,D2222,D1133,D2233,D3333,D1212,D1313,D2323`；`E1=E2=E3=E, nu12=nu13=nu23=nu, G=E/[2(1+nu)]` 时与各向同性 `E,nu` 矩阵一致；转换后经 `ccx_elastic_matrix_validate` 再次校验对称正定 |
| 温度、方向与分布复用 | `src/model/model_elastic.c` 的温度点接口、`src/materials/material.c` 的 `ccx_material_elastic_matrix_temperature`/`ccx_elastic_matrix_rotate`/`ccx_material_resolve_temperature`、`src/analysis/analysis.c` 与 `src/analysis/dynamics_system.c` 的实体几何构造 | 工程常数温度点按各自常数转换为矩阵并保存，按温度分段线性插值、端点截断、插值后校验正定；非零初始温度可求值，`*TEMPERATURE` 温度载荷仍拒绝；矩形 `*ORIENTATION`、`*DISTRIBUTION` 分布方向、可选旋转、逐单元覆盖选择和全部分析路径与既有各向异性/正交各向异性共用；输出保持整体坐标 |
| 分析路径与拒绝 | `src/elements/solid_geometry.c`、`src/analysis/analysis.c`/`analysis_static.c`/`analysis_eigen.c`/`dynamics_system.c`、`src/analysis/nlgeom.c` 及最终模型校验 | 支持全部三维实体 `C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R` 的刚度、积分点应力/应变、反力、质量/重力/离心、C3D8R 沙漏、线性静力、预载、模态、屈曲、隐式/显式动力、初始温度矩阵求值和方向/分布；二维/轴对称/桁架/梁/壳/连接单元、`*TEMPERATURE`、`*EXPANSION`/热应变、`*PLASTIC`/`*CYCLIC HARDENING`、`*CREEP`、`*HYPERELASTIC`/`*HYPERFOAM`、接触/绑定、`NLGEOM`、材料非线性静力组合明确拒绝（错误信息包含“工程常数”）；密度仍允许 |
| 自建测试 | `tests/test_core.c` 新增 `test_engineering_constants_parser`（`test_core` 796→851）；`tests/test_material.c` 新增 `test_engineering_constants_materials`（6119→6166）；`tests/test_solids.c` 新增 `build_engineering_probe_material`、`test_engineering_static_inputs`、`test_engineering_all_solid_types`（6201→6341）；`tests/test_eigen.c` 新增 `test_engineering_eigen`（1740→1761）；`tests/test_dynamics.c` 新增 `test_engineering_dynamics`（822→834） | 覆盖旧格式 8+1、单行 9 常数、别名、温度列/多温度点/单行带温度、方向/分布组合、字段/数值/正定/温度/重复/组合/非三维实体/温度载荷/绑定错误边界；柔度求逆矩阵解析值、与等价 `ORTHO` 常数及 `E,nu` 各向同性矩阵一致、方向旋转、温度插值/端点/解析副本；全部 8 种实体刚度与等价正交各向异性一致、C3D8R 沙漏、单轴与简单剪切解析、温度插值静态响应、分布方向静力/模态/屈曲/隐式显式动力一致；自建断言合计 36804→37079（+275） |
| 官方算例与验证 | 官方输入核对：`test/shell4.inp` 使用 `*ELASTIC,TYPE=ENGINEERING CONSTANTS` 但为壳单元，本实现壳各向异性仍明确拒绝；`test/lin_stat_twisted_beam.inp` 仅在参考文献标题中出现 `ENGINEERING`，不是关键字 | 阶段51未新增官方自动算例，保持 33 个官方算例、脚本实际 PASS 比较 64 项与阶段9集成检查 4 组；既有全部自建测试、官方比较和阶段9检查回归通过；干净构建 `make clean` + `make test` 无警告通过，ASan/UBSan 完整 `make test` 通过，恢复普通干净构建后再次完整 `make test` 通过；未创建提交或推送 |

## 阶段52测试源目录拆分

阶段52仅调整测试源码组织：原 `tests/test_<name>.c` 按测试主题拆分到 `tests/<name>/` 子目录（内部共享头、支持源、主题测试源、入口源），`test_beam_section.c`/`test_hyperelastic.c` 移入对应子目录并保持单文件，`Makefile` 按分目录源文件列表构建原测试二进制；功能、数值算法、输入/预期值、断言计数、输出和官方/阶段9比较行为未变，详见 `records/layout.md`、`records/tests.md` 和 `records/status.md` 阶段52节。

## 阶段53圆柱材料方向 `*ORIENTATION,SYSTEM=CYLINDRICAL`

以下功能在阶段52之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段53节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 圆柱方向模型与解析 | `include/model.h` 的 `CcxOrientation` 新增 `system=2`、`cylindrical_origin[3]`、`cylindrical_axis[3]` 及 `ccx_model_orientation_definition_for_element` 声明；`src/model/model_section.c` 新增 `orientation_build_cylindrical`（校验有限数、轴方向长度大于 `1e-12` 并归一化）；`ccx_model_add_orientation` 接受 `SYSTEM=CYLINDRICAL` 并按旧程序保存轴上第一点和归一化轴向，拒绝圆柱方向额外旋转；`ccx_model_add_orientation_distribution` 拒绝圆柱方向引用分布；`ccx_model_orientation_axes_for_element` 对圆柱方向明确报“需按点查询”；新定义查询对接单元几何构造；`src/input/input_section.c` 的 `handle_orientation` 接受 `SYSTEM=CYLINDRICAL`，数据行仍为六个有限数（两轴点），可选旋转行在模型接口明确拒绝；`src/input/input_internal.h` 注释同步 | 数据语义按旧程序 `orientations.f`/`transformatrix.f`：前三个数为轴线上第一点，后三个数为轴线上第二点；非有限、零长度/退化轴、重复名称、未知 SYSTEM、未知选项、缺数据/字段数错误、多余行、步内出现明确报错；圆柱方向与 `*DISTRIBUTION` 组合明确报错；圆柱方向仍只通过 `*SOLID SECTION,ORIENTATION` 用于三维实体，二维/轴对称/桁架/梁/壳明确拒绝；矩形方向、分布方向、温度数据与多方向行为保持 |
| 逐积分点局部轴 | `include/element.h` 的 `CcxSolidGeometry` 新增 `material_cylindrical_defined`、`material_axis_origin[3]`、`material_axis_direction[3]` 及 `ccx_solid_geometry_set_cylindrical_orientation`/`ccx_solid_orientation_axes_at`；`src/elements/solid_geometry.c` 实现按点计算局部 `1/2/3` 轴：径向 `e1` 为点到轴原点向量去除轴向分量后归一化，轴向 `e3` 为归一化轴方向，环向 `e2=e3×e1`，组成行主序方向余弦；投影长度小于 `1e-10` 时按旧程序回退选取与轴向垂直的任意基（依 `|e3x|`、`|e3y|` 否则分支） | 轴上/近轴行为与旧程序 `transformatrix` 一致并有测试覆盖；轴向/轴点非有限、轴向零长度、重复设置方向、矩形方向与圆柱方向混设明确报错；矩形方向按点查询仍返回常量方向余弦 |
| 材料矩阵与单元路径 | `src/elements/solid_internal.h`/`solid_geometry.c` 的 `solid_material_matrix` 新增积分点整体坐标参数，圆柱方向逐积分点调用 `ccx_elastic_matrix_rotate` 旋转温度相关/常值局部矩阵；`solid_point_coordinates` 由形函数插值积分点整体坐标；`src/elements/solid_stiffness.c`、`solid_results.c`、`solid_loads.c` 均传入积分点坐标；`solid_hourglass_accumulate` 对 C3D8R 在减缩积分中心点的圆柱方向旋转后取等效剪切模量；`src/analysis/analysis.c` 与 `src/analysis/dynamics_system.c` 的实体几何构造改用方向定义查询并按系统类型设置圆柱轴或矩形方向 | 各向同性材料不变；各向异性/正交各向异性/工程常数三维实体全部 `C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R` 的刚度、积分点应力/应变、反力、质量/重力/离心、C3D8R 沙漏、线性静力、静力预载、模态、屈曲、隐式 HHT-α、显式中心差分均逐积分点使用局部方向；温度相关矩阵按积分点温度插值后旋转；输出保持整体坐标；既有矩形方向/分布方向/各向同性结果不回归；温度载荷/热膨胀/塑性/蠕变/超弹性/泡沫/接触/绑定/NLGEOM/二维/梁壳/桁架方向等既有拒绝保持 |
| 官方算例与验证 | 核对官方 `test/` 中含 `SYSTEM=CYLINDRICAL` 的输入仅 `cyl.inp` 和 `coupling3.inp`，二者均把圆柱方向用于 `*COUPLING,ORIENTATION` 而非材料 `*ORIENTATION` 引用，且依赖本实现不支持的耦合 `ORIENTATION` | 阶段53未新增官方自动算例，保持 33 个官方算例、脚本实际 PASS 比较 64 项与阶段9集成检查 4 组 |
| 自建测试 | `tests/core/test_core_advanced_parsers.c` 新增圆柱方向解析正例/轴退化/额外旋转/分布引用拒绝（`test_core` 851→860）；新建 `tests/solids/test_solids_cylindrical.c` 并加入 `SOLID_TEST_SOURCES`，新增轴定义/局部轴/轴上回退/设置错误边界、全部实体刚度逐积分点参考对比、C3D8R 中心等价与轴线单元、各向同性不变、温度相关矩阵、工程常数等价、线性位移场解析、重力/离心和拒绝测试（`test_solids` 6341→6640）；`tests/material/test_material_anisotropic.c` 新增圆柱方向旋转与温度插值可交换/对称正定测试（`test_material` 6166→6218）；`tests/eigen/test_eigen_rotational_anisotropic.c` 新增圆柱方向模态/预载模态/屈曲与中心等价矩形方向一致测试（`test_eigen` 1761→1780）；`tests/dynamics/test_dynamics_advanced.c` 新增隐式/显式动力圆柱方向与中心等价矩形方向一致测试（`test_dynamics` 834→840） | 按 10 个测试程序实际输出自建断言合计 37079→37464 项（+385）；矩形方向、分布方向、工程常数及各向同性回归全部通过 |
| 测试计数与验证 | 阶段53 自建断言合计 37464 项（`test_core` 860、`test_solids` 6640、`test_structures` 11693、`test_eigen` 1780、`test_nlgeom` 6351、`test_material` 6218、`test_contact` 493、`test_dynamics` 840、`test_beam_section` 78、`test_hyperelastic` 2511），官方算例 33 个、脚本实际 PASS 比较 64 项、`make test` 总 PASS 行 68 | 干净构建 `make clean` + `make test` 无警告通过；ASan/UBSan 完整 `make test` 通过；恢复普通干净构建后再次完整 `make test` 通过；未创建提交或推送 |

## 阶段54二维实体各向异性/正交各向异性/工程常数线弹性

- 支持范围：`CPE3/CPE4/CPE4R/CPE6/CPE8`、`CPS3/CPS4/CPS4R/CPS6/CPS8`、`CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R` 的 `*ELASTIC,TYPE=ANISOTROPIC/ORTHO/ORTHOTROPIC/ENGINEERING CONSTANTS`（含阶段49至阶段51温度数据点、多温度点及初始温度矩阵求值）线弹性；材料轴按整体坐标不旋转；质量、重力、离心、线性静力、静力预载、模态、屈曲、隐式/显式动力和温度数据求值路径复用既有实体材料矩阵调用。
- 材料矩阵选择：`src/materials/material.c` 新增 `material_plane_stress_condense`（按 `D_cond,ab=D_ab-D_a2*D_2b/D_22`，a,b∈{xx,yy,xy}，仅填充面内分量并校验对称/正定）和公开接口 `ccx_material_plane_stress_ezz`（按 `εzz=-(D20*εxx+D21*εyy+D23*γxy)/D22` 计算面外应变）；`include/material.h` 增补声明。`ccx_elastic_solid_matrix`/`ccx_elastic_solid_matrix_temperature` 对一般各向异性/正交/工程常数材料在 `dimension=2, plane_strain=1` 返回完整 6x6（平面应变或轴对称），`dimension=2, plane_strain=0` 返回 σzz=0 缩聚的面内 3x3 嵌入 6x6 矩阵（其余行列清零），`dimension=3` 返回完整矩阵；各向同性、温度插值和端点截断规则不变。
- 单元与结果：`src/elements/solid_geometry.c` 的 `solid_material_matrix` 允许二维各向异性（不旋转），二维几何若设置矩形或圆柱材料方向仍明确报错；轴对称仍按完整 6x6（x=径向、y=轴向、z=环向）并沿用 `2*pi*r` 测度；`src/elements/solid_results.c` 对平面应力各向异性用完整矩阵和 `ccx_material_plane_stress_ezz` 求 `εzz` 并置 `σzz=0`，平面应变用完整矩阵输出 `σzz`，轴对称输出全部环向/径向/轴向/剪切分量；单点减缩 `CPE4R/CPS4R/CAX4R` 的沙漏等效剪切模量取对应二维有效材料矩阵的面内剪切刚度 `D[3][3]`（平面应力为缩聚矩阵，平面应变/轴对称为完整矩阵），三维 `C3D8R` 仍取三个剪切对角均值；静态/预载/模态/屈曲/隐式/显式动力和质量/体力/离心路径自动复用。
- 方向与组合限制：`*SOLID SECTION,ORIENTATION` 与 `*DISTRIBUTION` 仅三维实体，二维实体引用方向/分布继续明确报错；各向异性二维与 `*TEMPERATURE`、`*EXPANSION`/非零热应变、`*PLASTIC`/`*CYCLIC HARDENING`、`*CREEP`、`*HYPERELASTIC`/`*HYPERFOAM`、接触/绑定、`NLGEOM`/材料非线性静力组合明确拒绝；桁架、梁、壳和连接单元仍拒绝各向异性；`src/input/input.c`、`src/analysis/analysis.c` 将只允许三维实体改为只允许实体单元（含二维），`src/elements/shell.c` 的壳平面应力矩阵入口新增显式拒绝；三维各向异性、方向/分布/圆柱、工程常数和全部既有各向同性二维行为保持。
- 测试与计数：新增 `tests/material/test_material_2d_anisotropic.c`、`tests/solids/test_solids_2d_anisotropic.c`、`tests/core/test_core_2d_anisotropic.c`、`tests/eigen/test_eigen_2d_anisotropic.c`、`tests/dynamics/test_dynamics_2d_anisotropic.c` 并加入 `Makefile`；更新 `tests/core/test_core_parsers.c`、`tests/core/test_core_advanced_parsers.c`、`tests/solids/test_solids_anisotropic_orientation.c`、`tests/material/test_material_anisotropic.c` 中旧的二维拒绝断言为接受/矩阵一致性断言。自建断言合计 37464→41326（`test_core` 902、`test_solids` 10168、`test_structures` 11693、`test_eigen` 1855、`test_nlgeom` 6351、`test_material` 6313、`test_contact` 493、`test_dynamics` 962、`test_beam_section` 78、`test_hyperelastic` 2511），相对阶段53增加 3862 项；保持官方 33 个算例、脚本实际 PASS 比较 64 项、`make test` 总 PASS 行 68 与阶段9集成检查 4 组全部通过；未新增官方算例（官方二维相关输入 `dam.inp` 的各向异性为 `*CONDUCTIVITY` 且弹性为各向同性，`anipla*.inp` 为 C3D20 三维正交各向异性并依赖塑性/蠕变，无仅依赖已支持组合的二维各向异性线弹性独立输入）。

## 阶段56全固定/零自由方程非线性静力与模态空打印块（spring4/spring7）

以下功能在阶段55之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段56节为准。

- 零自由方程非线性静力：`src/analysis/nlgeom.c` 的 `nl_workspace_init` 移除零自由方程拒绝，`free_count==0` 时仍完成自由度映射、单元缓存、材料历史和接触工作区构建；`nl_solve_increment` 在残差为零时直接返回（`iteration_count==0`），不调用稠密/SPOOLES 线性求解，`nl_run_load_steps` 按默认单增量完成并记录一条增量历史（迭代列至少 1、相对残差 0），提交位移、材料历史、接触状态、反力与最终结果；`nl_prepare_result` 对全固定模型按 `internal_global-external_global` 给出反力，`result->free_dof_count=0`。线性静力在 `free_count==0` 时跳过 SPOOLES 求解并按固定/指定位移恢复解与反力；模态/屈曲零自由方程仍在 `analysis_eigen.c` 明确报“模型没有自由自由度”。
- 弹簧节点活动自由度扩展：`src/analysis/analysis.c` 的 `ccx_analysis_build_active_mask` 对 SPRING1/SPRING2 节点激活全部三个平移自由度并保留 `*SPRING` 指定自由度（含 4～6 转动自由度）；SPRINGA 保持激活两节点三个平移自由度。该规则使官方 `spring7` 中节点 2 的 y 方向非零边界（弹簧仅作用于 x）成为活动自由度并接受指定值 3，反力 y/z 为零；其他未连接/未固定平移自由度参与既有悬空自由度检查。
- 模态/屈曲空打印块：`src/input/input.c` 的 `finish_block` 在 `*FREQUENCY`/`*BUCKLE` 步允许无分量行的空 `*NODE PRINT`/`*EL PRINT` 块，按无打印请求处理并把对应打印频率置 0，保留已解析的 NSET/ELSET；静态/动力空打印块仍在非 `FREQUENCY=0` 时明确报缺少分量行，`FREQUENCY=0` 关闭规则保持；`*NODE FILE`/`*EL FILE` 仍要求分量行。
- 预载静力步结果与 DAT 输出：`include/analysis.h` 新增 `CcxPreloadPrintSpec`、`CcxAnalysisSpec.preload_print`、`CcxEigenResult.preload_result/has_preload_result`；`src/input/input_step.c` 的 `snapshot_preload` 保存第一静力步节点/单元/接触打印分量、频率、集合过滤、接触过滤与步时间；`src/analysis/analysis_eigen.c` 成功时把预载静力结果移交给 `CcxEigenResult`，`src/analysis/analysis_results.c` 释放；`src/output/output.c` 新增 `apply_preload_print_snapshot`，在 `.dat` 中先复用 `write_dat_file` 写出预载步打印块，再写第二分析步特征值表/模态块，步骤号在存在预载结果时为 2（`write_dat_eigen_file` 与 `write_dat_eigen_mode_header` 同步）；预载步 FRD 文件块与参与系数/有效质量表仍未输出。
- 官方比较与差异：`tests/run_official_nlgeom.sh` 加入 `spring7`，`tests/compare_stage5_examples.py` 新增反力表读取与 `spring7` 分支（节点集合与三分量，rel `1e-5`/abs `1e-8`）；`spring7` 节点 1 fx=-20、节点 2 fx=20 与参考完全一致（最大绝对差 0，其余分量为 0）。`tests/run_official_eigen.sh` 加入 `spring4`，`tests/compare_stage4_examples.py` 新增 `spring4` 分支，比较预载步位移（rel `1e-5`/abs `1e-8`，9 个节点最大绝对差 0）与第一阶特征值（rel `1e-4`/abs `1e-10`：参考 `1.602412E+11`、本实现 `1.6024125E+11`，最大绝对差 `5.0e4`、相对差约 `3.12e-7`）；`spring4` 正常完成静力预载+频率两步（CPE8 平面应变厚度 0.2、SPRINGA、8 个自由方程、1 阶模态）。官方算例 34→36 个、脚本实际 PASS 比较 65→68 项（spring7 1 项、spring4 位移与特征值 2 项）、`make test` 总 PASS 行 69→72。
- 自建测试与计数：新增 `tests/core/test_core_empty_print_zero_free.c`（模态/屈曲空打印解析、静态/动力空块与空文件块错误边界、SPRING1/2 活动自由度掩码）、`tests/structures/test_structures_zero_free.c`（SPRING2/SPRINGA/SPRING1 全固定线性静力位移/反力、固定自由度载荷平衡和 C3D8 全固定单轴应变解析）、`tests/nlgeom/test_nlgeom_zero_free.c`（spring7 全固定非线性静力解析/反力/DAT-STA 输出、SPRING1 非线性曲线、StVK 全固定实体解析反力、高屈服 J2 全固定实体解析、全固定接触激活与压力）、`tests/eigen/test_eigen_stage56.c`（模态/屈曲空打印运行与 DAT/FRD 输出、零自由方程模态/屈曲拒绝、预载结果保留与 STEP 1/2 DAT 输出、预载后频率步 U 块）；已加入 `Makefile` 各测试源列表、共享头和 `main`。按 10 个测试程序实际输出自建断言合计 41464→41589 项（`test_core` 977→1008、`test_structures` 11696→11721、`test_eigen` 1857→1885、`test_nlgeom` 6407→6448；`test_solids` 10168、`test_material` 6313、`test_contact` 493、`test_dynamics` 964、`test_beam_section` 78、`test_hyperelastic` 2511 不变），相对阶段55增加 125 项；阶段9集成检查 4 组与全部既有回归通过。
- 验证与限制：干净构建 `make -C CalculiX/ccx_2.22/ccx_c clean` 后完整 `make test` 无警告通过；ASan/UBSan 完整 `make test` 通过；恢复普通干净构建后再次完整 `make test` 通过。零自由方程模态/屈曲仍拒绝；静态/动力空打印块除 `FREQUENCY=0` 外仍拒绝；预载步 FRD 文件块、模态参与系数/有效质量表、`spring3`（NLGEOM 静力后第二频率步）等仍未支持。按本阶段约定未创建提交或推送。


## 阶段57模态存储与模态动力分析（`*FREQUENCY,STORAGE=YES` + `*MODAL DYNAMIC`，含官方 `spring5`）

以下功能在阶段56之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段57节为准。

- 解析与两分析步控制：`*FREQUENCY` 新增 `STORAGE=YES/NO` 选项（缺省等同 `NO`），未知选项与非法 STORAGE 值明确报错；`*FREQUENCY,STORAGE=YES` 第一分析步保存特征模态，允许定义未施加的 `*AMPLITUDE` 曲线但要求该步载荷为空。`include/analysis.h` 新增 `has_modal_dynamic`、`frequency_storage`、`previous_frequency_storage`、`modal_dynamic_direct` 与模态动力时间参数；`src/input/input_internal.h` 新增 `BLOCK_MODAL_DYNAMIC`、`parse_modal_dynamic_data`/`handle_modal_dynamic`；`src/input/input_step.c` 支持 `*MODAL DYNAMIC`（数据行 2～4 字段 `初始增量,总时间[,最小增量[,最大增量]]`，`DIRECT` 无值或 `YES` 按固定步长、`DIRECT=NO` 明确未实现，未知选项明确报错）与放宽第二分析步前步类型为静力预载步或 `*FREQUENCY,STORAGE=YES` 步；仍最多两个分析步，几何/材料/接触/绑定/非线性弹簧模型后不继续第二分析步，频率存储步带 `*CLOAD`/`*DLOAD` 明确拒绝，第二分析步仅允许 `*MODAL DYNAMIC`；模态动力步接受 `*CLOAD`/`*DLOAD`/`*DSLOAD`、`*AMPLITUDE`（含 `TIME=STEP TIME/TOTAL TIME`）、位移/速度 `*INITIAL CONDITIONS` 及 `U`/`V`/`RF`/`ROT`/`NT` 节点输出与 `S`/`E`/`PEEQ`/`CENT`/`COORD`/`ENER` 单元输出；模态步内 `*NODE`/`*MATERIAL` 等改变模型的卡片按既有规则拒绝；`*STEP,INC` 限制模态动力增量数；`*DAMPING` 全局 Rayleigh 阻尼可用于模态动力，`*MODAL DAMPING` 按未知关键字明确拒绝；`*MODAL DYNAMIC` 缺少前一频率存储步、前一频率步未存储或前步为静力步均明确报错。
- 模态存储与归一化：`src/analysis/analysis_eigen.c` 对频率模态按质量矩阵归一化（`phi^T M phi = 1`）后写出，修正单方程特征向量未归一化问题；`src/solver/solver_arpack.c` 对 `n<=64` 且请求数量不小于自由方程数的情形新增稠密 Cholesky 化+Jacobi 旋转全模态求解（仍仅使用标准 C 数学函数，无新增外部数值库），使 `*FREQUENCY` 请求全部自由模态时不再退化为 `n-1` 阶；`*MODAL DYNAMIC` 使用前步请求/频率过滤后保存的全部模态与顺序。
- 模态动力求解：新增 `src/analysis/analysis_modal.c`（`ccx_analyze_modal_dynamic` 及内部函数），先清除模态动力步输出请求后调用 `ccx_analyze_eigen` 计算并存储频率模态，再建立自由方程映射和按振幅分组的载荷向量；模态坐标方程 `q'' + 2*zeta*omega*q' + omega^2*q = phi^T F(t)`，广义力由整体载荷向量与质量归一化振型投影，支持 `*EQUATION` 耦合/依赖自由度载荷；每个时间增量内按两端广义力线性变化做精确解析积分（无阻尼、欠阻尼与零频率刚体模态闭式解），全局 Rayleigh 阻尼比取 `(alpha+beta*omega^2)/(2*omega)`，`zeta>=1` 或阻尼器单元明确拒绝；初始模态位移/速度由 `phi^T M u0`/`phi^T M v0` 计算并校验固定/非活动自由度和多点约束；时间步长固定、末端压缩命中总时间，`*STEP,INC` 上限明确报错；支持模态叠加位移/速度/加速度，并通过既有 `dyn_store_snapshot` 生成与既有 `CcxStaticResult` 动力快照兼容的位移/速度/加速度/反力/能量快照；物理初始条件支持，静力预载后 `*MODAL DYNAMIC` 明确拒绝。
- 结果输出：`CcxStaticResult` 新增 `is_modal_dynamic`/`dynamic_step_number`；`include/output.h` 与 `src/output/output.c` 新增 `ccx_output_write_modal_dynamic_results`，`.dat` 先写 STEP 1 特征值表（`write_dat_eigen_file`）再按既有动力快照格式写 STEP 2 位移/速度/反力等块（`src/output/output_dynamic.c` 按步骤号写 `S T E P 2`），`.frd` 写出网格与既有动力 DISP/VELO/FORC/STRESS/TOSTRAIN/ENER 块，`.sta` 按 STEP 2 快照记录增量，`.cvg` 写表头；`src/core/main.c` 新增 `has_modal_dynamic` 分析/输出分支。参与系数/有效质量表、稳态频响/谱分析、复特征值、模态阻尼（`*MODAL DAMPING`/结构阻尼）和静力预载模态动力仍未实现并在限制中登记；频率存储步的振型输出请求不重放（组合输出只写 STEP 1 特征值表）。
- 官方 `spring5`：`tests/run_official_dynamics.sh` 新增 `spring5` 分支并新增 `tests/compare_modal_dynamic_examples.py`（标准库 Python，解析 `.dat` 特征值表和 200 个时刻的 NODE PRINT 位移块）；实测特征值相对差 `1.248e-07`（参考 `0.1602493E+12` 与当前 `1.6024932E+11`），位移时间历程 200 个时刻最大绝对差 `0.0`、最大相对差 `0.0`、最大时间差 `0.0`（容差 rel `1e-4`/abs `1e-8`）；官方算例 36→37 个、脚本实际 PASS 比较 68→70 项、`make test` 总 PASS 行 72→74（含阶段9集成检查 4 行）。参考中的参与系数/有效质量表本实现未输出，不参与比较。
- 自建测试与计数：新增 `tests/core/test_core_modal_dynamic.c`（`STORAGE` 选项、两分析步控制、`MODAL DYNAMIC` 数据/选项/前步/错误步类型/载荷与振幅/初始条件/输出复位/步内模型卡片拒绝）、`tests/eigen/test_eigen_modal_storage.c`（`STORAGE=YES/NO/缺省` 等价、单步频率存储、单自由度与双自由度质量归一化/正交、普通频率步仍拒绝振幅）、`tests/dynamics/test_dynamics_modal.c`（单自由度阶跃/斜坡/初始位移/初始速度解析、简谐振幅、`TIME=TOTAL TIME` 等价、`GRAV` 模态投影、`*EQUATION` 依赖节点载荷投影、Rayleigh 欠阻尼解析/过阻尼与阻尼器拒绝/INC 上限/固定自由度初值错误、双自由度/桁架/B31 模态叠加与直接动力一致性、DAT/FRD/STA/CVG 输出）；更新 `tests/core/test_core_truss_input.c` 与 `tests/eigen/test_eigen_basic.c` 两处旧拒绝断言，并扩展 `Makefile` 及各共享头/入口。按 10 个测试程序实际输出自建断言合计 41589→42254 项（`test_core` 1008→1087、`test_eigen` 1885→1908、`test_dynamics` 964→1527；`test_solids` 10168、`test_structures` 11721、`test_nlgeom` 6448、`test_material` 6313、`test_contact` 493、`test_beam_section` 78、`test_hyperelastic` 2511 不变）。
- 验证与限制：阶段1至阶段56全部自建测试、官方算例 37 个 70 项实际 PASS 比较、阶段9集成检查 4 组全部通过；普通干净构建 `make -C CalculiX/ccx_2.22/ccx_c clean` 后完整 `make test` 无警告通过；`CC="cc -fsanitize=address,undefined -fno-omit-frame-pointer" CFLAGS="-O1 -g"` 完整 `make test` 通过（退出码 0）；随后恢复普通干净构建并再次完整 `make test` 通过。剩余限制：稳态频响/谱分析/复特征值/屈曲后模态动力未实现；模态参与系数/有效质量表未输出；`*MODAL DAMPING`/结构阻尼和阻尼器单元、过阻尼/临界阻尼模态、静力预载后模态动力、模态步内模型修改、频率存储步振型重放未支持；模态阻尼仅支持全局 Rayleigh 欠阻尼；固定步长无自适应时间步（`DIRECT=NO` 明确拒绝）；`*AMPLITUDE` 总时间以频率步无时长（偏移 0）计；非零边界、材料非线性/接触/绑定/温度载荷/非线性弹簧/几何非线性组合仍明确拒绝。按本阶段约定未创建提交或推送。

## 阶段58稳态谐响应与模态阻尼（`*STEADY STATE DYNAMICS` + `*MODAL DAMPING`）

以下功能在阶段57之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段58节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 输入与步控制 | `include/analysis.h` 新增 `has_steady_state`、`steady_state_frequency_lower/upper/points/bias`、`modal_damping_defined/rayleigh/alpha/beta`、`CcxModalDampingRange` 数组和 `ccx_analysis_spec_add_modal_damping_range`；`src/input/input_internal.h` 新增 `BLOCK_STEADY_STATE`/`BLOCK_MODAL_DAMPING`；新建 `src/input/input_steady.c` 实现 `parse_steady_state_data`、`handle_steady_state`、`parse_modal_damping_data`、`parse_modal_damping_rayleigh_line`、`handle_modal_damping`；`input_step.c`/`input.c`/`input_load.c`/`input_output.c` 接入关键字分派、块结束、`*END STEP`、两分析步与输出/载荷校验 | `*STEADY STATE DYNAMICS` 必须位于第二分析步且前接 `*FREQUENCY,STORAGE=YES`；缺失/前步非存储/前步静力预载/重复/同一步其他分析类型/`*STEP,INC`/NLGEOM 第二分析步/步内模型卡片明确报错。数据行 `fmin,fmax[,n[,bias]]`（缺省 n=20、bias=3）要求 2 到 4 字段、fmin/fmax 为正有限数、fmax>=fmin、n 为 >=2 整数、bias>=1 有限；零/负/非有限/上下界逆序/字段数错误明确报错。支持 `HARMONIC=YES`（默认），`HARMONIC=NO`/其他值、`SOLVER=`/未知选项明确报错；`*CLOAD`/`*DLOAD`/`*DSLOAD` 在稳态步接受，`*NODE PRINT` 支持 `U/ROT/RF`、`*EL PRINT` 支持 `S/E`，`NT/V/PEEQ/CENT/COORD`、`*NODE FILE`/`*EL FILE`、稳态 `FREQUENCY=` 输出选项明确拒绝。频率存储步允许全零占位 `*CLOAD` 并在步结束清除（非零仍按阶段57拒绝） |
| 模态阻尼 | `handle_modal_damping`、`parse_modal_damping_rayleigh_line`、`parse_modal_damping_data`、`ccx_analysis_spec_add_modal_damping_range`、`steady_build_damping` | `*MODAL DAMPING` 仅允许位于未结束的 `*STEADY STATE DYNAMICS` 步内、每步一次；支持 `RAYLEIGH`（旧格式 `,,α,β`，前两个逗号字段保留不用）与直接模态阻尼 `MODAL=DIRECT`（默认；数据行 `起始模态[,终止模态],ζ`，两字段时终止等于起始）；未知选项/`STRUCTURAL`、`RAYLEIGH=值`、`RAYLEIGH`+`MODAL` 互斥、`MODAL` 非 DIRECT、字段数错误、非数值/非有限、负数、零/负模态号、逆序、重复/重叠范围、缺数据/RAYLEIGH 多行均明确报错；直接阻尼模态号超过实际存储模态数在求解阶段报错。优先级：稳态步给出 `*MODAL DAMPING` 时完全覆盖全局 `*DAMPING`（RAYLEIGH 使用其 α/β；直接阻尼按区间赋 ζ，未列模态 ζ=0）；未给出时回退阶段57全局 `*DAMPING` 的 Rayleigh α/β；`*DAMPING,STRUCTURAL` 继续保持未支持 |
| 载荷与投影 | `dyn_build_load_set`、`dyn_evaluate_load_vector`、`steady_project_forces` | 稳态载荷为实数谐波幅值（`*CLOAD`、`*DLOAD` 压力/重力/梁壳载荷、`*DSLOAD` 表面压力），经既有载荷分组/MPC 展开后在整体自由度空间投影到质量归一化振型 `phi_i^T F`；`*EQUATION` 依赖自由度载荷可正确投影。`*AMPLITUDE` 按旧程序/手册在稳态步中作为“频率（cycles/time）—比例”曲线求值，总时间与频率相同；`*DLOAD,CENTRIF` 在稳态步明确拒绝（旋转系/Coriolis 未实现）；阻尼器单元、接触/绑定、材料非线性、非线性弹簧、温度载荷、非零指定位移、NLGEOM 明确拒绝 |
| 频响求解 | 新建 `src/analysis/analysis_steady.c`（800 行），加入 `Makefile`；实现 `ccx_steady_state_result_init/free`、`steady_build_frequency_list`、`steady_build_damping`、`steady_add_internal_force`、`ccx_analyze_steady_state` | 先调用 `ccx_analyze_eigen` 求存储模态；频率采样按旧程序 `steadystate.c`：fmin、范围内不重复特征频率（间隔 <1e-5 rad/time 去重）、fmax 为固定点，各区间按 `n`/`bias` 的 `y=-1+2j/(n-1)` 与 `|y|^(1/bias)` 插值；`fmin=fmax` 单点。对每个频率点（ω=2πf rad/time）计算 `q_i=(phi_i^T F)/(lambda_i-omega^2+i fric_i omega)`，`fric_i=alpha+beta lambda_i`（Rayleigh/全局）或 `2 zeta_i omega_i`（直接模态阻尼），零频模态按 `omega_i<=1e-10` 时质量阻尼项置 0；无阻尼在模态频率（相对阈值 1e-12）明确报奇异。叠加复位移并计算复反力为单元弹性内力减外载；结果按频率点保存 `frequencies/omegas/modal_factor_real/imag/displacements_real/imag/reactions_real/imag` |
| 输出 | 新建 `src/output/output_steady.c`（273 行）；`include/output.h` 新增 `ccx_output_write_steady_state_results`；`src/output/output.c` 的 `open_output_file`/`close_output_file`/`write_sta_file`/`write_cvg_file`/`write_dat_eigen_file` 改为模块内可见；`src/output/output_internal.h` 增加声明；`src/core/main.c` 增加稳态分支与结果释放 | `.dat` 先写 STEP 1 特征值表（复用 `write_dat_eigen_file`），随后 STEP 2 每个频率点写 `PARTICIPATION FACTORS FOR FREQUENCY` 模态坐标表（模态号、模态频率 cycles/time、实部/虚部），请求打印时按旧顺序先写实部后写虚部的 `U`/`ROT`/`RF`/`E`/`S` 块（`NSET`/`ELSET` 过滤沿用既有逻辑，S/E 由该复部分位移经线性弹性结果计算）；标题时间取频率（cycles/time）。`.frd` 仅写网格与 `9999`（稳态文件输出已在解析/分析阶段拒绝）；`.sta`/`.cvg` 写既有摘要格式。未输出 STEP 1 参与系数/有效质量表（登记为限制） |
| 官方 shellf/shellf2 评估 | 只读运行评估，未加入自动比较 | `shellf.inp` 在当前严格解析器下于 `*CLOAD 15,3,3,0.` 报 3 字段数据行错误：该官方样例使用旧程序 `cloads.f` 接受但忽略第 4 字段的 4 列写法，且频率存储步含非零 `*CLOAD`（第 3 列 3），与阶段57“频率存储步不接受非零载荷”的既有校验冲突，因此未修改既有阶段57语义去接受；`shellf2.inp` 可运行完成并生成响应块，但本实现 S8 节点厚度壳离散的第一阶频率为 11729.25 cycles/time，参考为 19246.92 cycles/time（约 39% 差异），19000 cycles/time 处 N15 z 实部位移 0.763310 与参考 19.81227 差异显著，响应块无法在合理容差内比较。因此阶段58保持官方算例 37 个、脚本实际 PASS 比较 70 项、`make test` 总 PASS 行 74，不新增 `shellf`/`shellf2` 自动比较，差异已登记 |
| 自建测试与验证 | 新增 `tests/core/test_core_steady_state.c`（460 行）与 `tests/dynamics/test_dynamics_steady.c`（1105 行），在 `tests/eigen/test_eigen_modal_storage.c` 增加 `test_eigen_steady_state_storage`；更新三个测试程序源列表、共享头与入口 | `test_core` 1087→1276（+189）覆盖关键字正反例、数据行/选项/步控制/输出分量/模态阻尼 RAYLEIGH/直接阻尼/重复/重叠/不支持选项、零值频率步 CLOAD、DSLOAD/DLOAD 接受；`test_eigen` 1908→1915（+7）覆盖频率存储步零值占位载荷不改变特征值/归一化振型及频率步拒绝模态阻尼；`test_dynamics` 1527→1622（+95）覆盖单自由度解析实部/虚部/幅值/相位/复反力、Rayleigh 与直接模态阻尼等价、共振阻尼减半、零阻尼极限、扫频点/上下界/bias、频率振幅缩放、全局 *DAMPING 回退与 *MODAL DAMPING 覆盖、DLOAD GRAV 等价、双自由度/两单元桁架/两单元 B31 悬臂梁与直接复系数线性解一致、*EQUATION 依赖节点投影、输出块数量/数值/STA/CVG/FRD、模态号越界/阻尼器/离心/奇异共振/文件输出错误；自建断言合计 42254→42533（+279） |

## 阶段59模态动力 `*MODAL DAMPING` 与参与系数/有效模态质量输出

以下功能在阶段58之后新增，当前有效限制以 `records/limitations.md` 的阶段10至阶段59节为准。

| 功能 | 模块/接口 | 说明与验证 |
| --- | --- | --- |
| 模态动力模态阻尼解析 | `src/input/input_steady.c` 的 `handle_modal_damping`（复用阶段58 `parse_modal_damping_rayleigh_line`、`parse_modal_damping_data`、`ccx_analysis_spec_add_modal_damping_range`） | `*MODAL DAMPING` 现在允许位于未结束的 `*STEADY STATE DYNAMICS` 或 `*MODAL DYNAMIC` 分析步内（仍需位于分析类型关键字之后且每步一次）；继续支持 `RAYLEIGH`（旧格式 `,,α,β`）与直接模态阻尼区间 `起始模态[,终止模态],ζ`；未知/`STRUCTURAL`/互斥/非 DIRECT/字段数/非有限/负数/零或逆序模态号/重复或重叠区间/缺少数据行等错误保持；静态、频率、屈曲和步外仍明确报未支持 |
| 模态阻尼来源与覆盖 | `src/analysis/analysis_modal.c` 的 `modal_build_damping` | 当前步给出 `*MODAL DAMPING` 时：`RAYLEIGH` 用其 α/β 并完全覆盖全局 `*DAMPING`；直接模态阻尼只用区间 ζ、区间外模态 ζ=0，且忽略全局 Rayleigh；未给出 `*MODAL DAMPING` 时回退全局 `*DAMPING,ALPHA/BETA` 的 Rayleigh 阻尼；零频模态 Rayleigh 阻尼比按 0 处理；直接阻尼模态号超过实际存储模态数在求解阶段明确报错；阻尼比非负有限校验保持 |
| 临界/过阻尼精确步进 | `src/analysis/analysis_modal.c` 的 `modal_integrate_step` | 在原有刚体、无阻尼和欠阻尼精确线性载荷积分基础上新增临界阻尼（`|ζ-1|<=1e-6` 用 `q''+2ωq'+ω²q=F(t)` 闭式解）和过阻尼（`ζ>1+1e-6` 用双实根 `r1,r2=-ζω±β`、`β=ω sqrt(ζ²-1)` 闭式解）步进，载荷在增量内按两端值线性变化；更新模态位移/速度并由运动方程回代终点加速度；过阻尼采用小根/大根稳定形式 `r1=ω²/r2` 避免大阻尼相消，溢出或非有限系数明确报错；快照、反力、能量、初始条件和输出沿用阶段57，不破坏阶段57/58 行为 |
| 参与系数与有效模态质量 | `include/analysis.h`（`CcxEigenResult` 新增 `participation_factors/effective_modal_mass/effective_modal_mass_total/total_effective_mass`）、`src/analysis/analysis_eigen.c` 的 `eigen_add_influence_term`/`eigen_build_influence_vectors`/`eigen_compute_modal_mass_tables`、`src/analysis/analysis_results.c` 释放 | 在频率特征模态质量归一化（`phi^T M phi=1`）后，于基本自由方程空间构造六个刚体影响向量：`x/y/z` 平移在对应自由平移方程取 1；绕 x/y/z 转动按旧程序规则用节点参考坐标设置平动分量 `u=ω×r`（`X-ROT` 的 y/z 分量 `-z,+y`、`Y-ROT` 的 z/x 分量 `-x,+z`、`Z-ROT` 的 x/y 分量 `-y,+x`）；计算 `y=M x`、参与系数 `phi_i^T y`、有效模态质量 `(phi_i^T y)^2`、六分量合计和各分量总有效质量 `x^T M x`；屈曲结果不生成质量表；`*FREQUENCY`（含 `STORAGE=YES`）、模态动力/稳态频响的 STEP 1 特征值表均得到质量表 |
| `.dat` 参与系数/有效质量格式 | `src/output/output_dat.c` 的 `format_fortran_e14_7`/`write_fortran_e14_7_row`/`write_dat_eigen_modal_mass`、`src/output/output.c` 的 `write_dat_eigen_file`、`src/output/output_internal.h` | 在特征值表后按旧程序 `effectivemodalmass.f` 与 `spring4/spring5/beam8f/shellf` 参考格式依次写出 `P A R T I C I P A T I O N   F A C T O R S`、`E F F E C T I V E   M O D A L   M A S S`（含 `TOTAL` 合计行）和 `T O T A L   E F F E C T I V E   M A S S` 三块；每块列为 `MODE NO.   X-COMPONENT ... Z-ROTATION`，每行模态号宽 7 加六个 `2x,E14.7` 字段，采用 Fortran `0.dddddddE±dd` 尾数格式；屈曲结果不写块；既有 spring4/spring5/beam8f 等参考比较脚本不受影响 |
| 测试与验证 | `tests/core/test_core_modal_dynamic.c`、`tests/core/test_core_steady_state.c`、`tests/dynamics/test_dynamics_modal.c`、`tests/dynamics/test_dynamics_steady.c`、`tests/eigen/test_eigen_modal_storage.c` 及对应共享头/入口 | 新增模态动力步 `*MODAL DAMPING` 正反例（直接/RAYLEIGH/重叠/重复/缺数据行）、临界/过阻尼/直接区间/未覆盖零阻尼/覆盖全局 Rayleigh 解析验证、模态号越界错误、三点弹簧质量模型参与系数/有效质量/总有效质量解析与 `.dat` 参考格式的块顺序和数值校验；更新稳态输出参与系数表计数（增加 STEP 1 模态质量表头）；自建断言合计 42545→42609（`test_core` 1276→1285、`test_eigen` 1915→1958、`test_dynamics` 1622→1634，其余不变）；官方算例 37 个、脚本实际 PASS 比较 70 项、`make test` 总 PASS 行 74、阶段9集成检查 4 组，干净与 ASan/UBSan 完整测试均通过 |

## 阶段60各向异性热膨胀 `*EXPANSION,TYPE=ORTHO/ANISO` 与各向异性实体温度载荷

- 输入解析：`*EXPANSION` 支持 `TYPE=ISO`/`ISOTROPIC`（默认）、`ORTHO`/`ORTHOTROPIC`、`ANISO`/`ANISOTROPIC` 与 `ZERO=`；数据行字段数按类型严格校验（ISO 1/2、ORTHO 3/4、ANISO 6/7），未知 TYPE、字段数不符、非有限数、缺少 `*MATERIAL`、位于 `*STEP` 后、重复定义、常值/温度行混用、温度非严格递增、类型混用、ZERO 非有限或数据点不一致、空数据均明确报错。六分量补充按 Voigt `(xx,yy,zz,xy,xz,yz)`，后三为工程剪应变热膨胀系数，热应变向量直接为系数乘温差。
- 模型与材料：`CcxMaterial` 增加 `expansion_type` 与 `expansion_vector[6]`，`CcxExpansionPoint` 增加 `coefficients[6]`（保留 `expansion` 兼容）；新增 `ccx_model_set_expansion_vector`、`ccx_model_add_expansion_point_vector`、`ccx_material_expansion_coefficients`、`ccx_material_expansion_is_isotropic`、`ccx_material_expansion_has_out_of_plane_shear`、`ccx_elastic_thermal_strain_rotate`；ISO 旧字段手工初始化与标量接口保持兼容。温度相关各分量独立分段线性插值、区间外取端点；热应变按逐分量 secant `alpha_i(T_cur)(T_cur-ZERO)-alpha_i(T_init)(T_init-ZERO)`；`ccx_material_resolve_temperature` 更新六分量解析副本。
- 热应变旋转：三维实体存在矩形方向（含额外旋转）、`*DISTRIBUTION` 逐单元方向或 `SYSTEM=CYLINDRICAL` 逐积分点方向且膨胀系数各向异性时，按与 `ccx_elastic_matrix_rotate` 一致的方向余弦把局部工程剪应变热应变经对称张量（剪分量除 2）旋转后乘 2 转回工程剪应变，与同一积分点旋转后的刚度一致；各向同性膨胀不旋转、结果不变；二维实体材料方向仍拒绝。
- 单元与分析：`ccx_solid_thermal_load` 与 `ccx_solid_integration_results` 在全部 8 种三维实体和全部 16 种二维实体支持各向异性热膨胀；逐积分点形函数插值总温度；二维平面应力 εzz 修正为机械 εzz + 热 εzz（各向同性弹性机械项 `-ν/(1-ν)(εxx^mech+εyy^mech)`，各向异性弹性用 `ccx_material_plane_stress_ezz` 传入机械面内应变），面外剪应力保持 0；二维 ANISO 面外剪 αxz/αyz 非零明确报错，ORTHO 三分量二维全部支持；轴对称按 x=径向、y=轴向、z=环向、xy=γrz 使用六分量；温度载荷在 `*STATIC` 线性静力装配与结果/反力评估两条路径均正确，线性静力预载复用同路径；模态/屈曲/动力仅按初始温度求弹性矩阵、不施加温度载荷。
- 组合限制：解除各向异性弹性与 `*EXPANSION`/实体温度载荷的统一拒绝（仅限实体线性静力）；ORTHO/ANISO 膨胀与 `*PLASTIC`/`*CYCLIC HARDENING`/`*CREEP`/`*HYPERELASTIC`/`*HYPERFOAM`、接触/绑定、`*STEP,NLGEOM` 及任何非线性静力（含 `nlgeom.c` 入口）明确拒绝；非实体单元使用 ORTHO/ANISO 膨胀或各向同性膨胀配合非各向同性弹性明确拒绝；原有各向同性 ISO 行为不变。
- 测试：新增 `tests/core/test_core_anisotropic_expansion.c`、`tests/material/test_material_anisotropic_expansion.c`、`tests/solids/test_solids_anisotropic_expansion.c`、`tests/solids/test_solids_anisotropic_expansion_2d.c`、`tests/nlgeom/test_nlgeom_anisotropic_expansion.c`；更新旧拒绝断言。自建断言 42609→43257 项（`test_core` 1285→1392、`test_solids` 10168→10593、`test_nlgeom` 6448→6472、`test_material` 6313→6405，其余不变）。
- 官方算例：检索 `CalculiX/ccx_2.22/test/` 未发现仅依赖已支持功能且含 `*EXPANSION,TYPE=ORTHO/ORTHOTROPIC/ANISO` 的官方输入（现有含 `*EXPANSION` 算例均为默认/ISO，如 `beamt3`、`c3d6`、`c3d15` 等），未新增官方自动算例，保持 37 个官方算例、脚本实际 PASS 比较 70 项、`make test` 总 PASS 行 74（含阶段9集成检查 4 行）。
- 验证：干净构建完整 `make test` 无警告通过；ASan/UBSan 完整 `make test` 退出码 0 无 sanitizer 报错；恢复普通干净构建后再次完整 `make test` 通过；未创建提交或推送。

## 阶段61稳态结构阻尼 `*DAMPING,STRUCTURAL` 与官方 `beamfstrucdamp` 比较

- 输入与分析请求：`include/analysis.h` 的 `CcxAnalysisSpec` 新增 `structural_damping_defined` 与 `structural_damping`；`src/input/input_step.c` 的 `handle_damping` 解除 `STRUCTURAL` 拒绝，按非负有限数解析 `STRUCTURAL=value`，空值/非数值/负数/非有限值明确报错；`ALPHA/BETA/STRUCTURAL` 允许任意非空组合且至少给一个值，未知选项、位于 `*STEP` 后仍报错，重复调用保留未给字段并更新给定字段（`ALPHA/BETA` 更新 `rayleigh_damping_defined`，`STRUCTURAL` 更新 `structural_damping_defined`，保留原有 Rayleigh 语义与错误边界）。`src/input/input.c` 的 `validate_final_state` 保留全局 `*DAMPING` 需配合 `*DYNAMIC`/`*MODAL DYNAMIC`/`*STEADY STATE DYNAMICS` 的校验，并新增 `STRUCTURAL` 仅支持位于 `*FREQUENCY,STORAGE=YES` 之后的 `*STEADY STATE DYNAMICS`；与 `*DYNAMIC`、`*MODAL DYNAMIC`、静力或仅频率步组合明确报错（同时含 `ALPHA/BETA` 与 `STRUCTURAL` 也按含 `STRUCTURAL` 限制；仅 `ALPHA/BETA` 的动态/模态动力保持可用）。官方 `beamfstrucdamp.inp` 将 `*DAMPING,STRUCTURAL=0.03` 放在 `*MATERIAL`/`*DENSITY` 之后、`*STEP` 之前，按全局选项接受，不要求材料上下文。
- 稳态频响物理：`src/analysis/analysis_steady.c` 的 `steady_build_damping` 新增结构阻尼虚部数组 `structural_i = η*lambda_i`（`omega_i<=1e-10` 刚体模态按 0，与 `lambda=0` 一致）；模态坐标分母由 `(lambda_i - omega^2) + i*fric_i*omega` 扩展为 `(lambda_i*(1+i*eta) - omega^2 + i*omega*(alpha+beta*lambda_i))`，即实部 `x=lambda_i-omega^2`、虚部 `y=eta*lambda_i + fric_i*omega`。阻尼来源优先级保持：稳态步给出 `*MODAL DAMPING`（RAYLEIGH 或直接模态阻尼）时完全覆盖全局 `*DAMPING`（此时 `eta=0`），未给出时使用全局 `ALPHA/BETA` 与 `STRUCTURAL` 并在线性虚部叠加。无阻尼共振奇异判定改为仅当 `y==0` 且 `|x|<=1e-12*(|lambda|+omega^2)` 时报错；非零 `eta` 在特征频率处分母虚部非零，返回有限响应 `F/(i*eta*lambda)`；对 `x`、`y`、`denom=x^2+y^2` 非有限、分母非正/零或溢出、模态坐标非有限增加明确错误。复位移叠加、复反力 `K u - F`、实部/虚部 `U/ROT/RF/S/E` 输出、STEP 2 参与坐标表、`.dat` 格式/顺序、`.sta`/`.cvg` 与网格 FRD 复用阶段58既有路径，结构阻尼只改变模态坐标复数值；无结构阻尼结果不变。
- 测试：扩展 `tests/core/test_core_steady_state.c`（新增 `test_structural_damping_parser`，覆盖仅 STRUCTURAL、ALPHA/BETA/STRUCTURAL 组合、重复调用保留/更新语义、零 η、与 `*MODAL DAMPING` 共存、空选项/空值/非数值/负数/nan/inf/未知选项/无选项/步内位置、与 `*DYNAMIC`（含同时给 ALPHA）、`*MODAL DYNAMIC`、仅频率步、静力步组合拒绝）；新建 `tests/dynamics/test_dynamics_steady_structural.c`（421 行，加入 `DYNAMICS_TEST_SOURCES` 与共享头/入口，并由 `test_dynamics_steady.c` 的 `test_steady_state_dynamics` 调用），覆盖单自由度结构阻尼解析实/虚部/幅值/相位/复反力、结构阻尼+Rayleigh 与直接复方程 `((1+iη)K - ω²M + iω(αM+βK))u=F` 一致、`*MODAL DAMPING,RAYLEIGH` 与直接模态阻尼完全覆盖全局结构阻尼、特征频率处有限解析响应与零 η 仍报奇异、零 η 非共振退化、双自由度/桁架/梁多模态与直接复方程一致、频率扫描逐点解析与 `.dat` 实部/虚部块数值、`*DYNAMIC`/`*MODAL DYNAMIC` 拒绝；更新 `tests/dynamics/test_dynamics_basic.c` 的 `dyn_err_structural` 断言为限制错误（含“仅支持”），并增强测试辅助 `steady_read_nodal_block` 在块结束后正确停止读取。
- 官方 `beamfstrucdamp`：只读运行 `CalculiX/ccx_2.22/test/beamfstrucdamp.inp`（261 节点、32 个 C3D20R 单元、10 阶存储模态、39 个频率点），本地运行约 0.38 s，生成 `.dat` 与参考结构一致；新增标准库 Python 比较脚本 `tests/compare_steady_examples.py`，解析 STEP 1 十阶特征值表、STEP 2 39 个频率点表头顺序与 78 个 N1 位移块（实部/虚部、时间标签、节点号与三分量），容差 rel 1e-4/abs 1e-8；接入 `tests/run_official_dynamics.sh` 末尾。实测特征值最大相对差 `3.814e-7`，频率点最大相对差 `1.985e-12`，位移最大绝对差 `1.770e-11`（显著分量 `|ref|>1e-6` 最大相对差 0，近零分量绝对差在 1e-8 内），时间标签最大相对差 `3.844e-7`；官方算例 37→38 个、脚本实际 PASS 比较 70→72 项、`make test` 总 PASS 行 74→76（含阶段9集成检查 4 行）。
- 计数与验证：自建断言 43257→43378 项（`test_core` 1392→1449，+57；`test_dynamics` 1634→1698，+64；其余不变）；阶段1至阶段60全部自建测试、官方算例 38 个 72 项实际 PASS 比较与阶段9集成检查 4 组全部回归通过；干净构建 `make clean` + `make test` 无警告通过；ASan/UBSan 完整 `make test` 退出码 0 无 sanitizer 报错；恢复普通干净构建后再次完整 `make test` 通过；未创建提交或推送。
- 剩余限制：仅支持全局均匀结构阻尼 η（不支持按材料/单元/模态相关结构阻尼、频率相关阻尼、复模量温度依赖）；仅用于无预载、无几何/材料/接触/绑定非线性、无温度载荷、无非零指定位移的 `*STEADY STATE DYNAMICS`；`*MODAL DAMPING` 完全覆盖全局 `ALPHA/BETA/STRUCTURAL` 而不叠加；`*DYNAMIC`/`*MODAL DYNAMIC` 不使用结构阻尼并明确拒绝；阻尼器单元、谱分析、复特征值、`HARMONIC=NO`、稳态 FRD/幅值相位直接输出等仍不支持。

## 阶段62温度相关非线性弹簧 `*SPRING,NONLINEAR`（力,位移,温度）

- 输入解析：`src/input/input_internal.h` 的解析器状态新增 `spring_columns`、`spring_groups`/`spring_group_count`/`spring_group_capacity` 与 `spring_parser_reset`；`src/input/input_section.c` 的 `parse_spring_data`/`spring_group_append_point`/`finish_spring_block`/`handle_spring` 支持两列常值曲线（完全兼容阶段55）和三列温度相关曲线（至少 2 个温度组、每组至少 2 点、组内位移严格递增、温度组连续且组间严格递增、力和位移及温度有限、禁止同一块混用两列和三列、字段数/非数值/空数据/重复/非弹簧/步内位置错误明确报错），SPRING1/2 仍先读整数自由度行，SPRINGA 直接读曲线行；`src/input/input.c` 清理改用 `spring_parser_reset`。模型接口 `ccx_model_set_spring_nonlinear_temperature` 原子校验并深拷贝温度组与各组点数组。
- 模型与求值：`include/model.h` 新增 `CcxSpringCurveGroup`，扩展 `CcxSpringCurve`（保留 `points/count/capacity` 常值字段，新增 `temperature_dependent`、`groups/group_count/group_capacity`）；`src/model/model_spring.c` 扩展温度组校验、模型校验与释放（`src/model/model.c` 释放各组点数组和温度组数组），新增 `ccx_model_has_temperature_dependent_spring`、`ccx_model_spring_curve_is_temperature_dependent`、`ccx_model_spring_curve_eval_temperature`（各温度组内按位移分段线性插值/内部断点右侧斜率/端点常值零切线，再按温度在相邻组间线性插值力和切线，低于首组取首组、高于末组取末组；允许负切线和有限性检查），`ccx_model_spring_curve_eval` 保留为按查询温度 0 的兼容包装。
- 非线性静力温度路径：`src/analysis/nlgeom.c` 的 `nl_validate_geometry` 在 `*TEMPERATURE` 温度场下允许含温度相关曲线的 SPRING（不要求 `*EXPANSION`），拒绝线性弹簧/常值非线性曲线弹簧温度载荷以及非实体温度与接触/绑定组合；`src/analysis/nlgeom_beam_shell.c` 的 `nl_element_internal` 计算连接单元局部总温度（SPRINGA/SPRING2 两节点算术平均、SPRING1 单节点温度）并传入 `nl_connection_internal`（`src/analysis/nlgeom_solid.c`/`nlgeom_internal.h`）和 `ccx_connection_nonlinear_internal`（`src/elements/connection.c`/`include/connection.h`），最终调用 `ccx_model_spring_curve_eval_temperature`；`nl_estimate_stiffness_scale` 零位移估算使用当前节点总温度；`src/analysis/analysis_static.c` 明确拒绝线性静力中线性弹簧/阻尼器等连接单元与温度载荷组合。其余非线性静力增量、线搜索/回退、`*STATIC,DIRECT`/自动增量、`*STEP,INC`、`*AMPLITUDE`、MPC、结果/DAT/FRD/STA/CVG/反力路径复用既有框架，弹簧不进入积分点结果数组。
- 测试与计数：扩展 `tests/core/test_core_spring_nonlinear.c`（`test_spring_nonlinear_temperature_parser`、`test_spring_nonlinear_temperature_eval` 及常数曲线字段断言/旧温度列拒绝用例更新，`test_core` 1449→1522，+73）与 `tests/nlgeom/test_nlgeom_spring_nonlinear.c`（`test_spring_nonlinear_temperature_internal`、`test_spring_nonlinear_temperature_solves`、`test_spring_nonlinear_temperature_mixed`、`test_spring_nonlinear_temperature_rejections` 及既有 `nl_connection_internal` 调用同步温度参数，`test_nlgeom` 6472→6528，+56），加入对应共享头原型与入口调用；覆盖 SPRINGA/SPRING1/SPRING2 温度曲线解析/保存/校验/求值、组间插值/端点外推/断点右侧斜率/软化负切线、解析错误边界、默认/初始/两节点平均温度求解、*TEMPERATURE ramp（DIRECT 四增量与自动增量）、振幅、非零指定位移、DAT/FRD/STA/CVG 输出、超载无平衡报错、与线性弹簧/桁架/实体/材料非线性混用、线性弹簧+温度/常值曲线+温度/绑定+温度/线性静力拒绝；自建断言合计 43378→43507 项（`test_core` 1522、`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 493、`test_dynamics` 1698、`test_beam_section` 78、`test_hyperelastic` 2511）。
- 官方算例：检索 `CalculiX/ccx_2.22/test/` 仅 `spring2.inp` 含 `*SPRING,NONLINEAR` 且为两列常值曲线，无三列温度相关曲线官方输入；未新增官方算例，保持官方算例 38 个、脚本实际 PASS 比较 72 项、`make test` 总 PASS 行 76（含阶段9集成检查 4 行），`spring2`/`spring7` 等既有比较全部回归。
- 验证与限制：干净构建完整 `make test` 无警告通过；ASan/UBSan 完整 `make test` 退出码 0 无 sanitizer 报错；恢复普通干净构建后再次完整 `make test` 通过；未创建提交或推送。剩余限制：曲线温度仅用于非线性静力温度场，线性静力/模态/屈曲/动力/第二分析步不支持；不支持弹簧热应变/`*EXPANSION`、`ORIENTATION`/方向随变形更新、质量/阻尼、积分点/专用内力输出、多轴/质量/方向相关曲线；温度组外推为端点常值；常数曲线/线性弹簧与温度载荷组合拒绝。


## 阶段63稳态频响阻尼器单元（常值与频率相关阻尼表）

- 输入解析与模型：保留 `*DASHPOT,ELSET=...` 常值单字段行为（DASHPOTA、DASHPOT1/2 先读整数自由度行再读系数行，常值系数仍须为正有限数）；新增频率相关阻尼表格式，数据行 `系数,频率`（第一列阻尼系数、第二列频率，单位 cycles/time，旧程序 `dashpots.f`/`dashdamp.f` 通过列反转后以频率插值；按官方 `dashpot3.inp` 语义核实）。同一块只能统一为单行 1 字段常值或至少 2 行 2 字段频率表，禁止混用、3 字段（第三列温度明确报不支持）/4 字段；频率非负有限且严格递增（重复/递减报错），系数非负有限；空数据、非数值、非有限、未知选项、缺 ELSET、不存在/空 ELSET、非阻尼器 ELSET、重复定义、步内位置均明确报错；表在块结束时校验并原子提交，失败不修改模型/单元。`include/model.h` 新增 `CcxDashpotPoint`/`CcxDashpotTable`、`CcxElement.dashpot_table_index`、`CcxModel.dashpot_tables/dashpot_table_count/dashpot_table_capacity` 与 `ccx_model_set_dashpot_table`、`ccx_model_validate_dashpot_tables`、`ccx_model_has_frequency_dependent_dashpot`、`ccx_model_dashpot_coefficient_at`、`ccx_model_element_dashpot_coefficient`；新建 `src/model/model_dashpot.c` 实现校验/原子深拷贝写入/表插值与端点外推（表内按频率分段线性插值，低于首点取首系数、高于末点取末系数，非有限/负查询频率/越界索引明确报错），常值 `dashpot_coefficient` 字段保持兼容；新建 `src/input/input_dashpot.c` 实现暂存/模式互斥/解析/块结束提交，`input_internal.h` 新增暂存字段与 `finish_dashpot_block`/`dashpot_parser_reset`；`input.c` 块结束调用、临时数组清理与最终校验。
- 分析类型限制：仅允许频率相关阻尼表用于 `*FREQUENCY,STORAGE=YES` 之后的 `*STEADY STATE DYNAMICS`；模型含频率表而分析为 `*DYNAMIC`、`*MODAL DYNAMIC`、静力/非线性静力、仅频率或屈曲时在输入最终校验与 `ccx_analysis_validate_model` 明确报错；前导频率步特征值求解忽略阻尼器且不误用/不报错频率表（内部特征值调用保留 `has_frequency`）；常值阻尼器静力零刚度、动力阻尼与频率/模态跳过行为不变。
- 稳态频响求解：移除“稳态频响不支持阻尼器单元”拒绝；`src/analysis/analysis_steady.c` 新增局部单元常值/带系数阻尼矩阵接口调用（`src/elements/connection.c` 新增 `ccx_connection_damping_coefficient`，常值 `ccx_connection_damping` 拒绝频率表单元并转发保存系数）与模态投影 `C_modal,ij(f)=phi_i^T C_dashpot(f) phi_j`（使用展开后的整体模态振型，对称累加，支持常值预计算与频率表按当前 cycles/time 频率更新）。模态复系数矩阵为 `diag(lambda_i*(1+i*eta)-omega^2+i*omega*fric_i)+i*omega*C_modal(f)`，无阻尼器或 `C_modal` 全零时保持原逐模态标量公式与全部边界语义；有非零阻尼矩阵时用实现内稠密复数部分主元高斯消元求解（维度=模态数）；结构阻尼、全局/Rayleigh 阻尼、`*MODAL DAMPING` 覆盖规则（覆盖全局但阻尼器仍参与）按阶段61叠加；有阻尼器贡献时原无阻尼共振给出有限响应，阻尼器行无贡献且无其他阻尼时仍报无阻尼共振奇异；矩阵/坐标非有限、奇异、分母异常明确报错。
- 输出与兼容：稳态频响允许多个 `*NODE PRINT` 块（`CcxAnalysisSpec` 新增 `CcxSteadyNodePrint` 数组与 `ccx_analysis_spec_add_steady_node_print`），按出现顺序保存各块 `NSET` 与 `U/ROT/RF` 并在 `src/output/output_steady.c` 按块输出实部/虚部，非稳态重复定义仍拒绝；输出路径、复位移/反力、`.sta/.cvg`/网格 FRD 复用既有路径。测试：新建 `tests/core/test_core_dashpot.c`（480 行，常值兼容、表正例/模型求值/原子失败/错误边界/分析组合拒绝）与 `tests/dynamics/test_dynamics_steady_dashpot.c`（752 行，单自由度常值/表插值/共振有限响应、阻尼优先级、多自由度 DASHPOT2/DASHPOTA/DASHPOT1/表与直接复方程一致、`*EQUATION` 投影、多频率多打印块 DAT 实虚部、奇异错误）；更新既有稳态错误测试移除阻尼器拒绝用例；`test_core` 1522→1616（+94）、`test_dynamics` 1698→1772（+74），自建断言合计 43507→43675（+168）。官方 `dashpot2`/`dashpot3` 接入 `tests/compare_steady_examples.py` 与 `tests/run_official_dynamics.sh`（解析特征值、频率点/参与坐标表及全部位移/反力块，实虚部按块顺序；容差 rel `1e-4`/abs `1e-8`）；官方算例 38→40、脚本实际 PASS 比较 72→79、`make test` 总 PASS 行 76→83（含阶段9集成检查 4 行）。`dashpot2` 实测特征值最大相对差 `1.248e-7`，39 频率点最大相对差 `6.752e-13`，参与坐标显著值最大相对差 `2.803e-7`（模态频率列 7 位格式量化最大绝对差 `1.000e-3`），78 个 N2 位移块与 78 个 N1 反力块最大绝对差 0、最大时间相对差 `7.931e-8`；`dashpot3` 特征值/频率点同上，参与坐标显著值最大相对差 `3.823e-7`，78 个 N2 位移块最大绝对差 0、最大时间相对差 `7.931e-8`。干净构建、ASan/UBSan 完整 `make test`、恢复普通干净构建复测全部通过。剩余限制：阻尼器仅线性常值或频率相关表、仅 DASHPOTA/DASHPOT1/DASHPOT2、频率表仅稳态频响、表外端点常值、无温度相关阻尼、无材料/单元依赖结构阻尼、无阻尼器非线性/接触/预载频响、稳态输出仍不支持 NT/V/PEEQ/CENT/COORD、NODE/EL FILE、FREQUENCY 选项、谱分析/复特征值/HARMONIC=NO/幅值相位输出。

## 阶段64稳态频响复谐波载荷（`LOAD CASE=2`）与官方 `beamdy9`/`beamdy8`

- 载荷工况解析与模型：`*CLOAD`、`*DLOAD`、`*DSLOAD` 新增 `LOAD CASE=1/2` 选项（大小写不敏感，兼容官方 `LOAD CASE` 和无空格 `LOADCASE`，缺省 1 实部，2 为稳态频响虚部；非整数/0/负数/>2/空值/未知选项/重复冲突值/非稳态使用明确报错；`AMPLITUDE` 等既有选项保持不变）。`CcxLoad`/`CcxDistributedLoad` 新增 `load_case` 字段（0/缺省视为实部 1，2 为虚部），`include/model.h` 新增 `ccx_model_add_load_case`、`ccx_model_add_pressure_case`、`ccx_model_add_gravity_case`、`ccx_model_add_centrifugal_case`、`ccx_model_add_shell_pressure_case`、`ccx_model_add_surface_pressure_case`、`ccx_model_add_beam_pressure_case`，旧接口保留为零载荷工况包装；`src/model/model_load.c` 校验 0/1/2 并保存，`*DLOAD` 全部载荷类型及 `*DSLOAD` 展开记录均携带工况；`src/input/input_internal.h` 解析器状态新增 `load_case`，`src/input/input_load.c` 实现选项扫描解析与各载荷记录传递，频率存储步零值占位 `*CLOAD` 清除逻辑保持不变且带 LOAD CASE 的占位/非零载荷仍拒绝；`src/analysis/analysis.c` 校验载荷工况编号并在非稳态分析入口拒绝 `load_case=2`；`*DLOAD` 离心载荷在稳态仍按既有规则拒绝。
- 稳态复载荷求解：`src/analysis/dynamics_system.c` 新增 `dyn_build_load_set_case` 按工况过滤集中力与分布载荷并保留振幅分组/MPC 展开，`dyn_build_load_set` 改为实部工况 1 包装（动力/模态动力行为不变），暴露 `dyn_load_set_free`；`src/analysis/analysis_steady.c` 分别构造实部 `F_re`（工况 1/0）和虚部 `F_im`（工况 2，无虚部载荷时不构造并保持原路径）载荷组，按频率 `*AMPLITUDE` 求值并投影为模态力 `phi_i^T F_re`/`phi_i^T F_im`；无阻尼器标量路径用 `q=(f_re+i f_im)/(x+i y)` 的复除法实部 `(f_re*x+f_im*y)/(x^2+y^2)`、虚部 `(f_im*x-f_re*y)/(x^2+y^2)`（`f_im=0` 退化为既有公式），有阻尼器复数矩阵路径右端改为 `f_re+i f_im`；复位移叠加、复反力 `K u - F_re - i F_im`、复应力/应变、参与坐标表、实部/虚部 `U/ROT/RF/S/E` 输出、多 `*NODE PRINT` 块、`.sta/.cvg`/FRD 复用既有路径。无阻尼共振仍报奇异，有阻尼返回有限响应。
- 官方比较与测试：`tests/compare_steady_examples.py` 新增 `beamdy8`/`beamdy9` 分支解析 STEP 1 特征值、STEP 2 频率点/参与坐标表与全部 N1 位移块（实部/虚部），参与坐标表按每阶模态允许特征向量任意符号统一翻转后比较（如实输出翻转模态），容差 rel `1e-4`/abs `1e-8`；`tests/run_official_dynamics.sh` 接入 `beamdy8`/`beamdy9`。实测两算例特征值最大相对差 `3.814e-7`、9 频率点最大相对差 `1.668e-12`、参与坐标最大绝对差 `4.000e-10`/显著值最大相对差 `4.322e-7`（符号翻转：`beamdy9` 第 5/7/8 阶、`beamdy8` 第 7 阶）、18 个 N1 位移块最大绝对差 `beamdy9` `3.269e-14`/`beamdy8` `8.741e-12`、显著分量最大相对差 0、最大时间相对差 `4.128e-7`。新增 `tests/core/test_core_load_case.c`（494 行）与 `tests/dynamics/test_dynamics_steady_complex_loads.c`（1239 行）；自建断言 43675→43912 项（`test_core` 1616→1748、`test_dynamics` 1772→1877）；官方算例 40→42、脚本实际 PASS 比较 79→85、`make test` 总 PASS 行 83→89（含阶段9集成检查 4 行）。干净构建、ASan/UBSan 完整测试、恢复普通干净构建复测全部通过。剩余限制：LOAD CASE 仅支持稳态频响 1/2，不支持相位/其他工况与复指定位移；无预载/非线性/接触/绑定/温度/非零指定位移频响；无谱分析/复特征值/旋转系/HARMONIC=NO/稳态 FRD/幅值相位输出；稳态其他输出分量与 FILE 输出仍不支持。


## 阶段65稳态频响指定位移边界与官方 `beamdy10`/`beamdy10dd`

- 输入与边界覆盖：`include/analysis.h` 新增 `CcxSteadyBoundaryOverride`（节点索引、自由度 1..6、实部幅值）及 `CcxAnalysisSpec.steady_boundary_overrides/count/capacity`，新增 `ccx_analysis_spec_add_steady_boundary_override`（同节点同自由度同值幂等、冲突值明确报错、非法参数/内存错误检查）和 `ccx_analysis_spec_clear_steady_boundaries`，`src/analysis/analysis.c` 的 `ccx_analysis_spec_free` 释放覆盖数组。`src/input/input_load.c` 在 `*STEADY STATE DYNAMICS` 步内（未结束的稳态步）把 `*BOUNDARY` 解析为稳态覆盖：数据行仍为 `节点或节点集,起始自由度[,终止自由度[,数值]]`，支持节点/节点集展开、自由度 1..6 与同值幂等；已有全局约束同自由度必须为零值且无振幅，不修改模型全局零约束，仅在分析请求中记录覆盖；尚未约束的自由度在模型中补充零值固定约束后再记录覆盖；模型已有全局非零约束或既有约束带振幅时明确拒绝；同一稳态步重复冲突值明确报错；稳态步内 `*BOUNDARY,AMPLITUDE` 明确报错 `稳态频响指定位移不支持振幅`；步外和非稳态分析步（静力/非线性静力/动力/模态/屈曲/模态动力）的非零/零值边界行为保持原样。`src/input/input_step.c` 在每次新 `*STEP` 开始时清空稳态边界覆盖，前导 `*FREQUENCY,STORAGE=YES` 步仍使用模型全局零约束且不读取覆盖；`src/analysis/analysis_steady.c` 不再把 `ccx_model_has_nonzero_constraint` 作为非零指定位移整类拒绝，而仅继续拒绝模型全局非零约束并接受稳态步覆盖。
- 求解约定（旧程序 `beamdy10`/`beamdy10dd` 核对）：新增 `src/analysis/analysis_steady_boundary.c`（`analysis_steady_boundary.h`，751 行）实现指定位移覆盖校验与 `u_b` 构造、含多点约束偏移的零阶静态边界场 `u_0`（固定自由度取覆盖幅值，依赖自由度按 `*EQUATION`/运动耦合/刚性体方程的齐次关系递推）、静力特解求解（在自由方程空间用既有 `ccx_solver_spooles_solve` 解 `K_ff u_p = -K_fb u_0`，右端力向量为零时按旧程序刚体平动回退填充首个非零边界值）、质量投影 `A_i = phi_i^T M u_p`（多点约束依赖自由度边界偏移计入质量场，固定边界自由度质量耦合项按旧程序省略以与官方参考一致）和阻尼器静态位移投影 `phi_i^T C_dashpot(f)(u_p+u_0)`。总位移为 `u_p + u_0 + sum(phi_i q_i)`，边界自由度和依赖自由度偏移显式加入实部、虚部为零；模态等效右端在旧程序约定下为实部 `phi_i^T F_re + omega^2 A_i`、虚部 `phi_i^T F_im - omega*damp_i*A_i - omega*phi_i^T C_dashpot(f)(u_p+u_0)`，其中直接模态阻尼 `damp_i=fric_i=2*zeta*omega_i`，Rayleigh/全局 Rayleigh 仅取质量比例系数 `alpha` 进入右端（刚度比例 `beta` 与结构阻尼 `eta` 在 `K(u_p+u_0)` 自由投影中抵消，只在模态阻抗与阻尼器模态矩阵中保留），`*MODAL DAMPING` 覆盖全局 `*DAMPING` 时 `eta=0` 且优先级保持；标量路径与阻尼器复数矩阵路径均使用修正后的实/虚部右端，无指定位移时保持既有零修正路径完全不变；复反力仍为 `K u - F_re - i F_im`，固定自由度反力使用含指定位移的总复位移。
- 官方 `beamdy10`/`beamdy10dd`：`tests/compare_steady_examples.py` 保持 `beamfstrucdamp`/`dashpot2`/`dashpot3` 逻辑与容差不变，新增 `beamdy10`/`beamdy10dd` 分支（复用 `beamdy8`/`beamdy9` 特征值、频率点/参与坐标表（允许每阶模态统一符号翻转）、全部 N1 实/虚部位移块比较），`tests/run_official_dynamics.sh` 接入两算例。实测 `beamdy10`：特征值 10 阶最大相对差 `3.814e-7`、9 频率点最大相对差 `1.668e-12`、参与坐标最大绝对差 `4.000e-10`/显著值最大相对差 `3.667e-7`（翻转模态 `[7]`）、18 个 N1 位移块最大绝对差 `2.171e-11`、显著分量最大相对差 0、最大时间相对差 `4.128e-7`；`beamdy10dd`：特征值最大相对差 `3.814e-7`、频率点最大相对差 `1.668e-12`、参与坐标最大绝对差 `5.000e-11`/显著值最大相对差 `3.531e-7`（翻转模态 `[7]`）、18 个 N1 位移块最大绝对差 `8.304e-13`、显著分量最大相对差 0、最大时间相对差 `4.128e-7`；均以 rel `1e-4`/abs `1e-8` PASS。
- 测试与验证：新建 `tests/core/test_core_steady_boundary.c`（432 行）与 `tests/dynamics/test_dynamics_steady_boundary.c`（878 行），加入 `Makefile`/共享头/入口；覆盖解析正反例/接口语义/步复位，单自由度无阻尼/外载/结构阻尼/Rayleigh/直接模态阻尼/阻尼器组合解析，双自由度弹簧-质量-阻尼器与直接复系数方程一致，桁架/梁轴向指定位移与直接复方程一致，`*EQUATION` 依赖偏移质量耦合、多 `*NODE PRINT` 块输出、零覆盖回归、无阻尼共振奇异、全局非零与频率存储步拒绝及振幅/重复冲突错误。自建断言 43912→44061 项（`test_core` 1748→1826、`test_dynamics` 1877→1948，其余不变）；官方算例 42→44 个、脚本实际 PASS 比较 85→91 项、`make test` 总 PASS 行 89→95（含阶段9集成检查 4 行）；普通与 ASan/UBSan 干净构建完整 `make test` 及恢复普通干净构建复测全部通过。

## 阶段66稳态频响 FRD 文件输出与幅值/相位 `PU` 输出

- 输入与输出请求：`include/analysis.h` 的 `CcxAnalysisSpec` 新增 `node_file_pu`；`src/input/input_output.c` 的 `parse_node_file_data` 支持稳态步 `PU`（非稳态明确拒绝）、稳态步 `NT` 明确拒绝（`V` 保持既有仅动力/模态动力拒绝），`parse_el_file_data` 支持稳态步 `E`、`S` 与 `NOE`，稳态步 `PEEQ`/`ENER`/`CENT` 明确拒绝；`handle_node_file`/`handle_el_file` 解除稳态步整类拒绝并将 `FREQUENCY=` 选项在稳态步明确报错（保持默认输出频率 1），`OUTPUT=3D` 与未知分量规则不变；`src/input/input.c` 的 `*NODE FILE` 分量完整性检查加入 `PU`；`src/input/input_step.c` 第二分析步复位 `node_file_pu`；`src/analysis/analysis_steady.c` 的 `steady_clear_frequency_outputs` 清除 `node_file_pu`，入口校验由整类拒绝改为仅拒绝 `node_file_nt/node_file_v/el_file_peeq/el_file_ener` 及接触输出、放行 `node_file_u/rot/rf/pu` 与 `el_file_s/e/noe`；`src/analysis/analysis.c` 的 `ccx_analysis_validate_model`、`analysis_eigen.c` 与 `analysis_modal.c` 补充非稳态 `PU`/模态输出拒绝与复位，非稳态原有 `*NODE FILE`/`*EL FILE` 行为保持不变；`*NODE PRINT` 多块、`U/ROT/RF` 与 `*EL PRINT S/E` 及对 `NT/V/PEEQ/CENT/COORD` 的既有拒绝保持。
- 稳态 FRD 输出：新建 `src/output/output_frd_steady.c`（534 行，加入 `Makefile` 的 `COMMON_SOURCES`）实现 `write_frd_steady_file`，`src/output/output_steady.c` 改为调用该函数写出网格、逐频率点结果块和 `9999`。每个频率点按实部、虚部两遍输出：实部 `DISP`（`*NODE FILE,U`）、`ROT`（`ROT`）、`STRESS`/`TOSTRAIN`（`*EL FILE,S/E`）、`FORC`（`RF`）；虚部 `DISPI`、`ROTI`、`STRESSI`、`TOSTRAII`、`FORCI`，最后在虚部遍写出 `PDISP`（`PU`）。每个结果块前单独写 `1PSTEP`/`100CL` 记录头，`1PSTEP` 的块序号从 1 递增、增量 0、分析步 2，`100CL` 的 kode 字段为 `100+(mode_count+frequency_index+1)`，第 58–62 列 kode 为 `mode_count+frequency_index+1`，频率时间采用旧 FRD 头格式（`log10` 在 `[0,10)` 用 `%12.nf`，否则 `%12.5E`），节点数量、分析类型 1 与 ASCII 标记 1 与 `beamdy20.frd.ref` 一致；`PDISP` 块头为 `-4  PDISP       6    1` 与 `MAG1..3`/`PHA1..3` 分量行。
- 数值来源与约定：`*EL FILE E/S` 的实部/虚部分别对每个频率点的 `displacements_real/imag` 调用既有 `ccx_analysis_evaluate_linear_results` 得到线性弹性积分点/节点平均结果（不含材料历史/非线性/几何非线性），节点顺序沿用模型节点顺序，行格式为节点号加六分量 `%12.5E`；FRD 应力分量顺序为 `SXX/SYY/SZZ/SXY/SYZ/SZX`，应变顺序相同，应变三个剪分量由内部工程剪应变除以二转换为张量剪应变以匹配旧程序 FRD 输出（应力剪分量不变）；`*NODE FILE,U/ROT/RF` 分别输出实部 `DISP/ROT/FORC` 与虚部 `DISPI/ROTI/FORCI` 块；`PDISP` 对每节点前三个平移分量计算幅值 `sqrt(re^2+im^2)` 与相位：幅值 `<1e-10` 时相位 0，`|re|<1e-10` 时相位为 ±90 度，否则 `atan(im/re)*180/pi` 并在 `re<0` 时加 180 度（与旧程序 `steadystate.c` 约定一致，因此第三象限相位位于 180–270 度）；无任何节点/单元文件请求时仍仅写网格与 `9999`，`.dat`、STA/CVG 输出保持原路径。
- 官方 `beamdy20` 比较：`tests/compare_steady_examples.py` 新增 `beamdy20` 分支（参数为参考/输出 DAT 与参考/输出 FRD；保持 `beamfstrucdamp`/`dashpot2`/`dashpot3`/`beamdy8/9/10/10dd` 逻辑与容差不变），解析 STEP 1 特征值、STEP 2 频率点/参与坐标表（允许每阶模态统一符号翻转）以及 FRD 的 `TOSTRAIN`/`TOSTRAII`/`PDISP` 块序列、记录头字段（块序号、kode、频率时间、节点数、步号）、分量行、节点号与六分量数值；FRD 容差 rel `1e-4`/abs `2e-7`。`tests/run_official_dynamics.sh` 接入 `beamdy20`。实测：特征值 10 阶最大相对差 `3.814e-7`，2 个频率点最大相对差 0，参与坐标最大绝对差 `5.000e-11`/显著值最大相对差 `4.322e-7`（翻转模态 `[7]`）；FRD 全部 6 个块头与分量行逐字符一致，块顺序为每个频率点 `TOSTRAIN`/`TOSTRAII`/`PDISP`，每块 261 节点；`TOSTRAIN` 最大绝对差 `1.900e-6`、显著分量（`|ref|>1e-6`）最大相对差 `1.295e-2`（发生在约 `7.3e-6` 的微小分量，按 abs `2e-7` 通过）、`TOSTRAII` 最大绝对差 `7.000e-7`、最大相对差 `2.853e-3`，`PDISP` 最大绝对差 `1.000e-6`、显著分量最大相对差 `5.151e-6`，最大时间相对差 0。全部 5 项 PASS（特征值、参与坐标、TOSTRAIN、TOSTRAII、PDISP）。
- 测试与计数：新增 `tests/core/test_core_steady_file.c`（202 行，解析正反例/分步复位/默认频率/共存与拒绝边界）与 `tests/dynamics/test_dynamics_steady_frd.c`（879 行，单自由度相位象限/±90 度/零幅值、仅 `PU` 与 `E` 的最小块顺序与 DAT 共存、C3D8 全分量 FRD 数值及剪应变折半、无文件请求、分析入口拒绝、非稳态 PU 校验与输出目录写失败）；更新 `tests/core/test_core_steady_state.c` 移除旧稳态文件输出整类拒绝用例，更新 `tests/dynamics/test_dynamics_steady.c` 改为校验稳态 `NT`/`PEEQ` 拒绝；自建断言 `test_core` 1826→1881（+55）、`test_dynamics` 1948→3313（+1365），其余不变，合计 44061→45481（+1420）。官方算例 44→45 个、脚本实际 PASS 比较 91→96 项、`make test` 总 PASS 行 95→100（含阶段9集成检查 4 行）。
- 剩余限制：稳态 `*NODE FILE` 仅支持 `U/ROT/RF/PU`，`NT`/`V` 明确拒绝；`*EL FILE` 仅支持 `E`/`S`/`NOE`，`PEEQ`/`ENER`/`CENT` 明确拒绝；稳态 `FREQUENCY=` 选项明确拒绝；`PU` 仅稳态且仅输出节点平移三个分量的幅值/相位，不实现 `PHS`/`PSTRESS`/`PCONTAC`/`PFORC`/`PNDTEMP` 等幅相块；稳态 `ROT/ROTI` 与 `FORC/FORCI` 为本实现既有 FRD 风格扩展（旧程序 FRD 无独立 ROT 块，广义位移并入 DISP）；FRD 文件输出无 NSET/ELSET 过滤；稳态 `ROT` 幅相、`PU` 转动分量、FRD 文件频率选项与更多稳态输出分量未实现；非稳态 PU 与稳态 NT/V/PEEQ/ENER 仍明确报错；静力/动力既有 FRD 应变仍按内部工程剪应变输出（非稳态行为未改），仅稳态新输出按旧程序 FRD 约定折半。

## 阶段67稳态频响基础运动 `*BASE MOTION` 与官方 `beamdy10bm` 比较

- 输入解析与请求：新增 `*BASE MOTION` 关键字（兼容无空格写法 `*BASEMOTION`），必须位于未结束的 `*STEP` 内且当前分析步为 `*STEADY STATE DYNAMICS`；静态、动力、仅频率、屈曲、模态动力（包括官方 `beamdy7bm`）等非稳态步明确报不支持；关键字本身无数据行，出现数据行明确报错。选项 `DOF=1..3` 与 `AMPLITUDE=名称` 必填，`TYPE=ACCELERATION`（缺省）或 `TYPE=DISPLACEMENT`（大小写不敏感）；非整数/越界/空值/重复选项、缺或未知振幅、空振幅名、未知/空 TYPE、未知选项均明确报错。`include/analysis.h` 新增 `CcxSteadyBaseMotion`（dof、amplitude_index、acceleration）与 `CcxAnalysisSpec.steady_base_motions/count/capacity`，`src/analysis/analysis.c` 新增 `ccx_analysis_spec_add_steady_base_motion`（同一 DOF 后定义覆盖前定义，不新增记录；参数/内存校验）与 `ccx_analysis_spec_clear_steady_base_motions`，并在 `ccx_analysis_spec_free`、`input_step.c` 新 `*STEP` 开始及 `analysis_steady.c` 前导频率求解副本中清理；`src/input/input_steady.c` 新增 `handle_base_motion`，`input_internal.h` 新增 `BLOCK_BASE_MOTION`/原型，`input.c` 增加数据行拒绝、块结束无操作与分派。
- 语义与约定：基础运动作用于模型中所有当前已由 `*BOUNDARY` 固定的、全局自由度方向等于所选 DOF 的自由度；单位边界向量在这些固定自由度置 1，在零阶静态边界场中按阶段65规则传播至 `*EQUATION`/运动耦合/刚性体依赖自由度。每个频率点按振幅曲线在当前频率（cycles/time）求值 `A(f)`：`TYPE=DISPLACEMENT` 的边界位移幅值为 `A(f)`，`TYPE=ACCELERATION` 按旧程序 `basemotions.f`/`steadystate.c` 约定为 `A(f)/(-omega^2)`（`omega=2*pi*f`，无相位实部）。基础运动不修改模型全局零约束，前导 `*FREQUENCY,STORAGE=YES` 仍用零位移固定；与阶段65步内 `*BOUNDARY` 常量覆盖在同一步同时定义时按线性叠加：同一固定自由度的总指定位移幅值为常量覆盖值加基础运动位移幅值，其余自由度保持常量覆盖，基础运动方向未覆盖的固定自由度为该基础运动幅值。同一 DOF 多次定义按后定义覆盖前定义，不同 DOF 同时定义按其各自频率相关边界幅值叠加。
- 稳态求解与接口：`src/analysis/analysis_steady_boundary.h/.c` 新增 `CcxSteadyBoundaryBasis`/`CcxSteadyBoundaryBases` 与 `ccx_steady_build_boundary_bases`、`ccx_steady_evaluate_boundary_coefficients`、`ccx_steady_combine_boundary_bases`：将阶段65常量覆盖和每个基础运动 DOF 分别作为线性基向量，预计算每个基向量的 `u_0`、静力特解 `u_p`、总静态场 `u_p+u_0`、质量投影 `A_i=phi_i^T M u_p`（依赖偏移计入质量场、固定边界质量耦合按旧约定省略）与常值阻尼器静态位移投影；每频率点求系数并按系数线性组合静态位移、质量投影和常值阻尼器投影，频率相关阻尼器表则在每频率按组合静态位移重算投影。`src/analysis/analysis_steady.c` 以基向量组合替换阶段65单一边界场预计算，右端实部 `omega^2 A_i`、虚部阻尼项与复反力/复位移/输出路径保持不变；无基础运动且无步内覆盖时路径完全不变，阶段65常值覆盖与阶段64复载荷、阶段63阻尼器、阶段61结构阻尼、阶段62/59模态阻尼、阶段66 FRD/`PU` 输出全部兼容。静力特解零力刚体回退仅在边界非零分量方向与自由方程方向有交集时使用，避免正交方向基础运动（无刚度耦合）被误作刚体平动，同时保持同方向刚体平动旧约定。
- 官方 `beamdy10bm`：`tests/compare_steady_examples.py` 保持既有算例逻辑与容差不变，将 `beamdy10bm` 纳入 `beamdy8`/`beamdy9`/`beamdy10`/`beamdy10dd` 系列 `run_beamdy_case` 分支（解析 STEP 1 特征值、STEP 2 频率点/参与坐标表并允许每阶模态统一符号翻转、全部 N1 实/虚部位移块）；`tests/run_official_dynamics.sh` 在 `beamdy8 beamdy9 beamdy10 beamdy10dd` 循环加入 `beamdy10bm`。只读运行 `CalculiX/ccx_2.22/test/beamdy10bm.inp`（32 个 C3D20R、10 阶存储模态、`*AMPLITUDE,NAME=A1 11000.,1.,15000.,1.`、`*STEADY STATE DYNAMICS 12000.,14000.,5`、`*MODAL DAMPING,RAYLEIGH ,,5000.,0.`、`*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION`、`*NODE PRINT,NSET=N1 U`）与 `beamdy10bm.dat.ref` 比较全部 PASS（3 项：特征值、频率点/参与坐标表、18 个 N1 位移块）：特征值 10 阶最大相对差 `3.814e-7`、9 频率点最大相对差 `1.668e-12`、参与坐标最大绝对差 `1.050e-16`/显著值最大相对差 0（无模态符号翻转）、N1 位移块最大绝对差 `3.207e-21`/显著分量最大相对差 0/最大时间相对差 `4.128e-7`，容差 rel `1e-4`/abs `1e-8`。官方算例 45→46 个、脚本实际 PASS 比较 96→99 项、`make test` 总 PASS 行 100→103（含阶段9集成检查 4 行）。
- 测试与计数：新增 `tests/core/test_core_base_motion.c`（340 行：解析正例/DOF 覆盖/大小写/多方向/与步内覆盖共存/接口语义/全部错误边界与非稳态含模态动力拒绝）与 `tests/dynamics/test_dynamics_steady_base_motion.c`（1052 行：单自由度 DISPLACEMENT/ACCELERATION 多点振幅扫频解析、结构阻尼/模态 Rayleigh/直接模态阻尼/阻尼器组合解析、双自由度弹簧-质量-阻尼器与直接复方程一致（含频率表阻尼器）、桁架/梁 ACCELERATION 基础运动直接复方程一致、多 DOF 叠加与常量覆盖线性组合、`*EQUATION` 依赖偏移、DAT 实虚部 U/ROT/RF 与 FRD `DISP/DISPI/ROT/ROTI/FORC/FORCI/PDISP` 输出、零幅值回归、正交方向无耦合、无阻尼共振奇异、振幅索引越界/振幅非有限、非稳态模型校验拒绝、模型全局非零拒绝）；在 `tests/core/test_core_common.h`/`test_core_main.c`、`tests/dynamics/test_dynamics_common.h`/`test_dynamics_main.c` 与 `Makefile` 加入原型、调用和源文件。自建断言 45481→45673 项（`test_core` 1881→1966，+85；`test_dynamics` 3313→3420，+107；`test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 493、`test_beam_section` 78、`test_hyperelastic` 2511 不变）。
- 剩余限制：`*BASE MOTION` 仅支持稳态频响分析步，其他分析类型（含模态动力 `beamdy7bm` 的 `TYPE=DISPLACEMENT`）明确拒绝；DOF 仅 1～3；TYPE 仅 ACCELERATION/DISPLACEMENT；基础运动仅作用于已被 `*BOUNDARY` 固定的自由度，不支持自动新增约束、旋转自由度基础运动、`TYPE=VELOCITY`、相对/绝对运动以外的激励类型或相位/复边界；同一 DOF 重复按后定义覆盖，不同 DOF 线性叠加；与阶段65步内 `*BOUNDARY` 覆盖采用线性叠加而非报错/覆盖；不实现基础运动与预载/非线性/接触/绑定/温度/离心/非线性弹簧/NLGEOM 组合，仍沿用既有稳态线性弹性、无预载、频域模态叠加、阻尼器/结构阻尼/模态阻尼和输出限制。

## 阶段68模态动力基础运动 `*BASE MOTION` 与官方 `beamdy7bm`

- 输入与请求扩展：`src/input/input_steady.c` 的 `handle_base_motion` 放宽为允许未结束的 `*STEADY STATE DYNAMICS` 或 `*MODAL DYNAMIC` 分析步；模态动力步仅接受显式 `TYPE=DISPLACEMENT`（缺省 ACCELERATION、显式 ACCELERATION、空/未知 TYPE 均明确报错），稳态步规则保持（缺省 ACCELERATION、显式 ACCELERATION/DISPLACEMENT）；`DOF=1..3`、`AMPLITUDE=步前已定义振幅`、未知选项、重复/空选项、数据行及步外/静力/动力/频率/屈曲/步内未声明分析类型等拒绝规则保持；同 DOF 后定义覆盖前定义、不同 DOF 共存。模态动力与稳态共用 `CcxSteadyBaseMotion` 与 `CcxAnalysisSpec.steady_base_motions/count/capacity`（`acceleration=0` 表示位移型），每新 `*STEP` 清空；`src/analysis/analysis.c` 的 `ccx_analysis_validate_model` 允许模态动力携带 `acceleration=0` 记录并明确拒绝模态动力 `acceleration=1`，非稳态/非模态仍拒绝；前导 `*FREQUENCY,STORAGE=YES` 求解副本清空基础运动与稳态覆盖记录，仍用零约束求解模态；模态动力仍保持模型全局非零约束拒绝、基础运动不修改模型全局零约束。
- 模态动力求解：新增 `src/analysis/analysis_modal_base.c/.h`（577/62 行）实现每方向单位边界静态场 `u_0`（固定自由度取 1、`*EQUATION` 依赖偏移递推）、自由方程静态特解 `u_p`（复用阶段65/67 `ccx_steady_build_static_field`/`ccx_steady_solve_static_particular`，`K_ff u_p+K_fb u_b0=0`）、总静态场 `u_p+u_0`、质量投影 `A_i=phi_i^T M u_p`（复用 `ccx_steady_project_mass_vector`，固定边界质量耦合按旧程序约定省略、多点约束依赖偏移计入质量场）和刚度投影 `K_i=phi_i^T K u_p`（单元局部刚度对展开整体模态投影，供 Rayleigh 刚度比例项）。`ccx_modal_base_force` 按旧程序 `dynboun`/`temploadmodal` 约定由时间振幅曲线中心差分计算 `B'(t),B''(t)`（初始时刻 `B_minus=B_center=0,B_plus=B(h)`，后续 `B(t±h)`，端点超出表按端点常值截断），模态等效广义力为 `-[A_i B'' + damping_i B']`，其中 Rayleigh/全局 Rayleigh 阻尼项 `(alpha*A_i+beta*K_i)B'`（精确特征对等价于 `2*zeta_i*omega_i*A_i B'`），直接模态阻尼区间用 `2*zeta_i*omega_i*A_i B'`；多个基础运动方向线性叠加。`src/analysis/analysis_modal.c` 将基础运动接入精确模态步进（首步与后续每步线性变化力一致、无基础运动路径保持既有结果不变），并在快照时刻组装整体绝对位移/速度/加速度 `u=sum(static_total_j B_j)+Phi q`、`v=sum(static_total_j B'_j)+Phi q'`、`a=sum(static_total_j B''_j)+Phi q''`（固定节点输出 `B/B'/B''`，自由与依赖节点输出绝对场），新增 `dynamics_state.c` 的 `dyn_store_snapshot_global` 直接以整体状态计算残差/能量与快照（反力含固定边界内力与惯性项、能量由总位移应变积分）；无基运动路径继续使用原 `dyn_store_snapshot`。目标方向模型无任何固定自由度时明确报错；初始条件、`*NODE PRINT`/`*NODE FILE`、DAT/FRD/STA/CVG 输出、`*MODAL DAMPING`/全局 `*DAMPING` 与模态阻尼/几何线性组合保持兼容。
- 官方 `beamdy7bm`：只读运行 `CalculiX/ccx_2.22/test/beamdy7bm.inp`（261 节点、32 个 C3D20R、`*FREQUENCY,STORAGE=YES 10`、频率存储步内 `*BOUNDARY CN7,1,3`、`*MODAL DYNAMIC 1.E-6,1.E-4`、`*BASE MOTION,DOF=2,AMPLITUDE=A1,TYPE=DISPLACEMENT`、`*NODE PRINT,NSET=N1,FREQUENCY=10 U`；10 个输出时刻 1e-5～1e-4）。扩展 `tests/compare_modal_dynamic_examples.py`（保持 `spring5` 逻辑与容差不变）新增 `beamdy7bm` 分支：解析 STEP 1 特征值、参与系数表（允许每阶模态统一符号翻转）、有效模态质量/TOTAL/总有效质量表与 STEP 2 全部 N1 位移块（时间/节点/三分量，rel `1e-4`/abs `1e-8`），并接入 `tests/run_official_dynamics.sh`。实测 4 项 PASS：特征值 10 阶最大相对差 `3.814e-7`；参与系数 10 阶最大绝对差 `1.173e-15`/最大相对差 0（符号翻转 `[4,5,7,8,9]`）；有效模态质量 10 阶含 TOTAL 最大绝对差 `5.171e-31`/最大相对差 0；10 个 N1 位移块最大绝对差 `5.140e-11`、最大相对差 `2.401e-4`（首时刻微小 y 分量 `-2.14e-7`，按 abs `1e-8` 通过；显著分量最大相对差约 `1.08e-6`）、最大时间差 0。官方算例 46→47 个、脚本实际 PASS 比较 99→103 项、`make test` 总 PASS 行 103→107（含阶段9集成检查 4 行）。
- 测试与计数：新增 `tests/core/test_core_modal_base_motion.c`（259 行，3 个测试函数：模态动力解析正例/多 DOF 覆盖/接口生命周期/完整错误边界）与 `tests/dynamics/test_dynamics_modal_base_motion.c`（975 行，7 个测试函数：单自由度无阻尼二次基础位移解析含固定/自由 U/V/A、反力、能量，单自由度全局 Rayleigh 与直接模态阻尼线性斜坡解析，两自由度弹簧-质量链与等效 `*CLOAD` 一致，两方向独立体系多 DOF 叠加与同 DOF 覆盖，`*EQUATION` 依赖偏移解析，初始位移叠加与 DAT/FRD 绝对输出，无固定自由度/非零边界/ACCELERATION/非有限振幅错误），并更新 `tests/core/test_core_base_motion.c` 旧模态动力拒绝用例为缺省 ACCELERATION 拒绝；加入 `Makefile`、共享头与入口。自建断言 45673→45887 项（`test_core` 1966→2037，+71；`test_dynamics` 3420→3563，+143；其余 `test_solids` 10593、`test_structures` 11721、`test_eigen` 1958、`test_nlgeom` 6528、`test_material` 6405、`test_contact` 493、`test_beam_section` 78、`test_hyperelastic` 2511 不变）。
- 剩余限制：模态动力基础运动仅 `TYPE=DISPLACEMENT`、`DOF=1..3`、仅作用于现有 `*BOUNDARY` 固定自由度（不自动新增约束，无固定自由度方向明确报错）、振幅按时间曲线线性插值且仅中心差分导数方案（不解析跳变/独立插值），固定边界质量耦合按旧程序省略，非零 `*BOUNDARY` 仍拒绝；稳态步仍支持 ACCELERATION/DISPLACEMENT 且以频率振幅求值；不实现谱分析、复特征值、旋转自由度、空间分布、相位/复激励、预载/材料/几何/接触/温度组合及既有模态动力输出限制；旧程序全局 `*DAMPING` 在纯模态积分的内部行为未逐位复现，本实现按阶段57/59模态阻尼语义同时作用于模态阻抗与基础等效力（无阻尼官方 `beamdy7bm` 已对齐）。

## 阶段69接触输出分量 `CELS`/`CNUM`/`CF`/`CFN`/`CFS` 与接触能量/接触力统计

以下功能在阶段68之后新增；阶段41“接触能/接触力分量明确报未实现”的描述对新分量按本节更新，历史章节原文保留。

- 输入与请求：`src/input/input_output.c` 的 `parse_contact_print_data` 新增 `CELS`（别名 `CELST`）接触弹簧能量、`CNUM` 接触单元数量、`CF`/`CFN`/`CFS` 接触力统计分量，可与 `CDIS`/`CSTR` 及别名在同一 `*CONTACT PRINT` 块混合；`FREQUENCY`/`SLAVE`/`MASTER` 选项及大小写、面名匹配规则保持。`include/analysis.h` 为 `CcxAnalysisSpec` 与 `CcxPreloadPrintSpec` 新增 `contact_print_cels/cnum/cf/cfn/cfs` 标志；`src/input/input.c` 输出分量完整性检查与新分量触发 `*CONTACT PAIR` 校验、`src/input/input_step.c` 第二分析步复位与预载快照复制、`src/output/output.c` 预载打印快照恢复、`src/analysis/analysis_modal.c`/`analysis_steady.c` 输出标志清除与稳态接触输出拒绝均同步扩展。`*CONTACT FILE` 的 `CELS`、`CNUM`、`CF`/`CFN`/`CFS` 仍明确报未实现错误（FRD 接触输出范围不变）。
- 接触状态字段：`include/contact.h` 的 `CcxContactNodeState` 与 `include/analysis.h` 的 `CcxContactStatus` 新增从节点代表面积 `slave_area`、主面朝外单位法向 `normal[3]`（状态已有法向同步写入结果）和接触弹簧能量 `contact_energy`；`src/contact/contact.c` 的 `ccx_contact_evaluate_node_law` 在每次投影/装配时写入试验状态并在 `ccx_contact_fill_result` 写入最终状态。未激活状态保留面积与法向、压力/切向应力/能量为零；TIED 接触对沿用既有约定不生成普通接触状态记录（因此不产生 CELS 行、不计入 CNUM、不参与接触力统计）。
- 接触弹簧能量：`contact_normal_energy_density`/`contact_tabular_energy` 按旧程序 `calcspringforc` 与压力-过盈关系积分，从节点能量 `E = A_slave * ∫ p d(overclosure)`：线性 law 0 为 `0.5*K*max(-gap,0)^2*A`；指数 law 1 为 `(pressure-p0)/beta*A`（带符号积分）；线性扩展 law 2 为 arctan 压力函数的解析原函数 `K*[0.25*d^2+(0.5*(d^2+eps^2)*atan(d/eps)-0.5*eps*d)/pi]*A`；表格 law 3 按旧程序表格规则从首点前首点常值压力、首点初项 `p0*d0`、表内分段线性梯形积分、末点后末点常值压力线性累加（支持负过盈/负压力，未激活为 0）。能量只含法向接触弹簧项，不加入摩擦切向弹性/滑移耗散能（与旧程序 `springforc_n2f` 中额外切向能量不同，已在 `physics.md` 记录）。
- `CELS`/`CNUM` 块：`src/output/output_contact.c` 新增 `write_dat_contact_extended` 等函数并在 `src/output/output_dat.c` 的 `write_dat_contact_print` 中调用；固定块顺序为既有 `CDIS`、`CSTR` 之后依次 `CELS`、`CNUM`、`CF`、`CFN`、`CFS`。`CELS` 标题 `contact spring energy (slave node,energy) for all contact elements and time %14.7E`，每行 `%10lld %13.6E`（从节点号、能量），按状态顺序及 SLAVE/MASTER 过滤输出，未激活节点输出零行；`CNUM` 标题 `total number of contact elements for time %14.7E` 及 `%10lld` 数量行，数量为过滤后的普通接触状态记录数（含未激活状态、不含 TIED）；`TOTALS=YES` 选项仍不支持（故未实现旧程序 `total contact spring energy`/`TOTALS=ONLY` 总能量块）。
- 接触力统计：`CF`/`CFN`/`CFS` 使用过滤后的接触状态统计：`dF = A_slave*(pressure*normal + traction)`（`CFN` 仅 `A*pressure*normal`，`CFS` 仅 `A*traction`），其中 `normal` 为主面朝外单位法向、`traction` 为物理切向接触应力；该力与既有接触力装配/反力符号一致（压缩双块外载 -10z 时 CF 总力 +10z 等于底部支反力 +z）。以变形后从节点坐标 `x+u` 计算对坐标原点力矩与绕重心力矩；重心与平均法向按全部选中状态面积加权平均，平均法向取 `-normal`（主面内法向），故法向力 `f·mean_normal` 压缩为负、拉伸为正，匹配旧程序 `(+ = tension)` 约定；切向力大小为 `|f-(f·n)n|`。SLAVE/MASTER 未指定时标题面名显示 `all` 并统计全部非 TIED 接触对，指定时显示过滤面名；无匹配状态或 TIED-only 时面积/重心/平均法向/力/力矩均输出有限零值，不除零、不报错。块头/行格式按旧 `printoutcontact.f`：`statistics for slave set ..., master set ... and time ...`、`total surface force ...`/`total normal surface force ...`/`total shear surface force ...`、`center of gravity and mean normal`、`moment about the center of gravity(mx,my,mz)`、`area,  normal force (+ = tension) and shear force (size)`，数值行 `%13.6E` 格式。
- 预载与测试：预载静力步快照复制并恢复 5 个新标志（`FREQUENCY=0` 时可无接触对解析测试快照），第二分析步复位全部接触打印标志。自建测试新增 `tests/core/test_core_contact_print.c`（解析正反例、混合/别名/零频率/非静力/无接触对/`*CONTACT FILE` 拒绝、预载快照与复位）与 `tests/contact/test_contact_energy_force.c`（线性/线性扩展/指数/表格能量解析与端点/失活/负首点约定、线性双块 CELS/CNUM/CF/CFN/CFS 数值与块顺序、摩擦切向力与支反力平衡、双接触对过滤与不匹配零值、未激活从节点零能量与面积/数量约定、TIED-only 空表零值），并更新 `tests/contact/test_contact_output.c` 解析/复位断言。自建断言 45887→46058 项（`test_core` 2037→2106、`test_contact` 493→595）。官方检索未见仅依赖已支持功能的 `CELS`/`CNUM`/`CF` 官方算例（`contact5` 面面接触+NLGEOM+`CF`、`contactenergy` 面面接触+`TOTALS=YES`、`contact18` NLGEOM 显式动力两步+`CELS` 等均含未支持组合），未新增官方算例，保持官方算例 47 个、脚本实际 PASS 比较 103 项、`make test` 总 PASS 行 107（含阶段9集成检查 4 行）。


## 阶段70稳态频响 `*EL FILE,PHS` 应力幅值/相位输出（`PSTRESS` 块）

以下功能在阶段69之后新增；阶段66“稳态 `*EL FILE` 仅支持 `E/S/NOE`、`PHS`/`PSTRESS` 未实现”的限制按本节更新，历史章节原文保留。

- 输入与请求：`include/analysis.h` 的 `CcxAnalysisSpec` 新增 `el_file_phs`；`src/input/input_output.c` 的 `parse_el_file_data` 接受大小写不敏感的 `PHS`，仅允许在 `*STEADY STATE DYNAMICS` 分析步的 `*EL FILE` 数据行中使用（可与 `S`、`E`、`NOE` 同块同请求或单独请求 `PHS`），静力/动力/频率/屈曲/模态动力等非稳态步明确报错；`parse_el_print_data` 对 `*EL PRINT` 的 `PHS` 明确报“尚未实现”；`src/input/input.c` 的 `*EL FILE` 块结束分量完整性检查纳入 `PHS`（仅 `NOE` 或空块仍报错）；`src/input/input_step.c` 的第二分析步复位、`src/analysis/analysis_modal.c` 的 `modal_clear_frequency_outputs` 与 `src/analysis/analysis_steady.c` 的 `steady_clear_frequency_outputs` 清除 `el_file_phs`；`src/analysis/analysis.c` 的 `ccx_analysis_validate_model` 拒绝非稳态 `el_file_phs`，`src/analysis/analysis_eigen.c` 模态/屈曲输出拒绝表加入 `el_file_phs`，`src/analysis/analysis_steady.c` 入口放行 `PHS`（更新支持项错误消息为 `E/S/PHS`，仍拒绝 `NT/V/PEEQ/ENER/CENT`、接触输出、稳态 `FREQUENCY=` 文件选项及既有不支持分量）。既有 `*EL FILE S/E/NOE`、`*NODE FILE U/ROT/RF/PU`、`*NODE PRINT`、`*EL PRINT` 共存规则保持；预载打印快照仅保存打印请求，不含文件输出标志，PHS 不适用于静力预载步。
- FRD 输出：`src/output/output_frd_steady.c` 新增静态 `steady_frd_write_pstress_block`，在每个频率点现有块序列末尾（`PDISP` 之后，按旧 `frd.c` 中 `PDISP` 后写 `PSTRESS` 的顺序）写出 `PSTRESS` 块：块头 ` -4  PSTRESS    12    1`，随后 12 个分量行 `MAGXX/MAGYY/MAGZZ/MAGXY/MAGYZ/MAGZX` 与 `PHAXX/.../PHAZX`（与旧程序字段宽度/标签一致），每节点两行：` -1`+10 宽节点号+6 个 `%12.5E` 幅值，续行 ` -2`+10 空格+6 个 `%12.5E` 相位，块尾 ` -3`。数值复用阶段66稳态实/虚部位移分别经 `ccx_analysis_evaluate_linear_results` 得到的节点平均应力；分量输出顺序 XX、YY、ZZ、XY、YZ、ZX（内部节点应力映射 `{0,1,2,3,5,4}`，与既有 `STRESS`/`STRESSI` 一致）；幅值 `sqrt(re*re+im*im)`，相位采用与 `PDISP` 相同的 `steady_frd_magnitude_phase` 规则转为度：幅值 `<1e-10` 相位 0，`|re|<1e-10` 相位 ±90 度（`im>0` 取 +90，否则 -90），否则 `atan(im/re)` 转度并在 `re<0` 时加 180 度。仅请求 `PHS` 时每频率点只写 `PSTRESS` 块并计算实/虚部线性结果；`S`/`E`/`PHS` 同请求时同时写实/虚部应力/应变块及 `PSTRESS`；`PU`+`PHS` 时 `PDISP` 后写 `PSTRESS`；每频率点独立块头（`kode=mode_count+frequency_index+1`、同一频率时间）、块序号递增；结果数组缺失或写文件失败返回相应错误码，复用既有稳态输出生命周期。
- 官方算例检索：检索 `CalculiX/ccx_2.22/test/` 仅 `multistage_radial.inp`（`**PHS`）与 `segment.inp`（`**S,PHS,ENER,NOE,MAXS`）包含 `PHS` 字样且均为注释行，二者还依赖循环对称/`*SELECT CYCLIC SYMMETRY MODES` 等未支持功能；`beamdy20` 仅请求 `PU`+`E`。无仅依赖已支持功能且请求 `PHS` 的独立官方算例，未新增官方自动算例，保持官方算例 47 个、脚本实际 PASS 比较 103 项、`make test` 总 PASS 行 107（含阶段9集成检查 4 行），既有 `beamdy20` 等全部回归。
- 测试：新增 `tests/core/test_core_steady_phs.c` 与 `tests/dynamics/test_dynamics_steady_phs.c` 并加入 `Makefile`/共享头/入口；`test_core` 新增 3 个测试函数覆盖解析正例（大小写、与 S/E/NOE 组合、仅 PHS、共存、缺省频率）、错误边界（静力/动力/频率/屈曲/模态动力拒绝、`*EL PRINT PHS`、空块、仅 NOE、未知分量、稳态 `FREQUENCY=`、非 3D 输出、重复定义、`NSET` 不支持选项）、第二分析步/预载复位与非稳态模型校验拒绝/稳态允许；`test_dynamics` 新增 4 个测试函数覆盖单自由度桁架幅相象限/纯虚部/负实部/近零相位规则与零分量、8 节点 C3D8 多分量非均匀复应力与 `STRESS`/`STRESSI` 幅相换算一致、仅 `PHS`/`S+PHS`/`NOE+PHS`/`PU+PHS` 组合块顺序与数量、逐频率块头/分量行逐字符/节点行 12 分量/输出目录失败与非稳态/选项拒绝；自建断言合计 46058→48394 项（`test_core` 2106→2175、`test_dynamics` 3563→5830，其余不变）；普通与 ASan/UBSan 干净构建完整测试及恢复普通干净构建复测均通过。
- 仍不支持/明确限制：`*EL PRINT,PHS` 未实现并明确报错；`PSTRESS` 仅包含节点平均应力六分量的幅值/相位，不支持节点集/单元集文件过滤、`FREQUENCY=` 文件选项、局部坐标/主应力/其他分量或 `PCONTAC`/`PFORC`/`PNDTEMP` 等其他幅相块；稳态 FRD 既有 `ROT/ROTI`、`FORC/FORCI` 命名扩展和非稳态 FRD 应变工程剪应变约定不变；`PSTRESS` 及其他新增块不改变阶段66块顺序（仅追加在每频率点块序列末尾，与旧 `frd.c` 的 `PDISP` 后 `PSTRESS` 顺序一致）；既有稳态分析物理限制（线性弹性、无预载/非线性/接触/绑定/温度、频率相关阻尼器/结构阻尼等既有规则）保持。
