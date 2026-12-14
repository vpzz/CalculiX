# 阶段1至阶段8关键字登记表

手册位置统一指 CalculiX 2.22 User's Manual 的 "Input deck format" 章节中同名关键字条目。

| 关键字 | 支持的选项和取值 | 数据行 | 处理位置 | 测试 |
| --- | --- | --- | --- | --- |
| `*NODE` | `NSET` | 节点号[,x[,y[,z]]] | `handle_node`、`parse_node_data` | 单杆、实体、梁壳、官方 b31 |
| `*ELEMENT` | `TYPE=T3D2/CPS3/CPE3/CPS4/CPE4/CPS6/CPE6/CPS8/CPE8/C3D4/C3D6/C3D8/C3D10/C3D15/C3D20/B31/B32/S3/S4/S4R/S6/S8/S8R/SPRINGA/SPRING1/SPRING2/DASHPOTA/DASHPOT1/DASHPOT2`、`ELSET` | 单元号,节点连接，允许逗号续行 | `handle_element`、`parse_element_data` | 全部类型测试、官方算例 |
| `*NSET` | `NSET` | 节点号列表 | `handle_nset`、`parse_nset_data` | 单杆、实体、梁壳输入 |
| `*ELSET` | `ELSET` | 单元号列表 | `handle_elset`、`parse_elset_data` | 单杆、梁壳输入 |
| `*BOUNDARY` | 无选项 | 节点号或节点集名,起始自由度[,终止自由度[,零数值]]，自由度 1 到 6 | `handle_boundary`、`parse_boundary_data` | 单杆、实体、梁扭转、壳弯曲、耦合 |
| `*MATERIAL` | `NAME` | 无 | `handle_material` | 全部算例 |
| `*ELASTIC` | `TYPE=ISO` 或 `ISOTROPIC` | 弹性模量,泊松比 | `handle_elastic`、`parse_elastic_data` | 全部算例 |
| `*PLASTIC` | `HARDENING=ISOTROPIC`（可省略）；只支持无温度依赖数据 | 屈服应力,等效塑性应变，可多行 | `handle_plastic`、`parse_plastic_data`、`ccx_model_add_plastic_point` | J2 硬化曲线、材料点加载/卸载/再加载、塑性立方体与错误输入 |
| `*HYPERELASTIC` | `NEO HOOKE`（位置式或 `MODEL=NEO HOOKE`）；只支持无温度依赖数据 | C10,D1 | `handle_hyperelastic`、`parse_hyperelastic_data`、`ccx_model_set_hyperelastic_neo_hooke` | Neo-Hooke 材料点、超弹性立方体与错误输入 |
| `*AMPLITUDE` | `NAME`、`TIME=STEP TIME/TOTAL TIME` | 多行时间,比例数据对，时间严格递增 | `handle_amplitude`、`parse_amplitude_data`、`ccx_model_add_amplitude_point` | 循环加载立方体、振幅插值、线性静力拒绝与错误输入 |
| `*DENSITY` | 无选项 | 正的常密度值 | `handle_density`、`parse_density_data` | C3D8 重力、梁/壳重力 |
| `*EXPANSION` | `TYPE=ISO/ISOTROPIC`、`ZERO` | 一个常热膨胀系数 | `handle_expansion`、`parse_expansion_data` | 实体温度测试 |
| `*SOLID SECTION` | `ELSET`、`MATERIAL`、`OFFSET=0` | 桁架面积或二维厚度；三维实体无数据行 | `handle_solid_section`、`parse_section_data` | 单杆、全部实体、官方 planestrain |
| `*BEAM SECTION` | `ELSET`、`MATERIAL`、`SECTION=RECT/CIRC` | 两个截面尺寸行、可选局部 1 方向行 | `handle_beam_section`、`parse_beam_section_data` | B31/B32、官方 b31、错误截面 |
| `*SHELL SECTION` | `ELSET`、`MATERIAL`、`OFFSET=0` | 一个正的厚度 | `handle_shell_section`、`parse_shell_section_data` | S4 拉伸、压力和弯曲 |
| `*SPRING` | `ELSET` | SPRING1/2 的方向行（整数）和线性刚度行 | `handle_spring`、`parse_spring_data` | SPRINGA/SPRING1/SPRING2 算例 |
| `*DASHPOT` | `ELSET` | DASHPOTA 的系数行；DASHPOT1/2 的方向行和系数行 | `handle_dashpot`、`parse_dashpot_data` | 阻尼器静态零刚度算例、阶段8 DASHPOT1 动力阻尼测试 |
| `*EQUATION` | 无选项 | 第一行为项数，后续为 节点,自由度,系数 三元组 | `handle_equation`、`parse_equation_data` | 方程约束算例、错误输入 |
| `*SURFACE` | `NAME`、`TYPE=ELEMENT/NODE` | 单元面为“单元或集合,面标签 `S1..Sn`”；节点面为节点号或节点集合名 | `handle_surface`、`parse_surface_data`、`ccx_model_add_surface_face` | 耦合算例、阶段7接触/绑定输入与错误测试 |
| `*CONTACT PAIR` | `INTERACTION`、`TYPE=NODE TO SURFACE`（可省略，默认 NODE TO SURFACE） | 从面,主面 | `handle_contact_pair`、`parse_contact_pair_data`、`ccx_model_add_contact_pair` | 阶段7接触双立方体与错误输入测试 |
| `*SURFACE INTERACTION` | `NAME` | 无 | `handle_surface_interaction`、`ccx_model_add_interaction` | 阶段7接触输入解析和错误测试 |
| `*SURFACE BEHAVIOR` | `PRESSURE-OVERCLOSURE=LINEAR` | 一个正法向罚刚度 | `handle_surface_behavior`、`parse_surface_behavior_data`、`ccx_model_set_surface_behavior_linear` | 阶段7法向接触、投影摩擦与错误输入测试 |
| `*FRICTION` | 无选项 | 摩擦系数[,切向罚刚度]；切向刚度省略时取法向刚度 | `handle_friction`、`parse_friction_data`、`ccx_model_set_friction` | 阶段7摩擦状态更新和粘着摩擦块测试 |
| `*TIE` | `NAME`、`POSITION TOLERANCE`、`ADJUST=NO` | 从面,主面 | `handle_tie`、`parse_tie_data`、`ccx_model_add_tie` | 阶段7绑定双立方体、容差和错误输入测试 |
| `*COUPLING` | `REF NODE`、`SURFACE`、`CONSTRAINT NAME` | 无 | `handle_coupling` | 运动耦合算例 |
| `*KINEMATIC` | 无选项 | 起始自由度[,终止自由度]，仅 1 到 3 | `handle_kinematic`、`parse_kinematic_data` | 运动耦合算例 |
| `*INITIAL CONDITIONS` | `TYPE=TEMPERATURE`、`TYPE=DISPLACEMENT`、`TYPE=VELOCITY` | 温度：节点或节点集名,温度；位移/速度：节点或节点集名,自由度,初值 | `handle_initial_conditions`、`parse_initial_condition_data`、`parse_initial_motion_data` | C3D8 温度输入；阶段8初始位移/速度自由振动和错误输入测试 |
| `*STEP` | `NLGEOM`、`INC` | 无 | `handle_step` | 全部算例；阶段4支持最多两个分析步；`INC` 为动力增量上限，阶段8解析和显式/隐式测试 |
| `*STATIC` | 无选项 | 可为空；一行最多四个字段：初始增量、总时间、最小增量、最大增量 | `handle_static`、`parse_static_data` | 全部静力算例；几何非线性增量控制测试 |
| `*DYNAMIC` | `ALPHA=`、`DIRECT`、`EXPLICIT` | 2 到 4 个字段：初始增量,总时间[,最小增量[,最大增量]] | `handle_dynamic`、`parse_dynamic_data` | 阶段8隐式/显式解析、错误输入、单自由度解析解和官方 dyncube/dyncubeexp |
| `*DAMPING` | `ALPHA=`、`BETA=`；`STRUCTURAL` 明确报错 | 无 | `handle_damping` | 阶段8质量/刚度比例阻尼解析解测试 |
| `*FREQUENCY` | 无选项 | 特征值数量[,频率下界[,频率上界]]，频率单位为 cycles/time | `handle_frequency`、`parse_frequency_data` | 桁架解析频率、B31 悬臂模态、官方 beam8f |
| `*BUCKLE` | 无选项 | 屈曲因子数量[,相对容差] | `handle_buckle`、`parse_buckle_data` | B31 悬臂屈曲、预载屈曲、官方 beam8b |
| `*CLOAD` | 可选 `AMPLITUDE`（静力/非线性静力/动力） | 节点号或节点集名,自由度 1 到 6,集中力或弯矩；静力、动力或屈曲步 | `handle_cload`、`parse_cload_data` | 单杆、梁扭转/弯曲、壳拉伸、屈曲参考载荷、材料非线性循环载荷、阶段8斜坡振幅动力载荷 |
| `*DLOAD` | 可选 `AMPLITUDE`（静力/非线性静力/动力） | 实体 `P1..P6`；壳 `P`；梁 `P1/P2`；实体/梁/壳 `GRAV`；静力、动力或屈曲步 | `handle_dload`、`parse_dload_data` | 实体压力/重力、楔形压力、壳压力、梁分布载荷、振幅分布载荷解析 |
| `*TEMPERATURE` | 无选项 | 节点或节点集名,温度 | `handle_temperature`、`parse_temperature_data` | C3D8 温度输入 |
| `*EL PRINT` | `ELSET`、`FREQUENCY`（可为 0）、`GLOBAL=YES` | 输出分量 `S`、`E`；模态/屈曲步只接受 `FREQUENCY=0` 空块 | `handle_el_print`、`parse_el_print_data` | 官方算例、beam8f、shell2 手工运行 |
| `*NODE PRINT` | `NSET`、`FREQUENCY`（可为 0） | 输出分量 `U`、`V`、`RF`；模态/屈曲步只接受 `FREQUENCY=0` 空块（`V` 仅动力步） | `handle_node_print`、`parse_node_print_data` | 阶段1-3 算例、beam8f、阶段8动力位移/速度输出 |
| `*NODE FILE` | `OUTPUT=3D`（可省略）、`FREQUENCY` | 输出分量 `U`、`V`、`RF`（`V` 仅动力步） | `handle_node_file`、`parse_node_file_data` | 官方 truss、planestrain、b31、官方 dyncube/dyncubeexp |
| `*EL FILE` | `OUTPUT=3D`（可省略）、`FREQUENCY` | 输出分量 `S`、`E`、`NOE`、`ENER`（`ENER` 仅动力步） | `handle_el_file`、`parse_el_file_data` | 官方 truss、planestrain、b31、官方 dyncube/dyncubeexp |
| `*END STEP` | 无选项 | 无 | `handle_end_step` | 全部算例 |

## 关键字登记检查

- 表中每个关键字和列出的选项都在 `tests/test_core.c`、`tests/test_solids.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_nlgeom.c`、`tests/test_material.c`、`tests/test_contact.c`、`tests/test_dynamics.c` 或官方算例测试中至少出现一次。
- 测试输入中出现的关键字均在表中登记。
- 未登记的关键字、选项、单元类型、截面类型、输出分量和载荷标签会返回未支持错误。
