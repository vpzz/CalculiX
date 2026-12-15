# 阶段1至阶段9及阶段10至阶段21扩展关键字登记表

手册位置统一指 CalculiX 2.22 User's Manual 的 "Input deck format" 章节中同名关键字条目。

| 关键字 | 支持的选项和取值 | 数据行 | 处理位置 | 测试 |
| --- | --- | --- | --- | --- |
| `*HEADING` | 无选项；必须位于 `*STEP` 前 | 标题文本行，至少一行，内容不参与力学计算 | `handle_heading`、`parse_heading_data`、`BLOCK_HEADING` | 官方 `beamt4`；阶段16 `*HEADING` 正反向输入测试 |
| `*NODE` | `NSET` | 节点号[,x[,y[,z]]] | `handle_node`、`parse_node_data` | 单杆、实体、梁壳、官方 b31 |
| `*ELEMENT` | `TYPE=T3D2/CPS3/CPE3/CPS4/CPE4/CPS4R/CPE4R/CPS6/CPE6/CPS8/CPE8/CAX3/CAX4/CAX6/CAX8/CAX4R/CAX8R/C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R/B31/B32/B31R/B32R/S3/S4/S4R/S6/S8/S8R/SPRINGA/SPRING1/SPRING2/DASHPOTA/DASHPOT1/DASHPOT2`、`ELSET` | 单元号,节点连接，允许逗号续行 | `handle_element`、`parse_element_data` | 全部类型测试、官方算例、阶段12减缩积分单元测试、阶段13轴对称单元测试、阶段19轴对称减缩单元测试与官方 `axial` |
| `*NSET` | `NSET`、`GENERATE` | 普通：节点号列表；GENERATE：起始节点,终止节点[,增量]，要求起始≥1、终止≥起始、增量≥1 | `handle_nset`、`parse_nset_data` | 单杆、实体、梁壳输入；阶段16 GENERATE 正反向测试和官方 `beamt4` |
| `*ELSET` | `ELSET`、`GENERATE` | 普通：单元号列表；GENERATE：起始单元,终止单元[,增量]，要求起始≥1、终止≥起始、增量≥1 | `handle_elset`、`parse_elset_data` | 单杆、梁壳输入；阶段16 GENERATE 正反向测试和官方 `beamt4` |
| `*BOUNDARY` | `AMPLITUDE` | 节点号或节点集名,起始自由度[,终止自由度[,指定位移值]]，自由度 1 到 6；非零值支持线性/非线性静力，动态/模态/屈曲仍只接受零值；完全包含于既有约束且值/振幅相同的重复约束视为幂等接受（官方 `shell1lin` 的冗余约束），部分重叠或值冲突仍报错 | `handle_boundary`、`parse_boundary_data`、`apply_boundary` | 单杆、实体、梁扭转、壳弯曲、耦合、非线性指定位移与边界振幅测试 |
| `*MATERIAL` | `NAME` | 无 | `handle_material` | 全部算例 |
| `*ELASTIC` | `TYPE=ISO` 或 `ISOTROPIC` | 常值单行：弹性模量,泊松比；温度相关多行：弹性模量,泊松比,温度（温度严格递增，不能与常值行混用） | `handle_elastic`、`parse_elastic_data`、`ccx_model_set_elastic`、`ccx_model_add_elastic_point` | 全部算例；阶段16 温度相关解析/插值/错误测试和官方 `beamt4` |
| `*PLASTIC` | `HARDENING=ISOTROPIC`（默认）、`KINEMATIC`、`COMBINED`；`USER`/`JOHNSON COOK` 明确拒绝；支持常值行或温度相关行（同一材料不可混用） | 常值行：屈服应力,等效塑性应变；温度相关行：屈服应力,等效塑性应变,温度，可多行，每个温度段首点应变为 0、段内应变严格递增且不软化、温度严格递增，段内应变点可与其他温度段不同；`KINEMATIC` 时作为随动硬化曲线，`COMBINED` 时作为随动曲线并由 `*CYCLIC HARDENING` 提供各向同性曲线 | `handle_plastic`、`parse_plastic_data`、`ccx_model_add_plastic_point`、`ccx_model_add_plastic_point_temperature`、`ccx_model_set_plastic_hardening` | J2 硬化曲线、各向同性/随动/混合材料点加载-卸载-再加载、塑性立方体、切线一致性、温度相关多段解析与插值、初始温度和温度加载立方体及错误输入 |
| `*CYCLIC HARDENING` | 无选项；支持常值行或温度相关行（同一材料不可混用） | 常值行：屈服应力,等效塑性应变；温度相关行：屈服应力,等效塑性应变,温度，可多行，每个温度段首点应变为 0、段内应变严格递增且不软化、温度严格递增；必须位于同一材料 `*PLASTIC,HARDENING=COMBINED` 之后 | `handle_cyclic_hardening`、`parse_cyclic_data`、`ccx_model_add_cyclic_point`、`ccx_model_add_cyclic_point_temperature` | 混合硬化解析曲线、立方体混合硬化、温度相关循环曲线解析/插值/材料点验证、缺失/重复/非混合硬化/混用/温度乱序/软化错误测试 |
| `*CREEP` | `LAW=NORTON`（默认；`LAW=USER` 等明确拒绝）；支持无温度的一行数据或带温度的多行数据（同一材料不可混用）；必须位于同一材料 `*ELASTIC` 之后 | 无温度行：`A,n[,m]`（省略 `m` 按 0）；带温度行：`A,n,m,温度`，每个温度点一行，温度严格递增；要求每点 `A>0`、`n>0`、`m>=0`；参数按温度线性插值并在区间外取端点值 | `handle_creep`、`parse_creep_data`、`ccx_model_set_creep`、`ccx_model_add_creep_point`、`ccx_material_creep_properties` | 蠕变解析与默认值、温度相关多段解析/插值/端点、LAW=USER/无弹性/与塑性或超弹性组合/混用/温度乱序/非正系数/缺数据错误测试；常应力材料点解析与单轴立方体解析测试 |
| `*HYPERELASTIC` | `NEO HOOKE`、`MOONEY-RIVLIN`、`YEOH`、`ARRUDA-BOYCE`、`OGDEN,N=1..3`、`POLYNOMIAL,N=1..3`、`REDUCED POLYNOMIAL,N=1..3`（可省略模型时按一阶 POLYNOMIAL）；高阶 N=3 可按手册分两行给数据；只支持无温度依赖数据 | NEO HOOKE：C10,D1；MOONEY-RIVLIN：C10,C01,D1；YEOH：C10,C20,C30,D1,D2,D3；ARRUDA-BOYCE：μ,λm,D；OGDEN：μ1,α1[,μ2,α2[,μ3,α3]],D1[,D2[,D3]]；POLYNOMIAL N=2：C10,C01,C20,C11,C02,D1,D2；N=3 追加 C30,C21,C12,C03,D3；REDUCED POLYNOMIAL N=2：C10,C20,D1,D2；N=3：C10,C20,C30,D1,D2,D3；N>3 明确拒绝 | `handle_hyperelastic`、`parse_hyperelastic_data`、`ccx_model_set_hyperelastic`、`ccx_model_set_hyperelastic_ogden`、`ccx_model_set_hyperelastic_polynomial` | Neo-Hooke/Mooney-Rivlin/Yeoh/Arruda-Boyce/Ogden/高阶多项式材料点、小载荷和解析测试、等价模型、立方体与错误输入 |
| `*AMPLITUDE` | `NAME`、`TIME=STEP TIME/TOTAL TIME` | 多行时间,比例数据对，时间严格递增 | `handle_amplitude`、`parse_amplitude_data`、`ccx_model_add_amplitude_point` | 循环加载立方体、振幅插值、线性静力拒绝与错误输入 |
| `*DENSITY` | 无选项 | 正的常密度值 | `handle_density`、`parse_density_data` | C3D8 重力、梁/壳重力 |
| `*EXPANSION` | `TYPE=ISO/ISOTROPIC`、`ZERO` | 常值单行：热膨胀系数；温度相关多行：热膨胀系数,温度（温度严格递增，不能与常值行混用，数据点 ZERO 一致） | `handle_expansion`、`parse_expansion_data`、`ccx_model_set_expansion`、`ccx_model_add_expansion_point` | 实体温度测试；阶段16 温度相关解析/插值/错误测试和官方 `beamt4` |
| `*SOLID SECTION` | `ELSET`、`MATERIAL`、`OFFSET=0` | 桁架面积或平面二维厚度；轴对称单元（含 `CAX4R`/`CAX8R`）厚度行可省略（省略按 1 占位，存在时必须为正且计算中忽略，超过一行报错）；三维实体无数据行 | `handle_solid_section`、`parse_section_data`、块结束校验 | 单杆、全部实体、官方 planestrain、官方 `axial`、阶段13轴对称截面测试、阶段19 `CAX4R`/`CAX8R` 厚度行正反例测试 |
| `*BEAM SECTION` | `ELSET`、`MATERIAL`、`SECTION=RECT/CIRC/PIPE/BOX`；`NODAL THICKNESS` 明确拒绝 | RECT/CIRC 一到两个尺寸；PIPE 外半径和壁厚；BOX 六参数 a,b,t1,t2,t3,t4；可选局部 1 方向行 | `handle_beam_section`、`parse_beam_section_data`、`ccx_model_add_beam_section`、`ccx_beam_section_properties` | B31/B32/B31R/B32R、官方 b31、PIPE/BOX 解析、错误截面及阶段21梁节点厚度拒绝测试 |
| `*SHELL SECTION` | `ELSET`、`MATERIAL`、`OFFSET=0`、`NODAL THICKNESS`（无值布尔选项） | 一个正的名义厚度；使用 `NODAL THICKNESS` 时名义厚度仍须给出但不作为实际厚度，截面内每个壳单元全部节点必须已由 `*NODAL THICKNESS` 给出厚度，否则明确报错；非零 `OFFSET` 仍拒绝 | `handle_shell_section`、`parse_shell_section_data`、`ccx_model_add_shell_section_nodal`、`ccx_shell_geometry_init_nodal` | S4 拉伸、压力和弯曲；阶段21解析字段/标志、等厚等价、变厚度刚度和载荷测试、官方 `shell1lin` |
| `*NODAL THICKNESS` | 无选项；必须位于 `*STEP` 前 | 节点号或节点集名,厚度；可多行并展开节点集；厚度必须为正的有限数；只支持壳单厚度形式，多于一个厚度值按未支持梁节点厚度格式报错；重复节点、未知节点/集合、空数据、步内出现和未知选项报错 | `handle_nodal_thickness`、`parse_nodal_thickness_data`、`ccx_model_set_nodal_thickness`、`ccx_model_validate_nodal_thickness_sections` | 阶段21正例（节点、节点集、多行）和错误边界测试、官方 `shell1lin` |
| `*SPRING` | `ELSET` | SPRING1/2 的方向行（整数）和线性刚度行 | `handle_spring`、`parse_spring_data` | SPRINGA/SPRING1/SPRING2 算例 |
| `*DASHPOT` | `ELSET` | DASHPOTA 的系数行；DASHPOT1/2 的方向行和系数行 | `handle_dashpot`、`parse_dashpot_data` | 阻尼器静态零刚度算例、阶段8 DASHPOT1 动力阻尼测试 |
| `*EQUATION` | 无选项 | 第一行为项数，后续为 节点,自由度,系数 三元组；非线性静力支持齐次方程消元 | `handle_equation`、`parse_equation_data`、`src/analysis.c`、`src/nlgeom.c` 的依赖自由度消元 | 线性方程约束、非线性多点约束平衡和错误输入 |
| `*SURFACE` | `NAME`、`TYPE=ELEMENT/NODE` | 单元面为“单元或集合,面标签 `S1..Sn`”；节点面为节点号或节点集合名 | `handle_surface`、`parse_surface_data`、`ccx_model_add_surface_face` | 耦合算例、阶段7接触/绑定输入与错误测试 |
| `*CONTACT PAIR` | `INTERACTION`、`TYPE=NODE TO SURFACE`（可省略，默认 NODE TO SURFACE） | 从面,主面 | `handle_contact_pair`、`parse_contact_pair_data`、`ccx_model_add_contact_pair` | 阶段7接触双立方体与错误输入测试 |
| `*SURFACE INTERACTION` | `NAME` | 无 | `handle_surface_interaction`、`ccx_model_add_interaction` | 阶段7接触输入解析和错误测试 |
| `*SURFACE BEHAVIOR` | `PRESSURE-OVERCLOSURE=LINEAR/HARD/EXPONENTIAL/TIED` | LINEAR：一个正法向罚刚度；HARD：无数据行，默认 50E；EXPONENTIAL：正的 c0,p0；TIED：无数据行，接触对按绑定罚函数约束，拒绝与 `*FRICTION`/`*CLEARANCE` 组合 | `handle_surface_behavior`、`parse_surface_behavior_data`、`ccx_model_set_surface_behavior_linear/hard/exponential/tied` | 阶段7法向接触、HARD、指数压力-过盈、投影摩擦；阶段15 TIED 解析、数据行与组合错误、双立方体绑定接触测试 |
| `*CLEARANCE` | `MASTER`、`SLAVE`、`VALUE`（无数据行，位于 `*STEP` 前） | 选项内联给出主面、从面和目标初始间隙；接触对必须已定义且每对只能定义一次 | `handle_clearance`、`ccx_model_set_contact_clearance`、`src/contact.c` 逐从节点间隙偏移 | 阶段15 CLEARANCE 解析/字段保存/错误输入及位移控制接触解析测试 |
| `*FRICTION` | 无选项 | 摩擦系数[,切向罚刚度]；切向刚度省略时取法向刚度 | `handle_friction`、`parse_friction_data`、`ccx_model_set_friction` | 阶段7摩擦状态更新和粘着摩擦块测试 |
| `*TIE` | `NAME`、`POSITION TOLERANCE`、`ADJUST=NO/YES` | 从面,主面 | `handle_tie`、`parse_tie_data`、`ccx_model_add_tie` | 阶段7绑定双立方体、容差、ADJUST=YES 初始间隙闭合和错误输入测试 |
| `*COUPLING` | `REF NODE`、`SURFACE`、`CONSTRAINT NAME` | 无 | `handle_coupling` | 线性与非线性运动耦合/方程消元算例 |
| `*KINEMATIC` | 无选项 | 起始自由度[,终止自由度]，仅 1 到 3 | `handle_kinematic`、`parse_kinematic_data` | 线性与非线性运动耦合算例 |
| `*INITIAL CONDITIONS` | `TYPE=TEMPERATURE`、`TYPE=DISPLACEMENT`、`TYPE=VELOCITY` | 温度：节点或节点集名,温度；位移/速度：节点或节点集名,自由度,初值 | `handle_initial_conditions`、`parse_initial_condition_data`、`parse_initial_motion_data` | C3D8 温度输入；阶段8初始位移/速度自由振动和错误输入测试 |
| `*STEP` | `NLGEOM`、`INC` | 无 | `handle_step` | 全部算例；最多两个分析步；`INC` 现限制动态和非线性静力增量数，用于线性静力时忽略但校验正整数，用于模态或屈曲步时明确报错；第二阶段开始时复位 `U/ROT/NT/V/RF/S/E/PEEQ/ENER` 等输出标志 |
| `*STATIC` | `DIRECT` | 可为空；一行最多四个字段：初始增量、总时间、最小增量、最大增量；DIRECT 固定增量不自动调整 | `handle_static`、`parse_static_data` | 全部静力算例；几何非线性增量控制、固定增量与增量历史测试 |
| `*DYNAMIC` | `ALPHA=`、`DIRECT`、`EXPLICIT` | 2 到 4 个字段：初始增量,总时间[,最小增量[,最大增量]] | `handle_dynamic`、`parse_dynamic_data` | 阶段8隐式/显式解析、错误输入、单自由度解析解和官方 dyncube/dyncubeexp |
| `*DAMPING` | `ALPHA=`、`BETA=`；`STRUCTURAL` 明确报错 | 无 | `handle_damping` | 阶段8质量/刚度比例阻尼解析解测试 |
| `*FREQUENCY` | 无选项 | 特征值数量[,频率下界[,频率上界]]，频率单位为 cycles/time；请求数量超过自由方程数时先按自由方程数限制 | `handle_frequency`、`parse_frequency_data` | 桁架解析频率、B31 悬臂模态、官方 beam8f、超大请求数量测试 |
| `*BUCKLE` | 无选项 | 屈曲因子数量[,相对容差] | `handle_buckle`、`parse_buckle_data` | B31 悬臂屈曲、预载屈曲、官方 beam8b |
| `*CLOAD` | 可选 `AMPLITUDE`（静力/非线性静力/动力） | 节点号或节点集名,自由度 1 到 6,集中力或弯矩；静力、动力或屈曲步 | `handle_cload`、`parse_cload_data` | 单杆、梁扭转/弯曲、壳拉伸、屈曲参考载荷、材料非线性循环载荷、阶段8斜坡振幅动力载荷 |
| `*DLOAD` | 可选 `AMPLITUDE`（静力/非线性静力/动力；动力步拒绝 CENTRIF） | 实体 `P1..P6`（轴对称单元边压力按 `2*pi*r` 积分）；壳 `P`；梁 `P1/P2`；实体/梁/壳 `GRAV`；实体/桁架/梁/壳 `CENTRIF,ω²,x0,y0,z0,ax,ay,az`（9 字段，ω²>0，轴归一化，要求材料 `*DENSITY`，轴限制：平面平行 z、轴对称平行 y 且轴上点 x=0，同一单元仅一个 CENTRIF）；静力或屈曲步参考载荷；动力步 CENTRIF 明确报错 | `handle_dload`、`parse_dload_data`、`apply_dload_to_element`、`ccx_model_add_centrifugal` | 实体压力/重力、楔形压力、壳压力、梁分布载荷、振幅分布载荷解析、轴对称压力载荷、阶段18 CENTRIF 解析/错误边界、模块合力和整体解析测试、官方 `achtelc` |
| `*TEMPERATURE` | 无选项 | 节点或节点集名,温度 | `handle_temperature`、`parse_temperature_data` | C3D8 温度输入；线性桁架/B31/B32/S4 自由热膨胀；非线性三维实体热膨胀；轴对称自由热膨胀测试 |
| `*EL PRINT` | `ELSET`、`FREQUENCY`（0 到 `INT_MAX`）、`GLOBAL=YES` | 输出分量 `S`、`E`、`PEEQ`、`CENT`；`*EL PRINT,CENT` 输出与官方兼容的 `centrifugal force(element,omega square)` 块（无载荷元素为 0，位于应力块之后）；`*EL FILE` 的 `CENT` 明确报错；模态/屈曲步只接受 `FREQUENCY=0` 空块；动力步支持 `S`、`E`（每个输出时刻由快照位移计算积分点应力/应变，含 ELSET 过滤和单元打印频率），动力 `PEEQ`、`CENT` 明确拒绝 | `handle_el_print`、`parse_el_print_data`、`write_dat_peeq`、`write_dat_centrifugal`、`write_dat_dynamic_file`、`ccx_analysis_evaluate_linear_results` | 官方算例、beam8f、shell2 手工运行、阶段9频率范围、塑性 PEEQ 输出测试、阶段18 `S,CENT` 块与顺序测试、官方 `achtelc`；阶段20单自由度隐式/显式桁架 S/E 解析值、动力 ELSET 过滤及实体/梁/壳快照一致性测试 |
| `*NODE PRINT` | `NSET`、`FREQUENCY`（0 到 `INT_MAX`） | 输出分量 `U`、`ROT`、`NT`、`V`、`RF`；`ROT` 支持线性/非线性静力和动力快照；`NT` 仅支持线性/非线性静力（取初始温度加 `*TEMPERATURE` 覆盖值，支持 NSET 过滤和集合展开），动力步 `NT` 解析拒绝；模态/屈曲步只接受 `FREQUENCY=0` 空块（`V` 仅动力步） | `handle_node_print`、`parse_node_print_data`、`write_dat_rotation_values`、`write_dat_temperature` | 阶段1-3 算例、beam8f、阶段8动力位移/速度输出、阶段9频率范围测试；阶段20 ROT 解析值/动力 ROT、NT 初温/覆盖/NSET 过滤、非线性 NT 和拒绝测试 |
| `*NODE FILE` | `OUTPUT=3D`（可省略）、`FREQUENCY`（0 到 `INT_MAX`） | 输出分量 `U`、`ROT`、`V`、`RF`（`V` 仅动力步）；`NT` 明确报错；模态/屈曲步只支持 `U` 振型输出 | `handle_node_file`、`parse_node_file_data`、`write_frd_rotation_values` | 官方 truss、planestrain、b31、官方 dyncube/dyncubeexp、阶段9频率范围测试；阶段20 ROT 块格式/解析值、动力 ROT 和 `*NODE FILE,NT` 拒绝测试 |
| `*EL FILE` | `OUTPUT=3D`（可省略）、`FREQUENCY`（0 到 `INT_MAX`） | 输出分量 `S`、`E`、`PEEQ`、`NOE`、`ENER`（`ENER` 仅动力步；`PEEQ` 静态输出 FRD 标量块 `-4  PE          1    1` / `-5  PE          1    1    0    0`，线性结果为零；`SDV`、`CENT` 明确报错；动力 `PEEQ` 明确报错，动力支持 `S`/`E`/`ENER`） | `handle_el_file`、`parse_el_file_data`、`write_frd_pe`、`write_frd_dynamic_file` | 官方 truss、planestrain、b31、官方 dyncube/dyncubeexp、阶段9频率范围测试；阶段20塑性/线性立方体 PE 块、动力 S/E 解析值和实体/梁/壳一致性、SDV/动力 PEEQ 拒绝测试 |
| `*END STEP` | 无选项 | 无 | `handle_end_step` | 全部算例 |

## 关键字登记检查

- 表中每个关键字和列出的选项都在 `tests/test_core.c`、`tests/test_solids.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_nlgeom.c`、`tests/test_material.c`、`tests/test_contact.c`、`tests/test_dynamics.c`、`tests/test_beam_section.c`、`tests/test_hyperelastic.c` 或官方算例测试中至少出现一次。
- 测试输入中出现的关键字均在表中登记。
- 未登记的关键字、选项、单元类型、截面类型、输出分量和载荷标签会返回未支持错误。
