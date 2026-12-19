# 阶段1至阶段9及阶段10至阶段67扩展关键字登记表

手册位置统一指 CalculiX 2.22 User's Manual 的 "Input deck format" 章节中同名关键字条目。

| 关键字 | 支持的选项和取值 | 数据行 | 处理位置 | 测试 |
| --- | --- | --- | --- | --- |
| `*HEADING` | 无选项；必须位于 `*STEP` 前 | 标题文本行，至少一行，内容不参与力学计算 | `handle_heading`、`parse_heading_data`、`BLOCK_HEADING` | 官方 `beamt4`；阶段16 `*HEADING` 正反向输入测试 |
| `*NODE` | `NSET` | 节点号[,x[,y[,z]]] | `handle_node`、`parse_node_data` | 单杆、实体、梁壳、官方 b31 |
| `*ELEMENT` | `TYPE=T3D2/CPS3/CPE3/CPS4/CPE4/CPS4R/CPE4R/CPS6/CPE6/CPS8/CPE8/CAX3/CAX4/CAX6/CAX8/CAX4R/CAX8R/C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R/B31/B32/B31R/B32R/S3/S4/S4R/S6/S8/S8R/SPRINGA/SPRING1/SPRING2/DASHPOTA/DASHPOT1/DASHPOT2/MASS`、`ELSET` | 单元号,节点连接，允许逗号续行；MASS 为 单元号,单节点 | `handle_element`、`parse_element_data` | 全部类型测试、官方算例、阶段12减缩积分单元测试、阶段13轴对称单元测试、阶段19轴对称减缩单元测试与官方 `axial`、阶段29 平面应变/轴对称完全积分实体 J2 塑性全部类型正例与错误边界测试、阶段30 平面应力 `CPS3/CPS4/CPS6/CPS8` 正例与错误边界测试、阶段31 二维减缩积分 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R` 正例/沙漏/循环/温度/输出与错误边界测试、阶段33 二维完全积分 `CPE3/CPE4/CPE6/CPE8` 与 `CAX3/CAX4/CAX6/CAX8` 几何非线性正例/解析/错误边界测试、阶段34 平面应力 `CPS3/CPS4/CPS6/CPS8` 几何非线性正例/解析/错误边界与 `CPS4R` 拒绝测试、阶段37 十二种完全积分二维实体 `*STEP,NLGEOM` 超弹性正例/小载荷线弹性等效/大变形规定位移与二维减缩/材料/温度/接触绑定拒绝测试、阶段38 四种二维减缩积分实体 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R` 超弹性正例/等效线弹性与 StVK 一致/模型全表/沙漏/解析/厚壁圆筒/载荷增量/输出与错误边界测试；阶段47 `MASS` 单节点类型表/解析/字段数/未知节点/MASS 集合正反例测试与官方 mass1/mass2/mass3 |
| `*NSET` | `NSET`、`GENERATE` | 普通：节点号列表；GENERATE：起始节点,终止节点[,增量]，要求起始≥1、终止≥起始、增量≥1 | `handle_nset`、`parse_nset_data` | 单杆、实体、梁壳输入；阶段16 GENERATE 正反向测试和官方 `beamt4` |
| `*ELSET` | `ELSET`、`GENERATE` | 普通：单元号列表；GENERATE：起始单元,终止单元[,增量]，要求起始≥1、终止≥起始、增量≥1 | `handle_elset`、`parse_elset_data` | 单杆、梁壳输入；阶段16 GENERATE 正反向测试和官方 `beamt4` |
| `*BOUNDARY` | `AMPLITUDE` | 节点号或节点集名,起始自由度[,终止自由度[,指定位移值]]，自由度 1 到 6；非零值支持线性/非线性静力，动态/模态/屈曲仍只接受零值；阶段56 起 SPRING1/SPRING2 节点的三个平移自由度为活动自由度，允许在弹簧作用方向之外固定/指定非零平移位移（反力为零，如官方 `spring7` 的 `2,2,2,3.`）；完全包含于既有约束且值/振幅相同的重复约束视为幂等接受（官方 `shell1lin` 的冗余约束），部分重叠或值冲突仍报错；阶段65起在未结束的 `*STEADY STATE DYNAMICS` 步内支持实部零相位简谐非零指定位移覆盖：节点/节点集展开、自由度 1..6、同值幂等、重复冲突明确报错；已有全局约束同自由度必须为零且无振幅，未约束自由度补充零值固定约束；模型全局非零约束和稳态步内 `*BOUNDARY,AMPLITUDE` 明确拒绝，覆盖记录独立保存且新 `*STEP` 开始清空，步外/非稳态规则不变 | `handle_boundary`、`parse_boundary_data`、`apply_boundary`、`apply_steady_boundary`、`ccx_analysis_spec_add_steady_boundary_override`、`ccx_analysis_spec_clear_steady_boundaries` | 单杆、实体、梁扭转、壳弯曲、耦合、非线性指定位移与边界振幅测试；阶段65 稳态步指定位移覆盖解析正反例/节点集与自由度范围/零值/冲突/未知节点集合/振幅拒绝/频率存储步与静力步回归测试 |
| `*MATERIAL` | `NAME` | 无 | `handle_material` | 全部算例 |
| `*ELASTIC` | `TYPE=ISO` 或 `ISOTROPIC`；阶段48新增 `TYPE=ANISOTROPIC`（别名 `ANISO`）和 `TYPE=ORTHO`（别名 `ORTHOTROPIC`）；阶段51新增 `TYPE=ENGINEERING CONSTANTS`（别名 `ENGINEERINGCONSTANTS`，9 个工程常数 `E1,E2,E3,nu12,nu13,nu23,G12,G13,G23`，按旧程序 8+1 两行或单行 9 常数及温度列读取，转换为正交各向异性刚度矩阵；要求 E/G>0、泊松比满足柔度矩阵正定、转换矩阵对称正定）；未知 TYPE 明确报错 | ISO：常值单行 `E,nu` 或温度相关多行 `E,nu,温度`（温度严格递增，不能与常值行混用）；ANISOTROPIC：21 个常数按旧程序顺序 `D1111,D1122,D2222,D1133,D2233,D3333,D1112,D2212,D3312,D1212,D1113,D2213,D3313,D1213,D1313,D1123,D2223,D3323,D1223,D1323,D2323`，可单行或多行累计（官方 `aniso` 为 8+8+5），无温度数据时恰为 21 个常数；支持旧程序温度数据格式，每个温度点的常数可单行或多行累计（ORTHO 旧格式 8+1 两行，ANISOTROPIC 8+8+5 三行），在一组常数最后一个数后附温度列形成温度点，可给多个温度点（温度严格递增、不得与无温度行混用、每点矩阵对称正定，插值后矩阵仍校验对称正定）；ORTHO/ORTHOTROPIC：9 个常数 `D1111,D1122,D2222,D1133,D2233,D3333,D1212,D1313,D2323`，无温度时恰为 9 个，同样支持常数列+温度列与多温度点，正应力-剪应力耦合项为零；阶段51的 ENGINEERING CONSTANTS 顺序为 `E1,E2,E3,nu12,nu13,nu23,G12,G13,G23`（旧格式第一行 8 个、第二行 `G23[,温度]`；也可单行 9 个或单行 10 字段含温度），由柔度矩阵求逆等价公式得到与 ORTHO 同布局的刚度矩阵，支持常值/温度数据、多温度点和 `*ORIENTATION`/`*DISTRIBUTION` 方向，E/G 非正、泊松比破坏正定、非数值/非有限、字段不足/多余、温度非递增/混用/类型混用明确报错；ANISOTROPIC/ORTHO/ENGINEERING CONSTANTS 支持全部三维实体 `C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R` 以及阶段54全部二维实体 `CPE3/CPE4/CPE4R/CPE6/CPE8`、`CPS3/CPS4/CPS4R/CPS6/CPS8`、`CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R`（二维材料轴固定整体坐标、不旋转；二维与 `*SOLID SECTION,ORIENTATION`/`*DISTRIBUTION` 方向组合明确拒绝），桁架/梁/壳/连接单元明确报错；`*TEMPERATURE` 温度载荷（非零初始温度允许用于温度相关矩阵求值，同温度无热应变）、`*PLASTIC`、`*CREEP`、`*HYPERELASTIC`/`*HYPERFOAM`、接触/绑定、`NLGEOM` 及材料非线性组合明确拒绝；阶段60起各向异性/正交各向异性/工程常数弹性材料在实体单元线性静力路径接受 `*EXPANSION` 全部类型与 `*TEMPERATURE` 温度载荷（并与各向异性膨胀组合）；材料方向由 `*SOLID SECTION,ORIENTATION=` 引用 | `handle_elastic`、`parse_elastic_data`、`ccx_model_set_elastic`、`ccx_model_add_elastic_point`、`ccx_model_set_elastic_anisotropic`、`ccx_model_set_elastic_orthotropic`、`ccx_model_set_elastic_engineering`、`ccx_model_add_elastic_anisotropic_point`、`ccx_model_add_elastic_orthotropic_point`、`ccx_model_add_elastic_engineering_point`、`model_engineering_matrix`、`input_elastic_type_name`、`ccx_elastic_matrix_validate`、`ccx_material_elastic_matrix_temperature`、`ccx_material_resolve_temperature` | 全部算例；阶段16 温度相关解析/插值/错误测试和官方 `beamt4`；阶段25 非实体单元非线性平均温度解析、B32 权重、温度相关 E 刚度变化测试；阶段48 各向异性/正交各向异性 21/9 常数解析正反例、映射/对称正定/组合拒绝测试、全部三维实体退化刚度/积分点结果、静力/模态/屈曲/预载/隐式显式动力已支持路径与官方 `aniso`；阶段49 温度列/多温度点/旧格式分行/混合/非递增/非正定正反例、矩阵插值与端点截断、温度相关各向异性与方向组合、初始温度矩阵求值及官方 `beampo1/2/3`；阶段51 工程常数解析/柔度求逆矩阵/各向同性退化/方向分布/温度/错误边界与全实体/静力/模态/屈曲/动力测试；阶段54 二维各向异性/正交/工程常数解析接受与温度数据点/非正定非有限/方向分布组合拒绝、二维平面应变/平面应力缩聚/轴对称矩阵与面外应变、全部 16 种二维实体刚度/积分点结果/静力/沙漏/质量重力离心/模态/预载/屈曲/隐式显式动力及二维方向/材料/接触/温度/NLGEOM 组合拒绝测试 |
| `*PLASTIC` | `HARDENING=ISOTROPIC`（默认）、`KINEMATIC`、`COMBINED`；`USER`/`JOHNSON COOK` 明确拒绝；支持常值行或温度相关行（同一材料不可混用） | 常值行：屈服应力,等效塑性应变；温度相关行：屈服应力,等效塑性应变,温度，可多行，每个温度段首点应变为 0、段内应变严格递增且不软化、温度严格递增，段内应变点可与其他温度段不同；`KINEMATIC` 时作为随动硬化曲线，`COMBINED` 时作为随动曲线并由 `*CYCLIC HARDENING` 提供各向同性曲线；阶段29起允许用于平面应变 `CPE3/CPE4/CPE6/CPE8` 和轴对称 `CAX3/CAX4/CAX6/CAX8` 完全积分实体，阶段30起进一步允许用于平面应力 `CPS3/CPS4/CPS6/CPS8` 完全积分实体，阶段31起扩展到二维减缩积分实体 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`（单点/2x2 减缩积分、单点沙漏内力/切线、CAX8R 无沙漏项）的小应变 J2 塑性；二维 `*CREEP` 与 `*PLASTIC` 组合仍明确报错，二维 `*STEP,NLGEOM` 与 `*PLASTIC` 组合仍明确拒绝（阶段33）；阶段37开放完全积分二维超弹性后，二维超弹性与塑性材料共存/组合仍明确拒绝 | `handle_plastic`、`parse_plastic_data`、`ccx_model_add_plastic_point`、`ccx_model_add_plastic_point_temperature`、`ccx_model_set_plastic_hardening`；`src/analysis/nlgeom_solid.c` 的 `nl_solid_2d_material_supported`/`nl_solid_internal`；`src/materials/material_plane_stress.c` 的 `ccx_material_plane_stress_update` | J2 硬化曲线、各向同性/随动/混合材料点加载-卸载-再加载、塑性立方体、切线一致性、温度相关多段解析与插值、初始温度和温度加载立方体及错误输入；阶段29 平面应变/轴对称全部完全积分类型正例、二维条带循环加载、轴对称单轴拉伸/压缩、温度 ramp 与二维错误边界测试；阶段30 平面应力全部完全积分类型各向同性/随动/混合正例、材料点等双轴/多轴/循环/初温、CPS4/CPS8 整体循环与输出、自由热膨胀/温度 ramp 和错误边界测试；阶段31 二维减缩积分 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R` 各向同性/随动/混合正例、积分点数量与材料点一致性、沙漏核验、CPS4R/CPE4R 循环与输出、CAX4R/CAX8R 单轴/环向/厚壁圆筒塑性、初温/温度 ramp 重放及二维减缩错误边界测试 |
| `*CYCLIC HARDENING` | 无选项；支持常值行或温度相关行（同一材料不可混用） | 常值行：屈服应力,等效塑性应变；温度相关行：屈服应力,等效塑性应变,温度，可多行，每个温度段首点应变为 0、段内应变严格递增且不软化、温度严格递增；必须位于同一材料 `*PLASTIC,HARDENING=COMBINED` 之后 | `handle_cyclic_hardening`、`parse_cyclic_data`、`ccx_model_add_cyclic_point`、`ccx_model_add_cyclic_point_temperature` | 混合硬化解析曲线、立方体混合硬化、温度相关循环曲线解析/插值/材料点验证、缺失/重复/非混合硬化/混用/温度乱序/软化错误测试；阶段29 平面应变与三维同构循环路径的随动/混合硬化对比测试；阶段30 平面应力随动/混合反向循环与三维同构更新对比及等双轴/多轴材料点测试；阶段31 二维减缩积分 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R` 混合/随动正例与 CPE4R 循环回归测试 |
| `*CREEP` | `LAW=NORTON`（默认；`LAW=USER` 等明确拒绝）；支持无温度的一行数据或带温度的多行数据（同一材料不可混用）；必须位于同一材料 `*ELASTIC` 之后；阶段14起用于三维实体，阶段32起在全部二维实体（`CPE*`/`CPS*`/`CAX*`，含减缩积分）的小应变材料非线性静力中按积分点温度解析并求值；二维 `*STEP,NLGEOM`、二维超弹性与蠕变组合/共存、二维接触/绑定仍明确拒绝（阶段37/38独立开放全部二维实体超弹性，但不与蠕变组合） | 无温度行：`A,n[,m]`（省略 `m` 按 0）；带温度行：`A,n,m,温度`，每个温度点一行，温度严格递增；要求每点 `A>0`、`n>0`、`m>=0`；参数按温度线性插值并在区间外取端点值 | `handle_creep`、`parse_creep_data`、`ccx_model_set_creep`、`ccx_model_add_creep_point`、`ccx_material_creep_properties` | 蠕变解析与默认值、温度相关多段解析/插值/端点、LAW=USER/无弹性/与塑性或超弹性组合/混用/温度乱序/非正系数/缺数据错误测试；常应力材料点解析与单轴立方体解析测试；阶段32 全部 16 种二维实体常轴力/固定横向/位移控制/温度相关/初温与温度 ramp/减缩沙漏/厚壁圆筒/材料点与切线/时间增量/输出和错误边界测试 |
| `*HYPERELASTIC` | `NEO HOOKE`、`MOONEY-RIVLIN`、`YEOH`、`ARRUDA-BOYCE`、`OGDEN,N=1..3`、`POLYNOMIAL,N=1..3`、`REDUCED POLYNOMIAL,N=1..3`（可省略模型时按一阶 POLYNOMIAL）；高阶 N=3 可按手册分两行给数据；只支持无温度依赖数据；阶段37起完全积分二维实体 `CPE3/CPE4/CPE6/CPE8`、`CPS3/CPS4/CPS6/CPS8`、`CAX3/CAX4/CAX6/CAX8` 的 `*STEP,NLGEOM` 支持全部现有模型，阶段38起进一步支持二维减缩积分实体 `CPS4R`/`CPE4R`/`CAX4R`/`CAX8R`（单点单元参考构型沙漏内力/切线、CAX4R 环向项、CAX8R 2x2 无沙漏、超弹性沙漏剪切模量取各模型初始剪切模量）；温度、与 `*PLASTIC`/`*CREEP` 材料共存及接触/绑定组合仍明确拒绝 | NEO HOOKE：C10,D1；MOONEY-RIVLIN：C10,C01,D1；YEOH：C10,C20,C30,D1,D2,D3；ARRUDA-BOYCE：μ,λm,D；OGDEN：μ1,α1[,μ2,α2[,μ3,α3]],D1[,D2[,D3]]；POLYNOMIAL N=2：C10,C01,C20,C11,C02,D1,D2；N=3 追加 C30,C21,C12,C03,D3；REDUCED POLYNOMIAL N=2：C10,C20,D1,D2；N=3：C10,C20,C30,D1,D2,D3；N>3 明确拒绝 | `handle_hyperelastic`、`parse_hyperelastic_data`、`ccx_model_set_hyperelastic`、`ccx_model_set_hyperelastic_ogden`、`ccx_model_set_hyperelastic_polynomial` | Neo-Hooke/Mooney-Rivlin/Yeoh/Arruda-Boyce/Ogden/高阶多项式材料点、小载荷和解析测试、等价模型、立方体与错误输入；阶段37 完全积分二维实体全部模型/N=1..3 小应变等效、与 C3D8 同构一致、平面应变/平面应力/轴对称解析、平面应力 `λz`/`σzz≈0`、12 类型大变形、切线能量、刚体转动客观性、死载荷/增量/输出与错误边界测试；阶段38 四种二维减缩积分实体全部13组模型小应变等效、与完全积分均匀场一致、沙漏/K_hg 一致与切线中心差分、CPE4R/CPS4R/CAX4R/CAX8R 解析与厚壁圆筒、死载荷/增量/输出及错误边界测试 |
| `*HYPERFOAM` | `N=1/2/3`（缺省 N=1，N 非整数、0、4 等明确报错；未知选项和重复 N 报错）；必须位于 `*STEP` 前且在同一材料属性块内；不能与 `*HYPERELASTIC`/`*ELASTIC`/`*PLASTIC`/`*CREEP` 组合或重复定义；只支持无温度依赖数据；阶段45起三维实体与全部二维实体（`CPE*`/`CPS*`/`CAX*`，含减缩积分）的 `*STEP,NLGEOM` 均通过既有超弹性模型分派支持；仍需 `*STEP,NLGEOM`，非实体单元、温度、接触/绑定组合和不可压缩（ν=0.5）等明确报错 | N=1：`μ1,α1,ν1`；N=2：`μ1,α1,μ2,α2,ν1,ν2`；N=3 按旧程序分两行：第一行 `μ1,α1,μ2,α2,μ3,α3,ν1,ν2`，第二行 `ν3`；额外字段（温度列）和字段不足明确报错；要求 μ、α、ν 有限、α_i≠0、ν_i∈(-1,0.5)、初始剪切模量 Σμ_i>0、初始体积模量 Σ2μ_i(1/3+β_i)>0，β_i=ν_i/(1-2ν_i)；未使用的高阶项清零 | `handle_hyperfoam`、`parse_hyperfoam_data`、`ccx_model_set_hyperfoam`、`src/materials/hyperelastic.c` 的泡沫超弹性能量/应力实现、`src/materials/material_nl.c` 的模型参数分派、`src/elements/solid_geometry.c` 的沙漏剪切模量回退 | 阶段45：N 缺省/1/2/3 正例和参数保存，N=3 两行数据，字段不足/多余、温度列、N 非法、未知/重复选项、重复定义、与 *ELASTIC/*HYPERELASTIC/*PLASTIC/*CREEP 组合、步内/无 *MATERIAL、α=0、ν 越界、初始剪切/体积模量非正、非有限数等错误；N=1..3 材料点能量-应力中心差分、初始剪切/体积模量、手册公式对角解析、转动客观性、切线对称/中心差分、压缩大变形；C3D8/C3D8R/C3D20R 单轴拉伸/压缩、压力/重力/离心/振幅/`*STATIC,DIRECT`/`*STEP,INC`/回退收敛、DAT/FRD/STA/CVG 输出；二维完全/减缩全部类型与既有模型表、官方 `beamhf` 位移/单元平均应力比较 |
| `*AMPLITUDE` | `NAME`、`TIME=STEP TIME/TOTAL TIME`；阶段57起保存时间类型并按分析步时间/总时间求值 | 多行时间,比例数据对，时间严格递增 | `handle_amplitude`、`parse_amplitude_data`、`ccx_model_add_amplitude_point`、`ccx_model_amplitude_value_time` | 循环加载立方体、振幅插值、线性静力拒绝与错误输入；阶段33/34 二维几何非线性压力振幅与增量转折测试；阶段57 模态动力 STEP TIME/TOTAL TIME 等价与简谐/斜坡振幅测试 |
| `*DENSITY` | 无选项 | 正的常密度值 | `handle_density`、`parse_density_data` | C3D8 重力、梁/壳重力 |
| `*EXPANSION` | `TYPE=ISO`（别名 `ISOTROPIC`，默认）、`ORTHO`（别名 `ORTHOTROPIC`）、`ANISO`（别名 `ANISOTROPIC`）与 `ZERO`；未知 TYPE 明确报错 | 阶段60扩展：ISO 常值 1 字段、温度点 2 字段；ORTHO 常值 3 字段 `(αxx,αyy,αzz)`、温度点 4 字段；ANISO 常值 6 字段 `(αxx,αyy,αzz,αxy,αxz,αyz)`、温度点 7 字段；后三个剪系数为工程剪应变热膨胀系数，热应变向量直接为 `alpha_vec * ΔT`；温度严格递增、常值行与温度行不可混用、类型不可混用、数据点 ZERO 一致、空数据/字段数不符/非有限数/缺少 *MATERIAL/位于 *STEP 后/重复定义明确报错；ORTHO/ANISO 膨胀与 `*ELASTIC` 各类型在全部三维实体和全部二维实体线性静力路径接受（含 `*TEMPERATURE`、初始温度、ZERO、温度相关数据点），二维实体 ANISO 支持 αxx/αyy/αzz/αxy，αxz/αyz 非零明确报错；ORTHO/ANISO 膨胀与 `*PLASTIC`/`*CYCLIC HARDENING`/`*CREEP`/`*HYPERELASTIC`/`*HYPERFOAM`、接触/绑定、`*STEP,NLGEOM` 或任何非线性静力组合明确拒绝；非实体单元的 ORTHO/ANISO 膨胀及非实体单元非各向同性弹性既有拒绝保持；`TYPE=ISO` 与各向同性弹性既有行为不变 | `handle_expansion`、`parse_expansion_data`、`ccx_model_set_expansion`、`ccx_model_add_expansion_point`、`ccx_model_set_expansion_vector`、`ccx_model_add_expansion_point_vector`、`ccx_material_expansion_coefficients`、`ccx_material_expansion_coefficient`、`ccx_elastic_thermal_strain`、`ccx_elastic_thermal_strain_temperature`、`ccx_elastic_thermal_strain_rotate`、`solid_point_thermal_strain` | 实体温度测试；阶段16 温度相关解析/插值/错误测试和官方 `beamt4`；阶段25 非实体单元平均温度 secant 等效膨胀系数和热应变测试；阶段60 ISO/ORTHO/ANISO 解析正反例、温度点/ZERO/错误边界、材料级向量插值/secant/旋转/组合拒绝以及全部三维和二维实体自由/约束热膨胀、方向旋转、温度相关、DAT/FRD 和非线性拒绝测试 |
| `*SOLID SECTION` | `ELSET`、`MATERIAL`、`OFFSET=0`；阶段49新增 `ORIENTATION=方向名`（仅三维实体，方向必须已由 `*ORIENTATION` 定义或由分布方向引用定义；阶段53圆柱方向同样仅用于三维实体；未定义/非三维实体/二维/轴对称/桁架明确报错；梁壳截面不接受该选项）；阶段50起引用的单元集可稍后通过 `*ELSET` 定义，延迟到输入结束时解析（仅支持无需数据行的三维实体截面） | 桁架面积或平面二维厚度；轴对称单元（含 `CAX4R`/`CAX8R`）厚度行可省略（省略按 1 占位，存在时必须为正且计算中忽略，超过一行报错）；三维实体无数据行；`ORIENTATION` 仅保存材料方向索引，各向同性材料施加方向不改变结果；前向引用的单元集必须最终存在且非空、成员必须全部为三维实体单元；阶段54二维实体各向异性材料仍不接受 `ORIENTATION`（明确报错，材料轴固定整体坐标） | `handle_solid_section`、`parse_section_data`、`append_pending_section`、`resolve_pending_sections`、`ccx_model_add_section_oriented` | 阶段49 方向引用正反例/多方向/非三维实体拒绝/各向同性不变与官方 `beampo2/3`；阶段50 官方 `beampo4/5` 前向 ELSET 截面与分布方向引用；阶段53 圆柱方向三维实体引用与二维/桁架拒绝 | 单杆、全部实体、官方 planestrain、官方 `axial`、阶段13轴对称截面测试、阶段19 `CAX4R`/`CAX8R` 厚度行正反例测试、阶段29 平面应变厚度和轴对称无厚度行二维 J2 塑性测试、阶段30 平面应力 CPS4 厚度和二维 J2 塑性测试、阶段34 平面应力几何非线性 CPS4 参考构型厚度积分测试、阶段37 二维完全积分超弹性平面厚度/轴对称无厚度行及参考构型积分测试 |
| `*ORIENTATION` | `NAME=方向名`（必填，重复名称/过长/缺少报错）、`SYSTEM=RECTANGULAR`（默认）或阶段53新增 `SYSTEM=CYLINDRICAL`（未知 SYSTEM 报错），未知选项报错；必须位于 `*STEP` 前 | 矩形：第一行六个数（前三个为局部 1 轴方向向量，后三个为确定局部 1-2 平面的向量，正交化后为局部 2 轴，局部 3 轴=e1×e2，右手正交基），也可为单个 `*DISTRIBUTION` 分布名称（阶段50；非数值单字段，按分布默认/单元集覆盖方向选择）；可选第二行 `轴(1-3),角度(度)` 绕局部轴旋转（仅矩形，分布引用同样允许并作用于选中方向）；非有限数、零向量、两向量平行、退化、字段数不符、单数值字段、分布引用多字段、未知分布、多行数据均明确报错。圆柱（阶段53）：第一行仍为六个数，前三个为圆柱轴线上第一点、后三个为轴线上第二点（轴方向由第二点减第一点归一化，长度须大于 `1e-12`）；局部 1/2/3 轴为逐积分点的径向/环向/轴向；圆柱方向不支持额外旋转（第二行明确报错），也不支持 `*DISTRIBUTION` 分布名称引用（明确报错）；支持多个矩形/圆柱方向定义并按名称引用 | `handle_orientation`、`parse_orientation_data`、`ccx_model_add_orientation`、`orientation_build_cylindrical`、`ccx_model_add_orientation_distribution`、`ccx_model_find_orientation`、`ccx_model_orientation_axes_for_element`、`ccx_model_orientation_definition_for_element`、`ccx_solid_orientation_axes_at`、`ccx_elastic_matrix_rotate` | 阶段49 解析正反例、旋转行、方向余弦构造、各向异性 90 度性质交换/反向旋转还原/各向同性不变、实体单元与线性静力/模态/预载/动力/官方 `beampo2/3`；阶段50 分布引用解析/旋转/多分布、逐单元覆盖选择与官方 `beampo4/5/6`；阶段53 圆柱轴点/轴向解析、轴退化/额外旋转/分布引用拒绝、轴上/近轴回退、逐积分点旋转及实体/模态/屈曲/动力测试 |
| `*DISTRIBUTION` | `NAME=分布名`（必填，缺 NAME/重复名/过长报错）；只支持 NAME 选项，`LOCATION`、`TABLE` 等未知选项明确报错；必须位于 `*STEP` 前 | 首行默认方向行：无单元集前缀（空首字段或仅六个字段）给六个方向数；后续行 `ELSET,六个方向数` 为指定单元集覆盖方向；每行方向按矩形方向规则正交化并拒绝非有限/退化/平行轴；默认行必须首行且唯一，缺失/重复默认行、重复覆盖单元集、字段数错误、未知/空单元集均明确报错；单元集可在分布之后定义并在输入结束时校验；替代方向按覆盖行顺序后出现者优先，未覆盖单元用默认方向；阶段53起圆柱坐标系方向引用分布名称明确报错 | `handle_distribution`、`parse_distribution_data`、`ccx_model_add_distribution`、`ccx_model_add_distribution_default`、`ccx_model_add_distribution_override`、`ccx_model_validate_distributions` | 阶段50 `test_distribution_parser` 正反例、逐单元方向查询与官方 `beampo4/5`；阶段53 圆柱方向+分布拒绝 |
| `*BEAM SECTION` | `ELSET`、`MATERIAL`、`SECTION=RECT/CIRC/PIPE/BOX`、`OFFSET1=value`、`OFFSET2=value`（RECT/CIRC/PIPE/BOX 均支持非零偏移）；`NODAL THICKNESS`、`OFFSET` 明确拒绝 | RECT/CIRC 一到两个尺寸；PIPE 外半径和壁厚；BOX 六参数 a,b,t1,t2,t3,t4；可选局部 1 方向行；`OFFSET1/OFFSET2` 为局部 1/2 方向截面尺寸分数（默认 0，任意有限数，重心 `r_c=(0,-OFFSET1*d1,-OFFSET2*d2)`；RECT/CIRC 用 `d1,d2`，PIPE 用外径 `d1=d2=2R`，BOX 用外尺寸 `d1=a,d2=b`），非数值/非有限/未知选项明确报错，零偏移保持支持；接触/绑定与梁偏移组合仍拒绝 | `handle_beam_section`、`parse_beam_section_data`、`ccx_model_add_beam_section_offset`、`ccx_beam_section_properties`、`ccx_beam_distributed_load_section`、`beam_centroid_offset` | B31/B32/B31R/B32R、官方 b31、PIPE/BOX 解析、错误截面、阶段21梁节点厚度拒绝、阶段24 RECT/CIRC 偏移与阶段36 PIPE/BOX 非零偏移保存/非有限/未知选项/接触绑定组合、全梁类型 `K/M/K_geo` 变换等价与载荷/质量/结果测试、PIPE/BOX 偏心轴载/温度/重力/离心/模态/屈曲/动力整体测试 |
| `*SHELL SECTION` | `ELSET`、`MATERIAL`、`OFFSET=value`（任意有限数值，默认 0）、`NODAL THICKNESS`（无值布尔选项） | 一个正的名义厚度；`OFFSET` 为壳中面相对参考面的有符号厚度分数（正号沿壳局部正法向，偏移距离 `e=offset*thickness`；变厚度壳在积分点 `e(ξ)=offset*t(ξ)`），阶段36起非零 `OFFSET` 可与 `NODAL THICKNESS` 组合用于线性/模态/屈曲/动力路径；使用 `NODAL THICKNESS` 时名义厚度仍须给出但不作为实际厚度，截面内每个壳单元全部节点必须已由 `*NODAL THICKNESS` 给出厚度，否则明确报错；非数值/非有限 `OFFSET`、未知选项明确报错，几何/材料/接触非线性与偏移组合及接触/绑定与偏移/节点厚度组合仍明确拒绝 | `handle_shell_section`、`parse_shell_section_data`、`ccx_model_add_shell_section_nodal_offset`、`ccx_shell_geometry_init_offset`、`ccx_shell_geometry_init_nodal_offset`、`shell_strain_matrices`、`ccx_shell_stiffness`、`ccx_shell_mass`、`ccx_shell_integration_results` | S4 拉伸、压力和弯曲；阶段21解析字段/标志、等厚等价、变厚度刚度和载荷测试、官方 `shell1lin`；阶段23正/负/零偏移保存、错误边界、全壳类型变换等价性、偏心弯曲/自由热膨胀/载荷平衡/模态/屈曲/动力测试；阶段36 OFFSET+节点厚度组合解析/均匀等厚退化/变厚度 `de/dx` 解析能量与结果/质量/载荷/整体平衡与模态/屈曲/动力一致性测试；阶段24梁 `OFFSET1/OFFSET2` 正/负/零保存、错误边界与变换/整体测试 |
| `*NODAL THICKNESS` | 无选项；必须位于 `*STEP` 前 | 节点号或节点集名,厚度；可多行并展开节点集；厚度必须为正的有限数；只支持壳单厚度形式，多于一个厚度值按未支持梁节点厚度格式报错；重复节点、未知节点/集合、空数据、步内出现和未知选项报错 | `handle_nodal_thickness`、`parse_nodal_thickness_data`、`ccx_model_set_nodal_thickness`、`ccx_model_validate_nodal_thickness_sections` | 阶段21正例（节点、节点集、多行）和错误边界测试、官方 `shell1lin` |
| `*SPRING` | `ELSET`、可选无值选项 `NONLINEAR` | 线性：SPRING1/2 的整数自由度行和单字段线性刚度行（旧行为不变；阶段56 起 SPRING1/2 节点三个平移自由度均激活、保留指定自由度，支持全固定零自由方程静力）；`NONLINEAR`：SPRING1/2 仍先给整数自由度行，后续曲线数据行为两列 `力,位移` 常值曲线（阶段55规则保持）或三列 `力,位移,温度` 温度相关曲线（阶段62新增）：两列至少 2 点、力/位移有限、位移严格递增、力可负可非单调；三列至少 2 个温度组、每组至少 2 点、组内位移严格递增、组间温度连续且严格递增、力/位移/温度有限；同一块内禁止混用两列和三列，缺少/多余字段、非数值、空数据明确报错；SPRINGA 无自由度行直接给曲线点；不允许同时给线性刚度、未知选项、`NONLINEAR=值`、重复定义、混合弹簧类型或非弹簧 ELSET | `handle_spring`、`parse_spring_data`、`spring_group_append_point`、`finish_spring_block`、`spring_parser_reset`、`ccx_model_set_spring_nonlinear`、`ccx_model_set_spring_nonlinear_temperature`、`ccx_model_spring_curve_eval_temperature` | 阶段55解析正反例、SPRINGA/1/2 非线性静力解析、官方 `spring2`；阶段62温度相关三列曲线解析/模型保存/校验/求值正反例、温度组插值/软化负切线、默认/初始/两节点平均温度非线性静力求解、*TEMPERATURE ramp/DIRECT/自动增量/振幅、混用与组合拒绝测试 |
| `*DASHPOT` | `ELSET`（唯一支持选项，未知选项/缺 ELSET/步内位置明确报错）；阶段63起支持常值与频率相关阻尼表 | DASHPOTA 的系数行；DASHPOT1/2 先给整数自由度行（1 到 6）再给系数行。常值：单行 1 字段正有限系数（DASHPOTA/1/2 保持既有行为，静力零刚度、动力阻尼）；频率表：多行 2 字段 `系数,频率`（单位 cycles/time），至少 2 点、频率非负有限且严格递增（重复/递减报错）、系数非负有限，表内分段线性插值、低于首点取首系数、高于末点取末系数；同一块禁止混用 1/2 字段、不允许 3 字段（第三列温度明确报不支持）或 4 字段，空数据、非数值/非有限、重复定义、不存在/空 ELSET、非阻尼器 ELSET 明确报错且失败不修改模型/单元。频率表仅允许用于 `*FREQUENCY,STORAGE=YES` 之后的 `*STEADY STATE DYNAMICS`，与 `*DYNAMIC`/`*MODAL DYNAMIC`/静力/仅频率/屈曲组合在输入最终校验与分析入口明确拒绝；前导频率步特征值忽略阻尼器且不误用表 | `handle_dashpot`、`parse_dashpot_data`、`finish_dashpot_block`、`dashpot_parser_reset`、`ccx_model_set_dashpot`、`ccx_model_set_dashpot_table`、`ccx_model_validate_dashpot_tables`、`ccx_model_dashpot_coefficient_at`、`ccx_model_element_dashpot_coefficient`、`ccx_connection_damping_coefficient` | 阻尼器静态零刚度算例、阶段8 DASHPOT1 动力阻尼测试；阶段63 `test_core_dashpot` 常值兼容/表正例（DASHPOTA/1/2）/模型求值/错误边界/非稳态拒绝、`test_dynamics_steady_dashpot` 单自由度常值/频率表/共振有限响应/阻尼优先级/多自由度与 EQUATION 投影/多用例输出和奇异测试，官方 `dashpot2`/`dashpot3` 自动比较 |
| `*MASS` | `ELSET`（唯一支持选项，未知选项/温度等明确报错）；必须位于 `*STEP` 前 | 一行且仅一个正有限质量值；ELSET 必须已定义且非空、全部成员为 `MASS` 点质量单元；空数据、非数值、0/负/非有限、多字段/多行、未知 ELSET、重复赋值、非 MASS 集合、步内出现和未知选项明确报错；未定义 *MASS 的 MASS 单元在解析末明确报错；MASS 不需要材料/截面/密度，*SOLID SECTION 等误用明确拒绝 | `handle_mass`、`parse_mass_data`、`BLOCK_MASS`、`ccx_model_set_mass`、`src/elements/mass.c` | 阶段47 `test_mass_parser` 正反例、`test_mass_static_overall` 重力/离心/MPC、`test_eigen`/`test_dynamics` 点质量解析与官方 mass1/mass2/mass3 |
| `*EQUATION` | 无选项 | 第一行为项数，后续为 节点,自由度,系数 三元组；非线性静力支持齐次方程消元 | `handle_equation`、`parse_equation_data`、`src/analysis.c`、`src/nlgeom.c` 的依赖自由度消元 | 线性方程约束、非线性多点约束平衡和错误输入；阶段33 二维 CPE4 齐次多点约束与非零指定位移组合拒绝测试 |
| `*RIGID BODY` | `NSET=节点集名` 或 `ELSET=单元集名`（二选一，必须且只能给出一个）、`REF NODE=节点号`、`ROT NODE=节点号`，三项必填；未知选项明确报错；无数据行；必须位于 `*STEP` 前 | 无数据行；`NSET` 展开节点集并跳过集合内 REF/ROT；`ELSET` 允许三维实体、BEAM（B31/B32/B31R/B32R）和 SHELL（S3/S4/S4R/S6/S8/S8R）单元及混合集合，展开全部节点按索引去重并跳过 REF/ROT，桁架/二维实体/连接单元等仍明确报错；`REF NODE` 坐标为刚性体转动中心，`ROT NODE` 的 1～3 自由度为绕整体 x、y、z 轴的小转动广义坐标；对每个从节点活动自由度生成方程：三维实体/桁架（及无单元连接节点）3 个平移方程 `u_j(node)-u_j(ref)-Σ_k c_jk q_k=0`（`r=x_node-x_ref`）；梁/壳等带转动自由度节点另生成 3 个转动方程 `θ_j(node)-q_j=0`（节点整体自由度 4～6 约束为 ROT 自由度 1～3）；梁/壳与实体/桁架混合节点按 6 自由度生成；二维实体/轴对称节点和仅由带转动自由度弹簧/阻尼器支持的节点明确拒绝；支持多个不同刚性体块；从节点仅限三维实体/三维桁架/梁/壳 | `handle_rigid_body`、`rigid_body_expand_elset`、`ccx_model_add_rigid_body`、`rigid_body_node_dof_mask`、`ccx_model_validate_rigid_bodies`、`src/analysis/analysis_static.c`/`analysis_eigen.c`/`dynamics.c` 的既有 MPC 消元与质量/几何刚度装配 | 阶段27/39 正例（NSET/ELSET 单块多块、节点集展开与跳过 REF/ROT、ELSET 去重与跳过 REF/ROT、REF=ROT）；阶段44 梁/壳转动节点正例（B31/B31R/B32/B32R、S4/S8R、混合实体+梁/壳、壳 ELSET）、转动方程系数、转动依赖冲突/重叠/循环依赖、弹簧转动节点/二维实体拒绝；缺项/未知集合/空集合/非整数/未知选项/同时给出 NSET 与 ELSET/步内/重复依赖/ELSET 混用桁架二维实体/与 *EQUATION 冲突/重叠 ELSET 冲突错误；线性静力、模态、屈曲、隐式动力、静力预载后频率/屈曲/动力，及 NLGEOM/材料非线性/接触绑定/显式动力/二维实体节点组合拒绝；方程系数与刚体位移场、梁弯/扭解析、梁/壳纯刚体转动零应变零内力、壳膜解析、双桁架解析、C3D8 立方体力矩与重力、温度载荷、链式 *EQUATION、官方 `beamprb`；梁/壳模态、屈曲、预载、隐式动力解析与测试 |
| `*SURFACE` | `NAME`、`TYPE=ELEMENT/NODE` | 单元面为“单元或集合,面标签 `S1..Sn`”；节点面为节点号或节点集合名 | `handle_surface`、`parse_surface_data`、`ccx_model_add_surface_face` | 耦合算例、阶段7接触/绑定输入与错误测试 |
| `*CONTACT PAIR` | `INTERACTION`、`TYPE=NODE TO SURFACE`（可省略，默认 NODE TO SURFACE） | 从面,主面 | `handle_contact_pair`、`parse_contact_pair_data`、`ccx_model_add_contact_pair` | 阶段7接触双立方体与错误输入测试 |
| `*SURFACE INTERACTION` | `NAME` | 无 | `handle_surface_interaction`、`ccx_model_add_interaction` | 阶段7接触输入解析和错误测试 |
| `*SURFACE BEHAVIOR` | `PRESSURE-OVERCLOSURE=LINEAR/HARD/EXPONENTIAL/TIED/TABULAR`；同一相互作用重复定义明确报错 | LINEAR：正法向刚度[,大间隙张拉值 sigma_inf[,c0 系数]]，正有限数，缺省第二/第三字段时保持阶段7双线性律，显式给出任一字段时按旧程序 `p=K*d*(0.5+atan(d/epsilon)/pi)`（`d=-g`、`epsilon=sigma_inf*pi/K`、缺省 sigma_inf=K/70000、c0=1e-3）和激活阈值 `g<=c0*sqrt(slave_area)`；HARD：无数据行，默认 50E；EXPONENTIAL：正的 c0,p0；TIED：无数据行，接触对按绑定罚函数约束，拒绝与 `*FRICTION`/`*CLEARANCE` 组合；TABULAR：每行“压力,过盈”两有限数，至少 2 点，过盈严格递增且间隔>1e-10，压力/过盈允许负值（张拉/间隙），表格存于相互作用并共享，端点外常值、区间内线性插值，激活阈值固定 `1e-3*sqrt(slave_area)`，TIED 数据行明确拒绝 | `handle_surface_behavior`、`parse_surface_behavior_data`、`ccx_model_set_surface_behavior_linear/linear_fields/tabular/hard/exponential/tied`、`ccx_model_add_surface_tabular_point`、`src/contact/contact.c` 的 `contact_evaluate_node_law` | 阶段7法向接触、HARD、指数压力-过盈、投影摩擦；阶段15 TIED 解析、数据行与组合错误、双立方体绑定接触测试；阶段40 LINEAR 单/两/三字段解析/错误与退化、TABULAR 正例/点数/递增/有限数/字段数/重复定义/未知选项/组合错误、单节点插值/端点外推/切线/激活/张拉解析、双立方体 TABULAR 非线性/线性等效/摩擦/CLEARANCE/NLGEOM/加载-卸载及 LINEAR 字段压缩/张拉/摩擦整体测试 |
| `*CLEARANCE` | `MASTER`、`SLAVE`、`VALUE`（无数据行，位于 `*STEP` 前） | 选项内联给出主面、从面和目标初始间隙；接触对必须已定义且每对只能定义一次 | `handle_clearance`、`ccx_model_set_contact_clearance`、`src/contact.c` 逐从节点间隙偏移 | 阶段15 CLEARANCE 解析/字段保存/错误输入及位移控制接触解析测试 |
| `*FRICTION` | 无选项 | 摩擦系数[,切向罚刚度]；切向刚度省略时取法向刚度（TABULAR 接触无名义法向刚度时按旧程序取首个弹性材料弹性模量的一半） | `handle_friction`、`parse_friction_data`、`ccx_model_set_friction` | 阶段7摩擦状态更新和粘着摩擦块测试；阶段40 TABULAR/LINEAR 扩展字段摩擦组合整体测试 |
| `*TIE` | `NAME`、`POSITION TOLERANCE`、`ADJUST=NO/YES` | 从面,主面 | `handle_tie`、`parse_tie_data`、`ccx_model_add_tie` | 阶段7绑定双立方体、容差、ADJUST=YES 初始间隙闭合和错误输入测试 |
| `*COUPLING` | `REF NODE`、`SURFACE`、`CONSTRAINT NAME`；`ORIENTATION` 和未知选项明确报错 | 无；必须位于 `*STEP` 前并紧跟 `*KINEMATIC`；参考节点/面必须已定义 | `handle_coupling` | 线性与非线性运动耦合/方程消元算例；阶段46 转动耦合解析、错误边界与方程/模态/屈曲/动力/非线性路径测试 |
| `*KINEMATIC` | 无选项 | 起始自由度[,终止自由度]，自由度范围扩展为 1～6（要求 1≤起始≤终止≤6；非整数/越界/逆序/空数据/同一耦合内重复自由度范围明确报错；同一耦合可用多行不重叠范围组合仅平移 1～3、仅转动 4～6 或平移+转动）；请求 4～6 时表面节点必须为梁/壳等 6 自由度节点，实体/桁架/二维实体/连接单元/混合表面明确报错；平移 1～3 方程保持 `u=u_ref+θ_ref×r`，转动 4～6 方程 `θ_j(node)=θ_j(ref)`（无位置交叉项），参考节点转动自由度由既有活动掩码激活 | `handle_kinematic`、`parse_kinematic_data`、`src/input/input.c` 的 `kinematic_node_has_rotation` 与 `BLOCK_KINEMATIC` 方程生成 | 线性与非线性运动耦合算例；阶段46 解析正反例、B31/B32/B31R/B32R 与 S3/S4/S4R/S6/S8/S8R 方程、线性静力/模态/屈曲/隐式与显式动力/预载/非线性齐次 MPC、转动耦合 ROT 输出与组合平移-转动位置项测试 |
| `*INITIAL CONDITIONS` | `TYPE=TEMPERATURE`、`TYPE=DISPLACEMENT`、`TYPE=VELOCITY` | 温度：节点或节点集名,温度；位移/速度：节点或节点集名,自由度,初值 | `handle_initial_conditions`、`parse_initial_condition_data`、`parse_initial_motion_data` | C3D8 温度输入；阶段8初始位移/速度自由振动和错误输入测试；阶段57 模态动力初始位移/速度模态坐标投影、固定自由度非零初值拒绝及自由振动解析 |
| `*STEP` | `NLGEOM`、`INC` | 无 | `handle_step` | 全部算例；最多两个分析步；阶段57 放宽第二分析步仅允许线性静力预载步或 `*FREQUENCY,STORAGE=YES` 步（前者仍按既有预载快照规则，后者后只能接 `*MODAL DYNAMIC` 或阶段58 `*STEADY STATE DYNAMICS`，仍拒绝几何/材料/接触绑定/非线性弹簧后继续步，频率存储步带非零载荷明确报错（全零占位 `*CLOAD` 可在步结束清除））；第二阶段开始时复位 `U/ROT/NT/V/RF/S/E/PEEQ/ENER/COORD/PU`、模态/屈曲步输出标志、输出频率和 NSET/ELSET 过滤以及接触输出标志；阶段65起每次新 `*STEP` 开始时清空稳态频响指定位移覆盖记录（前导频率存储步不读取覆盖）`INC` 限制 `*DYNAMIC`、`*MODAL DYNAMIC`（阶段57）和非线性静力增量数，用于线性静力时忽略但校验正整数，用于模态/屈曲步时明确报错；其余 `NLGEOM` 扩展范围按各阶段条目 |
| `*STATIC` | `DIRECT` | 可为空；一行最多四个字段：初始增量、总时间、最小增量、最大增量；DIRECT 固定增量不自动调整 | `handle_static`、`parse_static_data` | 全部静力算例；几何非线性增量控制、固定增量与增量历史测试；阶段33/34 二维平面应变/轴对称/平面应力几何非线性 DIRECT/多增量/线搜索/切回测试；阶段35 二维减缩单元压力振幅/`*STEP,INC`/`DIRECT` 与大压缩回退测试；阶段37 二维完全积分超弹性压力振幅/`*STEP,INC=2`/`INC` 上限/`*STATIC,DIRECT` 固定增量与大压缩回退测试 |
| `*DYNAMIC` | `ALPHA=`、`DIRECT`、`EXPLICIT` | 2 到 4 个字段：初始增量,总时间[,最小增量[,最大增量]] | `handle_dynamic`、`parse_dynamic_data` | 阶段8隐式/显式解析、错误输入、单自由度解析解和官方 dyncube/dyncubeexp |
| `*DAMPING` | `ALPHA=`、`BETA=`（全局 Rayleigh，可用于 `*DYNAMIC`、`*MODAL DYNAMIC` 及 `*STEADY STATE DYNAMICS` 回退）；阶段61新增 `STRUCTURAL=value`（全局均匀结构阻尼损耗因子 η，非负有限数；可与 ALPHA/BETA 任意非空组合并在线性稳态频响虚部叠加，仅支持位于 `*FREQUENCY,STORAGE=YES` 之后的 `*STEADY STATE DYNAMICS`，与 `*DYNAMIC`、`*MODAL DYNAMIC`、静力或仅频率步组合明确拒绝）；未知选项、空/非数值/负数/非有限值、位于 `*STEP` 后、无任何选项值或既无 ALPHA/BETA 又无 STRUCTURAL 明确报错；重复调用保留未给字段并更新给定字段；阶段58 `*MODAL DAMPING` 已支持，阶段59起 `*MODAL DYNAMIC` 步也支持 `*MODAL DAMPING` 并在给出时覆盖全局 `*DAMPING`（阶段61起包括 STRUCTURAL，覆盖时 η=0） | 无 | `handle_damping`、`handle_modal_damping` | 阶段8质量/刚度比例阻尼解析解测试；阶段57 模态动力 Rayleigh 欠阻尼解析；阶段58 稳态频响全局 *DAMPING 回退及 `*MODAL DAMPING` 覆盖测试；阶段59 模态动力临界/过阻尼与 `*MODAL DAMPING` 覆盖全局 `*DAMPING` 测试；阶段61 `*DAMPING,STRUCTURAL` 解析正反例/组合/重复更新/零值、稳态结构阻尼解析/直接复方程一致/模态阻尼覆盖/共振有限响应/扫频输出/分析类型拒绝测试与官方 `beamfstrucdamp` 自动比较 |
| `*FREQUENCY` | 无选项或阶段57新增 `STORAGE=YES/NO`（缺省 NO；其它 STORAGE 值/未知选项明确报错）；`*STEP,INC` 仍明确拒绝 | 特征值数量[,频率下界[,频率上界]]，频率单位为 cycles/time；请求数量超过自由方程数时先按自由方程数限制；`STORAGE=YES` 保存质量归一化特征模态供后续 `*MODAL DYNAMIC`/阶段58 `*STEADY STATE DYNAMICS` 使用，单步仍完成普通频率输出（阶段63起模型含频率相关阻尼表时该前导频率步忽略阻尼器、不误用表，但仅频率分析组合在最终校验明确拒绝）；存储步不允许非零 `*CLOAD`/`*DLOAD`，但允许无 LOAD CASE 的全零占位 `*CLOAD`（步结束清除，供官方 `shellf` 类输入结构参考）及未施加的 `*AMPLITUDE`；阶段64起频率存储步中的 `*CLOAD`（即使零值）带 `LOAD CASE` 选项均明确报错 | `handle_frequency`、`parse_frequency_data`、`ccx_analyze_eigen` | 桁架解析频率、B31 悬臂模态、官方 beam8f、超大请求数量测试；阶段57 `STORAGE=YES/NO/缺省` 等价、单步存储、质量归一化/正交、两步解析及官方 `spring5` 特征值比较；阶段59 模态质量表数值/格式测试；阶段64 零占位清除与带 LOAD CASE 占位拒绝测试 |
| `*MODAL DYNAMIC` | 阶段57新增；选项 `DIRECT`（无值或 `YES` 为固定步长；`DIRECT=NO` 自适应步长明确未实现；未知选项如 `SOLVER=` 明确报错）；必须位于 `*STEP` 内且前一分析步为 `*FREQUENCY,STORAGE=YES`（缺失/前步非存储/前步静力/同一模态步再次分析类型均报错）；模态动力步内禁止改变模型的 `*NODE`/`*MATERIAL`/`*ELASTIC` 等卡片，接受 `*CLOAD`/`*DLOAD`/`*DSLOAD`、`*AMPLITUDE`、位移/速度 `*INITIAL CONDITIONS`、阶段59 `*MODAL DAMPING` 与节点/单元输出；支持欠阻尼、临界阻尼与过阻尼模态精确步进 | 恰一行 2 到 4 字段：`初始增量,总时间[,最小增量[,最大增量]]`，初始量与总时间为正有限且初始量不大于总时间，可选最小/最大为正有限且最小不大于最大；固定步长、末端压缩命中总时间，`*STEP,INC` 限制增量数 | `handle_modal_dynamic`、`parse_modal_dynamic_data`、`ccx_analyze_modal_dynamic`、`handle_step`、`handle_modal_damping`、`modal_build_damping` | 阶段57 解析正反例、前步/步类型/两分析步规则/数据与选项/INC 上限、单自由度阶跃/斜坡/初值/简谐解析、`*EQUATION`/GRAV 载荷投影、Rayleigh 欠阻尼、双自由度/桁架/梁模态叠加与直接动力一致、DAT/FRD/STA/CVG 输出、官方 `spring5` 200 时刻位移时间历程；阶段59 `*MODAL DAMPING` 正反例、临界/过阻尼/直接区间/未覆盖零阻尼/覆盖全局 `*DAMPING` 解析与模态号越界 |
| `*BUCKLE` | 无选项 | 屈曲因子数量[,相对容差] | `handle_buckle`、`parse_buckle_data` | B31 悬臂屈曲、预载屈曲、官方 beam8b |
| `*CLOAD` | 可选 `AMPLITUDE`（静力/非线性静力/动力/阶段57 模态动力/阶段58 稳态频响）；阶段64新增 `LOAD CASE=1/2`（兼容无空格 `LOADCASE`，大小写不敏感，缺省 1 实部，2 为稳态虚部；仅允许 `*STEADY STATE DYNAMICS` 分析步，非整数/0/负数/>2/空值/未知选项/重复冲突值/非稳态步含 `LOAD CASE=1` 明确报错） | 节点号或节点集名,自由度 1 到 6,集中力或弯矩；静力、动力、模态动力、屈曲或阶段58稳态频响步；频率存储步仅接受无 LOAD CASE 的全零占位（步结束清除），非零载荷或带 LOAD CASE 的占位明确拒绝 | `handle_cload`、`parse_cload_data`、`parse_load_case_options`、`ccx_model_add_load_case` | 单杆、梁扭转/弯曲、壳拉伸、屈曲参考载荷、材料非线性循环载荷、阶段8斜坡振幅动力载荷、阶段57 模态动力投影与振幅测试；阶段58 稳态频响谐波幅值/频率振幅曲线/MPC 投影与零值占位测试；阶段64 `LOAD CASE=1/2` 正例/错误边界/振幅/集合展开/全局模型接口与稳态复载荷解析测试 |
| `*DLOAD` | 可选 `AMPLITUDE`（静力/非线性静力/动力/阶段57模态动力/阶段58稳态频响，动力步支持 CENTRIF）；阶段64新增 `LOAD CASE=1/2`（兼容 `LOADCASE`，缺省 1 实部，2 稳态虚部，仅允许 `*STEADY STATE DYNAMICS`，取值/冲突/未知选项/非稳态错误规则同 `*CLOAD`） | 实体 `P1..P6`（轴对称单元边压力按 `2*pi*r` 积分）；壳 `P`；梁 `P1/P2`；实体/梁/壳 `GRAV`；实体/桁架/梁/壳 `CENTRIF,ω²,x0,y0,z0,ax,ay,az`（9 字段，ω²>0，轴归一化，要求材料 `*DENSITY`，轴限制：平面平行 z、轴对称平行 y 且轴上点 x=0，同一单元仅一个 CENTRIF）；静力/屈曲参考载荷；动力步作为惯性系参考构型死载荷：无 `AMPLITUDE` 常值满额、带 `AMPLITUDE` 按分析步时间缩放并参与动力载荷分组，隐式/显式、初始加速度、各步右端力及输出快照均使用该载荷；旋转系科里奥利/陀螺/离心刚化不建模；阶段64所有压力/重力/壳/梁/离心记录均保存 `load_case`，稳态离心仍按既有规则拒绝 | `handle_dload`、`parse_dload_data`、`apply_dload_to_element`、`parse_load_case_options`、`ccx_model_add_centrifugal_case`、`ccx_model_add_pressure_case`、`ccx_model_add_gravity_case`、`ccx_model_add_shell_pressure_case`、`ccx_model_add_beam_pressure_case`、`dyn_build_dload_local` | 阶段57 模态动力 GRAV 质量载荷投影与载荷分组测试；阶段58 稳态频响 GRAV 质量载荷解析、压力载荷解析接受，稳态步 CENTRIF 明确拒绝； 实体压力/重力、楔形压力、壳压力、梁分布载荷、振幅分布载荷解析、轴对称压力载荷、阶段18 CENTRIF 解析/错误边界、模块合力和整体解析测试、官方 `achtelc`；阶段33 二维几何非线性参考构型死压力/重力/离心与振幅测试；阶段37 二维超弹性参考构型死压力/重力/离心与压力振幅测试；阶段42 动力 CENTRIF 解析正例/振幅/错误边界、单自由度桁架隐式解析/振幅/初始条件/阻尼/预载/显式初始加速度、C3D8/C3D8R/CAX4/CAX4R/偏移 B32/偏移 S4 动力-静力载荷一致及解析合力力矩测试；阶段64 引力/压力/壳/梁/离心与 `*DSLOAD` 展开工况保存及错误边界测试 |
| `*DSLOAD` | 可选 `AMPLITUDE`（与 `*DLOAD` 相同，位于未结束的 `*STATIC`、`*DYNAMIC`、`*MODAL DYNAMIC`（阶段57）、`*STEADY STATE DYNAMICS`（阶段58）或 `*BUCKLE` 步内）；阶段64新增 `LOAD CASE=1/2`（兼容 `LOADCASE`，仅允许 `*STEADY STATE DYNAMICS`，错误规则同 `*CLOAD`） | 恰 3 字段：`表面名,P,压力值`；表面必须是已定义的 `*SURFACE,TYPE=ELEMENT` 且面列表非空，压力必须有限；只支持标签 `P`（大小写不敏感），`P1..P6`、`TRVEC`、`GRAV`、`CENTRIF`、`PR` 等明确报错；节点面、未知表面、空面列表、不支持单元类别、未知选项和错误位置报错；按面记录展开为实体/壳压力记录并携带 `load_case`，重叠载荷按既有分布载荷规则累加 | `handle_dsload`、`parse_dsload_data`、`parse_load_case_options`、`ccx_model_add_surface_pressure_case` | 阶段22 `test_core` 解析正例/错误边界、`test_solids` C3D8/C3D20R、`test_structures` C3D15/S4/S8、`test_nlgeom` 非线性小载荷/振幅、`test_eigen` 预载/屈曲、`test_dynamics` 常值/振幅，以及官方 `beamd3`；阶段57 模态动力共享载荷投影路径；阶段58 稳态频响 DSLOAD 解析接受与共享谐波载荷投影；阶段64 `LOAD CASE=2` 表面压力展开/振幅/错误边界测试 |
| `*TEMPERATURE` | 无选项 | 节点或节点集名,温度（未列节点保持初始温度；非线性静力按分析步时间 ramp 到目标值） | `handle_temperature`、`parse_temperature_data`、`src/nlgeom.c` 温度 ramp 与 `nl_update_element_temperature_material` | C3D8 温度输入；线性桁架/B31/B32/S4 自由热膨胀；轴对称自由热膨胀；阶段25 桁架 T3D2、B31/B32/B31R/B32R 和 S3/S4/S4R/S6/S8/S8R 非线性温度自由/约束热膨胀、温度相关材料、组合载荷、DIRECT 多增量、错误边界测试；阶段29 平面应变完全积分二维实体初始温度/温度 ramp 塑性、热应变扣除和 NT 输出测试；阶段30 平面应力完全积分二维实体初始温度/温度 ramp 塑性、热应变扣除、面外热应变和 NT/ROT/PEEQ 输出测试；阶段31 二维减缩积分 CPE4R/CPS4R 初温 100 与温度 ramp 重放、NT/ROT/PEEQ 输出及 CAX4R/CAX8R 初温材料点一致性测试；阶段32 二维实体 Norton 蠕变初温与温度 ramp（温度相关 *CREEP/*ELASTIC/*EXPANSION、secant 热应变、NT/ROT/PEEQ 输出）测试；阶段33 二维几何非线性温度载荷明确拒绝测试；阶段60 各向异性/正交/工程常数实体及各向异性热膨胀实体的温度载荷解析、约束热应力、温度相关矩阵/膨胀、SECANT/ZERO 与输出测试 |
| `*EL PRINT` | `ELSET`、`FREQUENCY`（0 到 `INT_MAX`）、`GLOBAL=YES` | 输出分量 `S`、`E`、`PEEQ`、`CENT`、阶段50新增 `COORD`（参考构型积分点整体坐标块 `global coordinates (elem, integ.pnt.,x,y,z)`，仅支持三维实体单元，模态/屈曲步明确拒绝，动力快照支持）；`*EL PRINT,CENT` 输出与官方兼容的 `centrifugal force(element,omega square)` 块（无载荷元素为 0，位于应力块之后）；`*EL FILE` 的 `CENT` 明确报错；模态/屈曲步支持 `S`、`E`（按模态块输出，`ELSET` 过滤，`FREQUENCY` 每 n 阶输出一次、0 关闭；`PEEQ`/`CENT`/`COORD` 仍明确报错；阶段56 无分量空块在模态/屈曲步按无打印请求关闭并把打印频率置 0，静态/动力空块仅在 `FREQUENCY=0` 时允许）；动力及阶段57模态动力步支持 `S`、`E`、`PEEQ`（每个输出时刻由快照位移计算积分点应力/应变，`PEEQ` 按零输出，含 ELSET 过滤和单元打印频率）、`COORD` 和 `CENT`（按单元打印频率和 ELSET 过滤写出输入 ω²，时间取快照时刻，不按分析步时间/振幅缩放） | `handle_el_print`、`parse_el_print_data`、`write_dat_peeq`、`write_dat_centrifugal`、`write_dat_coordinates`、`write_dat_dynamic_file`、`ccx_analysis_evaluate_linear_results` | 官方算例、beam8f、shell2 手工运行、阶段9频率范围、塑性 PEEQ 输出测试、阶段18 `S,CENT` 块与顺序测试、官方 `achtelc`；阶段20单自由度隐式/显式桁架 S/E 解析值、动力 ELSET 过滤及实体/梁/壳快照一致性测试；阶段28动力多快照/频率/ELSET PEEQ 零块和 CENT 拒绝测试（CENT 拒绝已由阶段42解除）；阶段42动力 CENT 块 20 快照频率、输入 ω² 不缩放、S/E 快照数值、ROT/NT/ENER/FRD 共存和振幅步 CENT 输出测试；阶段33/34 二维几何非线性 S/E 打印与 DAT/FRD 块测试（平面应力含 σzz≈0）；阶段37 二维超弹性 S/E 打印、Cauchy σzz≈0 与 DAT/FRD 块测试；阶段50 `COORD` 解析/输出块数值与官方 `beampo4/5`；阶段57 模态动力复用动力快照单元输出（S/E/PEEQ/CENT/COORD）与 DAT 输出路径；阶段58 稳态频响支持 S/E（实部/虚部分块，由对应位移场计算线性弹性结果），PEEQ/CENT/COORD 与 FREQUENCY= 选项明确拒绝 |
| `*NODE PRINT` | `NSET`、`FREQUENCY`（0 到 `INT_MAX`）；阶段63起 `*STEADY STATE DYNAMICS` 步内允许出现多个 `*NODE PRINT` 块（每块各自 `NSET` 与分量按出现顺序保存并分别输出实部/虚部，非稳态重复仍报错） | 输出分量 `U`、`ROT`、`NT`、`V`、`RF`；`ROT` 支持线性/非线性静力和动力快照；`NT` 支持线性/非线性静力（取初始温度加 `*TEMPERATURE` 覆盖值，支持 NSET 过滤和集合展开）和动力步（取模型节点初始温度，按节点打印频率输出温度块）；模态/屈曲步支持 `U`、`ROT`（按模态块输出，`NSET` 过滤，`FREQUENCY` 每 n 阶输出一次、0 关闭；`NT`/`RF`/`V` 仍明确报错；阶段56 无分量空块在模态/屈曲步按无打印请求关闭并把打印频率置 0；静态/动力空块需 `FREQUENCY=0`；`V` 仅动力/阶段57模态动力步） | `handle_node_print`、`parse_node_print_data`、`write_dat_rotation_values`、`write_dat_temperature` | 阶段1-3 算例、beam8f、阶段8动力位移/速度输出、阶段9频率范围测试；阶段20 ROT 解析值/动力 ROT、NT 初温/覆盖/NSET 过滤和非线性 NT 测试；阶段28隐式/显式动力 NT 温度块与值测试；阶段33/34 二维几何非线性 U/RF/ROT/NT 与 .dat/.sta/.cvg 输出测试；阶段37 二维超弹性 U/RF/ROT/NT、节点外推与 .dat/.sta/.cvg 输出测试；阶段57 模态动力 U/V/RF/ROT/NT 输出、NSET/FREQUENCY 过滤与官方 spring5 U 时间历程；阶段58 稳态频响支持 U/ROT/RF 实部/虚部分块，NT/V 与 FREQUENCY= 选项明确拒绝 |
| `*NODE FILE` | `OUTPUT=3D`（可省略）、`FREQUENCY`（0 到 `INT_MAX`；阶段66起稳态频响步该选项明确报错） | 输出分量 `U`、`ROT`、`NT`、`V`、`RF` 与阶段66新增 `PU`（幅值/相位块 `PDISP`，仅平移三分量）；`PU` 仅允许稳态频响步、非稳态明确报错；阶段66稳态频响步支持 `U`、`ROT`、`RF`、`PU`，稳态 `NT`/`V` 明确报错；`V` 仍仅动力/阶段57模态动力步；`NT` 写出 FRD 标量块 `-4  NDTEMP      1    1` / `-5  NDTEMP      1    1    0    0`（静力取初始温度加 `*TEMPERATURE` 覆盖值，动力按快照取节点初始温度）；模态/屈曲步支持 `U`、`ROT`（按模态 FRD 块输出，`FREQUENCY` 每 n 阶输出一次、0 关闭；`NT`/`RF`/`V` 仍明确报错；文件关键字仍需至少一个分量行） | `handle_node_file`、`parse_node_file_data`、`write_frd_rotation_values`、`write_frd_ndtemperature` | 官方 truss、planestrain、b31、官方 dyncube/dyncubeexp、阶段9频率范围测试；阶段20 ROT 块格式/解析值、动力 ROT 测试；阶段28静力/非线性/动力 NDTEMP 值、默认零值、块头与模态/屈曲拒绝测试；阶段33/34 二维几何非线性 DISP/FORC/ROT/NDTEMP/STRESS/TOSTRAIN 块测试；阶段37 二维超弹性同类 FRD 块与节点外推测试；阶段57 模态动力 DISP/VELO/FORC/ENER FRD 快照块测试；阶段58 稳态频响拒绝 *NODE FILE（阶段66已解除并实现 U/ROT/RF/PU FRD 块）；阶段66 `test_core_steady_file` 解析正反例/复位/共存、`test_dynamics_steady_frd` FRD 块头/顺序/数值/PDISP 与官方 `beamdy20` 比较 |
| `*EL FILE` | `OUTPUT=3D`（可省略）、`FREQUENCY`（0 到 `INT_MAX`；阶段66起稳态频响步该选项明确报错） | 输出分量 `S`、`E`、`PEEQ`、`NOE`、`ENER`（`ENER` 仅动力/阶段57模态动力步；阶段66稳态频响步支持 `E`、`S`、`NOE` 并写出实/虚部 FRD 块 `TOSTRAIN/TOSTRAII/STRESS/STRESSI`，稳态 `PEEQ`/`ENER`/`CENT` 明确报错；`PEEQ` 输出 FRD 标量块 `-4  PE          1    1` / `-5  PE          1    1    0    0`，线性静力按零、动力每个输出快照按零写出；`SDV`、`CENT` 明确报错；动力支持 `S`/`E`/`PEEQ`/`ENER`；模态/屈曲步支持 `S`、`E`（含 `NOE`，按模态 FRD 块输出，`FREQUENCY` 每 n 阶输出一次、0 关闭；`PEEQ`/`ENER` 仍明确报错）） | `handle_el_file`、`parse_el_file_data`、`write_frd_pe`、`write_frd_dynamic_file` | 官方 truss、planestrain、b31、官方 dyncube/dyncubeexp、阶段9频率范围测试；阶段20塑性/线性立方体 PE 块、动力 S/E 解析值和实体/梁/壳一致性、SDV 拒绝测试；阶段28动力多快照/频率 PE 零块测试；阶段33/34 二维几何非线性 S/E FRD 块测试；阶段37 二维超弹性 S/E FRD 块测试；阶段57 模态动力 ENER/FRD 动力快照块与 DAT/FRD/STA/CVG 输出测试；阶段58 稳态频响拒绝 *EL FILE（阶段66已解除并实现 E/S FRD 块）；阶段66 解析/数值/顺序测试与官方 `beamdy20` 比较 |
| `*CONTACT PRINT` | `FREQUENCY`（0 到 `INT_MAX`）、`SLAVE=面名`、`MASTER=面名`；仅允许位于静力分析步内，动力/频率/屈曲/步外/重复定义/未知选项或未知面明确报错 | 输出分量 `CDIS`（含 `CDISP` 别名）接触相对位移与 `CSTR`（含 `CSTRESS` 别名）接触应力；`CELS`/`CNUM`/`CF`/`CFN`/`CFS` 明确报未实现；`FREQUENCY=0` 允许省略分量行并关闭输出 | `handle_contact_print`、`parse_contact_print_data`、`BLOCK_CONTACT_PRINT`、`src/output/output_dat.c` 的 `write_dat_contact_print` | 阶段41：解析正例/别名/频率/面过滤/步复位与未知分量/选项/面/重复/步外/动力/频率/无接触对错误；DAT CDIS/CSTR 标题、六分量数值（间隙/局部切向相对位移/压力/局部切向应力）、激活与分离节点、SLAVE/MASTER 过滤、既有 contact status 状态表保持；摩擦滑动状态局部剪切/滑移输出 |
| `*CONTACT FILE` | `FREQUENCY`（0 到 `INT_MAX`）、`OUTPUT=3D`、`NSET=节点集名`；仅允许位于静力分析步内，动力/频率/屈曲/步外/重复定义/未知选项/未知集合/未知 OUTPUT/非法频率明确报错 | 输出分量 `CDISP`（含 `CDIS` 别名）与 `CSTRESS`（含 `CSTR` 别名）；`CELS` 接触能与未知分量明确报未实现；`FREQUENCY=0` 允许省略分量行并关闭输出 | `handle_contact_file`、`parse_contact_file_data`、`BLOCK_CONTACT_FILE`、`src/output/output_frd.c` 的 `write_frd_contact` | 阶段41：解析正例/别名/NSET/OUTPUT=3D/频率与错误边界；FRD `CONTACT` 块头/六分量 `COPEN/CSLIP1/CSLIP2/CPRESS/CSHEAR1/CSHEAR2` 格式与数值、激活/分离节点、NSET 过滤、摩擦滑动局部切向分量、与既有 FRD 块顺序兼容 |
| `*SECTION PRINT` | `SURFACE=表面名`（必填）、`NAME=输出名`（必填）；仅允许位于未结束的静力分析步内，动力/频率/屈曲/模态动力/稳态/步外/预载后第二分析步明确报错；未知选项（`TOTALS`、`FREQUENCY`、`TIME POINTS`、`DRAG` 等）明确报错；同一分析步内 NAME 与 SURFACE 均不可重复（大小写不敏感），名称长度受 `CCX_NAME_MAX` 限制；兼容无空格别名 `*SECTIONPRINT` | 至少一行输出标签，大小写不敏感，支持 `SOF`（截面力）、`SOM`（截面力矩）与 `SOAREA`（按旧程序映射为 SOF 同一统计输出）；旧程序三者输出同一完整统计块，本实现任一标签置位均输出完整统计块；`DRAG`/`FLUX` 明确报尚未实现，未知标签/空数据行/缺少数据行明确报错；`SURFACE` 必须引用已定义、非空、`TYPE=ELEMENT` 的 `*SURFACE`，且全部面属于支持的三维实体单元 `C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R`（面节点数 3/4/6/8）；节点面、壳面、二维/轴对称实体、梁/桁架/连接表面明确报错；表面定义可与接触表面复用；数据和统计按面记录外法向、节点平均应力积分，线性静力用参考坐标、`*STEP,NLGEOM` 用参考坐标加位移当前构型；DAT 块按请求出现顺序输出，标题使用表面名与 Fortran E14.7 时间格式，可与节点/单元/接触输出共存 | `handle_section_print`、`parse_section_print_data`、`finish_section_print_block`、`validate_section_print_final`、`ccx_analysis_spec_add_section_print`、`ccx_analysis_spec_clear_section_prints`、`ccx_model_validate_section_print_surface`、`write_dat_section_prints`、`section_print_compute`、`section_face_shape`、`section_face_rule` | 阶段72 `tests/core/test_core_section_print.c` 解析正反例/生命周期/预载拒绝、`tests/solids/test_solids_section_print.c` 全实体类型单轴/弯曲/扭矩解析/输出格式/共存/零应力/NLGEOM 刚性平移/缺少应力/退化面错误；官方 `beamp` SECTION PRINT 统计块与 FRD 位移 2 项 PASS |
| `*STEADY STATE DYNAMICS` | `HARMONIC=YES`（默认；`HARMONIC=NO`/其他值、`SOLVER=`/未知选项明确报错）；必须位于未结束 `*STEP` 内、第二分析步且前接 `*FREQUENCY,STORAGE=YES`；缺失前步/前步非存储/前步静力预载/重复/同步其他分析类型/`*STEP,INC`/NLGEOM 第二分析步/步内模型卡片明确报错；阶段61起全局 `*DAMPING,STRUCTURAL` 可叠加到模态分母虚部，`*MODAL DAMPING` 仍完全覆盖全局 `*DAMPING`（含 STRUCTURAL）；阶段63起稳态频响接受 DASHPOTA/DASHPOT1/DASHPOT2 常值或频率相关阻尼表（按当前 cycles/time 频率插值），阻尼器物理模态阻尼矩阵 `C_modal(f)=Phi^T C_dashpot(f) Phi` 与结构/Rayleigh/模态阻尼叠加，无阻尼器或全零模态阻尼矩阵保持既有标量公式，有阻尼器时稠密复数方程求解并保留奇异/共振/非有限检查；阶段64起 `*CLOAD`/`*DLOAD`/`*DSLOAD` 支持 `LOAD CASE=2` 稳态虚部载荷，与实部载荷分别投影 `f_re=phi^T F_re`、`f_im=phi^T F_im`，标量路径按 `(f_re+i f_im)/(x+i y)` 复数除法、矩阵路径右端 `f_re+i f_im`，复反力减 `F_re+i F_im`；`*NODE PRINT` 可用多个块分别指定集合与 U/ROT/RF，输出仍为 `.dat` 实部/虚部块；阶段66起支持 `*NODE FILE` 的 `U/ROT/RF/PU` 与 `*EL FILE` 的 `E/S/NOE` FRD 输出（每频率点实/虚部块与 `PDISP` 幅相块，稳态文件 `FREQUENCY=` 选项仍拒绝） | 恰一行 2 到 4 字段：`频率下界,频率上界[,点数[,bias]]`，单位 cycles/time；下界/上界为正有限且上界>=下界，点数缺省 20 且为 >=2 整数，bias 缺省 3 且 >=1 有限；`fmin=fmax` 为单频率点；`*MODAL DAMPING` 可位于步内；`*CLOAD`/`*DLOAD`/`*DSLOAD` 按谐波幅值接受（`*AMPLITUDE` 按频率 cycles/time 缩放，虚部载荷同样缩放；`LOAD CASE=2` 仅允许本分析步）；`*NODE PRINT U/ROT/RF` 与 `*EL PRINT S/E` 写 `.dat` 实部/虚部块；`*NODE FILE` 支持 U/ROT/RF/PU，`*EL FILE` 支持 E/S/NOE，稳态文件 `FREQUENCY=` 选项、`*NODE FILE NT/V`、`*EL FILE PEEQ/ENER/CENT`、`*NODE PRINT NT/V`、`*EL PRINT PEEQ/CENT/COORD` 与接触输出明确拒绝 | `handle_steady_state`、`parse_steady_state_data`、`ccx_analyze_steady_state`、`ccx_output_write_steady_state_results`、`handle_step`、`dyn_build_load_set_case`、`steady_dashpot_modal_matrix`、`steady_complex_solve` | 阶段58 解析正反例、步控制/选项/频率校验、单自由度 Rayleigh/直接模态阻尼/零阻尼/共振/扫频/振幅解析、两自由度/桁架/梁直接复频响一致、`*EQUATION` 投影、DAT 输出块、模态阻尼/阻尼器/离心/奇异错误；阶段61 结构阻尼单自由度解析/与 Rayleigh 叠加/直接模态阻尼与 `*MODAL DAMPING` 覆盖/特征频率有限响应/零 η 边界/双自由度·桁架·梁直接复方程一致/扫频与输出块数值测试及官方 `beamfstrucdamp` 自动比较；阶段63 阻尼器常值/频率表/非对角模态阻尼矩阵/多打印块输出与官方 `dashpot2`/`dashpot3`；阶段64 复载荷单自由度解析/实虚部反力/振幅缩放/直接模态阻尼/阻尼器矩阵路径/双自由度桁架梁直接复方程/`*EQUATION` 投影虚部载荷/多打印块与 S/E 实虚部输出/非稳态拒绝测试及官方 `beamdy9`/`beamdy8` 自动比较；官方 `shellf2` 评估但未加入自动比较；阶段65 支持稳态步内 `*BOUNDARY` 实部简谐指定位移覆盖，基于静力特解 `u_p`/零阶边界场 `u_0` 与模态叠加修正，支持结构阻尼/Rayleigh/直接模态阻尼/阻尼器/虚部载荷组合及多点约束偏移，官方 `beamdy10`/`beamdy10dd` 自动比较 PASS；阶段66 稳态 FRD 文件输出、`PU` 幅相块与官方 `beamdy20`（5 项）自动比较 PASS |
| `*MODAL DAMPING` | `RAYLEIGH`（可选项无值，数据行前两字段保留、第三/第四为 α/β）或 `MODAL=DIRECT`（默认，也接受无选项直接阻尼）；`RAYLEIGH` 与 `MODAL` 互斥、`STRUCTURAL`/未知选项/`RAYLEIGH=值`/`MODAL` 非 DIRECT 明确报错；阶段58仅允许未结束 `*STEADY STATE DYNAMICS` 步，阶段59起允许 `*STEADY STATE DYNAMICS` 或 `*MODAL DYNAMIC` 步内，每步一次，其他分析类型/步外/重复定义明确报错 | RAYLEIGH：恰一行 4 个逗号字段 `,,α,β`，α/β 为非负有限数；直接阻尼：一行或多行 `起始模态[,终止模态],ζ`（两字段时终止=起始），模态号为正整数且终止>=起始，ζ 为非负有限数，区间不可重复/重叠；无数据行/RAYLEIGH 多行/字段数/非数值/非有限/负数/零或逆序模态号报错；实际模态号超过存储模态数在求解阶段报错 | `handle_modal_damping`、`parse_modal_damping_data`、`parse_modal_damping_rayleigh_line`、`ccx_analysis_spec_add_modal_damping_range`、`steady_build_damping`、`modal_build_damping` | 阶段58 解析正反例（RAYLEIGH、MODAL=DIRECT、两字段、重叠/重复/选项/数据行/步类型/步外错误）、单自由度与等价 Rayleigh 一致性、全局 *DAMPING 回退与模态阻尼覆盖、模态号越界错误；阶段59 模态动力步正反例、临界/过阻尼解析与覆盖全局 Rayleigh |
| `*BASE MOTION` | `DOF=1..3`（必填，非整数/越界/空值/重复选项报错）、`AMPLITUDE=名称`（必填，必须引用 `*STEP` 前已定义振幅，未知/空/缺项报错）、`TYPE=ACCELERATION`（缺省）或 `TYPE=DISPLACEMENT`（大小写不敏感，其他值/空值报错）；未知选项明确报错；必须位于未结束 `*STEP` 内的 `*STEADY STATE DYNAMICS` 分析步（位于分析类型关键字之后；静力/动力/仅频率/屈曲/模态动力等非稳态步明确报不支持）；关键字无可数据行，出现数据行明确报错；兼容无空格 `*BASEMOTION`；同一 DOF 重复定义时后定义覆盖前定义，不同 DOF 及与阶段65步内 `*BOUNDARY` 常量覆盖按线性叠加 | 无数据行 | `handle_base_motion`、`ccx_analysis_spec_add_steady_base_motion`、`ccx_analysis_spec_clear_steady_base_motions`、`ccx_steady_build_boundary_bases`、`ccx_steady_evaluate_boundary_coefficients`、`ccx_steady_combine_boundary_bases`、`src/analysis/analysis_steady.c` | 阶段67：`test_core_base_motion.c` 解析正反例（DOF=1/2/3、缺省/显式 ACCELERATION、DISPLACEMENT、大小写振幅/类型、多方向、重复 DOF 覆盖、步内覆盖共存、缺/非法/重复 DOF、缺/未知/空振幅、非法/空 TYPE、未知选项、数据行、步外/静力/动力/频率/屈曲/模态动力拒绝、接口/清空/释放）；`test_dynamics_steady_base_motion.c` 单自由度位移/加速度解析与扫频振幅、阻尼组合、双自由度/桁架/梁直接复方程、多方向叠加与常量覆盖、`*EQUATION` 依赖偏移、DAT/FRD 输出、奇异/非有限/非稳态与全局非零拒绝；官方 `beamdy10bm` 自动比较 3 项 PASS |
| `*END STEP` | 无选项 | 无 | `handle_end_step` | 全部算例 |

## 关键字登记检查

- 表中每个关键字和列出的选项都在 `tests/test_core.c`、`tests/test_solids.c`、`tests/test_structures.c`、`tests/test_eigen.c`、`tests/test_nlgeom.c`、`tests/test_material.c`、`tests/test_contact.c`、`tests/test_dynamics.c`、`tests/test_beam_section.c`、`tests/test_hyperelastic.c` 或官方算例测试中至少出现一次。
- 测试输入中出现的关键字均在表中登记。
- 未登记的关键字、选项、单元类型、截面类型、输出分量和载荷标签会返回未支持错误。

## 阶段68 `*BASE MOTION` 与 `*MODAL DYNAMIC` 关键字更新

- 上表 `*BASE MOTION` 行中“仅允许 `*STEADY STATE DYNAMICS`、模态动力拒绝、TYPE 缺省 ACCELERATION”等限制按阶段68更新为：`*BASE MOTION` 可位于未结束的 `*STEADY STATE DYNAMICS` 或 `*MODAL DYNAMIC` 分析步；`DOF=1..3`、`AMPLITUDE=步前已定义振幅`、无数据行、未知/重复/空选项与步外/静力/动力/频率/屈曲/步内未声明分析类型拒绝规则保持；稳态步 `TYPE` 缺省 ACCELERATION、支持 ACCELERATION/DISPLACEMENT；模态动力步仅支持显式 `TYPE=DISPLACEMENT`（缺省/显式 ACCELERATION、空/未知 TYPE 明确报错）；模态动力步振幅按分析步时间曲线求值，稳态步按频率曲线求值；同 DOF 重复后定义覆盖，不同 DOF 线性叠加，新 `*STEP` 清空；不修改模型全局零约束，前导 `*FREQUENCY,STORAGE=YES` 仍用零边界；模态动力既有非零 `*BOUNDARY` 仍拒绝，目标方向无固定自由度明确报错。模态动力实现接口为 `src/input/input_steady.c` 的 `handle_base_motion`、`ccx_analysis_spec_add_steady_base_motion`/`ccx_analysis_spec_clear_steady_base_motions`、`src/analysis/analysis_modal_base.c` 的 `ccx_modal_build_base_bases`/`ccx_modal_base_force`/`ccx_modal_base_state`、`src/analysis/analysis_modal.c`、`src/analysis/dynamics_state.c` 的 `dyn_store_snapshot_global` 及 `src/analysis/analysis.c` 的模型校验。
- 上表 `*MODAL DYNAMIC` 行按阶段68扩展：模态动力步内现接受 `*BASE MOTION,TYPE=DISPLACEMENT`（时间幅值基础运动），可使用位移/速度初始条件、`*MODAL DAMPING`/全局 `*DAMPING`、`*NODE PRINT`/`*NODE FILE` 及既有输出；仍不支持 ACCELERATION 基础运动、非零 `*BOUNDARY`、预载/材料/几何/接触/温度/非线性组合及既有模态动力限制；实现接口新增 `handle_base_motion`、`ccx_modal_base_*` 与 `dyn_store_snapshot_global`。
- 阶段68测试登记：`tests/core/test_core_modal_base_motion.c` 覆盖模态动力 `*BASE MOTION` 解析正例（大小写、显式 DISPLACEMENT、多 DOF、同 DOF 覆盖、与 `*CLOAD`/`*NODE PRINT`/`*MODAL DAMPING` 共存、无数据行、零约束保持）、错误边界（缺省/显式 ACCELERATION、非法/空 TYPE、缺/非法/非整数 DOF、缺/未知/空 AMPLITUDE、未知/重复选项、数据行、位于 `*MODAL DYNAMIC` 前及频率存储步内拒绝）与请求数组生命周期/模型入口校验；`tests/dynamics/test_dynamics_modal_base_motion.c` 与 `tests/core/test_core_base_motion.c` 更新用例及官方 `beamdy7bm` 自动比较（4 项 PASS）覆盖求解与输出；`*BASE MOTION` 在稳态步的既有测试与官方 `beamdy10bm` 保持通过。

## 阶段69 `*CONTACT PRINT` 接触能/接触力分量关键字更新

- 上表 `*CONTACT PRINT` 行按阶段69更新：数据行新增 `CELS`（别名 `CELST`）接触弹簧能量、`CNUM` 接触单元数量、`CF`/`CFN`/`CFS` 总/法向/切向接触力统计，可与 `CDIS`/`CSTR` 及别名混合；`FREQUENCY`、`SLAVE=`、`MASTER=` 选项和仅静力步内/重复定义/未知选项/未知面/步外/非静力拒绝规则保持；`FREQUENCY=0` 仍允许省略分量行并关闭输出；`TOTALS=YES` 等未知选项继续明确报错。`*CONTACT PRINT` 的任一分量（含新分量）与 `FREQUENCY!=0` 触发 `*CONTACT PAIR` 存在性校验；新分量输出使用同一 SLAVE/MASTER 面过滤，未给定过滤时统计全部非 TIED 接触对。
- 上表 `*CONTACT FILE` 行保持：`CELS`、`CNUM`、`CF`/`CFN`/`CFS` 仍明确报未实现（FRD 输出仅 `CDISP`/`CSTRESS` 及别名）。
- 阶段69实现接口：`src/input/input_output.c` 的 `parse_contact_print_data`、`src/input/input.c` 输出分量完整性与接触对校验、`include/analysis.h` 的 `contact_print_cels/cnum/cf/cfn/cfs`（含预载快照字段）、`src/contact/contact.c` 的接触能量/面积/法向填充、`src/output/output_contact.c` 的 `contact_print_selected`/`write_dat_contact_extended` 与 `src/output/output_dat.c` 的 `write_dat_contact_print` 调用。
- 阶段69测试登记：`tests/core/test_core_contact_print.c`（`test_contact_print_parser_positive`、`test_contact_print_parser_errors`、`test_contact_print_preload_snapshot`）覆盖混合/别名/零频率/频率与面过滤、空块/未知分量/`TOTALS=YES`/未知面/重复/步外/动力/频率/屈曲/模态动力拒绝、无接触对拒绝、`*CONTACT FILE` 新分量未实现错误与预载快照/步复位；`tests/contact/test_contact_energy_force.c` 与 `tests/contact/test_contact_output.c` 覆盖 CELS/CNUM/CF/CFN/CFS 解析、能量公式、DAT 块顺序/格式、摩擦符号平衡、过滤、未激活与 TIED 约定。


## 阶段70 `*EL FILE,PHS` 与 `*EL PRINT,PHS` 关键字更新

- 上表 `*EL FILE` 行按阶段70更新：数据行新增大小写不敏感的 `PHS`（稳态频响应力幅值/相位输出选择）；`PHS` 仅允许位于未结束 `*STEADY STATE DYNAMICS` 分析步的 `*EL FILE` 中（可与 `S`、`E`、`NOE` 同块或单独请求），静力/动力/频率/屈曲/模态动力等非稳态步明确报错；稳态步 `*EL FILE` 支持分量更新为 `E/S/PHS/NOE`，`PEEQ/ENER/CENT` 仍明确报错；`*EL FILE` 块结束完整性检查接受仅 `PHS`，空块/仅 `NOE` 仍报错；`OUTPUT=3D`、重复定义、稳态 `FREQUENCY=` 选项拒绝规则保持。`*EL PRINT` 的 `PHS` 数据项明确报“尚未实现”（不静默接受）。
- 输出格式与物理约定：稳态每频率点写 `PSTRESS` 12 分量块（块头 ` -4  PSTRESS    12    1`，分量行 `MAGXX/MAGYY/MAGZZ/MAGXY/MAGYZ/MAGZX` 与 `PHAXX/.../PHAZX`），每节点两行（6 幅值 + 6 相位，续行 ` -2`），幅值 `sqrt(re^2+im^2)`、相位与 `PDISP` 同规则（`<1e-10` 幅值相位 0、`|re|<1e-10` 相位 ±90 度、否则 `atan(im/re)` 转度并在实部为负时加 180 度），分量顺序 XX/YY/ZZ/XY/YZ/ZX，数值复用阶段66实/虚部位移线性结果节点平均应力；块顺序在 `PDISP` 之后（与旧 `frd.c` 一致）。
- 实现接口：`include/analysis.h` 的 `CcxAnalysisSpec.el_file_phs`、`src/input/input_output.c` 的 `parse_el_file_data`/`parse_el_print_data`、`src/input/input.c` 块结束完整性检查、`src/input/input_step.c` 第二分析步复位、`src/analysis/analysis.c` 非稳态模型校验、`src/analysis/analysis_eigen.c` 模态/屈曲拒绝、`src/analysis/analysis_modal.c`/`analysis_steady.c` 输出清除、`src/output/output_frd_steady.c` 的 `steady_frd_write_pstress_block` 与 `write_frd_steady_file` 调用。
- 阶段70测试登记：`tests/core/test_core_steady_phs.c`（解析正例/大小写/组合/仅 PHS/共存/缺省频率、非稳态与模态动力拒绝、`*EL PRINT PHS`/空块/仅 NOE/未知分量/`FREQUENCY=`/`OUTPUT=2D`/重复/`NSET` 拒绝、第二分析步与预载复位、非稳态模型校验拒绝/稳态允许）与 `tests/dynamics/test_dynamics_steady_phs.c`（桁架幅相象限/纯虚部/负实部/近零阈值与零分量、立方体多节点 12 分量与 STRESS/STRESSI 一致性、仅 PHS/S+PHS/NOE+PHS/PU+PHS 组合顺序与数量、块头/分量行逐字符、输出写入失败与非稳态拒绝）；官方 `beamdy20` 等既有算例回归保持通过。

## 阶段71 `*CONTACT PRINT,TOTALS` 与 `*CONTACT FILE,CELS` 关键字更新

- 上表 `*CONTACT PRINT` 行按阶段71更新：新增选项 `TOTALS=YES`/`TOTALS=ONLY`（大小写不敏感；互斥/冲突/重复选项、`TOTALS=NO`/空值/非已知值明确报错；`FREQUENCY`、`SLAVE`、`MASTER` 与仅静力步内/重复定义/未知选项/未知面/缺少分量行/无接触对规则保持）。数据行仍支持 `CDIS`/`CDISP`、`CSTR`/`CSTRESS`、`CELS`/`CELST`、`CNUM`、`CF`/`CFN`/`CFS`；`TOTALS=YES` 在逐从节点 `CELS` 块后追加总接触能块，`TOTALS=ONLY` 抑制 `CDIS`/`CSTR`/`CELS` 逐从节点块仅输出总接触能及 `CNUM`/`CF`/`CFN`/`CFS` 总量块；`CDIS`/`CSTR` 无额外总计块；总接触能为 SLAVE/MASTER 过滤后全部从节点接触能之和。实现接口 `handle_contact_print`、`parse_contact_print_data`、`write_dat_contact_print`、`output_contact.c` 的 `contact_print_total_energy`/`write_dat_contact_total_energy`、`CcxAnalysisSpec.contact_print_totals`/`CcxPreloadPrintSpec.contact_print_totals`。
- 上表 `*CONTACT FILE` 行按阶段71更新：数据行新增 `CELS` 标量接触弹簧能量（可与 `CDISP`/`CSTRESS` 及别名组合）；`CNUM`/`CF`/`CFN`/`CFS` 与未知分量仍明确报未实现；`FREQUENCY`、`OUTPUT=3D`、`NSET`、仅静力步内及既有错误规则保持。FRD 在 `CONTACT` 六分量块之后写出旧程序风格 `CELS` 块（块头 ` -4  CELS        1    1`、分量行 ` -5  CELS        1    1    0    0`、每唯一从节点一行 ` -1`+节点号+`%12.5E`+` -3`，节点值为各状态能量之和，未激活为 0，NSET 过滤复用接触文件节点规则，无状态时仅块头/块尾）。实现接口 `parse_contact_file_data`、`write_frd_contact_cels`、`write_frd_file`、`CcxAnalysisSpec.contact_file_cels`。
- 阶段71测试登记：`tests/core/test_core_contact_totals_cels.c`（解析正反例、大小写/冲突/非法值、组合、`*CONTACT FILE,CELS` 正反例与组合、预载快照/第二分析步复位/稳态与模态副本清除）与 `tests/contact/test_contact_output_totals_cels.c`（`TOTALS=YES/ONLY` DAT 块顺序/头/数值格式/总能量求和、过滤无匹配零值、未激活零能量、TIED 零状态、仅 CDIS/CSTR+ONLY 无输出、`*CONTACT FILE,CELS` FRD 块头/分量行/节点顺序/数值、与 `CONTACT` 六分量块共存、NSET 过滤、同节点多状态求和、网格不变、无状态空块与无效 NSET 错误）；更新 `tests/core/test_core_contact_print.c` 与 `tests/contact/test_contact_output.c` 旧断言。


## 阶段72 `*SECTION PRINT` 截面统计输出关键字更新

- 新增关键字 `*SECTION PRINT`（兼容 `*SECTIONPRINT`）：仅允许未结束的静力分析步内；必填 `SURFACE`/`NAME`，重复 NAME/SURFACE、未知/空选项、步外、动力/频率/屈曲/模态动力/稳态拒绝、含截面打印的静力预载步后接第二分析步拒绝。数据行支持大小写不敏感的 `SOF`/`SOM`/`SOAREA`（`SOAREA` 映射为 SOF，三者均输出旧程序完整统计块），`DRAG`/`FLUX` 报尚未实现，空数据行/未知标签/缺少分量行报错。`SURFACE` 必须为已定义非空 ELEMENT 表面且全部面属于支持的三维实体单元（`C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R`），节点面/壳面/二维/轴对称/梁/桁架表面明确报错，可复用接触表面。
- 实现接口：`src/input/input_section_print.c`（`handle_section_print`/`parse_section_print_data`/`finish_section_print_block`/`validate_section_print_final`）、`src/output/output_section_print.c`（`section_face_shape`/`section_face_rule`/`section_print_compute`/`write_section_print_block`/`write_dat_section_prints`）、`include/analysis.h`（`CcxSectionPrintRequest`/`ccx_analysis_spec_add_section_print`/`ccx_analysis_spec_clear_section_prints`）、`include/model.h`/`src/model/model_contact.c`（`ccx_model_validate_section_print_surface`）、`src/output/output_dat.c`（`format_fortran_e14_7` 改模块内共享、`write_dat_file` 调用截面块）、`src/input/input.c`/`input_internal.h`/`input_step.c`、`src/analysis/analysis.c`/`analysis_modal.c`/`analysis_steady.c`。`SOF`/`SOM`/`SOAREA` 均触发完整统计块，NAME 仅用于请求标识/去重，块标题沿用表面名与 `beamp.dat.ref` 一致。
- 阶段72测试登记：`tests/core/test_core_section_print.c`（`test_section_print_parser_positive`、`test_section_print_parser_errors`、`test_section_print_lifecycle`）与 `tests/solids/test_solids_section_print.c`（`test_section_print_solid_types`、`test_section_print_bending_and_torque`、`test_section_print_output_and_nonlinear`、`test_section_print_errors`）覆盖上述解析/错误/请求生命周期/表面校验/全部三维实体面解析统计/组合截面弯曲与扭矩/输出顺序与格式/与 NODE PRINT/FILE 共存/零应力/NLGEOM 当前构型/缺少应力/退化面，以及官方 `beamp` 比较。

## 阶段73各向异性平面壳材料关键字更新

- 上表 `*ELASTIC,TYPE=ANISOTROPIC/ORTHO/ORTHOTROPIC/ENGINEERING CONSTANTS` 行按阶段73更新：在既有实体单元支持之外，新增平面壳单元 `S3/S4/S4R/S6/S8/S8R` 支持（含温度相关矩阵数据）；材料坐标系固定为壳局部坐标轴，不新增 `*SHELL SECTION,ORIENTATION`，`*SHELL SECTION` 的 `ORIENTATION`/`COMPOSITE` 选项仍明确报不支持；`*SHELL SECTION` 仅支持 ELSET/MATERIAL/OFFSET/NODAL THICKNESS 的既有规则不变。桁架/梁/连接/非壳非实体单元仍保持各向异性弹性拒绝；壳 `*EXPANSION,TYPE=ORTHO/ORTHO.../ANISO` 仍明确拒绝（仅实体单元），壳各向异性弹性与 NLGEOM/材料非线性/接触/绑定组合仍明确拒绝。
- 实现接口：`src/elements/shell.c` 的 `shell_plane_stress_matrix`（改用 `ccx_elastic_solid_matrix(material,2,0,...)` 缩聚矩阵及面内索引 0/1/3）、新增静态 `shell_shear_modulus`（各向同性 `E/(2(1+ν))`，各向异性取 `D_xz,xz`/`D_yz,yz` 对角元平均）；`src/input/input_material.c` 的 `input_validate_anisotropic_rules` 与 `src/analysis/analysis.c` 的 `ccx_analysis_validate_model` 允许 `CCX_CATEGORY_SHELL` 通过各向异性弹性校验，错误消息更新为“只支持实体单元和壳单元”；`src/materials/material.c` 的 `ccx_elastic_axial` 错误消息明确排除桁架/梁等非实体非壳单元。
- 阶段73测试登记：`tests/structures/test_structures_shell_anisotropic.c` 覆盖三类各向异性壳解析与拒绝边界、解析解/极限一致性/剪切与弯曲/整体变换/温度与热膨胀/DAT 与 FRD 输出；`tests/core/test_core_parsers.c` 的 `aniso_shell.inp` 拒绝断言改为接受并检查材料类型。


## 阶段74 `*STEADY STATE DYNAMICS,HARMONIC=NO` 与时间振幅边界关键字更新

- 上表 `*STEADY STATE DYNAMICS` 行按阶段74更新：`HARMONIC=YES`（缺省）保持既有 2..4 字段数据行与行为不变；`HARMONIC=NO` 数据行严格读取 7 个字段 `fmin,fmax,ndata,bias,nfour,tmin,tmax`（`fmin>=0`、`fmax>=fmin`、`ndata>=1` 整数、`bias>0`、`nfour` 为 1..100000 整数、`tmax>tmin`；字段数/空/非数值/非有限/范围错误明确报错）；仍仅允许位于未结束 `*STEP` 的第二分析步且前接 `*FREQUENCY,STORAGE=YES`，重复/同步其他分析类型/`*STEP,INC`/预载/非线性/接触/绑定/温度/离心等既有拒绝规则保持；`HARMONIC=NO` 接受时间周期指定位移与外载并输出时间历史位移/反力块，输出请求与拒绝边界见 features/physics。
- 上表 `*BOUNDARY` 行按阶段74更新：`*STEADY STATE DYNAMICS,HARMONIC=NO` 步内接受 `*BOUNDARY,AMPLITUDE=步前已定义振幅名`，按时间振幅（周期 `[tmin,tmax]` 采样）作为覆盖记录保存，不修改模型全局零约束；已有全局零约束保持、未约束自由度补零固定、全局非零/已有振幅/重复冲突/未知振幅拒绝规则保持；`HARMONIC=YES` 稳态步内 `*BOUNDARY,AMPLITUDE` 继续明确报“不支持振幅”；非稳态步 `*BOUNDARY,AMPLITUDE` 既有规则不变；无振幅 `*BOUNDARY` 在 `HARMONIC=NO` 步内按常数时间历史（仅直流）覆盖。
- `*NODE PRINT` 在 `HARMONIC=NO` 步内支持多个块与 `U/ROT/RF`，按每个时间点写 DAT 时间块；`*BASE MOTION` 在 `HARMONIC=NO` 步内明确报不支持；`*NODE FILE`/`*EL FILE`/`*EL PRINT` 在 `HARMONIC=NO` 稳态步内明确报不支持（`HARMONIC=YES` 既有支持保持）；`LOAD CASE=2` 虚部载荷与 `HARMONIC=NO` 组合在分析入口明确报不支持；`*CLOAD`/`*DLOAD`/`*DSLOAD` 的 `AMPLITUDE` 在 `HARMONIC=NO` 下按时间求值。
- 阶段74实现接口：`src/input/input_steady.c`（`parse_steady_state_data`/`handle_steady_state`）、`src/input/input_load.c`（`handle_boundary`/`apply_steady_boundary`）、`src/input/input_step.c` 与 `src/analysis/analysis.c`（`steady_state_harmonic`/`steady_state_time_points`/`steady_state_tmin`/`steady_state_tmax` 初始化、复位与覆盖振幅接口）、`src/analysis/analysis_steady_nonharmonic.c`（`ccx_analyze_steady_state_nonharmonic`）、`src/analysis/analysis_steady_boundary.c`（`ccx_steady_build_nonharmonic_boundary_bases`）、`src/output/output_steady.c`（非简谐时间块输出）。
- 阶段74测试登记：`tests/core/test_core_steady_harmonic_no.c` 覆盖 7 字段解析/范围错误、`HARMONIC=YES` 回归、`*BOUNDARY,AMPLITUDE` 正反例与常值覆盖、`*BASE MOTION`/`*NODE FILE`/`*EL PRINT` 拒绝与缺前步；`tests/dynamics/test_dynamics_steady_harmonic_no.c` 覆盖单自由度时间周期边界/外载解析响应与无阻尼共振奇异；官方 `beamdy11`/`beamdy12`/`beamdy13` 比较见 tests.md。


## 阶段75平面壳 `*EXPANSION,TYPE=ORTHO/ANISO` 关键字更新

- 上表 `*EXPANSION` 行按阶段75更新：`TYPE=ORTHO/ORTHOTROPIC/ANISO/ANISOTROPIC`（含常值/温度数据点与 `ZERO`）除实体单元外现支持平面壳 `S3/S4/S4R/S6/S8/S8R`，材料轴固定壳局部坐标轴；壳允许 `*ELASTIC` 各向同性/各向异性/正交/工程常数与任意 `*EXPANSION` 类型组合，`TYPE=ISO` 既有结果不变；壳 ORTHO/ANISO 膨胀仍与接触/绑定、塑性/循环硬化/蠕变/超弹性/泡沫、NLGEOM/非线性静力组合拒绝；桁架/梁/连接等非实体非壳单元仍拒绝；二维实体面外剪系数 `αxz/αyz` 非零仍拒绝；壳膜热响应只取热应变面内分量 `(strain[0],strain[1],strain[3])`（`αzz/αxz/αyz` 不进入壳膜热响应）。
- 实现接口：`src/input/input_material.c` 的 `input_validate_anisotropic_rules` 与 `src/analysis/analysis.c` 的 `ccx_analysis_validate_model` 允许 `CCX_CATEGORY_SHELL`；`src/elements/shell_loads.c` 的 `ccx_shell_thermal_load` 使用 `thermal_membrane={strain[0],strain[1],strain[3]}`；`src/elements/shell.c` 的 `ccx_shell_integration_results` 扣除面内热应变含工程剪应变 `strain[3]`；`src/analysis/analysis.c` 的 `analysis_resolve_element_material` 写入逐分量 secant `expansion_vector`（调用 `ccx_elastic_thermal_strain_temperature`）。
- 阶段75测试登记：`tests/core/test_core_anisotropic_expansion.c` 将壳 ANISO 膨胀旧拒绝断言改为接受并检查类型/系数（桁架/梁拒绝保持）；`tests/structures/test_structures_shell_anisotropic.c` 将旧壳 ORTHO 拒绝改为接受，并新增 `test_shell_anisotropic_expansion` 覆盖自由正交膨胀、`αxy` 约束热应力与 DAT/FRD、积分点热应变/零应力、温度相关 ORTHO secant 膨胀、NLGEOM 与桁架拒绝代表用例。


## 阶段76 `*SHELL SECTION,ORIENTATION` 关键字更新

- 上表 `*SHELL SECTION` 行按阶段76更新：新增选项 `ORIENTATION=名称`（大小写不敏感；名称须已由 `*ORIENTATION` 定义，允许矩形常量方向含额外旋转及 `*DISTRIBUTION` 分布方向；未知/空值/重复/非法选项明确报错；圆柱方向 `SYSTEM=CYLINDRICAL` 与壳组合明确报错）；与 `ELSET`/`MATERIAL`/`OFFSET`/`NODAL THICKNESS` 组合允许，仍须位于 `*STEP` 之前；未给 ORIENTATION 时材料轴保持壳局部坐标轴；`*SHELL SECTION,COMPOSITE` 及层合壳仍明确报不支持；各向同性材料/各向同性膨胀带 ORIENTATION 不改变结果，仅各向异性/正交/工程常数弹性与 ORTHO/ANISO 热膨胀使用旋转材料方向。方向定义仍沿用 `*ORIENTATION`（矩形/圆柱/额外旋转）与 `*DISTRIBUTION` 既有解析/模型规则，不改变 `*SOLID SECTION` 方向行为。
- 实现接口：`include/model.h` 的 `ccx_model_add_shell_section_oriented`（`CcxSection.orientation_index`，旧 `ccx_model_add_shell_section_nodal_offset` 为零方向包装）；`src/input/input_section.c` 的 `handle_shell_section`/`parse_shell_section_data`；`include/shell.h` 的 `CcxShellGeometry.material_axes`/`has_material_axes` 与 `ccx_shell_geometry_set_material_axes`/`ccx_shell_geometry_set_orientation`/`ccx_shell_geometry_apply_section_orientation`/`ccx_shell_geometry_material_rotation`；`src/elements/shell_orientation.c` 的 `shell_thermal_strain`；`src/elements/shell.c` 的 `shell_plane_stress_matrix`/`shell_shear_modulus` 方向旋转与 `ccx_shell_stiffness`/`ccx_shell_integration_results`；`src/elements/shell_loads.c` 的 `ccx_shell_thermal_load`；`src/analysis/analysis.c`/`dynamics_system.c`/`nlgeom_kinematics.c` 壳几何方向接入。
- 阶段76测试登记：`tests/structures/test_structures_shell_orientation.c`（439 行，3 个测试函数：解析正例与未知/圆柱/COMPOSITE 负例；90 度静力解析、30 度能量旋转、横向剪切能；分布方向逐单元材料轴、正交膨胀自由/约束旋转、各向同性膨胀回归与模态特征值回归）与 `tests/structures/test_structures_shell_anisotropic.c` 旧壳 ORIENTATION 拒绝断言更新；`Makefile`、`tests/structures/test_structures_common.h`、`test_structures_main.c` 登记。


## 阶段77壳截面圆柱材料方向 `*SHELL SECTION,ORIENTATION` 关键字更新

- 上表 `*SHELL SECTION` 与 `*ORIENTATION` 行按阶段77更新：`*SHELL SECTION,ORIENTATION=名称` 现接受已定义 `*ORIENTATION,SYSTEM=CYLINDRICAL` 方向（阶段76仅接受矩形常量/分布方向）；圆柱方向第一数据行前三点 `p0`、后三点 `p1`，轴向 `(p1-p0)` 归一化且长度须大于 `1e-12`，退化/非有限/额外旋转/`*DISTRIBUTION` 分布引用等校验沿用阶段53规则；`*SHELL SECTION,COMPOSITE`/未知方向/空值/非法选项保持明确报错，`*SOLID SECTION` 圆柱方向行为不变，矩形/分布方向保持阶段76规则。壳截面圆柱方向在 `CcxSection.orientation_index` 保存方向索引，壳几何保存轴向原点/归一化轴向并按积分点参考构型整体坐标逐点求径向/环向/轴向材料轴，无方向/矩形/分布保持原行为。
- 实现接口：`src/input/input_section.c` 的 `handle_shell_section` 接受圆柱方向；`src/model/model_section.c` 的 `ccx_model_add_shell_section_oriented` 移除圆柱方向拒绝；`include/shell.h` 的 `CcxShellGeometry.material_cylindrical_defined`/`material_axis_origin`/`material_axis_direction`、`ccx_shell_geometry_set_cylindrical_orientation`、`ccx_shell_geometry_material_rotation_at`；`src/elements/shell_orientation.c` 的 `ccx_shell_geometry_apply_section_orientation` 按坐标系类型分派、`shell_thermal_strain` 按积分点旋转；`src/elements/shell.c` 的 `shell_shape_global_point`/`shell_plane_stress_matrix`/`shell_shear_modulus`/`ccx_shell_stiffness`/`ccx_shell_integration_results`；`src/elements/shell_loads.c` 的 `ccx_shell_thermal_load`；`src/analysis/analysis.c`/`dynamics_system.c`/`nlgeom_kinematics.c` 既有壳几何构造复用路径。
- 阶段77测试登记：`tests/structures/test_structures_shell_orientation.c` 解析测试更新为圆柱方向接受正例（轴归一化/方向索引）与退化轴/COMPOSITE 负例，新增 `test_shell_orientation_cylindrical` 覆盖逐点旋转矩阵、单积分点 S3 刚度与结果手算、S4 四高斯点方向变化应力手算、圆柱方向正交自由热膨胀与各向同性模态回归；`test_structures_common.h`/`test_structures_main.c` 登记。
## 阶段78模态动力 `*BOUNDARY,AMPLITUDE` 关键字更新

- 上表 `*BOUNDARY` 行按阶段78更新：在未结束的 `*MODAL DYNAMIC` 分析步内接受 `*BOUNDARY,AMPLITUDE=步前已定义振幅名`（大小写不敏感、节点号或节点集、自由度 1..6、数值有限与既有 `*BOUNDARY` 校验一致），作为步内时间周期指定位移覆盖保存到 `CcxAnalysisSpec.steady_boundary_overrides`（记录节点索引、自由度、value 与 amplitude_index），不修改模型全局零约束，前导 `*FREQUENCY,STORAGE=YES` 仍按零约束求特征值；目标自由度必须已在模型中固定为零且不带振幅，未固定/既有振幅/全局非零明确报错；未知振幅、非有限值、重复同值幂等、异值/异振幅冲突按既有规则处理；同一步支持多条覆盖记录与不同振幅/数值组合；每新 `*STEP` 清空、请求释放与频率/稳态/模态求解副本清理；无 `AMPLITUDE` 的模态动力 `*BOUNDARY` 既有规则保持；非模态动力步 `*BOUNDARY,AMPLITUDE` 既有规则不变（稳态 `HARMONIC=NO` 阶段74支持、`HARMONIC=YES` 拒绝等）。
- 上表 `*MODAL DYNAMIC` 行按阶段78扩展：除 `*BASE MOTION,TYPE=DISPLACEMENT` 外，步内接受 `*BOUNDARY,AMPLITUDE` 覆盖既有零约束固定自由度，与 `*BASE MOTION` 按线性叠加，支持 `*NODE PRINT`/`*NODE FILE` 既有模态动力输出、模态阻尼/全局 Rayleigh、初始条件与 `*CLOAD`/`*DLOAD`/`*DSLOAD` 共存；仍拒绝非零无振幅 `*BOUNDARY`、预载/非线性/接触/温度/几何非线性/模型修改卡片及既有模态动力限制。
- 实现接口：`src/input/input_load.c` 的 `apply_modal_dynamic_boundary` 与 `parse_boundary_data` 分派；`src/analysis/analysis_modal_base.h/.c` 的 `CcxModalBaseBasis.kind`、`modal_base_build_basis`、`modal_base_validate_override`、`ccx_modal_build_base_bases`；`src/analysis/analysis_modal.c` 的 `has_base_motion` 条件与超阻尼线性载荷特解修正；`src/analysis/analysis.c` 既有覆盖数组清空/释放/追加接口复用；`Makefile` 未修改。
- 阶段78测试登记：`tests/core/test_core_modal_base_motion.c` 新增 `test_modal_boundary_override_parser`；`tests/dynamics/test_dynamics_modal_base_motion.c` 新增 `test_modal_boundary_override_sdof`；共享头与入口登记；官方 `beamdy7`、`beamdy2`–`beamdy6` 比较见 tests.md。

## 阶段79绑定接触梁算例 `*TIE` 选项验证更新

- 上表 `*TIE` 行及阶段7/15/40 绑定说明按阶段79验证补充：通过官方 `beamptied1`（缺省 `ADJUST`）、`beamptied1noadjust`（`ADJUST=NO,POSITION TOLERANCE=0.15`）、`beamptied2`（面从面）三算例确认 `ADJUST=YES/NO` 默认与显式语义、`POSITION TOLERANCE` 阳性校验、节点/面从面投影与线性静力绑定罚函数路径可用，相关解析与模型代码无需修改。
- 比较脚本与输出格式：新增 `tests/compare_contact_examples.py` 兼容官方无列标题位移块与当前 `node vx vy vz` 标题行；应力只按单元平均比较（C3D20R 积分点顺序与官方 3/4、7/8 互换）；未新增关键字或选项，未修改生产 C 源码与 `Makefile`。
- 计数与验证：自建断言保持 49396 项；官方算例 57→60 个、脚本实际 PASS 比较 129→135 项、`make test` 总 PASS 行 133→139（含阶段9集成检查 4 行）；普通干净构建、ASan/UBSan 完整构建测试与恢复普通干净构建复测均通过；未创建提交或推送。

## 阶段80稳态频响 `*NODE FILE`/`*EL FILE` 过滤选项关键字更新

- 上表 `*NODE FILE` 行按阶段80更新：在未结束的 `*STEADY STATE DYNAMICS`（`HARMONIC=YES`）分析步内新增支持 `NSET=节点集名` 与 `FREQUENCY=n`（与既有 `OUTPUT=3D` 任意组合，选项名/集合名大小写不敏感）；`NSET` 必须引用已定义且非空的节点集合（空值/过长/不存在/空集/重复选项/重复块明确报错），保存到 `CcxAnalysisSpec.node_file_nset`；`FREQUENCY` 为非负整数 `0..INT_MAX`（负数/非整数/空值/超限/重复选项报错），保存到 `node_file_frequency`，默认 1，n>=1 每 n 个频率点（索引 0,n,2n,...）输出节点块、n=0 关闭节点结果块；非稳态步 `NSET` 仍按未知选项拒绝，非稳态 `FREQUENCY` 既有语义不变；`HARMONIC=NO` 稳态步仍拒绝 `*NODE FILE`；`NSET` 只过滤节点块（DISP/DISPI/ROT/ROTI/FORC/FORCI/PDISP），按模型节点顺序写选中节点并令块头节点数=过滤后数量。
- 上表 `*EL FILE` 行按阶段80更新：在未结束的 `*STEADY STATE DYNAMICS`（`HARMONIC=YES`）分析步内新增支持 `ELSET=单元集名` 与 `FREQUENCY=n`（与 `OUTPUT=3D` 任意组合，大小写不敏感）；`ELSET` 必须引用已定义且非空的单元集合（空值/过长/不存在/空集/重复选项/重复块明确报错），保存到 `CcxAnalysisSpec.el_file_elset`；`FREQUENCY` 规则与 `*NODE FILE` 相同，保存到 `el_file_frequency`，n>=1 每 n 个频率点输出单元结果块、n=0 关闭；非稳态 `ELSET` 仍按未知选项拒绝，`*EL FILE,NSET` 继续按未知选项拒绝；`HARMONIC=NO` 仍拒绝 `*EL FILE`；`ELSET` 只过滤单元结果块（STRESS/STRESSI、TOSTRAIN/TOSTRAII、PSTRESS），以选中单元全部节点并集去重后按模型节点顺序输出，块头节点数=并集节点数；节点块不受其影响。
- 实现接口：`include/analysis.h` 新增 `node_file_nset`/`el_file_elset`；`src/input/input_output.c` 的 `handle_node_file`/`handle_el_file` 与选项重复计数辅助；`src/input/input.c` 的 `validate_steady_file_filters` 解析末校验；`src/input/input_step.c` 第二分析步复位；`src/analysis/analysis_steady.c`/`analysis_modal.c` 输出副本清除；`src/output/output_frd_steady.c` 过滤集合构造与全部稳态 FRD 块/块头写出路径。
- 阶段80测试登记：`tests/core/test_core_steady_file.c`（新增过滤正例保存检查、第二分析步清空集合与频率复位、非法频率/未知集合/HARMONIC=NO 拒绝；更新旧稳态 FREQUENCY 拒绝断言）与 `tests/core/test_core_steady_phs.c`（旧 FREQUENCY 拒绝改为非法负值拒绝）；`tests/dynamics/test_dynamics_steady_frd.c` 新增 `test_steady_frd_filters`（两个 C3D8 单元模型上 NSET/ELSET/FREQUENCY 联合与独立效果、块头节点数/行顺序/数值、与未过滤对应块一致、空集合/未知集合输出错误），并更新旧稳态 FREQUENCY 拒绝断言。

## 阶段81复合层合壳关键字更新

- 上表 `*SHELL SECTION` 行按阶段81更新：新增无值选项 `COMPOSITE`，与 `ELSET` 组合使用、与 `MATERIAL` 互斥（同时给出报 `*SHELL SECTION,COMPOSITE 与 MATERIAL 互斥`），与 `OFFSET`/`NODAL THICKNESS` 组合明确报暂不支持，可带截面默认 `ORIENTATION=名称`（未知方向报错）；`COMPOSITE` 后每层一行 3 或 4 字段 `厚度[,积分点数],材料名[,方向名]`，按逗号保留空字段解析：厚度必须正有限、积分点为空或 1~100 整数、材料名必须已定义、方向名非空时必须已定义、层数 1~100；空截面/字段数非 3/4/非法厚度/非法积分点/未知材料/未知方向/重复截面/`*STEP` 后位置/选项带值明确报错；`COMPOSITE` 不用 `MATERIAL`，总厚度为各层厚度之和；非 COMPOSITE 的 `MATERIAL`/`OFFSET`/`NODAL THICKNESS`/`ORIENTATION` 及单行厚度规则保持不变。
- 上表 `*SHELL SECTION` 组合限制按阶段81更新：复合层合壳支持线性静力、静力预载、模态、隐式/显式动力及 `*CLOAD`/`*DLOAD` 压力/重力/离心/温度载荷；与 `*STEP,NLGEOM`、任何材料非线性（`*PLASTIC`/`*CYCLIC HARDENING`/`*CREEP`/`*HYPERELASTIC`/`*HYPERFOAM`）、接触/绑定、`*BUCKLE`、`*MODAL DYNAMIC`、`*STEADY STATE DYNAMICS` 组合明确报错；层材料支持各向同性/各向异性/正交各向异性/工程常数线弹性及 ISO/ORTHO/ANISO 热膨胀（温度相关数据按单元平均温度解析副本），但不支持非线性层材料。

## 阶段82模态动力 `*EL PRINT` 选项与标签更新

- 上表 `*EL PRINT` 行按阶段82更新：新增大小写不敏感选项 `TOTALS=YES|ONLY`（非法/空/重复选项报错）；本阶段支持 `TOTALS=ONLY`，`TOTALS=YES` 明确报暂未实现。数据标签新增 `ELSE`（总内能）、`ELKE`（总动能）、`EVOL`（总体积），仅允许位于未结束 `*MODAL DYNAMIC` 分析步且必须配合 `TOTALS=ONLY`（不写逐单元能量块）；无 `TOTALS` 或 `TOTALS=YES` 下使用这些标签、非模态动力步（静力/动力/频率/屈曲/稳态/非线性）使用总量输出均明确报错。`ELSET` 用于总量求和的单元集合选择（空/不存在/过长沿用既有报错），`FREQUENCY` 沿用单元打印输出间隔并控制总量块输出，`GLOBAL` 仍只支持 `GLOBAL=YES`；`S`/`E`/`PEEQ`/`CENT`/`COORD` 既有规则及混合输出行为保持；`TOTALS=ONLY` 下既有 `S/E/PEEQ/CENT` 逐单元块不被抑制（与旧程序仅对总量标签使用 ONLY 字符的做法一致）。
- 上表 `*MODAL DYNAMIC` 行按阶段82更新：新增选项 `SOLVER=ITERATIVE SCALING` 或 `SOLVER=ITERATIVE CHOLESKY`（大小写不敏感，空值与未知 solver 明确报错），仅作为线性求解器选择接受，本实现使用内部求解器，选项不影响物理结果；`DIRECT` 选项既有规则不变。
- 实现接口：`include/analysis.h` 的 `CcxAnalysisSpec.el_print_else/elke/evol/totals` 与 `CcxStaticResult.dynamic_total_internal_energy/dynamic_total_kinetic_energy/dynamic_total_volume`；`src/input/input_output.c` 的 `parse_el_print_data`/`handle_el_print`；`src/input/input_step.c` 的 `handle_modal_dynamic` 与第二分析步复位；`src/analysis/analysis_modal.c` 总量计算与频率副本清除；`src/analysis/analysis_steady.c`/`analysis_eigen.c` 输出拒绝与清理；`src/analysis/dynamics_state.c` 输出步长判定；`src/output/output_dynamic.c` 总量块写出。
- 阶段82测试登记：`tests/core/test_core_modal_dynamic.c` 新增 `TOTALS`/`ELSE/ELKE/EVOL`/`SOLVER` 解析正反例；`tests/dynamics/test_dynamics_modal.c` 新增 `test_modal_dynamic_energy_totals`；官方 `beamdy1` 比较见 tests.md。

## 阶段83 `*EL PRINT,TOTALS=YES` 关键字更新

- 上表 `*EL PRINT` 行按阶段83更新：`TOTALS=YES` 在未结束且前一分析步为 `*FREQUENCY,STORAGE=YES` 的 `*MODAL DYNAMIC` 线性弹性步内接受，含义为逐单元块后接总量块（`TOTALS=ONLY` 仅总量块，既有行为不变）；`ELSE`/`ELKE`/`EVOL` 配合 `TOTALS=YES` 或 `ONLY` 均可，仍仅限模态动力；`TOTALS=YES` 与非能量标签（`S`/`E`/`PEEQ`/`CENT`/`COORD`）混用明确报错“仅支持 ELSE/ELKE/EVOL”，用于非模态动力分析步仍明确报错。非法/空/重复 `TOTALS`、无 `TOTALS` 使用能量标签、未知标签、`ELSET` 不存在/过长、`FREQUENCY` 解析、`GLOBAL=YES` 限制均保持阶段82规则；`ELSET` 选择参与逐单元与总量计算的单元，未指定为全部。
- 输出约定：逐单元块标题对齐旧程序 `internal energy (element, energy) for set ... and time ...`、`kinetic energy (elem, energy) for set ...`、`volume (element, volume) for set ...`，数据行 `%10单元号 %13.6E`；逐单元块按模型单元顺序仅输出选中单元，随后写既有 `total internal energy`/`total kinetic energy`/`total volume` 总量块（`%20.6E`）。
- 实现接口：`include/analysis.h` 的 `CcxStaticResult.dynamic_element_internal_energy/kinetic_energy/volume`；`src/input/input_output.c` 的 `parse_el_print_data`/`handle_el_print`；`src/analysis/analysis_modal.c` 的 `modal_snapshot_energy_totals`/`modal_fill_energy_totals`；`src/analysis/analysis_results.c` 的 `ccx_static_result_free`；`src/output/output_dynamic.c` 的逐单元与总量写出辅助。
- 阶段83测试登记：`tests/core/test_core_modal_dynamic.c` 更新 `TOTALS=YES` 正例（保存三标签与模式）并新增静力 `TOTALS=YES`、模态动力 `TOTALS=YES`+`S` 混用负例，能量标签无 `TOTALS` 错误文本更新；`tests/dynamics/test_dynamics_modal.c` 的 `test_modal_dynamic_energy_totals` 扩展双 C3D8 `TOTALS=YES` 逐单元/总量一致性、DAT 标题与行格式、未选单元不输出及仅 `ELSE` 不分配其他数组。


## 阶段84分布耦合 `*COUPLING`/`*DISTRIBUTING` 关键字更新

- 上表 `*COUPLING` 行按阶段84更新：选项 `REF NODE`、`SURFACE`、`CONSTRAINT NAME` 保持，`REF NODE` 必须引用已定义且不与单元连接、不属于任何表面的节点，`SURFACE` 必须引用已定义非空 `TYPE=ELEMENT` 三维实体面表面；`ORIENTATION=` 及未知选项继续明确报未支持（“不支持选项”）；关键字后必须紧跟 `*KINEMATIC` 或 `*DISTRIBUTING` 之一（其它关键字报“*COUPLING 之后必须紧跟 *KINEMATIC 或 *DISTRIBUTING”，输入结束缺失报错），并位于 `*STEP` 前。同一模型内参考节点重复或非空约束名重复明确报错（KINEMATIC/DISTRIBUTING 共用耦合登记）。
- 新增 `*DISTRIBUTING` 关键字：必须紧跟 `*COUPLING` 且位于 `*STEP` 前；不带选项，`CYCLIC SYMMETRY`/`CYCLICSYMMETRY` 明确报未支持，其它未知选项明确报错；数据行 0 到多行 `起始自由度[,终止自由度]`，严格要求整数且 4≤起始≤终止≤6，非整数、越界、范围逆序、重复自由度明确报错，空数据表示仅平移耦合；块在下一关键字或文件结束时提交计算权重/主惯量轴/系数并登记模型分布耦合。参考节点节点面/壳面/二维/轴对称/梁/桁架表面明确报错；仅接受三维实体 C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R 表面（面节点 3/4/6/8）。
- 独立关键字 `*DISTRIBUTING COUPLING` 明确报尚未实现。
- `*CLOAD` 作用在分布耦合参考节点（直接节点号或节点集合成员）时按阶段84分布系数转换为表面节点 `1..3` 方向等效集中力，保留原振幅与 `LOAD CASE`；使用未被 `*DISTRIBUTING` 选择的参考节点转动自由度 `4..6` 明确报错；参考节点上不再保留集中载荷。`*BOUNDARY`、`*TEMPERATURE`、初始温度/初始位移/初始速度、`*EQUATION`/运动耦合、`*RIGID BODY`、预载残留载荷等作用于参考节点明确报错。
- 实现接口：`include/model.h` 的 `CcxCouplingDefinition`/`CcxDistributingCoupling` 与 `ccx_model_add_coupling_definition`/`ccx_model_add_distributing_coupling`/`ccx_model_expand_distributing_load`/`ccx_model_validate_distributing_couplings` 等；`src/input/input_coupling.c` 的 `handle_distributing`/`parse_distributing_data`/`finish_distributing_block`/`validate_distributing_spec_uses`；`src/model/model_coupling.c` 的权重/主惯量轴/系数与载荷转换；`src/elements/solid_face.c/.h` 的共享面形函数与积分规则；`src/input/input_load.c` 的 `apply_cload_node`。历史关键字表原文保留，以本节为准。

## 阶段85 Johnson-Cook `*PLASTIC`/`*RATE DEPENDENT` 关键字更新

- 上表 `*PLASTIC` 行按阶段85更新：新增 `HARDENING=JOHNSON COOK`（`HARDENING=JOHNSONCOOK` 等价，大小写与选项内空格不敏感）；数据行恰为一行 `A,B,n,m[,Tmelt[,Ttransition]]`（4～6 字段；4 无热软化，5 字段 `Ttransition=0`，6 字段同时给出；字段不足/多余、非有限、`n<=0`、`m<=0`、`A<=0`、`B<0` 报错；第二行数据报错）。要求同一材料已有各向同性 `*ELASTIC`，拒绝与各向异性/正交/工程常数弹性、`*CREEP`、`*HYPERELASTIC`/`*HYPERFOAM`、`*CYCLIC HARDENING` 组合及重复定义；材料名不强制改名。`USER` 等其它硬化仍明确拒绝；普通 `*PLASTIC` 常值/温度曲线、`ISOTROPIC/KINEMATIC/COMBINED` 规则保持。
- 新增 `*RATE DEPENDENT` 关键字：位于 `*STEP` 前、同一材料 `*MATERIAL` 后、各向同性 `*ELASTIC` 与 JC `*PLASTIC` 之后；选项仅接受 `TYPE=JOHNSON COOK`（`JOHNSONCOOK` 等价，大小写不敏感），缺省 TYPE、其他 TYPE、未知选项明确报错；数据行恰为一行 `C,epsdot0`（有限、`C>=0`、`epsdot0>0`，字段不足/多余/非有限报错），重复定义报错；缺少 JC `*PLASTIC`、先于 `*PLASTIC` 或用于普通 J2 塑性/无塑性材料明确报错；JC `*PLASTIC` 缺 `*RATE DEPENDENT` 或反之在解析末/模型校验报错。实现接口：`include/model.h` 字段/枚举/API、`src/model/model_material.c` 参数校验保存、`src/input/input_internal.h` `BLOCK_RATE_DEPENDENT` 与声明、`src/input/input_material.c` 解析、`src/input/input.c` 关键字/数据分派、材料上下文与解析末校验。历史关键字表原文保留，以本节为准。

## 阶段86 `*MODAL DYNAMIC`、`*TIME POINTS` 与 `*NODE PRINT` 关键字更新

- 上表 `*MODAL DYNAMIC` 行按阶段86更新：选项新增 `DIRECT=NO`（自适应时间步；无值/`YES` 固定步长，未知值报错）、`DELTMX=值`（正有限数，缺省 `1e30`，仅允许与 `DIRECT=NO` 同时使用，否则报错）与 `STEADY STATE`/`STEADYSTATE`（无值、大小写及选项内空白不敏感，重复压缩名冲突报错；`STEADY STATE=值` 报错）；`SOLVER=` 与固定步长规则保持。`STEADY STATE` 数据行读 `tinc,precision[,tmin[,tmax]]`，第二字段为相对位移精度 `>0`，总时间名义 `1e10`；普通数据行 `tinc,tper[,tmin[,tmax]]` 保持。`DIRECT=NO`/`STEADY STATE` 与 `*BASE MOTION` 或步内 `*BOUNDARY,AMPLITUDE` 组合在分析入口明确拒绝；`*STEP,INC` 上限适用于自适应与稳态循环。
- 新增 `*TIME POINTS` 关键字（位于所有 `*STEP` 前；大小写不敏感；支持多命名集合）：`NAME=名称` 必填非空且长度受 `CCX_NAME_MAX` 限制、重复名称报错；`GENERATE` 无值选项数据行恰为一行 `起始时间,终止时间,增量`（有限、起始非负、增量 `>0`、终止 `>=起始`，生成含端点且避免重复的时间点列表，生成数量过大报错）；非 `GENERATE` 每行 1～8 个时间值、非负有限且同一集合内严格递增；至少一行数据与至少一个时间点；`TIME=...`（含 `TIME=TOTALTIME`）明确报尚未实现，未知选项/空数据/多余 `GENERATE` 行/步后位置明确报错。实现：`src/input/input_time_points.c` 的 `handle_time_points`/`parse_time_points_data`/`finish_time_points_block`、`src/analysis/analysis_timepoints.c` 集合管理 API、`include/analysis.h` 的 `CcxTimePointSet` 与请求字段、`src/input/input_internal.h` 的 `BLOCK_TIME_POINTS`。
- 上表 `*NODE PRINT` 行按阶段86更新：新增 `TIMEPOINTS=名称`（大小写不敏感；仅允许未结束的 `*MODAL DYNAMIC,DIRECT=NO` 步内；`DIRECT=YES`/非模态动力步、空名称、未知集合、与 `FREQUENCY=` 同时出现均明确报错），保存于 `node_print_timepoints` 并在新步复位。使用 TIMEPOINTS 时自适应步长在时间点精确落点并仅保存时间点及步末快照，输出仍遵守既有 `INCREMENT` 与时间格式。
- `*EL PRINT`、`*CONTACT PRINT`、`*SECTION PRINT` 出现 `TIMEPOINTS` 选项时明确报本阶段尚未实现；其他既有选项/分量规则保持。历史关键字表原文保留，以本节为准。

## 阶段87 二维实体 `*SOLID SECTION,ORIENTATION` 关键字更新

- 上表 `*SOLID SECTION` 行按阶段87更新：`ORIENTATION=名称` 现允许用于二维实体 `CCX_CATEGORY_SOLID` 类型 `CPE3/CPE4/CPE4R/CPE6/CPE8`、`CPS3/CPS4/CPS4R/CPS6/CPS8`、`CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R`，仍拒绝桁架/梁/壳/连接等非实体；引用方向须已定义，未知方向/空值/非法选项规则保持；二维平面实体的矩形/分布方向须使局部 1、2 轴在整体 x-y 平面内且局部 3 轴沿整体 z（圆柱轴平行整体 z），轴对称实体只接受 `SYSTEM=CYLINDRICAL` 且轴向平行整体 y、轴原点位于整体 y 轴上，否则输入/模型/几何层明确报错；前向 ELSET 延迟截面仍仅支持无需数据行的三维实体截面（方向索引传递保持）。
- 上表 `*ORIENTATION` 与 `*DISTRIBUTION` 行按阶段87更新：矩形方向（含额外旋转）、分布方向名称引用及 `SYSTEM=CYLINDRICAL`（平面实体轴沿 z、轴对称轴沿 y 且过对称轴）均可通过 `*SOLID SECTION,ORIENTATION` 用于二维实体；圆柱方向额外旋转/分布引用仍拒绝；分布方向仍按单元集覆盖输入顺序最后命中优先，逐单元查询结果用于二维实体材料矩阵/热应变/沙漏方向旋转。
- 材料关键字 `*ELASTIC,TYPE=ANISOTROPIC/ORTHO/ORTHOTROPIC/ENGINEERING CONSTANTS` 与 `*EXPANSION,TYPE=ORTHO/ANISO` 与二维实体方向组合现允许（线性静力路径及静力预载）：温度相关各向异性矩阵按积分点温度插值后旋转，ORTHO/ANISO 热应变按同一方向余弦旋转；各向同性材料/各向同性膨胀施加方向数值不变；二维各向异性方向与塑性/循环硬化/蠕变/超弹性/泡沫/接触/绑定/`NLGEOM`/非线性静力的既有组合拒绝保持；二维 ANISO 面外剪系数 αxz/αyz 非零仍拒绝。
- 实现接口：`include/model.h` 的 `ccx_model_validate_solid_orientations`；`src/model/model_section.c` 的兼容检查与截面/方向校验；`include/material.h` 的 `ccx_elastic_matrix_plane_stress_condense`/`ccx_elastic_matrix_plane_stress_ezz`；`src/elements/solid_orientation.c` 的 `ccx_solid_geometry_set_orientation`/`ccx_solid_geometry_set_cylindrical_orientation`/`ccx_solid_orientation_axes_at`/`solid_material_full_matrix`；`src/elements/solid_geometry.c` 的 `solid_material_matrix`/`solid_hourglass_accumulate`；`src/elements/solid_loads.c` 的 `solid_point_thermal_strain`；`src/elements/solid_results.c` 平面应力 εzz 路径。历史关键字表原文保留，以本节为准。

## 阶段88 软化塑性与二维 Johnson-Cook 关键字更新

- 上表 `*PLASTIC` 与 `*CYCLIC HARDENING` 行按阶段88更新：屈服应力-等效塑性应变数据允许非单调（含负斜率软化）曲线，数据点屈服应力必须为正有限数、等效塑性应变严格递增、各温度段温度严格递增、首点应变为 0、常值与温度相关不可混用等既有规则保持；`src/model/model_material.c` 移除“只支持非软化曲线”的拒绝，`src/input/input_material.c` 解析和字段/温度列/曲线顺序校验不变。曲线线性外推得到非正或非有限屈服应力时在材料求值阶段明确报错。
- 上表 `*PLASTIC,HARDENING=JOHNSON COOK` + `*RATE DEPENDENT,TYPE=JOHNSON COOK` 行按阶段88更新：现同时支持三维实体与全部二维实体（平面应变 `CPE*`、平面应力 `CPS*`、轴对称 `CAX*` 的完全/减缩积分类型）的小应变 `*STATIC` 静力，平面应力使用既有 `*PLASTIC`/`*CREEP` 平面应力面外应变求解路径，`PEEQ` 输出沿用 `*EL PRINT`/`*EL FILE` 规则；仍拒绝二维 `NLGEOM`（保留“Johnson-Cook 塑性不支持 NLGEOM 几何非线性”消息）、二维材料方向/各向异性组合、接触/绑定、非实体、与 `*CREEP`/`*HYPERELASTIC`/`*HYPERFOAM`/`*CYCLIC HARDENING`/各向异性弹性/各向异性膨胀组合及 JC/rate 缺配或顺序错误。历史关键字表原文保留，以本节为准。

## 阶段89 线性扰动步 `*STEP,PERTURBATION` 关键字更新

- 上表 `*STEP` 行按阶段89更新：新增无值选项 `PERTURBATION`（大小写不敏感，写成 `PERTURBATION=值`、重复给出或未知选项明确报错）；仅允许作为第二分析步且必须在已完成的线性静力预载步之后，首步、前一 `*FREQUENCY,STORAGE=YES`/动力/模态动力/稳态/非静力步明确报错；当前步分析类型仅接受 `*FREQUENCY`，配合 `*STATIC`、`*DYNAMIC`、`*MODAL DYNAMIC`、`*STEADY STATE DYNAMICS`、`*BUCKLE` 或 `*FREQUENCY,STORAGE=YES` 均明确报错；与既有第二分析步限制（禁止 `NLGEOM`、材料非线性、非线性弹簧、接触/绑定、振幅、`*SECTION PRINT`）保持一致；`*FREQUENCY` 数据行第二字段频率下界（如 `10,0.01`）沿用既有解析。标志保存到 `CcxAnalysisSpec.perturbation`，每个新 `*STEP` 复位；未带 `PERTURBATION` 的静力预载后频率路径保持原行为。
- 实现接口：`include/analysis.h` 新增 `perturbation`；`src/input/input_step.c` 的 `handle_step` 增加选项校验/第二分析步前置校验/步复位并对 `*STATIC`/`*DYNAMIC`/`*FREQUENCY`/`*BUCKLE`/`*MODAL DYNAMIC` 增加扰动类型限制；`src/input/input_steady.c` 的 `handle_steady_state` 拒绝 PERTURBATION；`src/input/input.c` 的 `validate_final_state` 校验扰动步必须为 `*FREQUENCY`；`include/element.h` 新增 `ccx_solid_initial_displacement_stiffness`，`src/elements/solid_stiffness.c` 实现预载位移二阶切线增量，`src/analysis/analysis_eigen.c` 在 `spec->perturbation` 三维实体预载路径调用。官方比较脚本 `tests/compare_stage4_examples.py`、`tests/run_official_eigen.sh` 新增 `beamf2`/`beamf3`，`tests/compare_modal_dynamic_examples.py`、`tests/run_official_dynamics.sh` 新增 `beamdy18`。
- 阶段89测试登记：`tests/core/test_core_perturbation.c` 覆盖 `*STEP,PERTURBATION` 正例与各类拒绝；`tests/eigen/test_eigen_perturbation.c` 覆盖斜桁架频率平方-轴力线性解析与既有预载路径一致；`tests/structures/test_structures_perturbation.c` 覆盖三维实体均匀预载初始位移切线增量；共享头/入口/`Makefile` 已登记。历史关键字表原文保留，以本节为准。

## 阶段90 分布耦合方向、独立分布耦合与节点打印总计关键字更新

- 上表 `*COUPLING` 行按阶段90更新：新增 `ORIENTATION=名称` 选项，仅允许与紧随的 `*DISTRIBUTING` 组合（与 `*KINEMATIC` 组合明确报尚未支持）；方向必须已定义，空值/未知方向/引用 `*DISTRIBUTION` 的方向明确报错；方向保存到分布耦合定义，用于参考节点载荷和力矩的局部方向变换；`REF NODE`、`SURFACE`、`CONSTRAINT NAME`、`*DISTRIBUTING` 自由度范围规则保持。
- 上表新增/更新独立 `*DISTRIBUTING COUPLING`（位于 `*STEP` 前，`ELSET=名称` 必填非空且必须恰好包含一个 `DCOUP3D` 单元；数据行 `节点号或节点集,权重`，权重有限、总权重非零、至少一行、节点/集合在解析结束前存在，节点集可稍后定义，重复节点/集合/单元/依赖自由度明确报错）；新增单元类型 `DCOUP3D`（`*ELEMENT,TYPE=DCOUP3D,ELSET=...` 单节点、节点可后定义、零刚度/零质量/无积分点，接受指向其集合的 `*SOLID SECTION` 但忽略材料属性）；为该单元生成平移自由度 1～3 的 `Σ w_i u_i - W u_ref = 0` 齐次方程；与 `*KINEMATIC` 的 `*COUPLING` 机制互不混用。
- 上表 `*NODE PRINT` 行按阶段90更新：新增大小写不敏感 `TOTALS=YES|ONLY`（不支持 `TOTALS=NO`；空/非法/重复/与 `TIMEPOINTS` 或非允许步类型冲突明确报错）；仅线性静力分析步 `RF` 分量支持，`YES` 在逐节点 RF 块后输出 `total force (fx,fy,fz) for set <名> and time <时间>` 块，`ONLY` 抑制逐节点 RF 块仅输出总计块；与 `U/ROT/NT` 共存时仅 RF 输出总计，非 RF 单独请求总计报错；预载步快照复制并随第二分析步复位。历史关键字表原文保留，以本节为准。

## 阶段91 热应变输出与嵌套集合/材料前向引用关键字更新

- `*EL FILE` 行新增数据项 `THE`（大小写不敏感，仅允许静力分析步；动力/模态/屈曲/稳态/频率步明确报错），请求节点平均热应变 FRD `THSTRAIN` 块并隐式输出 `TOSTRAIN`/`MESTRAIN`；`THE` 与 `S`/`E`/`PEEQ`/`ENER`/`NOE` 共存规则沿用既有块输出规则；缺失数据项校验消息纳入 THE。`*EL PRINT,THE` 明确报“尚未实现”。
- `*ELSET` 数据行按阶段91扩展：除直接单元号外，字段可为已定义单元集合名（大小写不敏感），解析时按出现顺序把被引用集合成员加入当前集合，拒绝不存在的集合、自身引用和重复成员；`GENERATE` 规则不变。
- `*BEAM SECTION` 的 `MATERIAL=名称` 允许材料在截面之后定义：解析时暂存截面（形状、尺寸、方向、OFFSET1/2、ELSET、材料名），输入结束时在 `resolve_pending_sections` 校验集合并创建截面；仍未定义的材料在输入末明确报错。`*SOLID SECTION` 既有延迟单元集合规则保持。历史关键字表原文保留，以本节为准。
## 阶段92 `*EQUATION,REMOVE`/`*EQUATION,REMOVE ALL`

- `*EQUATION` 选项扩展：支持无值（大小写/空白不敏感）`REMOVE`、`REMOVE ALL` 及紧凑拼写 `REMOVEALL`；未知选项、`REMOVE=值`/`REMOVE ALL=值`、同一关键字多个 REMOVE 类选项、普通 `*EQUATION` 位于 `*STEP` 内或步后明确报错；普通 `*EQUATION`（无选项）仍必须位于 `*STEP` 之前并保持项数行/三元组解析。
- `*EQUATION,REMOVE`：仅允许位于未结束的第二分析步内、前一分析步为已完成线性静力预载（`has_preload` 已置位且非 `previous_frequency_storage`）；位于步前、第一步、步外、频率存储步后的第二分析步明确报错。数据块一行或多行 `节点号或节点集,起始自由度[,终止自由度]`，自由度 1～6、起始不大于终止，按出现顺序对每个选定节点自由度匹配方程首项依赖自由度并移除；字段数、非整数自由度、越界/逆序、未知节点、未知/空节点集、空数据块、未找到匹配方程明确报错（未匹配采用明确报错而非静默警告）；支持同一分析步多个 `*EQUATION,REMOVE` 块顺序应用。
- `*EQUATION,REMOVE ALL`：无数据行，接受后清空模型当前全部多点约束方程并保留原方程快照；出现数据行明确报错。打开第二分析步时原始方程深拷贝存入 `CcxAnalysisSpec.preload_equations`，预载静力步使用快照，第二分析步使用移除后的模型方程（频率/屈曲/动力按既有第二分析步规则）。
- 处理函数与测试：`src/input/input_equation.c`（`handle_equation`、`parse_equation_data`、`parse_equation_remove_data`）、`src/model/model_contact.c`（`ccx_model_remove_equation_dof`、`ccx_model_remove_all_equations`、`ccx_model_copy_equations`、`ccx_model_free_equation_snapshot`）、`analysis.c`/`analysis_eigen.c`/`dynamics.c` 的预载快照应用；`tests/core/test_core_equation_remove.c`、`tests/eigen/test_eigen_equation_remove.c`、`tests/dynamics/test_dynamics_equation_remove.c`。官方 `equrem1`–`equrem4` 因双动力步/`*BOUNDARY,OP=NEW`/壳动力等未支持组合未接入自动比较。历史关键字表原文保留，以本节为准。

## 阶段93 多步模态动力关键字更新

- `*STEP`：最多允许三个分析步；在 `*FREQUENCY,STORAGE=YES` 及其后已结束 `*MODAL DYNAMIC` 步之后可再开一个 `*MODAL DYNAMIC` 步。第四个分析步、第三分析步使用 `*STATIC`/`*DYNAMIC`/`*FREQUENCY`/`*BUCKLE`/`*STEADY STATE DYNAMICS`、或前步非模态动力/非频率存储前置条件错误明确报错。打开第三分析步时保存前一模态动力步配置、阻尼区间与载荷快照并复位输出请求和当前载荷；第三分析步的 `*STEP,INC`、时间参数、阻尼、载荷和输出独立解析。
- `*MODAL DYNAMIC`：第三步（第二个模态动力步）仅支持固定步长，出现 `DIRECT=NO`/`DELTMX` 或 `STEADY STATE` 明确报错；`SOLVER`、数据行字段/范围既有规则保持。多步模态动力两模态动力步的 `*CLOAD`/`*DLOAD`、`*AMPLITUDE` 引用、`*MODAL DAMPING`、`*NODE PRINT`/`*EL PRINT`/`*NODE FILE`/`*EL FILE` 请求与频率相互独立，第二模态动力步使用同一存储模态基；`*BASE MOTION`、步内 `*BOUNDARY,AMPLITUDE`、`*NODE PRINT,TIMEPOINTS` 与多步组合明确报错。`*MODAL DAMPING` 只作用于当前模态动力步，打开新 `*STEP` 时复位（区间数组容量保留但计数清零）。
- `*FREQUENCY,STORAGE=YES`：仍只求解并写出一次 STEP 1 特征值表和参与系数/有效模态质量表，不因后续两个模态动力步重复计算或重复输出；频率步输出请求复位规则保持。
- `*NSET`：允许重复定义同名节点集合及重复列出同一节点，重复节点保持集合中已有成员不重复添加（官方 `beamdy19` 重复 `*NSET,NSET=N1`）；`*ELSET` 重复成员规则保持拒绝。历史关键字表原文保留，以本节为准。

## 阶段94 `*BOUNDARY,OP=NEW`/`OP=MOD` 关键字更新

- `*BOUNDARY`：选项 `AMPLITUDE` 保持，新增大小写不敏感 `OP=NEW`、`OP=MOD` 以及无空格紧凑写法 `OPNEW`、`OPMOD`；空值、未知值、紧凑写法带值、`OP` 选项重复（含 `OP=NEW,OPNEW` 等混合）和未知选项明确报错。`OP=NEW` 在当前数据块施加前清除模型全部位移约束（包括步前/步内既有约束），再按本块数据重建；`OP=MOD` 或缺省保持既有追加/合并/修改语义。同一分析步允许多个 `OP=NEW` 块，每次清除后重建；允许出现在 `*STEP` 前的全局约束路径并清除既有模型约束；分析步结束后仍拒绝。`OP=NEW` 在 `*STEADY STATE DYNAMICS` 与 `*MODAL DYNAMIC` 步内（含其边界覆盖路径）明确报未支持；与 `AMPLITUDE` 组合按既有振幅解析与错误规则执行。数据行 `节点或集合,起始自由度[,终止自由度[,数值]]` 格式、空块、未知节点/集合/振幅、非法自由度/数值规则保持。
- `*CLOAD`、`*DLOAD`、`*DSLOAD`：出现 `OP=NEW`/`OP=MOD`/紧凑 `OPNEW`/`OPMOD` 时明确报“尚未支持”，不静默忽略；其余选项、步位置和数据行规则保持。历史关键字表原文保留，以本节为准。

## 阶段95 CPS8R/CPE8R 关键字更新

- `*ELEMENT,TYPE=CPS8R`/`CPE8R`：新增二维8节点减缩积分实体类型（名称大小写不敏感），8节点连接、每节点2平移自由度、2x2 四点减缩积分，边界面 S1..S4 为 2/3 节点线边；`*SOLID SECTION` 需给正厚度数据行（与既有平面实体一致），`*DLOAD` 支持 P1..P4 线边压力，`*SURFACE,TYPE=ELEMENT` 数据行支持二维实体 S1..S4 线边面供 `*DSLOAD` 压力使用；`*SECTION PRINT`、接触/绑定、分布耦合等对二维线边面明确拒绝。
- `*EL PRINT`/`*EL FILE`/`*NODE PRINT`/`*NODE FILE`：沿用既有二维实体输出路径，积分点数量 4（2x2），节点外推采用双线性 4 项基，不新增输出选项。
- 与既有二维各向异性/正交/工程常数弹性、温度相关弹性/膨胀、`*ORIENTATION` 材料方向（面内矩形/分布/圆柱）、塑性/蠕变/JC、`*STEP,NLGEOM`、`*HYPERELASTIC`/`*HYPERFOAM` 等组合按既有二维支持规则生效，二维接触/绑定及二维非线性组合拒绝规则保持。历史关键字表原文保留，以本节为准。

## 阶段96 二维实体节点厚度关键字更新

- `*SOLID SECTION`：新增无值选项 `NODAL THICKNESS`（大小写不敏感；`NODAL THICKNESS=值` 明确报错；带 NODAL THICKNESS 时不允许厚度数据行）；仅允许用于二维平面应力/平面应变实体 `CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R`、`CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R`，CAX/三维实体/桁架/梁/壳/质量/DCOUP3D 组合明确报错；ELSET/MATERIAL/ORIENTATION 选项规则保持，OFFSET 仍只接受 0；支持单元集合尚未定义时的延迟截面解析。截面名义面积保存占位值 1，实际厚度来自节点厚度表。
- `*NODAL THICKNESS`：复用既有节点号或节点集、单厚度形式（多值梁格式继续拒绝）与正有限/重复/未知节点校验；用于同一模型的壳与二维平面实体截面节点厚度，必须位于所有 `*STEP` 前。
- 二维实体节点厚度与线性静力、静力预载、`*FREQUENCY`、`*BUCKLE`、隐式/显式 `*DYNAMIC`、温度/热膨胀、材料非线性、各向异性和 `*DLOAD`/`*DSLOAD` 压力组合生效；同一截面单元混用不同维数、截面引用未知/空集合或材料、缺失节点厚度仍在解析末明确报错。历史关键字表原文保留，以本节为准。

## 阶段97 `*EL PRINT,ME`/`*EL FILE,ME` 关键字更新

- `*EL PRINT`：数据行新增大小写不敏感 `ME`（机械应变，6 分量工程应变），可与 S、E、PEEQ、CENT、COORD 组合；`TOTALS=YES` 与 ME 混用按既有 S/E/PEEQ/CENT/COORD 规则明确报错，`TOTALS`/`ELSET`/`FREQUENCY`/`GLOBAL` 选项规则保持；`THE` 仍明确报“尚未实现”；`*STEADY STATE DYNAMICS,HARMONIC=NO` 不支持 EL PRINT 的规则保持，谐波稳态 ME 允许。DAT 标题为 `mechanical strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz) for set <集合> and time <时间>`，行格式与 S/E 相同，输出顺序 E、ME、S。
- `*EL FILE`：数据行新增 `ME`，仅允许位于静力分析步（动力/模态/屈曲/稳态/频率步明确报“仅支持静力分析步”）；仅请求 ME 时 FRD 只写 `MESTRAIN` 块，请求 THE 仍按阶段91 隐式写出总应变/机械应变/热应变块；`S/E/PEEQ/NOE/PHS/ENER/CENT` 规则保持；非静力/空块/OUTPUT 选项校验保持。
- `*HYPERELASTIC`：材料数据中绝对值小于 `1e-10` 的体积系数按旧程序规则自动替换为 `D_i=(0.1/um)^i`（`um` 按模型为 `2*C10`、`2*(C10+C01)`、`mu` 或 `sum(mu)`），负值与非有限值继续由模型校验拒绝；不改变非零参数解析与已有模型校验。
- 官方测试文件兼容：输入解析器跳过行首为 `>**` 的注释标记行（官方 `beamfsh1` 等测试文件首行）；模态无质量自由度判定仅拒绝相对最大质量小于等于 `1e-30` 的自由度。

## 阶段98 静力能量输出与 P?NP 压力边界关键字更新

- `*EL PRINT`：数据行新增大小写不敏感 `ENER`（仅 `*STATIC` 静力/预载分析步允许；`*DYNAMIC`、`*FREQUENCY`、`*BUCKLE`、`*MODAL DYNAMIC`、`*STEADY STATE DYNAMICS` 步明确报“仅支持静力分析步”）；`ELSE`/`EVOL` 在静力步无需 `TOTALS` 即可请求，`ELKE` 静力明确报不支持；静态 `ELSE`/`EVOL` 可与 `S/E/ME/PEEQ/CENT/COORD`、`ELSET`、`FREQUENCY` 组合，预载步写入快照且第二分析步复位；模态动力 `TOTALS=YES/ONLY` 的 `ELSE/ELKE/EVOL` 规则与静力 `TOTALS=YES/ONLY` 拒绝规则保持。DAT 块标题 `internal energy density (elem, integ.pnt.,energy)`、`internal energy (element, energy)`、`volume (element, volume)`，顺序位于 S 后。
- `*DLOAD`：新增标签 `P1NP`..`P6NP`（大小写不敏感），数据行第三字段必须为整数节点号（非整数、未知节点、额外字段明确报错）；引用节点必须存在 `*BOUNDARY` 第 2 自由度约束（解析末/模型校验报错）；记录保存节点索引，压力值在分析装配时取该节点指定位移值（非线性静力按边界振幅/时间 ramp 求当前值，`*DLOAD,AMPLITUDE` 不缩放该压力）；实体面号沿用既有 P1..P6 面编号，梁仅支持 P1NP/P2NP，壳映射为壳压力；未知面号、不支持单元类别明确报错；动力/模态动力/稳态频响使用 P?NP 明确报仅支持静力。
- `*DSLOAD`：仍只接受标签 `P`，`P?NP` 按既有规则明确拒绝。
- `*BOUNDARY`：`P?NP` 引用节点的自由度 2 必须固定；仅该参考自由度可位于无单元连接的独立节点并在结果中保留指定值（活动掩码扩展），未约束节点在解析末明确报错。

## 阶段99 几何非线性随动压力关键字更新

- `*DLOAD`/`*DSLOAD` 压力（`Pn`/`P`、面或边压力）在 `*STEP,NLGEOM` 三维实体与二维平面/轴对称实体上改为随动压力：作用在当前构型变形后表面，方向为当前外法向反向（符号约定不变），大小按当前面积/当前边长（平面厚度仍按参考/节点插值厚度，轴对称按当前半径 `2*pi*r`）积分；`*DLOAD,AMPLITUDE`、无振幅时间 ramp、`P?NP` 节点驱动压力（约束指定位移及边界振幅/时间 ramp）仍按既有框架缩放，`*DSLOAD` P?NP 继续拒绝。
- 线性静力及无 NLGEOM 的材料非线性/接触/绑定路径压力仍按参考构型死载荷；壳/梁在 `*STEP,NLGEOM` 下的压力仍保持既有参考构型语义（本阶段未改为随动，限制见 limitations.md）；`*DLOAD`/`*DSLOAD` 的 P 标签解析、面号/线边编号、P?NP 节点约束校验与动力/模态/稳态拒绝规则不变。历史关键字表原文保留，以本节为准。

## 阶段100 二维/轴对称节点-面接触关键字更新

- `*SURFACE,TYPE=ELEMENT`：二维实体 2 节点/3 节点线边现在可作为 `*CONTACT PAIR` 主面或从面（此前二维线边仅用于 `*DSLOAD` 压力）；二维线边节点顺序沿用单元面映射（三角形/四边形边为两端点，三节点二次边顺序为两端点后跟中点），法向由单元面 orientation 自动外翻。
- `*SURFACE,TYPE=NODE`：二维平面/轴对称实体节点集可作为节点-面接触从面，从节点代表面积按 tributary 长度乘厚度或 `2πr`。
- `*CONTACT PAIR`：`TYPE=NODE TO SURFACE` 在二维实体小应变路径支持非绑定接触（主面线边、从面节点/线边）；不支持 `SURFACE TO SURFACE`、二维 `*TIE`、二维 `NLGEOM`、二维接触+材料非线性/温度、二维与三维混合接触，均明确报错。
- `*SURFACE BEHAVIOR` / `*FRICTION` / `*CLEARANCE`：既有 HARD/LINEAR/EXPONENTIAL/TABULAR、摩擦和间隙调整语义在二维接触上保持一致。
- `*CONTACT PRINT`/`*CONTACT FILE`：CDIS/CSTR/CELS/CNUM/CF/CFN/CFS 与 CDISP/CSTRESS/CELS 在二维状态可用，面外分量为零，面积/能量按二维厚度或 `2πr` 测度；`TOTALS` 与既有非静力限制保持。历史关键字表原文保留，以本节为准。

## 阶段101 薄膜单元与 `*MEMBRANE SECTION` 关键字更新

- `*ELEMENT`：新增 `TYPE=M3D3`（3 节点三角）、`TYPE=M3D4`（4 节点四边）、`TYPE=M3D8`（8 节点二次四边），每节点 3 个平移自由度、无转动自由度，分别使用 1 点、2x2、3x3 完全积分；`M3D6`/`M3D4R`/`M3D8R` 明确报尚未支持。
- `*MEMBRANE SECTION`：必需 `ELSET`、`MATERIAL`，可选 `OFFSET`（仅接受 0，非零报未实现）；下一行一行正有限厚度（缺失/非正/非有限/多字段/多行报错）；未知选项（含 ORIENTATION/NODAL THICKNESS/COMPOSITE）、未知/空集合、未知材料、非薄膜单元集合、单元截面重复定义、位于 `*STEP` 之后均明确报错。截面绑定集合内所有薄膜单元，厚度保存为 `CcxSection.area`。
- `*CONTROLS`：仅接受 `PARAMETERS=TIME INCREMENTATION`（缺失/其他值/未知选项报错）；允许位于 `*STEP` 前或步内（`*STATIC` 后），读取最多两行、每行最多 8 个参数：第一行整数、第二行有限实数；第一行 `i0` 作为非线性静力 Newton 最大迭代次数（合法范围 1..10000），其余参数校验保存但本阶段不改变既有控制默认行为。
- `*DLOAD`：`GRAV`/`CENTRIF` 接受薄膜单元并生成面内一致体力；`P/P1..P6/P?NP` 对薄膜元素明确报“薄膜单元不支持压力载荷”；`*DSLOAD` 表面压力随表面记录仍只接受实体/壳面，薄膜面不支持。
- 组合限制：薄膜模型不与 `*CONTACT PAIR`、`*TIE`、`*RIGID BODY` 共同使用（解析末明确报错）；薄膜单元仅支持线性静力/`*STEP,NLGEOM` 静力，出现 `*DYNAMIC`、`*FREQUENCY`、`*BUCKLE`、`*MODAL DYNAMIC`、`*STEADY STATE DYNAMICS` 明确报仅支持静力；各向异性/正交/工程常数弹性与各向异性热膨胀、塑性/蠕变/超弹性/泡沫/JC 与薄膜组合明确报错；薄膜 ORIENTATION/材料方向未实现。历史关键字表原文保留，以本节为准。

## 阶段102 壳单元随动压力关键字更新

- `*DLOAD`/`*DSLOAD` 壳压力：`*DLOAD` 的 `P` 与 `P?NP`（壳面映射/节点驱动压力）及 `*DSLOAD` 的壳面 `P` 在 `*STEP,NLGEOM` 下改为随动压力：作用于变形后壳中面，法向与面积由当前构型等参面切向量叉积确定，压力正号沿用既有壳压力约定（`*DSLOAD` 壳面 2 取反压力值），压力值按既有振幅/时间 ramp/P?NP 约束指定位移与边界振幅规则缩放；体积力 GRAV/CENTRIF 及其他载荷语义不变。线性静力或无 NLGEOM 路径壳压力仍为参考构型死载荷。
- `*DSLOAD`：壳面 `S1`/`S2` 压力在 NLGEOM 下按随动压力计算（面 2 方向由既有符号翻转规则处理）；`*DSLOAD P?NP` 仍按既有规则明确拒绝；`*DLOAD P?NP` 仅保持既有静力/非线性静力/预载支持，动力/模态/稳态拒绝规则不变。
- 组合限制：复合壳截面（`*SHELL SECTION,COMPOSITE`）和非零 `OFFSET` 壳在 NLGEOM 下仍明确报尚未支持（不静默改用死载荷）；壳截面方向、NODAL THICKNESS、温度相关材料等既有 NLGEOM 组合规则不变。历史关键字表原文保留，以本节为准。

## 阶段103 `*CONTACT FILE,CELS` 复核与温度相关密度关键字更新

- `*DENSITY`：数据行支持单字段 `密度` 或两字段 `密度,温度`；温度相关数据允许多行且温度严格递增，密度必须为正有限数，同一材料不能混用常值与温度数据，常值仍只允许一行；由 `ccx_model_add_density_point` 保存并按 `ccx_material_density_temperature` 分段线性插值（区间外取端点值）。`*DENSITY` 块结束允许一行或多行数据（缺少数据行明确报错）。
- `*CONTACT FILE`：复核阶段71更新后的行为——数据行接受 `CDISP`/`CDIS`、`CSTRESS`/`CSTR`、`CELS` 任意组合，`CNUM`/`CF`/`CFN`/`CFS` 仍明确报未实现，未知分量报不支持；`FREQUENCY`（0～`INT_MAX`）、`OUTPUT=3D`、`NSET=`、仅静力步内、重复定义、缺少分量行与无 `*CONTACT PAIR` 规则保持；FRD `CELS` 标量块格式与 `CONTACT` 块顺序保持阶段71约定；节点行顺序按旧程序接触单元逆序（接触对索引降序、同对从节点号降序），同节点多状态仍合并为一个节点行。
- 官方脚本：`tests/compare_coupling_examples.py` 将 `coupling1`/`coupling2` 纳入 SECTION PRINT 比较算例；`tests/compare_stage4_examples.py` 增加 `beamft` 十阶模态比较分支；`tests/run_official_structures.sh` 与 `tests/run_official_eigen.sh` 分别加入对应算例。历史关键字表原文保留，以本节为准。

## 阶段104 `*SOLID SECTION` 与 `*FREQUENCY` 关键字更新

- `*SOLID SECTION`：二维平面应力/应变实体（CPS/CPE）的厚度数据行现为可选：省略时采用默认厚度 `1.0`（与旧程序二维展开缺省一致），提供一行时取给定正厚度，多行仍明确报错（多余数据行错误消息更新为“二维实体截面最多一行厚度数据”）；轴对称可选行为与 CAX 角度数据行规则不变；三维实体无数据行规则不变。材料定义后置（`*SOLID SECTION` 位于 `*MATERIAL` 之前）的三维/节点厚度截面现在与单元集前向引用一致地在输入末尾解析，材料或集合最终不存在仍明确报错；二维带数据行截面的材料前向引用仍按既有即时解析规则报错。
- `*FREQUENCY`：数据行为 1～3 个逗号字段（特征值数量、可选频率下界、可选频率上界），保持原有范围校验、`STORAGE` 与求解规则；逗号第 4 字段（旧程序为后续显式动力选择质量缩放最小增量 `tmin`）尚未实现，现明确报“*FREQUENCY 数据行第四字段（显式动力选择质量缩放最小增量）尚未实现”，不再因空字段压缩被静默当作第二字段解析；仅含尾随逗号的 1～3 字段行保持兼容。历史关键字表原文保留，以本节为准。

## 阶段105 二维 NLGEOM 节点-面接触关键字组合

- `*STEP,NLGEOM`：二维平面应变/平面应力/轴对称实体（`CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R`、`CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R`、`CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R`）与既有节点-面接触对、`*SURFACE BEHAVIOR`（HARD/LINEAR/EXPONENTIAL/TABULAR）、`*FRICTION`、`*CLEARANCE` 组合现允许几何非线性静力；`*CONTACT PRINT`/`*CONTACT FILE` 的 CDIS/CSTR/CELS/CNUM/CF/CFN/CFS 在 NLGEOM 下输出当前构型状态。
- 明确拒绝组合：二维 `*TIE`（含 TIED 接触对）与 `*STEP,NLGEOM`；二维 NLGEOM 接触与 `*PLASTIC`/`*CYCLIC HARDENING`/`*CREEP`/`*HYPERELASTIC`/`*HYPERFOAM`/`*RATE DEPENDENT` Johnson-Cook、`*TEMPERATURE`/`*EXPANSION`、各向异性/正交各向异性/工程常数弹性、二维材料方向 `*ORIENTATION`、二维/三维实体混合接触、非实体单元接触；既有二维小应变接触与三维 NLGEOM 接触组合规则保持。
- 未新增关键字或选项；二维 NLGEOM 接触仍仅作用于非线性静力（`*STATIC`/`*STEP,NLGEOM`）路径，线性静力预载后第二分析步、动力、模态、屈曲、稳态与二维接触组合限制保持。

## 阶段106 二维小应变接触与材料非线性关键字组合

- `*CONTACT PAIR`/`*SURFACE BEHAVIOR`/`*FRICTION`/`*CLEARANCE`：二维 CPE/CPS/CAX（含 4R/6/8/8R）小应变 `*STATIC` 非绑定节点-面接触现可与 `*PLASTIC`（各向同性/随动/混合、`*CYCLIC HARDENING`、软化曲线）、`*CREEP,LAW=NORTON`、`*PLASTIC,HARDENING=JOHNSON COOK` + `*RATE DEPENDENT,TYPE=JOHNSON COOK` 及常值/温度相关材料曲线组合；`*CONTACT PRINT`/`*CONTACT FILE` 的既有 CDIS/CSTR/CELS/CNUM/CF/CFN/CFS 与 CDISP/CSTRESS/CELS 分量继续可用。
- 明确拒绝组合：二维 `*TIE`（含 TIED 接触对）、二维 `*STEP,NLGEOM` 与材料非线性（塑性/循环/蠕变/超弹性/泡沫/Johnson-Cook）、二维 NLGEOM 接触+材料非线性、二维接触与 `*TEMPERATURE` 载荷、二维接触与各向异性/正交/工程常数弹性或各向异性热膨胀、二维 `*ORIENTATION` 与 Johnson-Cook、二维小应变接触与 `*HYPERELASTIC`/`*HYPERFOAM`、二维/三维混合接触和非实体接触；三维 Johnson-Cook 接触保持拒绝。历史关键字表原文保留，以本节为准。

## 阶段107 静力能量输出关键字更新

- `*EL FILE`：数据项 `ENER` 由仅支持动力/模态动力扩展为支持线性/非线性静力分析步（与 `S/E/ME/THE/PEEQ/NOE` 任意组合，`OUTPUT=3D`、`FREQUENCY` 既有解析规则保持）；稳态频响步 `ENER`、频率/屈曲步 `ENER` 仍明确拒绝，动力与模态动力既有 `ENER` 路径保持；非稳态 `NSET`/`ELSET` 选项仍按未知选项拒绝；同时请求 `S/E/THE/ME/PEEQ/RF` 时 FRD 块顺序与旧程序一致（RF 在 PEEQ 前、ENER 在 PEEQ 后），静力 ENER 块头为 ` -4  ENER        1    1`、` -5  ENER        1    1    0    0`，节点值为既有外推/平均规则得到的节点平均机械能量密度；第二分析步复位与预载 FRD 既有规则保持。
- `*EL PRINT`：静力数据项 `ENER/ELSE/EVOL` 的解析、`ELSET/FREQUENCY`、预载快照、第二分析步复位与错误边界不变；实现范围由实体扩展到实体、壳、复合壳、梁、桁架、薄膜单元（`ENER` 为逐积分点机械能量密度，`ELSE` 为逐单元内能，`EVOL` 为逐单元参考体积，块标题/行格式与实体一致）；MASS/DCOUP/SPRING/DASHPOT 等无法获得积分点能量或参考体积的单元请求输出时明确报错，不静默输出零值；静力 `ELKE`/`TOTALS`、动力/稳态等既有拒绝规则保持。历史关键字表原文保留，以本节为准。


## 阶段108 `*PRE-TENSION SECTION` 关键字更新

- `*PRE-TENSION SECTION`：支持 `SURFACE=` 与 `NODE=`（均必填，名称大小写不敏感），可选下一行三个有限实数法向向量（自动归一化；缺省由表面单元面外向平均法向确定）；`ELEMENT=` 识别为梁预紧并明确报本阶段不支持，`SURFACE` 与 `ELEMENT` 同时出现报互斥；空值、未知选项、重复选项、缺失必填项、出现在任一 `*STEP` 之后、同一模型重复预紧截面、未知表面/参考节点、节点面/空面/壳面/非实体面/二维与三维面混合、参考节点同时属于表面节点、法向数据行字段数/非实数/零向量、二维法向含面外 z 分量等明确报错；`*PRE-TENSION` 旧无 SECTION 关键字明确报不支持。
- 组合规则：仅允许单个线性静力分析步，预紧截面与 `*STEP,NLGEOM`、材料非线性（`*PLASTIC`/循环硬化/`*CREEP`/`*HYPERELASTIC`/`*HYPERFOAM`/Johnson-Cook）、接触/绑定/耦合/刚性体、`*DYNAMIC`/`*FREQUENCY`/`*BUCKLE`/`*MODAL DYNAMIC`/`*STEADY STATE DYNAMICS`、`*STEP,PERTURBATION`、第二分析步和 `*SECTION PRINT` 组合明确拒绝；允许 `*BOUNDARY`（含参考节点第 1 自由度非零指定位移）、`*CLOAD`、`*EQUATION` 与 `*TEMPERATURE`/`*INITIAL CONDITIONS,TYPE=TEMPERATURE`（温度同步到复制节点）。历史关键字表原文保留，以本节为准。

## 阶段109 梁单元预紧与多 `*NODE PRINT` 关键字更新

- `*PRE-TENSION SECTION`：`ELEMENT=单元号` 现支持线性梁单元 `B31/B31R` 预紧，与 `SURFACE=` 互斥，`NODE=` 仍必填；`ELEMENT=` 需为正整数且单元已定义，非梁或其他梁类型明确报错；可选下一行三个有限实数法向向量（归一化；缺省为梁节点 1 到节点 2 方向）；未知单元/节点、参考节点与梁节点重合、零长度梁缺省法向、零向量/非法法向、重复预紧截面、步后定义明确报错；梁预紧可与既有 `*EQUATION`、DCOUP3D、`*DISTRIBUTING COUPLING`、`*CLOAD`、`*BOUNDARY` 组合，但仍拒绝 `*COUPLING`、接触/绑定/刚性体、NLGEOM、材料非线性、动力/模态/屈曲/稳态/第二分析步及多个预紧截面。历史关键字表原文保留，以本节为准。
- `*NODE PRINT`：线性静力分析步内现允许同一步出现多个 `*NODE PRINT` 块（按输入顺序分别保存输出分量、`NSET`、`TOTALS=YES/ONLY`、`FREQUENCY` 等并依次输出），使官方 `pret3` 的位移块与两处耦合面 RF 总计块可共存；单块输出行为、预载快照、第二分析步复位与非静力（动力/模态/屈曲/稳态）流程保持既有规则，非静力重复定义仍拒绝。历史关键字表原文保留，以本节为准。

## 阶段110 局部方向运动耦合关键字更新

- `*COUPLING`：`ORIENTATION=方向名` 现同时适用于 `*DISTRIBUTING` 与 `*KINEMATIC`；方向名称必须已在之前的 `*ORIENTATION` 中定义（矩形常量或圆柱系统），空值/未知方向/引用 `*DISTRIBUTION` 的方向仍明确报错；`REF NODE`、`SURFACE`、`CONSTRAINT NAME` 规则保持不变。
- `*KINEMATIC`：无方向运动耦合仍支持整体自由度 1～6（含梁/壳转动 4～6 的既有规则）；与 `*COUPLING,ORIENTATION` 组合时仅接受局部平动自由度 1～3，范围含 4～6 明确报“方向运动耦合仅支持平动自由度 1 到 3”；未知选项、空数据行、非整数、越界、逆序、重复范围与缺少 `*KINEMATIC` 规则不变；不需要也不接受额外的 `*KINEMATIC` 选项。
- `*ORIENTATION`：既有矩形（含额外旋转）/圆柱（轴点与轴向、近轴回退）定义直接用于方向运动耦合的逐节点局部基；方向坐标固定于输入参考构型；引用 `*DISTRIBUTION` 的方向仍不能用于耦合；圆柱额外旋转/分布引用等既有拒绝保持。
- `*BOUNDARY`/`*SECTION PRINT`：线性静力中非零指定位移现可与普通多点约束/运动耦合同时使用（依赖自由度常数偏移与 RHS 修正沿用既有路径），支撑 `coupling3`/`cyl` 参考节点非零转动边界；刚性体模型仍拒绝非零指定位移，模态/屈曲/动力/非线性静力的非零指定位移限制保持；方向运动耦合可与 `*SECTION PRINT SOF,SOM` 组合输出线性静力截面统计。
历史关键字表原文保留，以本节为准。

## 阶段111 面面接触关键字更新

- `*CONTACT PAIR`：`TYPE=` 现接受大小写与空白不敏感的 `NODE TO SURFACE` 与 `SURFACE TO SURFACE`（省略 TYPE 保持既有 NODE TO SURFACE 语义），`TYPE=MORTAR`/`TYPE=MASSLESS` 及其他值明确报不支持；新增 `ADJUST=` 选项，支持非负有限实数阈值、已在之前定义的节点集名称或 `NO`，非法值/未知节点集明确报错；`SURFACE TO SURFACE` 的从面必须为 `*SURFACE,TYPE=ELEMENT` 单元面（节点从面明确报错）；同一接触对同时使用 ADJUST 与 `*CLEARANCE` 在解析/模型设置阶段明确报错；TIED 相互作用与 ADJUST 组合明确拒绝。
- `*SURFACE`/`*SURFACE INTERACTION`/`*SURFACE BEHAVIOR`/`*FRICTION`/`*CLEARANCE`：面定义、相互作用与 HARD/LINEAR/EXPONENTIAL/TABULAR/TIED 压力-过盈、库仑摩擦、CLEARANCE 既有选项规则保持；面面接触必须为三维实体 ELEMENT 单元面且节点数为 3/4/6/8；CLEARANCE 仅按已有接触对主从面匹配，重复/无匹配/与 ADJUST 冲突明确报错。
- 输出关键字扩展：`*CONTACT PRINT`/`*CONTACT FILE` 既有 CDIS/CSTR/CELS/CNUM/CF/CFN/CFS 分量与 `SLAVE`/`MASTER`/`FREQUENCY`/`TOTALS`/`NSET`/`OUTPUT` 选项规则保持，面面接触按从面单元+面号输出（FILE 为节点外推）；`*EL PRINT,ELSET=...,TOTALS=YES/ONLY` 在静力步允许 ELSE/EVOL 逐单元+总量输出（其他分量/ELKE 继续拒绝，非静力保持原规则）；`*NODE PRINT` 在接触静力/几何非线性步允许同一步多个块与 `TOTALS=YES/ONLY RF`（无接触 NLGEOM/材料非线性/非静力限制保持）。
- 历史关键字表原文保留，以本节为准。

## 阶段112 二维面面接触关键字更新

- `*CONTACT PAIR`：`TYPE=SURFACE TO SURFACE` 现支持二维实体（CPE*/CPS*/CAX*）ELEMENT 2/3 节点线边从/主面；新增 `SMALL SLIDING`（兼容 `SMALLSLIDING`）无值选项，仅允许与 `TYPE=SURFACE TO SURFACE` 组合并按旧程序规则在面面接触中忽略（转有限滑动）；与 `NODE TO SURFACE` 组合明确报错；节点从面、`TYPE=MORTAR`/`TYPE=MASSLESS`/未知类型、非法面标签、混合二维/三维、混合平面/轴对称及 ADJUST+CLEARANCE 等既有校验保持。
- `*SURFACE`/`*SURFACE INTERACTION`/`*SURFACE BEHAVIOR`/`*FRICTION`/`*CLEARANCE`：二维实体 ELEMENT 线边 2/3 节点面可用；HARD/LINEAR/EXPONENTIAL/TABULAR、Coulomb 摩擦、CLEARANCE、ADJUST=数值/节点集/NO 规则保持，二维面面接触按 1D 线边 Gauss 片积分。
- `*CONTACT PRINT`/`*CONTACT FILE`：面面接触 CDIS/CSTR 按从面单元号+面号+三局部分量输出，二维面面局部 tang2 与整体面外分量为零；CELS/CNUM/CF/CFN/CFS、SLAVE/MASTER/FREQUENCY/TOTALS/NSET/OUTPUT 规则保持；FRD CONTACT/CELS 二维面面按从面线边节点正权重外推。
- `*TEMPERATURE`/`*INITIAL CONDITIONS,TYPE=TEMPERATURE`：二维 NLGEOM 线弹性面面接触允许所有节点目标温度等于初始温度（零温差、无需 `*EXPANSION`、不产生热应变）；存在非零温差时仍明确拒绝二维几何非线性温度载荷。
- 历史关键字表原文保留，以本节为准。

## 阶段113 二维几何非线性热弹性关键字更新

- `*STEP,NLGEOM` + `*TEMPERATURE`/`*INITIAL CONDITIONS,TYPE=TEMPERATURE`：现支持二维平面应变/平面应力/轴对称实体（CPE*/CPS*/CAX* 全部 16 种）线弹性热弹性，温度目标按分析步时间线性 ramp；无 `*EXPANSION` 且存在非零温差明确报“需要材料定义 *EXPANSION”，零温差无需 `*EXPANSION`；温度相关 `*ELASTIC`/`*EXPANSION` 按积分点总温度解析，初始温度与 ZERO 参考温度规则沿用既有。
- 组合边界：二维 NLGEOM 热弹性允许节点-面/面面接触；塑性/蠕变/Johnson-Cook、超弹性+非零温度、TIE、接触材料方向、各向异性弹性/热膨胀、二维小应变接触+温度、预载/第二分析步/动力/模态等既有不支持组合继续明确拒绝；`*EL PRINT,ME` 可用于二维 NLGEOM 热弹性结果输出，非线性 `*EL FILE,THE/ME` 仍拒绝。
- `*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR`：两/三字段的节点-面接触仍按 arctan 张拉截断与 `c0` 阈值；面面接触（含二维 `SURFACE TO SURFACE`）按旧程序 f2f 线性分支取纯线性 `p=K*(-gap)`（第二字段不参与 f2f 压力），既有单字段线性行为与 HARD/EXPONENTIAL/TABULAR 规则保持。
- 历史关键字表原文保留，以本节为准。

## 阶段114 `*VISCO` 与材料组合关键字更新

- `*VISCO`：新增黏塑性分析步关键字，必须位于未结束 `*STEP` 内且不得与 `*STATIC`/`*DYNAMIC`/`*FREQUENCY`/`*BUCKLE`/`*MODAL DYNAMIC`/`*STEADY STATE DYNAMICS` 同一步重复；选项 `CETOL=` 必填正有限数，`DIRECT`/`DIRECT=YES` 固定增量、`DIRECT=NO` 自适应，`SOLVER=` 仅接受 SPOOLES/ITERATIVE SCALING/ITERATIVE CHOLESKY（大小写不敏感、兼容无空格拼写），未知/重复/非法值及 `PERTURBATION` 步、第二分析步定义明确报错；数据行 1～4 字段（初始增量、总时间、最小增量、最大增量）与无数据行默认值按旧程序规则处理；`*STEP,INC`/`NLGEOM`/载荷/振幅/输出/接触边界复用既有静力非线性规则。
- 材料关键字组合：`*PLASTIC` 与 `*CREEP` 可在同一各向同性线弹性材料共存（顺序不限）；Johnson-Cook `*PLASTIC` 与 `*CREEP`、各向异性/正交/工程常数弹性与 `*CREEP`、超弹性/超泡沫与 `*CREEP` 继续明确拒绝；`*PLASTIC` 零屈服仅允许与 `*CREEP` 共存（零屈服面蠕变），纯塑性零屈服仍在输入末校验报“塑性数据必须为有限正值”。
- `*EL PRINT`：接受 `PE` 作为等效塑性应变输出分量（与 `PEEQ` 等价，映射 `el_print_peeq`）；`TOTALS` 与非法分量规则保持；`CEEQ`/`PE` 之外未实现分量仍明确拒绝。既有单独 `*CREEP`、`*PLASTIC` 和 `*STATIC` 规则保持。
- 历史关键字表原文保留，以本节为准。

## 阶段115 C3D8I 关键字更新

- `*ELEMENT,TYPE=C3D8I`：连接行读取 8 个角节点（`nope=8`），解析完成后生成 3 个内部节点使展开节点数为 11；与旧程序一致，连接行在 8 角节点后的额外整数连接字段（官方 `dloadlinI`/`dloadlinIf` 每行附带的 2 个节点号）经整数格式校验后忽略，不参与拓扑；少于 8 个节点、重复节点、不存在节点、非法额外字段继续明确报错。
- `*STEP,INC`：`*FREQUENCY` 步接受 `*STEP,INC`（保存增量上限但模态求解忽略）；屈曲步既有 `*STEP,INC` 拒绝规则保持。
- `*NODE PRINT,TOTALS`：`TOTALS=YES/ONLY` 在全部静力分析步可用（含 `STEP,NLGEOM` 线性弹性静力，不需接触/绑定）；非静力分析步仍拒绝，`TOTALS` 仍只允许配合 RF 分量。
- `*NODE PRINT,RF`：模态/频率/屈曲步支持 RF 分量打印，输出每阶模态 `forces` 块与既有模态特征值/参与因子/有效模态质量表；`*NODE FILE,RF` 模态步仍拒绝；`NT/V/PEEQ/CENT/COORD/ENER` 等既有模态拒绝边界保持。
- `*SOLID SECTION`/`*SURFACE`/`*DLOAD`/`*DSLOAD`/`*DLOAD,CENTRIF`/`*TEMPERATURE`/`*INITIAL CONDITIONS,TYPE=TEMPERATURE`/`*BOUNDARY`/`*CLOAD`/`*ORIENTATION`/`*EL PRINT`/`*EL FILE`/`*NODE FILE` 沿用既有三维实体解析和校验路径；C3D8I 的材料非线性/接触/绑定和动力类分析组合明确报错。历史关键字表原文保留。

## 阶段116 三维节点-面接触面积语义关键字更新

- `*SURFACE,TYPE=NODE` / `TYPE=ELEMENT`、`*CONTACT PAIR,TYPE=NODE TO SURFACE`、`*SURFACE BEHAVIOR`、`*CLEARANCE`：关键字与选项解析规则不变；从节点面积改按旧程序外部面/单元面权重及主面局部 Jacobian 回退计算；`LINEAR` 扩展与 `TABULAR` 的 `c0*sqrt(slave_area)` 阈值使用原始从面面积（原始面积为零时阈值 `1e-10`），`EXPONENTIAL` 阈值不依赖面积；无新增关键字/选项。
- `*STEP,NLGEOM` 与非 NLGEOM 路径：三维小应变采用参考构型面积和冻结的参考投影，三维 NLGEOM 每次装配刷新当前构型面积；二维/轴对称及面面接触关键字路径保持，所有既有未支持选项/组合报错规则保持。历史关键字表原文保留。

## 阶段117 几何非线性预载扰动频率/模态动力关键字更新

- `*STEP,NLGEOM`：允许作为第一静力预载步并接续第二分析步；预载快照保存 NLGEOM 标记、`*STATIC` 时间/增量控制、`*STEP,INC` 上限与预载步时间，预载后仅允许 `*FREQUENCY`（普通或 `PERTURBATION`）或存储频率后的 `*STEP,PERTURBATION *MODAL DYNAMIC`；第二分析步再次 `NLGEOM`、预载后 `*STATIC`/`*DYNAMIC`/`*BUCKLE`/`*STEADY STATE DYNAMICS`、含材料非线性/接触/绑定/非线性弹簧/振幅的预载均明确报错。
- `*STEP,PERTURBATION`：`*FREQUENCY` 支持 `STORAGE=YES`/`NO`（取消原 STORAGE=YES 拒绝）；第二分析步扰动仍要求前一静态预载步，第三分析步扰动模态动力要求前一已结束 `*FREQUENCY,STORAGE=YES` 且扰动标记与存储频率步一致；`*MODAL DYNAMIC` 扰动步允许且初始扰动取零，拒绝 `*INITIAL CONDITIONS` 位移/速度；扰动静态/动力/屈曲/稳态仍拒绝。
- `*FREQUENCY`：预载后普通频率步（无 PERTURBATION）接受并保存 `frequency_perturbation=0`；`*STATIC` 数据行总时间同步写入 `step_time`，预载模态动力输出时间包含预载步时间；既有频率参数、模态数、频率窗与 `STORAGE` 规则保持。
- `*MODAL DYNAMIC`：新增预载扰动路径，预载后非扰动 `*MODAL DYNAMIC` 明确报错；多步模态动力既有频率存储步后两个模态动力步规则保持，第三分析步现在也接受“静态预载→频率存储→模态动力”三步序列；`*INITIAL CONDITIONS` 在扰动模态动力下明确拒绝。历史关键字表原文保留。

## 阶段118 二维/轴对称绑定关键字更新

- `*TIE`：`NAME=`、`POSITION TOLERANCE=`、`ADJUST=YES/NO` 解析与错误规则不变（未知选项、步后定义、主从面相同、主面非 ELEMENT、名称重复、非正或非有限容差、非法 ADJUST 明确报错）；支持 CPE*/CPS*/CAX* 二维/轴对称实体主面 2/3 节点线边及 TYPE=ELEMENT 线边或 TYPE=NODE 从面；主从面混合二维/三维或平面/轴对称明确报错；二维绑定仅使用 x/y 平动自由度，z 不参与装配。
- `*CONTACT PAIR`：`PRESSURE-OVERCLOSURE=TIED` 支持二维/轴对称 `NODE TO SURFACE` 与 `SURFACE TO SURFACE` 组合；TIED 与 ADJUST、`*CLEARANCE`、`*FRICTION` 组合继续明确拒绝；二维 TIED 接触对与 `*TIE` 均不输出普通接触状态。
- 组合与拒绝：Johnson-Cook 塑性+绑定、二维小应变绑定+温度、二维 NLGEOM 绑定+非零温度、二维 NLGEOM 绑定+材料非线性/材料方向、各向异性弹性/膨胀+绑定/接触、预紧截面+绑定/接触、壳/梁/薄膜+接触/绑定保持明确报错；三维 TIE、三维 TIED 接触对与既有二维接触/面面解析规则保持。历史关键字表原文保留。

## 阶段119 预紧组合与 *BOUNDARY 空字段关键字更新

- `*BOUNDARY`：逗号分隔数据行保留空字段并按旧程序语义解析，`节点或集合,起始自由度,,数值`（第三字段空）表示终止自由度等于起始自由度并读取第四字段数值；空/空白第三字段与第四字段省略或为空时终止自由度默认起始值、数值默认 0；兼容末尾逗号与 `节点,自由度,,`；空节点/集合名、空起始自由度、非整数自由度、非有限或非法数值、超过 4 个非空字段继续明确报错；不含逗号的数据行沿用既有空白/逗号切分规则。
- `*PRE-TENSION SECTION`：允许单个 `SURFACE=`（三维/二维实体面）或 `ELEMENT=`（B31/B31R 梁）预紧截面与既有三维/二维节点-面/面-面接触、`*TIE`、TIED 接触对、`*EQUATION`、参考节点 `*CLOAD`/`*BOUNDARY`（含非零指定位移）组合，走小应变线弹性静力（含接触时走既有小应变非线性静力/接触增量路径）；仍拒绝材料非线性、NLGEOM、第二分析步、动力/模态/屈曲/稳态/PERTURBATION、耦合、刚性体、多预紧截面、`*SECTION PRINT`、壳预紧及梁预紧单元分布载荷。
- `*CONTACT PRINT,SET=`：新增兼容旧输入的节点集过滤选项（大小写不敏感，要求引用已定义节点集，否则报错），保存到 `contact_print_nset` 并对节点面从节点/面面从面片节点过滤输出；`SLAVE=`、`MASTER=`、`FREQUENCY=`、`TOTALS=` 与各分量别名规则保持，`SET=` 与既有选项重复校验规则沿用；预载/模态动力/稳态快照和步复位同步该字段。历史关键字表原文保留。

## 阶段120 动力多 *NODE PRINT 与过滤 *EL FILE 关键字更新

- `*NODE PRINT`：未结束的 `*DYNAMIC`（隐式/显式）与 `*MODAL DYNAMIC` 步内允许重复出现多个块，按输入顺序保存 `NSET=`、`U/ROT/NT/V/RF` 分量、`FREQUENCY=`、`TOTALS=`（仅既有静力/接触规则允许）与 `TIMEPOINTS=`；动力 `V` 允许、稳态 `V/NT/TOTALS` 拒绝、其他分析步重复定义及空块/未知分量规则保持。`TIMEPOINTS=` 仍仅允许 `*MODAL DYNAMIC,DIRECT=NO` 步，未知/空/与 FREQUENCY 冲突报错；多块时每块可引用各自主时点集并合并为积分落点。
- `*EL FILE`：未结束的 `*DYNAMIC`/`*MODAL DYNAMIC` 步新增支持 `NSET=节点集` 或 `ELSET=单元集`（大小写不敏感、两者互斥、集合须存在且非空、选项不得重复）；静力/频率/屈曲步仍只支持 `OUTPUT=`/`FREQUENCY=`，稳态仍只支持既有 `ELSET=`，其他选项明确报错；`S/E/ENER/PEEQ/NOE` 等既有分量规则保持，`ME/THE` 仅静力、`PHS` 仅稳态、`CENT` 拒绝不变。过滤 EL FILE 未显式给 `FREQUENCY=` 时沿用步内最近显式输出频率（缺省 1），未过滤保持默认 1。
- 输出语义：`*NODE PRINT` 多块按块顺序、各自集合/分量/频率/时点写 DAT；`*EL FILE` 的 NSET/ELSET 过滤 FRD ENER/STRESS/TOSTRAIN/PEEQ 输出节点集合与步头节点数；*NODE FILE/EL PRINT/CONTACT PRINT/CONTACT FILE/SECTION PRINT 既有选项与拒绝规则不变。历史关键字表原文保留。

## 阶段121 *MODAL DYNAMIC 阻尼器关键字更新

- `*DASHPOT`：常值系数 DASHPOTA/DASHPOT1/DASHPOT2 可在 `*FREQUENCY,STORAGE=YES` 后的 `*MODAL DYNAMIC` 中使用，支持 DASHPOTA 沿节点连线、DASHPOT1 单节点自由度、DASHPOT2 两节点各自自由度；系数/自由度校验规则、缺少定义分析前校验与错误集合规则不变。频率相关两列 `系数,频率` 表在模态动力仍明确拒绝（解析末及模态校验均报错）。
- `*MODAL DYNAMIC`：允许与常值阻尼器、全局 `*DAMPING` 及 `*MODAL DAMPING`（直接或 `RAYLEIGH`）共存；阻尼器物理模态阻尼矩阵 `C_modal` 始终叠加，`*MODAL DAMPING` 覆盖全局 Rayleigh 时阻尼器贡献保留；`DIRECT=NO`/TIMEPOINTS/多步模态动力/初始条件/预载扰动路径按既有模态路径支持；`*BASE MOTION` 或步内 `*BOUNDARY,AMPLITUDE` 与阻尼器组合明确拒绝；既有非零指定位移、接触/绑定、温度、材料非线性、NLGEOM、非零初始等拒绝保持。历史关键字表原文保留。

## 阶段122 *DYNAMIC DIRECT 取值与默认增量规则

- `*DYNAMIC`：接受无值 `DIRECT`、`DIRECT=YES` 表示固定步长，接受 `DIRECT=NO` 表示非固定步长（缺省也为非固定步长，与旧程序 `idrct=0` 一致）；其他 DIRECT 取值明确报错。`DIRECT=NO` 时缺省最小增量按旧程序取 `min(初始增量, 1e-10*总时间)`，缺省最大增量为总时间，初始增量超过最大增量时按旧规则截断。
- 非 DIRECT 隐式动力收敛后按 1.5 倍增长步长并受最大增量与步末余量制约；`DIRECT`/`DIRECT=YES` 保持固定步长。`*DAMPING,ALPHA/BETA` 语义、解析位置与既有组合规则不变。

## 阶段123 *TRANSFORM 与 *NODE PRINT GLOBAL 关键字更新

- `*TRANSFORM`：仅允许位于所有 `*STEP` 之前；选项仅 `NSET=`（必填、须为已定义且非空的节点集合）与 `TYPE=`（`C` 圆柱、`R` 矩形；缺省按旧程序为矩形；其他取值报错）；唯一数据行为六个有限数（圆柱为轴线上两点 `x1,y1,z1,x2,y2,z2`，矩形为两个方向向量），缺失/多于六个、非数值、零长度轴或方向、平行方向明确报错；重复数据行、未知选项、节点重复变换（节点已属其他定义）明确报错；不同节点集合可分别定义。
- `*NODE PRINT`：新增 `GLOBAL=YES/NO`（大小写不敏感，缺省 `NO`），无效值或空值明确报错；该选项按每个 `*NODE PRINT` 块保存（静力/动力/模态动力多块数组 `CcxNodePrintRequest.global`、稳态块 `CcxSteadyNodePrint.global`、预载快照 `node_print_global`），与 `NSET=`、`TOTALS=`、`FREQUENCY=`、`TIMEPOINTS=` 组合规则保持；变换节点缺省/`GLOBAL=NO` 输出局部 U/RF 并附 ` L` 标记，`GLOBAL=YES` 输出整体值，`TOTALS` 与 FRD 仍按整体坐标。
- 组合拒绝：`*TRANSFORM` 与 `*STEP,NLGEOM`、材料非线性、`*VISCO`、接触/绑定、`*PRE-TENSION SECTION`、`*RIGID BODY`、`*COUPLING`/`*KINEMATIC`、`*DISTRIBUTING`/`*DISTRIBUTING COUPLING`、非线性弹簧、C3D8I、`*DYNAMIC`、`*MODAL DYNAMIC`、`*STEADY STATE DYNAMICS` 组合明确报错；变换节点无活动平动自由度时明确报错。历史关键字表原文保留。

## 阶段124 复合壳逐层 *EL PRINT GLOBAL 与结果输出关键字更新

- `*EL PRINT`：新增接受 `GLOBAL=YES` 与 `GLOBAL=NO`（大小写不敏感；空值由通用选项解析报 “关键字选项必须为 名称=值 形式”，其他值报 “GLOBAL 仅支持 YES 或 NO”）；`ELSET=`、`FREQUENCY=`、`TOTALS=` 规则不变，`el_print_global` 写入 `CcxAnalysisSpec`、预载快照 `CcxPreloadPrintSpec` 与模态动力步骤快照 `CcxModalDynamicStep` 并在新 `*STEP` 复位为 0。对复合壳：缺省（0）与 `GLOBAL=NO` 输出逐层点层材料局部结果并附 20 字符层标识，`GLOBAL=YES` 输出整体结果无标识；显式 `GLOBAL=NO` 作用于非复合壳单元（含实体/非复合壳等）时明确报错。
- `*SHELL SECTION,COMPOSITE` 逐层结果语义：第 2 字段积分点数仍只校验保存，不改变每层固定 2 个厚度 Gauss 点（旧程序壳展开语义）；层按输入顺序自底向上、层中心 `z` 相对总厚度中面；`*EL PRINT` 的 `S/E/ME` 按层主序、厚度下侧/上侧、面内规则顺序逐点编号输出，`S/E/ME` 六分量中 `σzz=σxz=σyz=0`、总应变 `εzz=εxz=εyz=0`（机械应变对应扣热应变分量）；`*EL FILE` 的 `S/E/NOE` 维持 FRD 节点平均块，由逐层结果按层厚加权平均得到。历史关键字表原文保留。

## 阶段125 S6 壳积分规则与关键字兼容更新

- 本阶段未新增或变更输入关键字及选项；`*ELEMENT,TYPE=S6`、`*SHELL SECTION`（单层/`COMPOSITE`/`OFFSET`/`NODAL THICKNESS`/`ORIENTATION`）、`*EL PRINT,GLOBAL=` 与 `*EL FILE` 的解析和校验规则保持不变。
- 单元内部积分语义：S6 横向剪切使用 3 点三角规则，钻孔稳定与一致质量矩阵使用 6 点四次精确三角规则（面内结果积分点仍为 3 点）；单层与复合 S6 共用上述规则，既有 `*SHELL SECTION,COMPOSITE` 逐层结果点数/层序/层标识输出与阶段124一致。历史关键字表原文保留。

## 阶段126 各向异性弹性 + *PLASTIC 与 *EL FILE SDV 关键字更新

- `*ELASTIC,TYPE=ORTHO/ORTHOTROPIC/ANISOTROPIC/ANISO/ENGINEERING CONSTANTS`：在既有三维实体线弹性基础上，允许与同一材料 `*PLASTIC`（ISOTROPIC/KINEMATIC/COMBINED、*CYCLIC HARDENING、软化、温度相关曲线）组合用于三维实体小应变静力/预载路径；要求无二维实体/壳、无接触/绑定、无 NLGEOM、无各向异性热膨胀、无蠕变/超弹性、非 Johnson-Cook；二维实体或壳等其他单元组合明确报错。
- `*PLASTIC`：不再因各向异性弹性本身在解析/模型设置阶段拒绝，改由最终输入与非线性入口按单元类别/分析类型校验；Johnson-Cook 与各向异性仍拒绝；*CREEP 与各向异性仍拒绝。
- `*EL FILE`：新增接受静力分量的 `SDV`（20 分量节点状态变量 FRD 块，仅材料非线性静力；线性静力/动力/模态/稳态明确报错）；`*EL PRINT,SDV` 仍拒绝。
- 其他既有组合与错误边界保持；历史关键字表原文保留。

## 阶段127 各向异性弹性 + *CREEP 与 *VISCO 关键字更新

- `*ELASTIC,TYPE=ORTHO/ORTHOTROPIC/ANISOTROPIC/ANISO/ENGINEERING CONSTANTS`：允许与同一材料 `*CREEP` 组合用于三维实体小应变静力/`*VISCO`（含温度相关矩阵/蠕变曲线与既有矩形/圆柱材料方向）；若同时定义 `*PLASTIC` 仅允许各向同性硬化（ISOTROPIC），KINEMATIC/COMBINED/`*CYCLIC HARDENING`、Johnson-Cook、超弹性/超泡沫、各向异性热膨胀、接触/绑定、二维实体、壳、`NLGEOM` 组合明确拒绝；各向异性塑性（无蠕变）规则保持阶段126。
- `*CREEP`：不再在解析/模型设置阶段拒绝各向异性弹性，改为按上述组合规则在输入末、模型校验及非线性入口核查；`LAW=NORTON`、A/n/m 正性与温度严格递增规则不变；`*CREEP` 数据行温度插值在与各向异性矩阵温度插值同一材料解析副本中进行；二维/壳/接触/绑定/`NLGEOM` 组合明确报错。
- `*VISCO`：选项与数据行规则（CETOL、DIRECT、SOLVER、时间增量/总时间/最小最大增量）不变；可驱动三维实体各向异性弹性 + `*CREEP`（及各向同性 `*PLASTIC`+`*CREEP`）小应变黏塑性分析，`CETOL` 使用 `plastic_strain_rate` 增量级率变化判据，既有固定/自适应时间增量、历史提交/回滚、输出规则保持。
- `*EL PRINT` / `*EL FILE`：新增接受 `CEEQ`、`CE` 作为 `PEEQ`/`PE` 的别名并按旧程序语义统一写入等效塑性应变块（`*EL PRINT,TOTALS` 与这些别名的互斥规则一致）；其余分量与错误边界保持。历史关键字表原文保留。

## 阶段128 接触/绑定频率与预载/控制关键字更新

- `*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED`：允许缺省或一行数据行（第一字段正法向罚刚度，可选第二张量值和第三 `c0` 系数；数值均须为有限正数），保存到相互作用 `normal_stiffness` 并由面面 TIED 频率/接触切线使用；`HARD` 仍不接受数据行。
- `*FRICTION`：TIED 接触对不再拒绝摩擦定义；面面 LINEAR/TIED 接触按摩擦系数与切向罚刚度（缺省取法向刚度）提供切向切线，频率步在预载扰动路径按已提交粘着/滑动状态选择分支；静态 TIED 锚点路径保持既有绑定罚函数语义。
- `*STEP,PERTURBATION` / `*STEP,NLGEOM` / `*FREQUENCY`：允许首步 `*STEP,PERTURBATION *FREQUENCY`（参考状态扰动频率）；允许 `*STEP *FREQUENCY`→`*STEP,NLGEOM *STATIC`→`*STEP,PERTURBATION *FREQUENCY` 三步序列（仅接触/绑定模型，第一步不接受打印/文件输出请求，第二步须 NLGEOM）；两步 `NLGEOM 静力预载`→`*STEP,PERTURBATION *FREQUENCY` 放开接触/绑定模型，普通第二静力/模态动力等既有拒绝保持。
- `*BOUNDARY`：模型定义阶段同一自由度重叠重复仍报错；分析步内（`step_count>0`）同一节点自由度再次给出 `*BOUNDARY` 时按旧程序 `bounadd` 覆盖语义更新指定位移与振幅，并保留掩码其余自由度。
- `*CONTROLS,PARAMETERS=LINE SEARCH`：新增接受（兼容 `LINESEARCH` 拼写），最多一行 5 个位置实数参数（`nls/smaxls/sminls/fls/etls`，空字段保留旧程序缺省 `1.5/0.25/1.01/1/1`）；面面接触几何非线性线搜索使用 `smaxls`/`sminls` 作为步长上下界，上下界相等时采用固定因子全步。
- `*MODEL CHANGE` 仍未实现，`beamptied3` 等输入在第 474 行明确报未支持关键字；历史关键字表原文保留。

## 阶段129 梁 `SECTION FORCES` 与 `OUTPUT=2D` 关键字更新

- `*EL FILE,SECTION FORCES`：新增无值选项（兼容 `SECTIONFORCES`），仅允许线性静力分析步，与 `OUTPUT=3D` 互斥，必须配合数据行 `S`；数据行 `S`、`NOE`、`FREQUENCY=` 及既有 `*EL FILE` 分量规则保持，`NOE` 与 `S`/`E`/`ME` 组合可用；非梁单元、非静力/`NLGEOM`/`*VISCO` 和非法选项明确报错。
- `*NODE FILE,OUTPUT=2D`：非稳态分析步接受 `OUTPUT=2D`（与既有 `OUTPUT=3D` 并存）；稳态频响步仍仅接受 `OUTPUT=3D`，保持既有错误语义。
- `*EL FILE,OUTPUT=2D`：仅在同时请求 `SECTION FORCES` 时接受并与 `OUTPUT=3D` 互斥；其余非稳态与稳态 `*EL FILE` 的 `OUTPUT=2D` 保持既有 `OUTPUT=3D` 报错，既有 `*EL FILE` 解析/输出回归不变。

## 阶段130 `*CONTACT DAMPING` 关键字更新

- `*CONTACT DAMPING`（兼容无空格别名 `*CONTACTDAMPING`）：必须位于所有 `*STEP` 之前且前有 `*SURFACE INTERACTION`，作用于当前活动相互作用；仅支持大小写不敏感选项 `TANGENTFRACTION=实数`（缺省 0，要求非负有限，空值/非数值/负值/非有限/未知选项/重复选项明确报错）；数据行严格要求恰好一行一个非负有限法向阻尼系数（缺失/多行/多字段/非数值/负数/非有限明确报错，第二行按重复定义报错）；同一相互作用重复定义报错，不同相互作用可分别定义；字段保存到 `CcxSurfaceInteraction`。关键字在静力接触分析中允许定义但不施加阻尼。
- 隐式 `*DYNAMIC` 接触组合规则：新增支持三维实体 `TYPE=NODE TO SURFACE`、非 TIED、无 `*FRICTION`、无 `*TIE`、无预载的接触对线性化刚度与接触阻尼；`*DYNAMIC,EXPLICIT`、`*TIE`、TIED 接触对、`TYPE=SURFACE TO SURFACE`、`*FRICTION`、二维/轴对称接触与含接触预载动力明确报错；既有 `*DYNAMIC` 的 NLGEOM、材料非线性、非线性弹簧、温度、非零边界、TRANSFORM、C3D8I、薄膜、模态/屈曲/稳态等组合限制保持。历史关键字表原文保留。

## 阶段131 `*MODEL CHANGE` 关键字更新

- `*MODEL CHANGE`：新增支持 `TYPE=CONTACT PAIR`（兼容 `TYPE=CONTACTPAIR` 无空格形式，大小写不敏感）与无值动作 `REMOVE`/`ADD`；必须位于未结束的 `*STEP` 内（可位于分析类型关键字之前或之后），步外或 `*END STEP` 后明确报错；仅支持频率/扰动频率分析步，`*STATIC`/`*DYNAMIC`/`*VISCO`/`*MODAL DYNAMIC`/`*STEADY STATE DYNAMICS`/`*BUCKLE` 等含模型变更的步明确报错；重复选项、空值、未知选项、缺少 `TYPE`、`ADD` 与 `REMOVE` 同现或都缺、`TYPE=ELEMENT`、`ADD=WITH STRAIN`、`MECHSTRAINTORESIDUAL` 明确拒绝。唯一数据行为“从面,主面”两个非空字段，按模型已定义接触对匹配（从面必须在前、主面在后），缺失/多行/字段数错误/未知面/未知接触对/主从顺序反向明确报错；同一分析步多个卡片按输入顺序记录且同一接触对以最后一条为准；含模型变更的分析步后继续下一分析步明确拒绝；普通 `*FREQUENCY` 步允许模型变更解析/运行但按既有语义忽略接触刚度。历史关键字表原文保留。

## 阶段132 GAPUNI 与 `*GAP` 关键字更新

- `*ELEMENT,TYPE=GAPUNI,ELSET=...`：新增二节点单轴非线性间隙单元类型（2 节点、每节点 3 个平移自由度、无转动/质量/积分点/截面）；节点数/缺失/未知节点/多余字段沿用既有单元解析规则报错；不要求 `*SOLID SECTION` 或 `*SPRING` 定义参数。
- `*GAP`：必须位于所有 `*STEP` 之前（步内/步后明确报错）；仅支持大小写不敏感选项 `ELSET=`（必填，未知/重复/空选项明确报错）；ELSET 必须已定义且非空并且集合内所有单元均为 GAPUNI（否则明确报错），同一 GAPUNI 单元不得被多个 `*GAP` 或同一集合重复赋值。数据块要求且只允许一行数据，字段数 4～7：字段 1 初始间隙 clearance（有限实数，可正可负）；字段 2～4 法向 `nx,ny,nz`（有限、非零向量，按输入原值使用不归一化）；字段 5 按旧程序忽略（允许空或任意内容，如官方 `0.,0.,0.,1.,,1.e5,0.1`）；字段 6 弹簧常数 `k`（可选，缺省 `1e12`，有限正数）；字段 7 大间隙极限力 `F_inf`（可选，缺省 `1e-3`，有限正数）。缺失数据/多行/字段数越界/非数值/非有限/零法向/`k<=0`/`F_inf<=0`/重复定义明确报错；本阶段不支持多数据行或温度相关 GAP 参数。为保留空字段 5，数据行按逗号分段并保留中间空字段。
- `*SOLID SECTION`/连接属性与 GAPUNI：GAPUNI 不接受 `*SOLID SECTION`（立即/延迟截面路径均明确报错）也不接受 `*SPRING`/`*DASHPOT`/`*MASS` 参数；缺少 `*GAP` 的 GAPUNI 在输入最终校验与模型校验明确报错。
- 分析范围：GAPUNI 仅允许在单分析步 `*STEP,NLGEOM` 线弹性静力中使用；非 NLGEOM 线性静力、频率/屈曲/动力/模态动力/稳态/`*VISCO`、多步/预载/扰动、材料非线性、接触/绑定、预紧、`*TRANSFORM`、温度、刚性体/耦合/分布耦合明确报错。
- FRD 几何类型码 11（二节点线单元）；含 GAPUNI 模型 `reactions` 取内部力口径，静态 FRD `FORC` 输出与之一致；历史关键字表原文保留。

## 阶段133 `*MOHR COULOMB` 与 `*MOHR COULOMB HARDENING` 关键字更新

- `*MOHR COULOMB`：必须位于所有 `*STEP` 之前且在 `*MATERIAL` 之后（当前材料属性定义序列内），不接受任何关键字选项；数据块要求且只允许一行、恰好两个有限字段 `phi,psi`（度），要求 `0<phi<90`、`0<=psi<90`（换算分母非零、`k>1`、`m>0` 有限），缺失/多行/字段数不为 2/非数值/非有限/越界/未知选项/步内步后明确报错；材料必须已有各向同性常值 `*ELASTIC`，拒绝重复定义、与 `*PLASTIC`/`*CREEP`/`*HYPERELASTIC`/`*HYPERFOAM`/`*RATE DEPENDENT`/`*CYCLIC HARDENING`/温度相关弹性或膨胀组合。
- `*MOHR COULOMB HARDENING`：必须位于所有 `*STEP` 之前并紧跟同一材料的 `*MOHR COULOMB`（缺前置或时间顺序错误明确报错）；数据块至少一行、每行恰好两个有限字段 `粘聚力,等效塑性应变`，不支持第三温度列；粘聚力与应变须非负、首行应变必须为 0、后续应变严格递增，缺失/多行字段/非数值/非有限/负值/首行非零/非递增/重复定义明确报错；保存为粘聚力-等效塑性应变曲线并拒绝温度相关定义。
- 材料组合与分析范围：`*MOHR COULOMB` 不能与 `*PLASTIC`、`*CREEP`、`*HYPERELASTIC`、`*HYPERFOAM`、`*RATE DEPENDENT`、Johnson-Cook、`*CYCLIC HARDENING` 共存；输入最终校验要求 `*MOHR COULOMB HARDENING` 曲线存在，否则明确报错。Mohr-Coulomb 材料仅支持单分析步三维实体（`C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R`）小应变静力，明确拒绝 NLGEOM、二维/轴对称、壳/梁/桁架/连接/质量单元、接触/绑定、预紧、刚性体/耦合/变换、温度载荷及温度相关 `*ELASTIC`/`*EXPANSION`、动力/模态动力/频率/屈曲/稳态频响/`*VISCO`、多分析步/预载/扰动、`*EL FILE,SDV` 和 `C3D8I`；`*EL FILE S/PEEQ/NOE`、`*EL PRINT S/E/PEEQ`、`*NODE FILE U`/`*NODE PRINT U,RF` 既有输出可用。历史关键字表原文保留。

## 阶段134 两步线性静力与 `*CHANGE SOLID SECTION` 关键字更新

- `*CHANGE SOLID SECTION`：必须位于未结束的 `*STEP` 内，本阶段仅允许位于第二线性静力分析步（第一静力步/其他分析类型/步外/`*END STEP` 后明确报错）；仅支持大小写不敏感选项 `ELSET=集合名`、`MATERIAL=材料名`，两者必填且不能为空，重复/未知/`ORIENTATION=` 明确报错；不接受数据行；`ELSET` 必须已定义且非空且集合内全部为三维实体单元（拒绝梁/壳/桁架/连接/GAP/二维/轴对称），`MATERIAL` 必须已定义且为常值线弹性材料（拒绝塑性/蠕变/超弹性/泡沫/Mohr-Coulomb/Johnson-Cook/循环硬化/温度相关材料）；同一分析步多张卡片按输入顺序记录，后定义覆盖前定义；可位于分析类型关键字前后，但若所在第二分析步非静力则在 `*END STEP` 明确报错。
- 第二 `*STATIC` 分析步：允许接在第一线性静力步（非 NLGEOM、无材料非线性、无非线性弹簧、无振幅、无接触/绑定、无 `*SECTION PRINT`、无变换/刚性体/耦合/预紧/GAP、无温度载荷）之后；第二静力步继承第一步集中力/分布载荷（新增载荷叠加）、保留位移约束与方程（`*BOUNDARY,OP=NEW` 清除并替换，`*CLOAD,OP=NEW`/`*DLOAD,OP=NEW` 仍明确拒绝）；两步线性静力后拒绝第三分析步；`*TEMPERATURE` 第二步明确拒绝；第一静力步打印/文件输出请求保存为快照用于第一步输出，第二静力步输出请求独立解析。
- 输出步号：静力 DAT 标题按步号输出 `S T E P 1`/`S T E P 2`，FRD 步长头按步号输出 `1PSTEP` 与 `100CL` 序号，第二步时间为累计步时间（默认 1.0→2.0）；历史关键字表原文保留。

## 阶段135 `*PHYSICAL CONSTANTS` 与 `*DLOAD,NEWTON` 关键字更新

- `*PHYSICAL CONSTANTS`：支持无空格别名 `*PHYSICALCONSTANTS`；仅支持 `NEWTON GRAVITY=数值`（大小写不敏感，允许 `NEWTON GRAVITY` 或 `NEWTONGRAVITY`，内部空白规范化删除），数值必须为正的有限数（支持 `D` 指数）；必须位于所有 `*STEP` 之前，步内/步后明确报错；不接受数据行（后续数据行报“不接受数据行”）；缺少选项、同一卡片重复选项、重复卡片、空值/非数值/非有限/零/负值明确报错；`ABSOLUTE ZERO=`、`STEFAN BOLTZMANN=` 明确报“尚不支持”，其他未知选项明确报“不支持选项”。
- `*DLOAD` `NEWTON`：数据行严格为 `单元或集合,NEWTON` 恰好 2 字段（多余幅值/方向字段、缺字段明确报错）；不支持 `AMPLITUDE=`、`LOAD CASE=` 选项组合（`OP=NEW` 按既有规则明确拒绝尚未支持）；必须已在 `*STEP` 前定义正的 `*PHYSICAL CONSTANTS,NEWTON GRAVITY`；仅允许位于单分析步隐式线性 `*DYNAMIC`（DIRECT 或自适应增量；拒绝 `*STATIC`/`*VISCO`/`*DYNAMIC,EXPLICIT`/`STEP,NLGEOM`/模态/屈曲/稳态/模态动力/预载/多步/扰动），并拒绝与接触/绑定/预紧/刚性体/耦合/`*TRANSFORM` 组合；目标可为单元号或已定义非空集合，展开到每个目标单元并记录 `CCX_DLOAD_NEWTON`、`amplitude_index=-1`、`load_case=1`；目标必须为三维实体 `C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R`（`C3D8I`、梁/壳/桁架/连接/质量/GAP/二维/轴对称明确报错），目标材料必须有正的常值 `*DENSITY`（缺失/零/非正/温度相关明确报错）；未知单元/未知集合/空集合明确报错；同一单元多张重叠 NEWTON 卡片按严格规则明确拒绝（不叠加，不同单元/互斥集合允许多卡片）。历史关键字表原文保留。

## 阶段136 `*RIGID BODY` 在 `*STEP,NLGEOM` 下关键字更新

- `*RIGID BODY,NSET=...` / `*RIGID BODY,ELSET=...`（`REF NODE=`、`ROT NODE=` 必填）：线性和模态/屈曲/动力/预载路径保留既有小转动线性多点约束方程与错误边界；在单分析步 `*STEP,NLGEOM` 线弹性静力中，允许三维实体从节点并解释为有限转动约束 `u_node=u_ref+(R(w)-I)(X_node-X_ref)`，ROT 节点平移自由度 1～3 为整体有限转动向量，REF 节点坐标仍为转动中心。`NSET` 和 `ELSET` 均可（`ELSET` 仅三维实体单元）；REF/ROT 可为无单元连接独立节点并支持 `*BOUNDARY`（含非零指定位移/时间 ramp/振幅）和既有 `*CLOAD`/`*DLOAD`；允许既有 `*NODE PRINT/FILE` 与 `*EL PRINT/FILE` 分量。
- NLGEOM 支持范围与拒绝：仅单分析步线弹性静力、单个刚性体、三维实体从节点（`C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R`）、全部模型单元为三维实体、常值各向同性线弹性材料；`REF NODE` 与 `ROT NODE` 不得相同；梁/壳带转动从节点、二维/轴对称、非三维实体单元、`C3D8I`、材料非线性、接触/绑定（含 TIED 相互作用）、预紧、`*TRANSFORM`、`*COUPLING`/`*DISTRIBUTING`、温度载荷、多分析步/预载/扰动、动力/模态/屈曲/稳态/`*VISCO`/显式动力、多个 `*RIGID BODY`、其他多点约束/方程组合均明确报错；从节点依赖自由度被 `*BOUNDARY` 固定仍明确报错。历史关键字表原文保留。

## 阶段137 初始塑性应变关键字更新

- `*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN`（兼容 `TYPE=PLASTICSTRAIN`，大小写与内部空白不敏感）：必须位于所有 `*STEP` 之前，仅允许 `TYPE=` 选项，缺/空/重复/未知选项明确报错；数据行严格 `单元号,积分点号,六个初始应变分量`（8 字段，数值有限，分量顺序 xx,yy,zz,xy,xz,yz，剪应变为旧程序张量剪应变）；单元须存在且为 `C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R` 三维实体（`C3D8I`、二维/轴对称、梁/壳/桁架/质量/弹簧等明确报错），积分点号须在 1..该单元积分点数；同单元/积分点后写覆盖，未定义单元/积分点视为零；缺数据行、错误字段数、非有限值、未知元素/积分点明确报错。
- `*INITIAL STRAIN INCREASE`：必须位于未结束的第二线性静力 `*STATIC` 分析步内，要求前置 `*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN` 且模型为两步线性静力支持范围（无 NLGEOM/材料非线性/非线性弹簧/接触/绑定/预紧/振幅/温度/动力/模态/屈曲/稳态/VISCO/扰动），步外/第一步/单步/其他分析类型/无初始应变明确报错；不允许选项（未知选项/重复选项/格式错误按既有规则报错），数据行与 PLASTIC STRAIN 同格式，多行/多元素/多积分点可累加到第二静力步模型副本，同一位置多行累加，不修改第一静力步使用的原始初始应变；可与 `*CHANGE SOLID SECTION` 同时使用。历史关键字表原文保留。

## 阶段138 稳态热传导关键字更新

- `*CONDUCTIVITY`：必须位于所有 `*STEP` 之前且在 `*MATERIAL` 材料数据块内（`active_material` 有效；步内/步后、材料外明确报错）；仅允许选项 `TYPE=`，缺省或 `TYPE=ISO` 为各向同性常值导热，`TYPE=ORTHO`/`TYPE=ANISO`/未知选项明确报错；数据块要求且只允许一行、恰好两个有限字段 `k,温度`（温度列为旧格式占位，可为任意有限数），`k` 必须为正有限数，缺失/多行（含温度相关多行）/字段数不为 2/非数值/非有限/非正 k/重复定义明确报错。
- `*HEAT TRANSFER`（兼容 `*HEATTRANSFER`）：必须位于未结束的 `*STEP` 内；必须带 `STEADY STATE`（兼容 `STEADYSTATE`，选项不接受取值且不得重复），无 `STEADY STATE` 明确报“仅支持 STEADY STATE 稳态热传导，瞬态尚未支持”；拒绝 `TIME RESET`（`TIMERESET`）、`FREQUENCY`、`MODAL DYNAMIC` 与未知选项；同一分析步重复或与 `*STATIC`、`*DYNAMIC`、`*VISCO`、`*FREQUENCY`、`*BUCKLE`、`*MODAL DYNAMIC`、`*STEADY STATE DYNAMICS` 组合明确报错；数据块恰好一行 2～4 个正有限字段 `初始增量,步时间[,最小增量,最大增量]`，初始增量不得大于步时间，最大不得小于最小，缺失/多行/字段数非法/非数值/非有限/非正明确报错；解析后保存 `has_heat/heat_steady_state/heat_initial_increment/heat_time_period/heat_min_increment/heat_max_increment` 与 `step_time=步时间`，`*STEP` 打开新步时清零并释放热记录；`*END STEP` 接受热分析步。
- `*BOUNDARY` 热自由度 11：仅在未结束的稳态热分析步内允许，起止自由度必须均为 11（可写 `节点或NSET,11,11,值`，2～4 字段沿用边界解析，缺省值 0），值有限；节点号或已定义非空 NSET；同一节点重复定义后值覆盖；`OP=NEW` 清空独立热温度边界数组（不改模型机械约束数组），默认 OP 按覆盖语义；拒绝 `AMPLITUDE`、1～6 自由度/`11,12` 范围、未知节点/空集合；机械分析步自由度 11 继续按 1～6 范围拒绝。
- `*DFLUX`：必须位于未结束的热分析步内；拒绝 `AMPLITUDE` 与其他选项（`OP` 等报不支持选项）；数据块至少一行，每行恰好 3 字段 `目标,标签,幅值`，幅值有限（负值允许）；标签 `S1..S9`（大小写不敏感）为目标单元号或已定义非空 ELSET 的单元面（目标单元须存在、活动、三维实体受支持类型，`C3D8I`/非实体/已移除拒绝，面号须在单元面范围内）；标签 `S` 为目标 `*SURFACE,NAME=` 名称，要求该表面已定义且为非空 `TYPE=ELEMENT` 表面，逐面记录展开到单元面；未知单元/集合/表面、错误标签、面越界、字段数错误、非有限值、空集合明确报错；多行/多目标/同面重复均按记录追加。
- `*CFLUX`：必须位于未结束的热分析步内；拒绝任何选项；数据块至少一行，每行恰好 3 字段 `节点或NSET,自由度,幅值`；自由度仅允许 `0` 或 `11`（均映射温度自由度），其他自由度明确报错；幅值有限；目标为已定义节点或非空 NSET，未知节点/集合明确报错；同一节点多行及集合展开按节点累加数值。
- `*FILM`：必须位于未结束的热分析步内；拒绝 `AMPLITUDE`/`FILM AMPLITUDE` 与其他选项；数据块至少一行，每行恰好 4 字段 `目标,标签,环境温度,膜系数`；标签仅支持单元/ELSET 的 `F1..F9`，环境温度有限，膜系数非负有限（0 允许，按无对流处理），目标单元须为支持的三维实体并检查面号；节点膜对流（标签 `F`）与表面名形式明确报“尚未支持”，未知元素/集合、面越界、非有限、负膜系数、字段数错误明确报错。
- 其他热学关键字：`*RADIATE`、`*SPECIFIC HEAT`（兼容 `*SPECIFICHEAT`）、`*COUPLED TEMPERATURE-DISPLACEMENT`、`*THERMAL NETWORK`、`*GAP HEAT GENERATION` 统一明确报“关键字 ... 尚未支持”，不静默忽略；`*TEMPERATURE`、`*CLOAD` 等机械载荷或热模型中的接触/绑定/预紧/刚性体/耦合/`*TRANSFORM`/方程/机械约束/振幅/`*INITIAL STRAIN INCREASE` 组合在解析最终校验明确拒绝。
- 热输出：`*NODE PRINT` 在热步内仅允许 `NT`、`RFL`（其他分量明确报“仅支持 NT 或 RFL”），`RFL` 在非热步报错；`*EL PRINT` 在热步内仅允许 `HFL`（其他分量明确报“仅支持 HFL”），`HFL` 在非热步报错；`*NODE PRINT/FILE` 的热集合过滤沿用 NSET/ELSET 校验；`*NODE FILE`/`*EL FILE` 在热步内明确报“稳态热传导尚未支持 ... 热结果输出”；`TOTALS`/`GLOBAL`、接触打印/文件与 `*SECTION PRINT` 在热步最终校验拒绝。
- `*PHYSICAL CONSTANTS` 扩展：接受的选项统一去空白大写后为 `NEWTONGRAVITY`、`ABSOLUTEZERO`、`STEFANBOLTZMANN`，可任意组合且至少一个；`NEWTON GRAVITY` 必须正有限、`ABSOLUTE ZERO` 必须有限（可负）、`STEFAN BOLTZMANN` 必须正有限；步前、无数据行、空值/非数值/非有限/未知选项、同一卡片重复选项或同一常数跨卡片重复定义明确报错；各常数分别保存到模型独立字段，保留牛顿引力既有行为；热稳态求解本身不使用绝对零点或 Stefan 常数（输出温度不叠加绝对零点）。历史关键字表原文保留。

- 阶段139关键字扩展：`*RADIATE` 在未结束 `*HEAT TRANSFER` 步内解析数据行 `目标,标签,环境温度,发射率`，目标支持三维实体单元号或 ELSET 展开，标签支持 `R1..R9`，环境温度有限、发射率非负有限，多行多目标累加保存；拒绝所有选项（含 `AMPLITUDE`）并明确提示未实现、表面名目标（标签 R）、未知单元/集合、面越界、字段数不为 4、非有限/负发射率、步外与机械步，以及缺少 `*PHYSICAL CONSTANTS` 的 `STEFAN BOLTZMANN` 或 `ABSOLUTE ZERO`；二维/轴对称单元上的 `*RADIATE`、`*DFLUX`、`*FILM` 因目标校验仅接受三维实体面而明确报错。`*SPECIFIC HEAT`（兼容 `*SPECIFICHEAT`）须位于所有 `*STEP` 前的 `*MATERIAL` 块内，无选项、仅单行 1 或 2 字段 `c[,温度]`、正有限常值保存到材料，拒绝多行/多字段/负值/重复/步内/非材料上下文；稳态热分析接受该卡但忽略（瞬态热传导仍拒绝）。`*CONDUCTIVITY` 数据行允许一个字段（常值 k）或两个字段 `k,温度`（温度有限但常值），仍拒绝三字段/多行/非正/非有限/`TYPE=ORTHO/ANISO`。`*HEAT TRANSFER,STEADY STATE` 允许没有数据行并沿用默认初始增量 1、步时间 1，有数据行仍按 2～4 字段语义校验；`*STEP,NLGEOM` 与稳态热步组合被接受并按旧程序忽略几何非线性，机械 NLGEOM 行为不变；`TIME RESET` 仍明确拒绝（阶段139评估其多增量载荷累计语义后未实现）。历史关键字条目保留。

## 阶段140 `*MPC` 几何约束关键字更新

- `*MPC`：必须位于所有 `*STEP` 之前（步内/步后与 `PERTURBATION` 步明确报错），无任何支持选项（出现选项明确报“不支持选项”）；数据块至少一行，首行首字段为类型标签（大小写不敏感、不能为数值），其余字段与后续行每个字段为直接节点号或已定义非空 NSET 名称（按 NSET 成员顺序展开）；空数据块、缺标签、未知节点/集合、空集合、集合引用不存在节点、重复节点明确报错。
- 标签：`BEAM` 恰为 2 个节点（节点数不足/过多、初始距离为零或退化明确报错），生成 1 个保持初始距离的方程，依赖自由度取节点 a 最大初始坐标差方向；`STRAIGHT` 至少 3 个节点（前两节点重合或约束节点与端点重合明确报错），前两节点定义直线、每个后续节点在除直线主导方向外的两个横向自由度各生成 1 个约束方程；`PLANE` 至少 4 个节点（前三点共线或平面退化明确报错），前三节点定义平面、每个后续节点在法向最大分量方向生成 1 个约束方程；`MEANROT`、`DIST`、`USER`、`CYCLIC` 及其他标签明确报“尚未支持”或“未知”。
- 语义与拒绝：BEAM/STRAIGHT/PLANE 自动开启几何非线性 NLGEOM 静力；仅支持单分析步三维实体常值各向同性线弹性静态/NLGEOM 静力，拒绝与 `*EQUATION`（含 REMOVE 几何 MPC 方程）、刚性体、耦合/分布耦合、接触/绑定、预紧、`*TRANSFORM`、温度载荷、`*AMPLITUDE`、多分析步、动力、模态、屈曲、稳态、热、黏塑性、扰动、显式、非三维实体单元、材料非线性/各向异性/温度相关弹性组合，依赖自由度与 `*BOUNDARY` 冲突/重复依赖自由度明确报错。历史关键字表原文保留。

## 阶段141 `*MPC,MEANROT` 与 `*CONTROLS,PARAMETERS=FIELD` 关键字更新

- `*MPC` 新增标签 `MEANROT`：数据字段为节点云每个节点连续重复 3 次后接转轴节点（共 `3n+1` 个、`n>=1`），支持直接节点号与已定义 NSET 名称（按展开顺序，允许同一节点重复构成三重复模式）；空块/缺标签/步内/步后/`PERTURBATION`/选项、未知节点/集合、节点数量不满足 `3n+1`、三重复模式不匹配、节点云重复节点、转轴节点属于节点云、转轴坐标向量长度小于 `1e-10` 均明确报错；`DIST`/`USER`/`CYCLIC` 与其他标签保持明确拒绝。
- `*CONTROLS,PARAMETERS=FIELD`：位于分析步内，不接受额外未知选项；数据行 1～8 个非负有限实数字段（`ran,can,qa0,qau,rap,ea,cae,ral`），逗号空字段保留缺省值（0.005/0.01/0/0/0.02/1e-5/1e-3/1e-8），非数值/负值/非有限/字段过多/多行/空块/未知 `PARAMETERS` 选项明确报错；参数保存至 `CcxAnalysisSpec.controls_field[8]` 与 `controls_field_defined`，当前 NL 求解仅保存不映射收敛控制，已在 records 说明。
- 语义与拒绝：`MEANROT` 不自动开启 NLGEOM，支持单分析步线性静力或显式 `*STEP,NLGEOM` 几何非线性三维实体常值各向同性线弹性模型（单 `MEANROT`、不得与 BEAM/STRAIGHT/PLANE/`*EQUATION` 混合，拒绝接触/绑定/预紧/变换/刚性体/耦合/分布耦合/材料非线性/温度/振幅/多步/预载/扰动/动力/模态/屈曲/稳态/热/`*VISCO`/显式），依赖自由度与 `*BOUNDARY` 固定或已有方程冲突明确报错；历史关键字表原文保留。

## 阶段142 `T2D2`/`T3D3` 桁架单元关键字更新

- `*ELEMENT,TYPE=T2D2`：2 节点二维 x-y 平面桁架，节点 z 坐标必须为零（分析校验明确报错），每节点 x、y 两个平动自由度，节点数不足/过多、未知节点、未知类型明确报错。
- `*ELEMENT,TYPE=T3D3`：3 节点三维二次桁架，节点顺序为端节点 1、中间节点、端节点 2，每节点 x、y、z 三个平动自由度，三点高斯轴向积分，节点数错误/未知节点明确报错。
- `*SOLID SECTION`：T2D2/T3D3 均需且只接受一行正值有限截面面积（T3D3 虽为三维仍保留面积字段）；同一单元集合不得混合桁架与非桁架单元，缺少/非正/非有限面积明确报错；T3D2 原有语义保持。
- `*DLOAD,GRAV`：新增允许作用于 T3D3 桁架（参考构型一致体力），T2D2/T3D2 仍拒绝；T2D2/T3D3 的 CENTRIF、压力、温度载荷明确拒绝；T3D3 仅接受 GRAV 分布载荷。
- `*EL FILE,SECTION FORCES`：除既有梁线性静力外新增支持纯 T3D3 线性静力及单分析步 `*STEP,NLGEOM` 几何非线性静力（须同时请求 S 输出，`OUTPUT=3D` 仍互斥），FRD `STRESS` 的 `SZZ` 输出轴向力，其余分量为零；梁与 T3D3 混合、T2D2、非静力/多步/材料非线性/接触/绑定/预紧等明确拒绝。`*CONTROLS,PARAMETERS=TIME INCREMENTATION` 数据行继续可解析接受。
- 支持范围与拒绝：T2D2 仅支持单分析步线性静力（可与二维平面/轴对称实体混合），拒绝 NLGEOM、动力/模态/屈曲/稳态/热/黏塑性、材料非线性/各向异性/温度相关弹性/热膨胀、接触/绑定/预紧/刚性体/耦合/分布耦合/方程/MPC/变换、温度与分布载荷；T3D3 仅支持纯 T3D3 模型单分析步线性静力或 NLGEOM 静力（允许 GRAV），拒绝与其他单元混合、温度/热膨胀、材料非线性、接触/绑定/预紧、方程/MPC/变换、多步/动力等；历史关键字表原文保留。

## 阶段143 瞬态热传导关键字更新

- `*HEAT TRANSFER`（无 `STEADY STATE`）：位于未结束 `*STEP` 内、与稳态/其他分析类型互斥、同一步重复定义拒绝；瞬态必须提供一行数据 `初始增量,总时间[,最小增量,最大增量]`（2～4 字段、有限正数、初始增量≤总时间、最大≥最小），缺数据行/非数值/非正/字段数非法明确报错；`TIME RESET`、`FREQUENCY`、`MODAL DYNAMIC` 及未知选项继续拒绝；`STEADY STATE` 稳态行为与无数据行默认值保持。
- `*STEP,INC=...`：瞬态热传导读取最大增量数（缺省 100），超出明确报错；`*STEP,AMPLITUDE=RAMP`/`AMPLITUDE=STEP` 新增解析（值大小写不敏感，其他值报错），仅允许用于热分析步，其他分析步在最终校验拒绝；`NLGEOM`/`PERTURBATION`/`INC` 既有行为保持。
- `*INITIAL CONDITIONS,TYPE=TEMPERATURE`：瞬态热传导以其作为初始温度场（节点/NSET/全模型，未显式节点缺省 0）；至少需要一条初温定义，完全缺失明确报错；既有机监测温解析/保存保持。
- `*SPECIFIC HEAT` 与 `*DENSITY`：瞬态必须存在且正有限；`*CONDUCTIVITY` 必须存在且正有限；单行常值/两字段常值规则沿用，多行温度相关数据与温度相关密度继续拒绝。
- `*BOUNDARY` 自由度 11：瞬态固定温度边界；`AMPLITUDE=RAMP` 时温度边界从节点初温线性过渡到指定值，`STEP`/缺省在首增量取全值。`*BOUNDARY,AMPLITUDE` 继续拒绝。
- `*FILM`、`*DFLUX`、`*CFLUX`：瞬态可用的三维面薄膜/分布热流与节点集中热流；`RAMP` 时 `*FILM` 环境温度与 `*DFLUX`/`*CFLUX` 幅值从 0 线性增长、膜系数不缩放，`STEP`/缺省首增量施加全值；二维 `*DFLUX`/`*FILM` 仍按“仅支持三维实体单元”拒绝；关键字级 `AMPLITUDE` 选项继续拒绝。
- `*RADIATE`：瞬态热传导明确拒绝（“瞬态热传导暂不支持 *RADIATE 辐射边界”）；稳态辐射原有解析/求解保持。
- `*NODE PRINT`/`*EL PRINT`：瞬态支持 `NT`/`RFL`（节点打印）与 `HFL`（单元打印），`FREQUENCY=n` 按增量号整除输出；`*NODE FILE`/`*EL FILE` 热输出与机械分量混用明确拒绝。
- 兼容性：单独 `*` 行按旧输入分隔行忽略；不实现 `*RESTART`、`*SUBMODEL`、`*SUBSTRUCTURE`；历史关键字条目原文保留。

## 阶段144 `*STEP,THERMAL NETWORK` 与 `*FILM,F#FC` 关键字更新

- `*STEP` 新增选项 `THERMAL NETWORK`（兼容 `THERMALNETWORK`）：接受空值，带取值报错“不接受取值”，两种写法同时给出报错重复，未知选项仍明确拒绝；记录 `spec.thermal_network=1`，每个 `*STEP` 重新复位；与 `*HEAT TRANSFER`（稳态/瞬态）及 `AMPLITUDE=RAMP/STEP` 组合允许，与静力、动力、频率/模态、屈曲、稳态频响、黏塑等非热分析组合在最终校验明确拒绝并提示仅支持 `*HEAT TRANSFER`。
- `*FILM` 数据行新增强制对流形式 `目标,F1FC..F9FC,环境节点号,膜系数`（标签大小写不敏感）：目标为单元号或 ELSET 并逐单元面展开，第三字段解析为已存在节点 ID（不存在的节点/非整数/误填环境温度明确报错，不支持节点集合），膜系数非负有限（0 允许）；可与普通 `目标,F1..F9,环境温度,膜系数` 行并存叠加；字段数不足/过多、非法面标签（含 F0FC 等）、负膜系数、步外或非热分析步、二维/非三维目标继续明确报错；`*FILM,AMPLITUDE`/`FILMAMPLITUDE` 选项仍拒绝。
- 强对流环境节点要求：必须在同一热分析步通过 `*BOUNDARY` 自由度 11 指定固定温度（无单元连接的固定节点合法并从自由系统消元）；缺少该边界时解析/校验阶段明确报错“强制对流 *FILM 环境节点必须通过 *BOUNDARY 自由度 11 指定固定温度”，不进入求解器产生奇异。
- 兼容性：单独 `*THERMAL NETWORK` 关键字仍明确报“尚未支持”；既有热/机械关键字与输出关键字行为保持；历史关键字条目原文保留。

## 阶段145 关键字与语义补充

- `*MPC`：新增 `DIST` 标签，数据行格式 `DIST, nodeA,nodeA,nodeA, nodeB,nodeB,nodeB, nodeC`（7 字段，A/B 连续重复三次，nodeC 为虚拟节点，其第一坐标绝对值给出距离上限 d）；节点号或 NSET 展开均按旧规则展开；要求 A/B/C 为不同且存在的节点、初始 A-B 距离及主导分量非零、d 为非零有限数、仅允许单一定义且不能与 BEAM/STRAIGHT/PLANE/MEANROT/用户 `*EQUATION` 混合；DIST 自动开启几何非线性（未显式 `*STEP,NLGEOM` 也按 NLGEOM 路径）；官方 `dist` 中虚拟节点 262 无单元连接、不参与结构活动自由度，`*BOUNDARY 262,1,1,0.` 可正常解析且不影响结构结果，`*NODE PRINT` 仅按 NSET 输出指定节点。
- 两步几何非线性 `*STEP`/`*STATIC`：支持第一 `*STEP,NLGEOM`（含 DIST 自动 NLGEOM）`*STATIC` 后接第二 `*STEP`（可省略或重复 `NLGEOM`，沿用第一步几何非线性状态）`*STATIC`；两步各自解析 `*STATIC,DIRECT` 数据行（初始增量、总时间、最小/最大增量）、`*CLOAD`、`*BOUNDARY` 与 `*NODE PRINT`/`*NODE FILE`/`*EL PRINT`/`*EL FILE` 请求并保存独立快照；第二分析步载荷值从第一步末值按步内时间线性过渡到本步目标值（本步内重复 `*CLOAD` 同节点/自由度后定义覆盖前值并覆盖上一步载荷；未重定义的旧载荷持续）；第二分析步固定自由度指定位移按相同起点到目标值线性过渡；支持边界重复定义与 `OP=NEW` 快照隔离；明确拒绝第三分析步、线性第一步后 NLGEOM、材料非线性、非线性弹簧、振幅、接触/绑定、预紧、变换、刚性体、耦合、温度/温度载荷、`*DLOAD` 分布载荷、`*CHANGE SOLID SECTION`、`*INITIAL STRAIN INCREASE`、`*SECTION PRINT`、非三维实体/C3D8I、混合分析类型（动力/模态/屈曲/稳态/热/黏塑性/扰动）等。
- 输出标题：两步几何非线性 DAT 每步输出 `S T E P n`，每收敛增量输出 `INCREMENT k` 与累计分析步时间（第二步时间从第一步时间周期叠加）；FRD/`.sta`/`.cvg` 同步按步和增量记录。

## 阶段146 `*MODEL CHANGE,TYPE=ELEMENT` 关键字更新

- `*MODEL CHANGE,TYPE=ELEMENT`：仅允许位于两步几何非线性静力（`*STEP,NLGEOM` `*STATIC`）序列的分析步内；支持 `REMOVE` 与 `ADD=WITH STRAIN`（`TYPE=ELEMENT` 与 `ADD=WITH STRAIN` 均兼容大小写与空格/无空格写法），不接受同时 `ADD` 与 `REMOVE`、无动作或未知选项/取值；数据块可多行，每字段为正整数单元号或已定义且非空的 ELSET 名称（按单元号展开），引用不存在的单元/集合、非三维实体单元、C3D8I、同一分析步内重复元素明确报错。
- 明确不支持并报错：`*MODEL CHANGE,TYPE=ELEMENT,ADD`（应力-free 激活）、`ADD=STRAINFREE`、`MECHSTRAINTORESIDUAL`；`TYPE=ELEMENT` 与 `TYPE=CONTACT PAIR` 在同一分析步混用、放在频率/动力/线性静力/热等非两步 NLGEOM 步或单步输入、第三分析步均明确拒绝；`TYPE=CONTACT PAIR` 既有频率/扰动步解析与错误行为保持不变。
- 两步元素模型变更快照：第一分析步元素变更（`preload_element_changes`）与第二分析步当前元素变更（`element_changes`）在打开第二 `*STEP` 时分离保存，当前步记录在新步开始时复位；第一分析步的 `REMOVE` 与第二分析步的 `ADD=WITH STRAIN` 通过活动状态推演校验（移除已移除、激活已激活单元报错）。
- 输出请求跨步持续：第二分析步未显式定义文件输出请求时继承第一分析步的 `*NODE FILE`/`*EL FILE`/`*CONTACT FILE` 请求（含集合过滤与频率），使官方 `modelchel` 第二分析步继续输出 FRD STRESS 块；关键字选项其他行为保持。

## 阶段147 三步 NLGEOM 与元素应力-free 激活关键字更新

- `*STEP`/`*STATIC`：支持最多三个连续 `*STEP`（第二/第三 `*STEP` 可省略 `NLGEOM`，继承几何非线性状态）后接 `*STATIC`（可 `DIRECT`）；第三步 `*STATIC` 独立解析并保存步参数，第三 `*STEP` 打开时对第二分析步载荷/约束/方程/温度/输出请求/元素模型变更做独立快照，第四 `*STEP` 明确报“最多支持三个分析步”；第三步必须为非混合几何非线性静力步，否则最终校验明确报错；第二步/第三步载荷未重定义时保持上一步数值（持久），重定义时覆盖并保留上一步基线用于步内线性过渡。
- `*MODEL CHANGE,TYPE=ELEMENT`：新增支持 `ADD`（无取值）与 `ADD=STRAINFREE`，二者与 `ADD=WITH STRAIN` 互斥且均与 `REMOVE` 互斥，重复/组合 ADD 明确报错；`ADD`/`ADD=STRAINFREE` 表示应力-free 重新激活（激活步起始当前构型应变存为初始应变使瞬间应力为零），`ADD=WITH STRAIN` 保持阶段146带应变激活；`MECHSTRAINTORESIDUAL` 继续明确报“尚未支持”；元素号/ELSET 展开、三维实体排除 C3D8I、空集合、未知单元、同一步重复与混用 `TYPE=CONTACT PAIR` 规则沿用；跨步状态冲突（移除已移除、激活已激活）在最终校验明确报错。
- 输出请求跨步继承：后续几何非线性静力分析步未显式给出任何 DAT 打印请求时，按旧程序请求跨步保持语义继承前一分析步生效的 `*EL PRINT`/`*NODE PRINT`/接触/截面打印请求（`*EL FILE`/`*NODE FILE`/`*CONTACT FILE` 沿用既有继承逻辑），使 `modelchel2` 第二/第三步继续输出 `ELSET=E1 S` 块（第二步元素移除后为空块）。

## 阶段148 五步 NLGEOM、`MECHSTRAINTORESIDUAL`、`*BOUNDARY,FIXED/OP=NEW` 与多步 `*DLOAD` 关键字更新

- `*STEP`/`*STATIC`：支持最多五个连续几何非线性静力分析步（第二至第五 `*STEP` 可省略 `NLGEOM` 并继承几何非线性，`*STATIC` 可带 `DIRECT`），每步独立快照步控制参数、载荷/分布载荷、约束、方程、打印请求与元素模型变更；第六 `*STEP` 明确报“最多支持五个分析步”；四/五步仅支持三维实体常值各向同性线弹性 NLGEOM 静力，其他序列第四/第五步及第四步线性/混合分析明确拒绝；模态动力仍最多三步。
- `*BOUNDARY,FIXED`：仅在多步 NLGEOM 静力分析步（含前一分析步）有效，将目标节点当前（上一分析步末）位移作为本步及后续继承步的固定指定位移；要求无取值、仅平动自由度 1～3、不给出指定位移数值、不得与 `AMPLITUDE` 同用、不得用于步前/单步 NLGEOM/线性/热/稳态/模态动力等，错误信息明确；普通 `*BOUNDARY` 重定义同自由度时清除固定标记，`*BOUNDARY,OP=NEW` 清除此前全部约束后按新约束求解；`*BOUNDARY` 的 `OP` 只接受 `NEW`/`MOD`（`OPNEW`/`OPMOD`），非法取值报错。
- `*DLOAD` 多步 NLGEOM：仅接受三维实体面压力 `P1..P6`（单元号或 ELSET 展开），拒绝 `GRAV`/`CENTRIF`/`P?NP`/壳梁 `P`/`NEWTON` 以及 `AMPLITUDE`/`LOAD CASE`、既有 `OP=NEW/OP=MOD` 仍明确拒绝；同单元面在后续步重定义覆盖旧记录，未重定义时持久继承；移除单元上的压力在移除步忽略、重新激活后按持久记录生效；`modelchel3` 第二分析步定义的 `11,P6,100.`/`9,P6,100.` 持续至第五步。
- `*MODEL CHANGE,TYPE=ELEMENT,MECHSTRAINTORESIDUAL`：可与 `TYPE=ELEMENT` 单独使用，明确不与 `ADD`/`ADD=STRAINFREE`/`ADD=WITH STRAIN`/`REMOVE` 同时（同关键字或同分析步混用报错），选项重复报错；元素号/ELSET 展开、空集合/未知单元/非三维实体/排除 C3D8I/同一步重复元素沿用；仅多步 NLGEOM 静力且需要前一分析步，目标单元必须当前活动（移除状态报错）；作用于当前活动单元的机械/Green-Lagrange 应变转换为残余初始应变，使当前位移下应力为零并在后续加载中由应变增量产生应力。
- 输出请求继承：后续分析步未显式给出 DAT 打印请求时按旧程序语义继承前一有效 `*EL PRINT`/`*NODE PRINT` 等请求（`modelchel3` 第一步 `EL PRINT ELSET=E1 S` 延续至第二至第五步，第二步移除元素后输出空块标题/空行）；FRD/STA/CVG 逐步逐增量与累计时间同步输出。

## 阶段149 `*INITIAL CONDITIONS,TYPE=STRESS` 关键字更新

- `*INITIAL CONDITIONS,TYPE=STRESS`：仅允许位于所有 `*STEP` 之前，支持大小写与 `TYPE=STRESS`（去空白比较）写法，选项仅接受 `TYPE` 与 `USER`；出现 `USER` 时明确报错“`*INITIAL CONDITIONS,TYPE=STRESS,USER（sigini 用户子程序）尚未支持`”，`resstress2`/`resstress3` 跳过。数据块可多行，每行必须 8 字段：`单元号,积分点号,sxx,syy,szz,sxy,sxz,syz`（积分点号从 1 开始）；缺失数据行、字段数错误、非整数单元号/积分点号、未知单元、积分点号越界、非有限分量明确报错。
- 单元与位置校验：仅支持三维实体 C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R（积分点数量按项目实体积分规则），明确拒绝 `C3D8I`、二维/轴对称实体、壳/梁/桁架等非三维实体与已移除单元；同一单元/积分点重复写入以后定义覆盖前定义，未定义积分点视为零；初始应力分量按全局坐标六分量直接保存，不缩放剪应力。
- 组合边界：仅支持单分析步三维实体常值各向同性线弹性静力；明确拒绝与 `TYPE=PLASTIC STRAIN`/`*INITIAL STRAIN INCREASE` 共存、两步/多步线性静力、NLGEOM、预紧、动力、模态、屈曲、稳态、热/瞬态热、接触/绑定、`*TRANSFORM`、`*RIGID BODY`、耦合/分布耦合、`*AMPLITUDE`、`*TEMPERATURE`、材料非线性/非线性弹簧、非三维实体单元及 GAP 等组合。
## 阶段150 `*CHANGE SURFACE BEHAVIOR` / `*CHANGE FRICTION` 关键字更新

- `*CHANGE SURFACE BEHAVIOR,INTERACTION=名称` / `*CHANGE FRICTION,INTERACTION=名称`（兼容 `*CHANGESURFACEBEHAVIOR`/`*CHANGEFRICTION` 无空格写法）：只允许位于未结束的 `*STEP` 内，仅接受 `INTERACTION` 选项且必须非空，目标相互作用必须存在且被至少一个 `*CONTACT PAIR` 引用；同一分析步对同一相互作用重复定义同类变更、未知选项、步前/步后、单步或非几何非线性静力序列明确报错。
- 变更数据：`*CHANGE SURFACE BEHAVIOR` 之后必须紧跟 `*SURFACE BEHAVIOR`，沿用既有 `PRESSURE-OVERCLOSURE=LINEAR/HARD/EXPONENTIAL/TIED/TABULAR` 与对应数据行规则；`*CHANGE FRICTION` 之后必须紧跟 `*FRICTION`，数据行为 `摩擦系数[,切向罚刚度]`（系数正有限、刚度非负）；缺失后续关键字、缺数据行、非法字段/数值、未知行为或没有 `*CHANGE` 而在步内直接写 `*SURFACE BEHAVIOR`/`*FRICTION` 明确报错；解析只保存变更记录（含 TABULAR 表格点深拷贝），不修改模型原始相互作用。
- 生效语义：变更记录按分析步号保存在分析请求中，在第二步至第五步几何非线性静力求解时逐步按解析顺序累积应用（当前步及后续步持续生效，直到再次变更）；允许与用户 `*EQUATION` 共存（不与 `*MPC,DIST` 混合且方程不引用非零指定位移自由度），`fricloop` 四步接触+方程序列接入并通过官方比较；与 `*MODEL CHANGE,TYPE=ELEMENT`、`*CHANGE SOLID SECTION`、`*INITIAL STRAIN INCREASE` 等元素/截面模型变更组合明确拒绝。
- 多步接触延续：两步至五步 NLGEOM 接触求解允许接触对/相互作用并与接触状态跨步快照配合；绑定 `*TIE`、材料非线性、温度、振幅、预紧、变换、刚性体、耦合、C3D8I、二维/非实体及混合分析仍明确拒绝；`*CONTACT FILE` 请求纳入预载打印快照并作为文件输出独立类别跨步继承。

## 阶段151 多步接触对模型变更与温度/热膨胀关键字更新

- `*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE/ADD`：仅在两步至五步 `*STEP,NLGEOM` `*STATIC` 分析步（且模型已定义 `*CONTACT PAIR`）内接受，单步/非 NLGEOM/线性频率以外分析步/超过五步/步外或步后明确报错；数据行严格为 `从面,主面` 两字段（空面/未知面/反向主从/未知接触对报错）；同一分析步同一接触对不得重复或冲突，不得与 `TYPE=ELEMENT`、`*CHANGE SURFACE BEHAVIOR`/`*CHANGE FRICTION` 同一步或同序列混用（跨步元素变更也在最终校验拒绝）；频率/扰动频率步既有解析与同对顺序记录语义不变。
- `*INITIAL CONDITIONS,TYPE=TEMPERATURE` / `*TEMPERATURE` / `*EXPANSION`：多步 NLGEOM 三维实体常值各向同性线弹性接触模型接受步前初始温度、步内节点/集合温度目标（可部分定义并在后续步保持未重定义节点温度）与常值各向同性热膨胀（零热膨胀与非零常值均接受，`ZERO` 参考温度沿用）；温度相关热膨胀/弹性、塑性/蠕变/超弹性等材料非线性、非三维实体/二维/壳梁、C3D8I 等组合仍明确拒绝；`*TEMPERATURE` 步内位置、数据行 2 字段与节点/集合存在性校验沿用既有规则。
- `*NODE FILE`：静态多步 NLGEOM 接触步中允许显式空数据块（重置本步节点文件请求并按步显式标记抑制继承，匹配 `contact2` 第二分析步空 `*NODE FILE`），非静态/模态空块仍按原规则报错；`*NODE PRINT,FREQUENCY=n` 在多步 NLGEOM 逐增量 DAT 输出中按频率筛选（末增量必输出），`contact2` 第 2 步仅输出最终时间块。
- 输出/比较：多步 NLGEOM DAT 逐增量标题/时间/节点集输出与 FRD 步块保持既有格式；新增比较分支按 STEP/time 匹配 DAT 位移块并比较节点集（大小写不敏感）、节点行数值与空块，本次接触对位移容差为 contact13/contact14 `disp_rel 2e-3/abs 1e-3`、contact2 `disp_rel 2e-3/abs 2e-3`，既有算例容差与逻辑未改。


## 阶段152 官方算例接入相关关键字更新

- `*EL FILE`：允许空数据块（关键字后无分量行，直接跟随下一关键字或 `*END STEP`），按旧程序 `noelfiles.f` 语义视为无单元文件分量请求并接受，不产生 STRESS/STRAIN/ENER 等单元结果块，分量标志保持 0；空块后第二分析步开始仍复位全部请求；仅 `NOE` 等非空但无结果分量块仍报“`*EL FILE` 的输出项必须包含 S、E、ME、THE、PHS、PEEQ、SDV 或 ENER”；未知分量/选项、重复 `*EL FILE`、`*EL FILE,GLOBAL=YES`（不支持选项）保持报错。
- `*DYNAMIC`：数据行第三字段（最小增量）和第四字段（最大增量）允许为 `0` 表示默认值，行为与省略该字段一致：自动步长最小增量取 `min(初始增量,1e-10*总时间)`、最大增量取总时间；`*DYNAMIC,DIRECT` 最小/最大增量取初始增量；`*DYNAMIC,EXPLICIT` 最小增量零值取 `1e-10`；负值仍明确报错“必须为非负数（0 表示使用默认值）”，初始增量/总时间仍要求为正；最小增量大于最大增量、初始增量越界等既有校验保持。
- `*NODE FILE`：新增 `GLOBAL=YES/NO` 选项解析（大小写不敏感）：`GLOBAL=YES` 为整体坐标（默认语义）接受；`GLOBAL=NO` 局部坐标输出暂未实现并明确报错“`*NODE FILE 的 GLOBAL=NO 局部坐标输出暂未实现`”；空值与 `YES/NO` 以外取值明确报错；`GLOBAL` 在非稳态与稳态 `*NODE FILE` 均接受；`OUTPUT=2D` 非稳态既有接受语义、`OUTPUT=2D` 稳态拒绝、`FREQUENCY`、重复 `*NODE FILE` 与空块报错保持。

## 阶段153 `*GAP CONDUCTANCE` 与纯热接触对关键字更新

- `*GAP CONDUCTANCE`：必须位于所有 `*STEP` 之前、当前 `*SURFACE INTERACTION` 块内且位于 `*SURFACE BEHAVIOR` 之后；选项仅允许无选项，`USER` 明确报需 `gapcon` 用户子程序尚未支持，其他选项报不支持选项；重复定义、缺少 `*SURFACE INTERACTION`/`*SURFACE BEHAVIOR`、步内出现、缺少数据行明确报错。
- 数据行：`导热系数[,压力[,温度]]`，第一字段导热系数必须为正的有限数，压力/温度缺省为 0 且必须有限；同一温度组多行压力必须严格递增（允许单行常值），当前仅支持单一温度组，出现不同温度明确报“温度相关 *GAP CONDUCTANCE 表尚未支持”；区间外按旧程序保持首/末点常数，区间内线性插值。
- 纯热接触对：`*CONTACT PAIR` 支持引用带 `*GAP CONDUCTANCE` 的 `*SURFACE INTERACTION`（允许接触对定义在相互作用之前与 `contact7` 顺序一致），节点-面与面-面接触对均接受；缺少 `*GAP CONDUCTANCE`、未定义相互作用、`*TIE`、TIED 行为、`*FRICTION`、`*CONTACT DAMPING` 及二维/轴对称间隙导热在纯热校验中明确拒绝。纯热步允许步前机械 `*BOUNDARY` 约束及 `*ELASTIC`/`*EXPANSION` 材料属性并忽略（不参与热导/热容），机械 `*CLOAD`/`*DLOAD`、`*TEMPERATURE` 等仍按既有规则拒绝。
- 热单元与耦合：`C3D8I` 在 `*HEAT TRANSFER` 稳态/瞬态与热面载荷/辐射目标中接受并按 C3D8 角节点热路径处理（内部节点不参与热自由度）；`*COUPLED TEMPERATURE-DISPLACEMENT`、`*GAP HEAT GENERATION`、`*THERMAL NETWORK` 关键字、`*FILM` 不支持形式及既有热限制保持；`contact8`/`contact9` 未接入。


## 阶段154 `*NSET,FREQUENCY`、`*STATIC,SOLVER`、多步振幅与 `*CONTACT PRINT,NSET`

- `*NSET,FREQUENCY=n`：`handle_nset` 允许 `FREQUENCY` 选项，值为非负整数且不超过 `INT_MAX`（非法文本、负值、空值/溢出明确报错），按旧 `noelsets.f` 语义接受但不改变节点集成员；`*NSET` 的 `NSET`/`GENERATE` 既有语义保持，其他未知选项仍报“不支持选项”。
- `*STATIC,SOLVER=名称`：`handle_static` 允许 `DIRECT` 与 `SOLVER`；`SOLVER` 去空白与大小写后仅接受 `SPOOLES`、`ITERATIVESCALING`/`ITERATIVE SCALING`、`ITERATIVECHOLESKY`/`ITERATIVE CHOLESKY`，保存规范化名称；空值（关键字选项语法）、重复选项、未知/不支持名称明确报错；`DIRECT=非空值` 既有报错保持。
- `*CONTACT PRINT,NSET=名称`：新增 `NSET` 为允许选项，与既有 `SET` 同为节点集过滤，二者同时给出报“不能同时给出”，空/不存在节点集报错；`FREQUENCY`、`SLAVE`、`MASTER`、`TOTALS` 既有语义保持。
- 多步 NLGEOM 接触 `*AMPLITUDE`/载荷：`*CLOAD`/`*DLOAD,AMPLITUDE=` 在两步至五步 NLGEOM 接触静力中接受（`*DLOAD` 仍仅实体面压力 `P1..P6`，多步 `LOAD CASE` 仍拒绝）；`*AMPLITUDE` 定义仍仅步前，支持常量/线性/多段表与 `TIME=STEP TIME`（默认）/`TIME=TOTAL TIME`；空振幅曲线解析报“缺少数据行”；无线接触多步静力仍拒绝 `*AMPLITUDE`。

## 阶段155 `*COUPLED TEMPERATURE-DISPLACEMENT` 与耦合步边界/输出

- `*COUPLED TEMPERATURE-DISPLACEMENT[,DIRECT][,STEADY STATE|STEADYSTATE][,SOLVER=名称][,DELTMX=值][,ALPHA=值]`：仅位于未结束 `*STEP`，同一分析步重复或与静力/动力/频率/屈曲/模态动力/稳态频响/热传导/`*VISCO` 同用明确报错；`SOLVER` 去空白大小写后接受 `SPOOLES`、`ITERATIVE SCALING`、`ITERATIVE CHOLESKY`（其他值/空值/重复报错）；`DELTMX` 必须正有限（默认 1e30）；`ALPHA` 必须有限并限制到 [-1/3,0]（默认 -0.05）；`DIRECT` 接受无值/YES/NO。
- 数据行恰好 2～4 字段（初始增量,总时间[,最小增量,最大增量]）：缺行、少/多字段、非正初始/总时间、初始大于总时间、负/非有限最小最大、最大小于最小明确报错；最小增量缺省/0 按旧程序 `min(tinc,1e-6*tper)`，最大缺省/0 为 `1e30`；非 DIRECT 时初始增量大于最大增量截断到最大，DIRECT 保持给定初始增量；步时间记录为总时间。
- 耦合步 `*BOUNDARY` 支持自由度为机械 1～6（平动/转动约束按既有自由度掩码）或 11（温度边界），`OP=NEW` 同时清除机械与热边界；带 `AMPLITUDE` 的机械边界拒绝；`*INITIAL CONDITIONS,TYPE=TEMPERATURE` 初温必需（缺失报“尚未支持”，保持阶段138/153兼容）；无温度边界报“缺少温度边界”。
- 耦合步允许 `*CONTACT PRINT`（CDIS/CSTRESS 打印请求），保留旧错误文案“*CONTACT PRINT 必须位于未结束的静力分析步内”；`*STEP,AMPLITUDE=RAMP`、机械 `*CLOAD/*DLOAD`、机械/热载荷、*TEMPERATURE、初始应力/初始塑性应变、其他打印/文件请求、绑定/预紧/刚性体/耦合/变换/MPC/方程均明确拒绝。
- `STEADY STATE`/`STEADYSTATE` 选项在解析阶段保存标志并允许完成解析（正例可检查 `coupled_steady_state`），求解入口 `ccx_analyze_coupled` 明确报“耦合温度-位移 STEADY STATE 稳态分析尚未支持”。

## 阶段156 稳态耦合与两步混合序列关键字更新

- `*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE`（含 `STEADYSTATE`）单分析步由新稳态求解入口 `ccx_analyze_coupled_steady` 求解，不再仅在求解阶段报尚未支持；数据行仍为 2～4 字段（初始增量,总时间[,最小,最大]），选项解析/默认值/截断语义沿用阶段155；`*STEP,AMPLITUDE=RAMP`、机械/热载荷、初始应力/初始塑性应变、绑定/预紧/刚性体/耦合/变换/MPC/方程、接触/绑定（稳态顺序求解入口拒绝）、C3D8I/二维/非实体、非线性或温度相关材料、无初始温度或无温度边界继续明确拒绝。
- 两步混合序列：`*STEP` `*STATIC`（可带 `*TEMPERATURE`、`*NODE PRINT`、`*EL PRINT`）后接 `*STEP[,NLGEOM]` `*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE`；要求第一分析步为线性静力（`preload_nlgeom=0`），第二分析步必须带 `STEADY STATE`（静态+耦合瞬态明确报“仅支持 STEADY STATE”），混合后第三分析步明确报“静态+耦合稳态两步混合分析后不支持第三个分析步”；第一静态步的温度/约束/方程/载荷与打印快照保存，第二耦合步继承温度与位移状态；`*STEP,NLGEOM` 第二耦合步允许，第一静力步 NLGEOM 明确拒绝。
- 耦合步输出：`*NODE PRINT` 的 U/NT 与 `*EL PRINT` 的 S 在稳态耦合步允许并解析保存（`NODE PRINT,NSET`/`EL PRINT,ELSET` 选项沿用）；瞬态耦合仍仅允许 `*CONTACT PRINT` CDIS/CSTRESS；稳态求解入口拒绝带接触的模型、`*NODE PRINT` RF/ROT/TOTALS/GLOBAL、`*EL PRINT` 除 S 外分量及任何节点/单元/接触文件输出。
- 错误信息：`*COUPLED TEMPERATURE-DISPLACEMENT` 位于静态+耦合瞬态序列、位于第三分析步、第一分析步带 NLGEOM、数据字段非法、同一步与 `*STATIC` 冲突、缺初始温度/温度边界、C3D8I/二维、稳态接触/不支持打印均给出明确中文错误；阶段155 原有单步瞬态与 `contact8`/`contact9` 解析及求解语义保持。

## 阶段157 显式动力学几何非线性关键字更新

- `*ELSET`：重复定义集合成员（含 `*ELEMENT,ELSET` 已包含成员后再用 `*ELSET,GENERATE`、直接重复列出或引用其他集合复制）按幂等语义忽略重复成员；未知单元号、非法 `GENERATE` 起止/增量（要求 `1<=起始<=终止`、增量 `>=1`）、不存在集合引用、自引用及重复单元定义仍明确报错。
- `*STEP,NLGEOM` + `*DYNAMIC,EXPLICIT`：允许三维实体 C3D8/C3D8R/C3D20/C3D20R/C3D4/C3D6/C3D10/C3D15，支持常值各向同性线弹性及 `*ELASTIC,TYPE=ORTHOTROPIC/ANISOTROPIC/ENGINEERING CONSTANTS`（三维方向/温度表沿用既有材料解析）、`*DAMPING,ALPHA=` 质量比例 Rayleigh 阻尼（`BETA` 必须为 0）、`*CLOAD`/`*DLOAD` 实体面压力及 `*AMPLITUDE`、`*NODE PRINT`/`*EL FILE`（ENER）输出；拒绝隐式 `NLGEOM`、C3D8I、二维/壳梁桁架/膜/弹簧/质量/连接单元、接触/`*TIE`/绑定、刚体、`*COUPLING`/`*DISTRIBUTING`、`*PRE-TENSION SECTION`、`*DLOAD` 非实体面压力（重力/离心/NEWTON/二维或壳梁压力）、`BETA!=0` 及既有材料非线性/温度/变换/非零边界/非线性弹簧等拒绝项。
- `*DYNAMIC,EXPLICIT` 数据行：第一字段为初始增量（旧程序非 `DIRECT` 显式步自动由稳定时间步确定，不再用它约束第三字段），第二字段为总时间；第三字段按旧程序 `dynamics.f` 语义为质量缩放目标时间步（缺省或 0 不启用选择性质量缩放，`*DYNAMIC,EXPLICIT` 下允许初始增量小于该目标，不再报“初始增量小于最小增量”）；第四字段为最大增量上限（缺省取分析步总时间）；`DIRECT` 时初始增量固定步长并要求不超过总时间；显式仍拒绝 `ALPHA` 选项。

## 阶段158 显式动力质量less接触关键字更新

- `*CONTACT PAIR,INTERACTION=...,TYPE=MASSLESS`：解析保存为类型 3（与 `NODE TO SURFACE`/`SURFACE TO SURFACE` 并列），仅显式动力步允许，隐式动力/静力步明确报“仅支持 *DYNAMIC,EXPLICIT 显式动力学分析步”；显式动力中其他接触类型明确报“显式动力学接触仅支持 TYPE=MASSLESS 接触对”；`TYPE=MORTAR` 保持拒绝。
- `*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD`：显式质量less接触必须为 HARD（LINEAR/EXPONENTIAL/TABULAR/TIED/未定义行为明确拒绝）；`*FRICTION` 摩擦系数需有限非负；`*CONTACT DAMPING`、`*GAP CONDUCTANCE`、`*CLEARANCE`、`ADJUST` 明确拒绝；从/主面必须为 `TYPE=ELEMENT` 且含有效单元面。
- `*DYNAMIC,EXPLICIT` 数据行：逗号连续空字段在 BLOCK_DYNAMIC 保留（`1.E-8,5.E-6,,2.5E-8` 解析为初始增量 1e-8、总时间 5e-6、最小/质量缩放目标 0、最大增量 2.5e-8）；空最小/最大字段按 0 默认；`DIRECT` 与正质量缩放目标在质量less接触中明确拒绝。
- `*NODE FILE,NSET=集合,FREQUENCY=...`：NSET 过滤从稳态频响扩展到动力分析（静力等非动力/非稳态仍拒绝），动力 FRD DISP/VELO/ROT/NDTEMP/FORC 节点块按选中节点写出并保持步长头节点数一致；未定义/空节点集合报错；`*NODE PRINT`/`*EL FILE` 的 NSET/FREQUENCY 语义沿用。
- 模型范围：显式质量less接触仅支持三维实体 C3D8/C3D8R/C3D20/C3D20R/C3D4/C3D6/C3D10/C3D15、常值各向同性线弹性与正密度、面压力 `*DLOAD`、`*CLOAD`/`*AMPLITUDE`；拒绝 C3D8I/二维/壳梁桁架膜/弹簧质量连接、材料非线性、温度、Rayleigh 阻尼、`*TIE`/`*MPC`/`*EQUATION`/刚体/耦合/分布耦合/预紧、非零固定接触节点自由度、预载/多步。

## 阶段159 显式罚接触/静力→显式两步/CHANGE CONTACT TYPE 关键字更新

- `*CONTACT PAIR,INTERACTION=...,TYPE=NODE TO SURFACE|SURFACE TO SURFACE`：显式动力步允许类型 1/2 罚接触；要求三维实体 `TYPE=ELEMENT` 单元面、`*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR`（`1.e7,3.` 或 `1.e7`）、可选 `*FRICTION`；`TYPE=NODE` 从面、HARD/TIED/指数/表格行为、接触阻尼、质量less与非质量less混合接触对明确报错。
- `*DYNAMIC,EXPLICIT` 数据行：第一字段可为空（初始增量 0），总时间必填；第三字段仍为质量缩放目标（0 表示不启用）；非 DIRECT 显式步允许初始增量与目标步长独立；`DIRECT` 固定增量仍拒绝（罚接触）或按既有质量less限制。
- `*CHANGE CONTACT TYPE,TO NODE TO SURFACE|TO MASSLESS`：仅允许在显式动力分析步内、已定义接触对、单步单目标；记录当前分析步号与目标类型（1/3），步外/静态步/隐式动力/无接触对/空目标/未知目标/重复定义报错；静力预载→显式两步中作用于第二显式步，第一静力步保持原接触类型。
- 静力→显式两步：第一分析步 `*STEP,NLGEOM` + `*STATIC`（预载），第二分析步 `*STEP,NLGEOM` + `*DYNAMIC,EXPLICIT`；两步均需显式 NLGEOM、需定义接触对、总步数恰为 2；第二显式步继承第一静力步的文件/打印请求，输出频率按旧程序单一全局频率合并（`*NODE FILE`/`*EL FILE`/`*CONTACT FILE`/`*NODE PRINT`/`*EL PRINT`/`*CONTACT PRINT` 共用）。
- 输出请求：显式步允许 `*EL PRINT` 的 `ELSE`/`ELKE`/`ENER`/`EVOL` 与 `*CONTACT PRINT`（`CELS`/`CDIS`/`CSTR`/`CF`/`CFN`/`CFS`/`CNUM`），并允许 `*CONTACT FILE` 接触块；FRD 混合输出每块一个 PSTEP/100CL 记录头，时间按 `1.00000E-20` 科学 5 位格式，静力步块序 DISP/STRESS/FORC/ENER/CONTACT，显式步逐快照给出 DISP/STRESS/FORC/ENER/CONTACT。

## 阶段160 柱坐标变换/级联 MPC 官方算例关键字核对

- 阶段160未新增关键字或解析规则；核对并接入的既有语义包括 `*TRANSFORM,TYPE=C` + `*BOUNDARY` 柱坐标约束与级联 MPC、`*EQUATION` 级联约束、`*DLOAD,CENTRIF`、柱坐标 `*CLOAD`、`*NODE PRINT,NSET=...,GLOBAL=YES`（整体坐标输出，无 `L` 标记）与默认局部坐标输出（受变换节点行末 ` L` 标记）、`*EL PRINT,ELSET=...` 的 `S` 块。
- 官方算例 `segment1`（`*TRANSFORM,TYPE=C,NSET=Nfixy`、`GLOBAL=YES`）、`segment2`（全平动 `*BOUNDARY` + `Nfixc` 变换、默认局部坐标输出）、`segmentf`（`Nfixc` 柱坐标 `*CLOAD`、`GLOBAL=YES` 的 `U,RF` 与 `S`）、`segmentm`（`*TRANSFORM,TYPE=C` + `*EQUATION` 级联 MPC、`*CLOAD`、`GLOBAL=YES` 的 `RF`）均通过既有解析与求解路径运行；未新增关键字限制或放宽。

## 阶段161 剩余官方静态算例关键字核对

- 阶段161未新增关键字或解析规则；核对并接入的既有语义包括 `*EL FILE` 的 `E`/`ME` 应变输出请求（对应 FRD TOSTRAIN/MESTRAIN，现按旧程序张量剪应变约定写出）、`*ELASTIC` 三维实体材料与 `*BOUNDARY` 剪切位移、`*CONTACT PAIR,...,SMALL SLIDING,ADJUST=0.005|CONTACT,TYPE=SURFACE TO SURFACE` 与 `*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR`（punch1/2）、`*STEP,NLGEOM`+`*STATIC,DIRECT` 梁算例 `beamnld`、`*BUCKLE`（`beamb` 保持跳过）及 `*STATIC,SOLVER=ITERATIVE CHOLESKY|SCALING`（解析接受但当前走直接求解，`beampic`/`beampis` 保持跳过）。
- 20 节点砖单元 FRD 网格连接按旧 `frd.c` 的 `0..11,16..19,12..15` 顺序输出，属于输出格式兼容而非输入关键字变化；`largerot2/4/5` 的 `*USER MATERIAL,CONSTANTS=...` 仍未实现，解析明确报错。


## 阶段162 迭代求解器/MPC/屈曲算例关键字核对

- 阶段162未新增关键字或解析规则；核对并接入的既有语义包括 `*STATIC,SOLVER=ITERATIVE CHOLESKY`（`beampic`）、`*STATIC,SOLVER=ITERATIVE SCALING`（`beampis`）的解析接受与直接 SPOOLES 求解路径、`*STEP,NLGEOM` + `*EQUATION`（`beamnlmpc`）的几何非线性 MPC 路径、`*BUCKLE` 数据行 `模态数,容差` 与 `*CLOAD` 参考载荷（`beamb`）；`*BUCKLE` 的求解语义由原 ARPACK 移位反迭代改为旧程序 `arpackbu.c` 的 ARPACK 屈曲模式（MODE=4），不改变关键字解析与数据规则。

## 阶段163 MORTAR 接触与静力节点文件过滤关键字核对

- 新增支持：`*CONTACT PAIR,INTERACTION=...,TYPE=MORTAR`（三维实体 ELEMENT 单元面从/主面；二维平面/轴对称、节点从面、非三维实体面明确报错；`SMALL SLIDING` 仍仅支持 SURFACE TO SURFACE）；`*SURFACE INTERACTION` 可无 `*SURFACE BEHAVIOR`（MORTAR 按旧程序默认 HARD 处理），显式 `PRESSURE-OVERCLOSURE=LINEAR/HARD` 与 `*FRICTION` 支持库仑摩擦；TIED/EXPONENTIAL/TABULAR 对 MORTAR 在分析工作区明确报错；`*NODE FILE,...,NSET=...` 的 NSET 过滤现允许静力分析（静态 U/ROT/NT/FORC 节点块过滤，网格节点数不变）；`*NODE PRINT`/`*CONTACT FILE` 既有分支支持 MORTAR 状态输出，DAT 自动接触状态表不针对 MORTAR 状态写出。
- 既有语义保持：`*STEP,NLGEOM`+`*STATIC` 初始/总/最小/最大增量、`*DLOAD` 压力、`*CLOAD`、`*BOUNDARY`、`*SURFACE,NAME=...,TYPE=ELEMENT/NODE` 解析不变；MORTAR 不支持组合均在解析或 `ccx_contact_workspace_build` 给出明确错误，无静默忽略。
