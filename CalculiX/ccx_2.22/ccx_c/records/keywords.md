# 阶段1至阶段2关键字登记表

手册位置统一指 CalculiX 2.22 User's Manual 的 "Input deck format" 章节中同名关键字条目。

| 关键字 | 支持的选项和取值 | 数据行 | 处理位置 | 测试 |
| --- | --- | --- | --- | --- |
| `*NODE` | `NSET` | 节点号[,x[,y[,z]]] | `handle_node`、`parse_node_data` | 单杆、C3D8 压力输入、官方 truss |
| `*ELEMENT` | `TYPE=T3D2/CPS3/CPE3/CPS4/CPE4/CPS6/CPE6/CPS8/CPE8/C3D4/C3D8/C3D10/C3D20`、`ELSET` | 单元号,节点连接，允许逗号续行 | `handle_element`、`parse_element_data` | 全部类型单元测试、beam10p 续行、官方算例 |
| `*NSET` | `NSET` | 节点号列表 | `handle_nset`、`parse_nset_data` | 单杆、C3D8 压力/重力输入 |
| `*ELSET` | `ELSET` | 单元号列表 | `handle_elset`、`parse_elset_data` | 单杆输入 |
| `*BOUNDARY` | 无选项 | 节点号或节点集名,起始自由度[,终止自由度] | `handle_boundary`、`parse_boundary_data` | 单杆、全部实体输入、官方算例 |
| `*MATERIAL` | `NAME` | 无 | `handle_material` | 全部算例 |
| `*ELASTIC` | `TYPE=ISO` 或 `ISOTROPIC` | 弹性模量,泊松比 | `handle_elastic`、`parse_elastic_data` | 单杆、C3D8 压力/温度输入、官方算例 |
| `*DENSITY` | 无选项 | 正的常密度值 | `handle_density`、`parse_density_data` | C3D8 重力输入 |
| `*EXPANSION` | `TYPE=ISO/ISOTROPIC`、`ZERO` | 一个常热膨胀系数 | `handle_expansion`、`parse_expansion_data` | C3D8 温度输入 |
| `*SOLID SECTION` | `ELSET`、`MATERIAL`、`OFFSET=0` | 桁架面积或二维厚度；三维实体无数据行 | `handle_solid_section`、`parse_section_data` | 单杆、全部实体、官方 planestrain |
| `*INITIAL CONDITIONS` | `TYPE=TEMPERATURE` | 节点或节点集名,初始温度 | `handle_initial_conditions`、`parse_initial_temperature_data` | C3D8 温度输入 |
| `*STEP` | 无选项 | 无 | `handle_step` | 全部算例 |
| `*STATIC` | 无选项 | 无 | `handle_static` | 全部算例 |
| `*CLOAD` | 无选项 | 节点号或节点集名,自由度,集中力 | `handle_cload`、`parse_cload_data` | 单杆、两杆、beam8p、beam10p |
| `*DLOAD` | 无选项 | 单元或集合,`P1..P6`,压力；或 单元或集合,`GRAV`,幅值,dx,dy,dz | `handle_dload`、`parse_dload_data` | C3D8 压力/重力输入、全部类型载荷力测试 |
| `*TEMPERATURE` | 无选项 | 节点或节点集名,温度 | `handle_temperature`、`parse_temperature_data` | C3D8 温度输入 |
| `*EL PRINT` | `ELSET`、`FREQUENCY` | 输出分量 `S`、`E` | `handle_el_print`、`parse_el_print_data` | 官方 truss、planestrain、planestrain2、beam8p、beam10p |
| `*NODE PRINT` | `NSET`、`FREQUENCY` | 输出分量 `U`、`RF` | `handle_node_print`、`parse_node_print_data` | 单杆、C3D8、官方算例 |
| `*NODE FILE` | `OUTPUT=3D`（可省略） | 输出分量 `U`、`RF` | `handle_node_file`、`parse_node_file_data` | 官方 truss、planestrain、planestrain2 |
| `*EL FILE` | `OUTPUT=3D`（可省略） | 输出分量 `S`、`E`、`NOE` | `handle_el_file`、`parse_el_file_data` | 官方 truss、planestrain、planestrain2 |
| `*END STEP` | 无选项 | 无 | `handle_end_step` | 全部算例 |

## 关键字登记检查

- 表中每个关键字和列出的选项都在 `tests/test_core.c`、`tests/test_solids.c` 或官方算例测试中至少出现一次。
- 测试输入中出现的关键字均在表中登记。
- 未登记的关键字、选项、单元类型、输出分量和载荷标签会返回未支持错误。
