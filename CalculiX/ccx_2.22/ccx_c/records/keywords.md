# 阶段1关键字登记表

手册位置统一指 CalculiX 2.22 User's Manual 的 "Input deck format" 章节中同名关键字条目。

| 关键字 | 阶段1支持的选项 | 数据行 | 处理位置 | 手册位置 | 测试 |
| --- | --- | --- | --- | --- | --- |
| `*NODE` | `NSET` | 节点号, x, y[, z] | `handle_node`、`parse_node_data` | User's Manual: *NODE | 单杆、错误输入、官方 `truss.inp` |
| `*ELEMENT` | `TYPE=T3D2`、`ELSET` | 单元号, 节点1, 节点2 | `handle_element`、`parse_element_data` | User's Manual: *ELEMENT | 单杆、官方 `truss.inp`、不支持单元类型测试 |
| `*NSET` | `NSET` | 节点号列表 | `handle_nset`、`parse_nset_data` | User's Manual: *NSET | 单杆输入 |
| `*ELSET` | `ELSET` | 单元号列表 | `handle_elset`、`parse_elset_data` | User's Manual: *ELSET | 单杆输入 |
| `*BOUNDARY` | 无 | 节点号或节点集名, 起始自由度[, 终止自由度] | `handle_boundary`、`parse_boundary_data` | User's Manual: *BOUNDARY | 单杆、官方 `truss.inp`、重复约束测试 |
| `*MATERIAL` | `NAME` | 无 | `handle_material` | User's Manual: *MATERIAL | 单杆、缺失材料测试、官方 `truss.inp` |
| `*ELASTIC` | `TYPE=ISO`（可省略） | 弹性模量, 泊松比 | `handle_elastic`、`parse_elastic_data` | User's Manual: *ELASTIC | 缺失弹性常数测试、单杆、官方 `truss.inp` |
| `*SOLID SECTION` | `ELSET`、`MATERIAL` | 截面面积 | `handle_solid_section`、`parse_section_data` | User's Manual: *SOLID SECTION | 单杆、非法截面和重复截面测试、官方 `truss.inp` |
| `*STEP` | 无 | 无 | `handle_step` | User's Manual: *STEP | 单杆、官方 `truss.inp` |
| `*STATIC` | 无 | 无 | `handle_static` | User's Manual: *STATIC | 单杆、官方 `truss.inp` |
| `*CLOAD` | 无 | 节点号, 自由度, 集中力 | `handle_cload`、`parse_cload_data` | User's Manual: *CLOAD | 单杆、官方 `truss.inp` |
| `*EL PRINT` | `ELSET`、`FREQUENCY` | 输出分量，阶段1只接受 `S` | `handle_el_print`、`parse_el_print_data` | User's Manual: *EL PRINT | 官方 `truss.inp`、单杆 `.dat` 检查 |
| `*NODE PRINT` | `NSET`、`FREQUENCY` | 输出分量 `U`、`RF` | `handle_node_print`、`parse_node_print_data` | User's Manual: *NODE PRINT | 单杆 `.dat` 检查 |
| `*NODE FILE` | `OUTPUT=3D`（可省略） | 输出分量 `U`、`RF` | `handle_node_file`、`parse_node_file_data` | User's Manual: *NODE FILE | 官方 `truss.inp`、单杆 `.frd` 检查 |
| `*EL FILE` | `OUTPUT=3D`（可省略） | 输出分量 `S`、`NOE` | `handle_el_file`、`parse_el_file_data` | User's Manual: *EL FILE | 官方 `truss.inp`、单杆 `.frd` 检查 |
| `*END STEP` | 无 | 无 | `handle_end_step` | User's Manual: *END STEP | 单杆、官方 `truss.inp` |

## 关键字登记检查

- 上表列出的每个关键字都在 `tests/test_core.c` 或 `tests/run_official_truss.sh` 中至少出现一次。
- 测试输入中出现的关键字均在上表中登记。
- `*NODE FILE`、`*EL FILE`、`*NODE PRINT`、`*EL PRINT` 的未登记输出分量会返回未支持错误。
