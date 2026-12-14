# 阶段1至阶段2功能与模块对应表

## 已实现功能

| 功能 | 新模块 | 主要接口 | 验证 |
| --- | --- | --- | --- |
| 模型、节点、单元、集合、材料、截面、约束和集中载荷 | `src/model.c`、`include/model.h` | `ccx_model_add_*`、`ccx_model_find_*` | 单杆、实体载荷、错误输入测试 |
| 实体与桁架单元类型表及静态属性 | `src/element_types.c`、`include/element_types.h` | `ccx_element_type_info`、`ccx_element_type_from_name` | 全部实体类型测试、官方算例 |
| T3D2 桁架几何、刚度、轴向应力和应力张量 | `src/element.c`、`include/element.h` | `ccx_truss_*` | 刚度、刚体、单杆、两杆、官方 truss |
| 二维三角形、四边形和三维四面体、六面体等参单元 | `src/solid.c`、`include/element.h` | `ccx_solid_geometry_init`、`ccx_solid_stiffness`、`ccx_solid_integration_results` | 常应变、刚体位移/转动、官方平面和三维算例 |
| 二次三角形、二次四边形、二次四面体和二次六面体 | `src/solid.c` | 形状函数、完全积分和节点外推 | CPE8、C3D10 官方算例及全部类型单元测试 |
| 位移压力 `P1..P6` 和重力体力 `GRAV` | `src/solid.c`、`src/analysis.c`、`src/input.c` | `ccx_solid_pressure_load`、`ccx_solid_body_load`、`*DLOAD` 解析 | 全部类型压力/体力合力、C3D8 压力与重力输入测试 |
| 常热膨胀、初始温度和当前步温度 | `src/material.c`、`src/solid.c`、`src/analysis.c`、`src/input.c` | `ccx_elastic_thermal_strain`、`ccx_solid_thermal_load`、`*EXPANSION`、`*TEMPERATURE` | 全部类型热膨胀测试、C3D8 升温输入测试 |
| 各向同性线弹性平面应力、平面应变和三维材料矩阵 | `src/material.c`、`include/material.h` | `ccx_elastic_solid_matrix` | 全部类型常应变测试、官方平面和三维算例 |
| 应力与应变积分点输出及节点平均/外推 | `src/analysis.c`、`src/solid.c`、`src/output.c` | `CcxStaticResult`、`ccx_solid_extrapolate_to_nodes` | `.dat`、`.frd` 文件检查与官方参考比较 |
| SPOOLES 稀疏对称方程组适配 | `src/solver_spooles.c`、`include/solver.h` | `ccx_solver_spooles_solve` | 桁架、平面和三维实体静力求解 |
| `.dat`、`.frd`、`.sta`、`.cvg` 输出 | `src/output.c`、`include/output.h` | `ccx_output_write_results` | 单杆文件检查、阶段1和阶段2官方参考比较 |
| 公共结构体、枚举和接口集中在头文件 | `include/ccx_types.h`、`model.h`、`element_types.h`、`element.h`、`material.h`、`analysis.h`、`solver.h` | 头文件中的结构体字段和函数声明 | 编译和全部测试 |

## 阶段2暂不支持

- 楔形实体、降阶积分单元 `C3D8R`、非协调单元 `C3D8I` 和带沙漏控制的单元。
- `CAX` 轴对称单元和 `CPS/CPE` 平面应力单元的 CalculiX 三维厚度展开兼容行为。
- 非零 `OFFSET` 平面截面偏移。
- 温度相关弹性常数、温度相关热膨胀系数和超过一个温度数据行的材料表。
- 离心力、科氏力、重力方向变化、非均匀分布压力和用户自定义分布载荷。
- 除 `P1..P6` 和 `GRAV` 以外的 `*DLOAD` 类别。
- 除固定零位移以外的指定位移、多点约束、耦合、振幅和初始条件其他类型。
- 几何非线性、材料非线性、接触、绑定、动力学、模态和屈曲。
- 多个分析步、非 `*STATIC` 分析过程、`NLGEOM` 和增量控制选项。
- 集合的 `GENERATE` 和集合运算形式。
- 独立热传导、热-流-固耦合、声学、辐射、流体、电磁、裂纹、网格生成、优化、子结构和用户单元。

遇到未列出的关键字、选项、单元类型、输出分量或载荷类别时，解析器返回错误并停止，不忽略后继续计算。
