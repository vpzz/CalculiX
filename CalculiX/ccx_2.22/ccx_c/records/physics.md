# 阶段1分析、单元、材料与截面登记表

| 类别 | 已实现内容 | 实现位置 | 测试 |
| --- | --- | --- | --- |
| 分析类型 | 单个线性静力步 | `src/analysis.c`、`src/input.c` | 单杆、官方 `truss.inp` |
| 单元 | 两节点三维桁架 `T3D2` | `src/element.c` | 局部/整体刚度、刚体平移、单杆、官方 truss |
| 材料 | 各向同性线弹性，使用弹性模量和泊松比 | `src/material.c`、`src/model.c` | 单杆、官方 truss |
| 截面 | `*SOLID SECTION` 单一正面积，绑定单元集合与材料 | `src/model.c` | 单杆、非法截面和重复截面测试 |
| 边界 | 固定自由度，支持节点号和节点集合 | `src/model.c`、`src/input.c` | 单杆、官方 truss、重复约束测试 |
| 载荷 | 节点集中力 | `src/model.c`、`src/input.c`、`src/analysis.c` | 单杆、官方 truss |
| 接触形式 | 阶段1无 | 无 | 无 |

## 物理量约定

- 单元位移自由度为两端节点的 `x、y、z`，共 6 个。
- 局部刚度采用 2x2 轴向形式；整体刚度由方向余弦扩展到 6x6。
- 应力张量按 `xx、yy、zz、xy、xz、yz` 存储；FRD 写出时转换为 `SXX、SYY、SZZ、SXY、SYZ、SZX`。
- 整体刚度按行优先扁平存储；SPOOLES 适配层接收 0 基行列条目并完成格式转换。
