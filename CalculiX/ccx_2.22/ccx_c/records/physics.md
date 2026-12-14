# 阶段1至阶段2分析、单元、材料与截面登记表

| 类别 | 已实现内容 | 实现位置 | 测试 |
| --- | --- | --- | --- |
| 分析类型 | 单个线性静力步 | `src/analysis.c`、`src/input.c` | 单杆、两杆、实体载荷输入、官方算例 |
| 桁架单元 | 两节点三维桁架 `T3D2` | `src/element.c` | 刚度、刚体、单杆、官方 truss |
| 平面应力单元 | `CPS3`、`CPS4`、`CPS6`、`CPS8` | `src/solid.c` | 全部类型常应变、刚体、压力、体力、温度测试 |
| 平面应变单元 | `CPE3`、`CPE4`、`CPE6`、`CPE8` | `src/solid.c` | 全部类型单元测试、官方 planestrain、planestrain2 |
| 三维实体单元 | `C3D4`、`C3D8`、`C3D10`、`C3D20` | `src/solid.c` | 全部类型单元测试、官方 beam8p、beam10p |
| 积分规则 | 三角形 1 点/3 点、四边形 2x2/3x3、四面体 1 点/4 点、六面体 2x2x2/3x3x3 完全积分 | `src/solid.c` | 积分点数量、常应变、刚体测试 |
| 材料 | 各向同性线弹性，使用弹性模量和泊松比 | `src/material.c`、`src/model.c` | 单杆、全部实体、官方算例 |
| 截面 | 桁架面积、二维厚度、三维无面积数据；支持 `OFFSET=0` | `src/model.c` | 官方 planestrain、错误截面测试 |
| 边界 | 固定自由度，支持节点号和节点集合 | `src/model.c`、`src/input.c` | 单杆、实体输入、官方算例 |
| 集中载荷 | 节点或节点集合上的集中力 | `src/model.c`、`src/input.c`、`src/analysis.c` | 单杆、两杆、beam8p、beam10p |
| 压力载荷 | 二维边和三维面上的 `P1..P6` 正压力 | `src/solid.c`、`src/model.c`、`src/analysis.c` | 全部类型压力合力、C3D8 压力输入 |
| 体力载荷 | `GRAV` 重力加速度乘以材料密度 | `src/solid.c`、`src/model.c`、`src/analysis.c` | 全部类型体力合力、C3D8 重力输入 |
| 温度载荷 | 常热膨胀系数、初始温度和当前步节点温度 | `src/material.c`、`src/solid.c`、`src/analysis.c` | 全部类型热膨胀测试、C3D8 温度输入 |
| 结果 | 积分点应力/应变、节点平均/外推应力/应变、位移和反力 | `src/analysis.c`、`src/output.c` | 文件检查、官方参考比较 |
| 接触形式 | 阶段2无 | 无 | 无 |

## 物理量约定

- 位移自由度为节点 `x、y、z`；二维实体只启用平面内两个自由度，z 位移保持为零。
- 二维和三维实体采用等参格式，形状函数、雅可比和 B 矩阵统一在 `src/solid.c` 中实现。
- 应力、应变六分量顺序为 `xx、yy、zz、xy、xz、yz`；FRD 输出时转换为 `SXX、SYY、SZZ、SXY、SYZ、SZX` 和 `EXX、EYY、EZZ、EXY、EYZ、EZX`。
- 平面应力材料矩阵只包含面内刚度；平面应变使用三维各向同性矩阵并保持总应变 `εzz=0`。
- 热应变按常膨胀系数乘以当前温度减初始温度计算；应力使用总应变扣除热应变后的机械应变。
- 体力按 `密度 × 重力加速度向量 × 体积` 积分；压力正方向为指向单元内部。
- 整体刚度按行优先扁平存储；SPOOLES 适配层接收 0 基行列条目并完成格式转换。
