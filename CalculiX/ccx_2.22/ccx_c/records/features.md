# 阶段1功能与模块对应表

## 已实现功能

| 功能 | 新模块 | 主要接口 | 验证 |
| --- | --- | --- | --- |
| 模型、节点、单元、集合、材料、截面、约束和载荷存储 | `src/model.c`、`include/model.h` | `ccx_model_add_*`、`ccx_model_find_*` | `tests/test_core.c` 的单杆和错误输入测试 |
| 文本输入解析与错误诊断 | `src/input.c`、`include/input.h` | `ccx_input_parse_file` | 单杆输入、官方 `truss.inp`、错误输入测试 |
| T3D2 桁架几何、局部/整体刚度、轴向应力和应力张量 | `src/element.c`、`include/element.h` | `ccx_truss_geometry`、`ccx_truss_stiffness`、`ccx_truss_stress` | `test_truss_stiffness`、单杆轴向拉伸、官方 truss |
| 各向同性线弹性轴向应力与切线 | `src/material.c`、`include/material.h` | `ccx_elastic_axial` | 刚度模块测试、单杆轴向拉伸、官方 truss |
| 稀疏对称方程组的 SPOOLES 适配 | `src/solver_spooles.c`、`include/solver.h` | `ccx_solver_spooles_solve` | 单杆和官方 truss 的静力求解 |
| 总刚装配、固定约束消元、集中力、悬空自由度检查和静力求解 | `src/analysis.c`、`include/analysis.h` | `ccx_analyze_static` | 单杆、悬空自由度、官方 truss |
| 节点位移/反力、单元应力、节点平均应力结果 | `src/analysis.c`、`include/analysis.h` | `CcxStaticResult` | 单杆与官方 truss |
| `.dat`、`.frd`、`.sta`、`.cvg` 输出 | `src/output.c`、`include/output.h` | `ccx_output_write_results` | 单杆文件内容检查、官方结果比较 |
| 独立命令行入口 | `src/main.c` | `ccx_c` 可执行文件 | `make test` 调用 |
| 独立构建与测试入口 | `Makefile`、`tests/run_official_truss.sh`、`tests/compare_truss.py` | `make`、`make test`、`make clean` | 阶段1验收运行 |

## 阶段1暂不支持

- 除 T3D2 以外的所有单元类型。
- 除各向同性线弹性以外的材料行为、温度依赖弹性常数。
- 压力、体力、离心力、温度载荷、指定位移、多点约束、振幅和初始条件。
- 非零指定位移；`*BOUNDARY` 只固定自由度。
- 几何非线性、材料非线性、接触和绑定约束。
- 多个分析步、多个 `*STEP`、非 `*STATIC` 分析过程。
- `*NSET`、`*ELSET` 的 `GENERATE` 形式和集合运算。
- 输出集合选项、节点平均应力之外的积分点文件格式。
- 独立热传导、热-流-固耦合、声学、辐射、流体、电磁、裂纹、网格生成、优化、子结构和用户单元。

遇到未列出的关键字、选项、单元类型或输出分量时，解析器返回错误并停止，不忽略后继续计算。
