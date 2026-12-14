# 阶段状态与交接说明

## 当前状态

- 阶段1、阶段2、阶段3、阶段4已实现并通过当前工作区测试。
- 阶段3和阶段4的改动都仍在未提交工作区中；当前分支为 `main`，没有暂存或提交内容。
- 阶段4已完成，尚未开始阶段5。按照计划应先停下等待检查，得到确认后再进入几何非线性阶段。
- 不自动提交或推送；需要提交时由调用者明确要求。

## 最近一次验证

从工程根目录执行：

```sh
make -C CalculiX/ccx_2.22/ccx_c clean
make -C CalculiX/ccx_2.22/ccx_c test
```

结果：

- 自建测试断言：`test_core` 116、`test_solids` 2755、`test_structures` 8082、`test_eigen` 1236，共 12189 次；全部通过。
- 官方算例：既有 truss、平面/三维实体、B31 比较全部通过；新增 `beam8f` 前 10 阶模态和 `beam8b` 前 2 阶屈曲因子与官方参考一致。
- 断言次数和官方算例数量的区别见 `records/tests.md` 的“测试计数口径”。

## 阶段4关键实现

- 单元一致质量和初始应力几何刚度：`src/element.c`、`src/solid.c`、`src/beam.c`、`src/shell.c`。
- ARPACK 对称广义特征值适配：`src/solver_arpack.c`，使用零位移反迭代和 SPOOLES 求解移位刚度方程。
- 模态/屈曲输入和两步静力预载：`src/input.c`、`include/analysis.h`。
- 模态/屈曲装配和求解：`src/analysis.c` 中的 `ccx_analyze_eigen`。
- 结果文件输出：`src/output.c` 中的 `ccx_output_write_eigen_results`。
- 阶段4测试：`tests/test_eigen.c`、`tests/run_official_eigen.sh`、`tests/compare_stage4_examples.py`。

## 已知限制

完整限制见 `records/features.md` 的“阶段4暂不支持与限制”。交接时需要特别注意：

- 最多两个分析步，只支持静力预载后接一个模态或屈曲步。
- 频率步不接受新增载荷；屈曲步必须有参考载荷。
- 方程数大于 1 时 ARPACK 最多返回自由方程数减 1 个特征值。
- 梁/壳几何刚度目前只包含轴力/膜预应力的主要几何项。
- 模态/屈曲步暂不支持 DAT 分量打印和单元应力/应变 FRD 输出。
- `beam8b` 只将前两阶屈曲因子纳入官方自动比较，高阶局部模态差异已登记在 `records/tests.md`。

## 下一会话接续建议

1. 先阅读 `CCX_C_REWRITE_PLAN.md`、本文件和 `records/tests.md`。
2. 检查 `git status` 和当前未提交工作区，确认阶段3、阶段4改动仍在。
3. 等待检查者确认后再开始阶段5“几何非线性”；在确认前保持工作区不再改动。
4. 阶段5从几何非线性线弹性验证开始：先建立变形、转动和切线刚度路径，再验证小载荷与线性静力一致，最后与旧程序结果对照。
