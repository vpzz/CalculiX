# 阶段状态与交接说明

## 当前状态

- 阶段1至阶段6已实现并通过当前工作区完整测试。
- 当前分支为 `main`；阶段3/4与阶段5的基线提交分别为 `e809c70`、`68f0027`。
- 阶段6“材料非线性”改动位于工作区，尚未执行 `git commit` 或推送。
- 阶段6完成后按计划停止，等待检查；阶段7“接触非线性”尚未开始。
- 不自动提交或推送；只有调用者明确要求时才创建提交或推送。

## 最近一次验证

从工程根目录执行：

```sh
make -C CalculiX/ccx_2.22/ccx_c clean
make -C CalculiX/ccx_2.22/ccx_c test
```

结果：

- 自建测试断言：`test_core` 116、`test_solids` 2755、`test_structures` 8082、`test_eigen` 1236、`test_nlgeom` 75、`test_material` 382，共 12646 次；全部通过。
- 官方算例：既有 10 个官方算例、23 项比较全部通过，包括 truss、平面/三维实体、B31、beam8f、beam8b、spring1 和 spring6。
- 阶段6没有新增可直接运行的官方 `*PLASTIC`/`*HYPERELASTIC` 算例：现有官方材料非线性算例使用 C3D20R、正交弹性、载荷幅值与其他选项组合、多分析步、`*STATIC,DIRECT`、温度或 SDV 输出等阶段6未纳入特性。自建单轴立方体的旧 CalculiX 2.22 运行结果已用于核对：小应变 J2 单调加载与 Neo-Hooke 超弹性结果与旧程序一致；相关数值和限制见 `records/tests.md`。

## 阶段6关键实现

- 积分点材料历史与提交/回滚：`include/material_nl.h`、`src/material_nl.c` 中的 `CcxMaterialHistory`、`CcxMaterialPointResult`、`ccx_material_solid_update`；`src/nlgeom.c` 工作区用 `history`/`trial_history` 在收敛增量后提交，线搜索和失败增量不污染已提交状态。
- J2 各向同性硬化塑性：`*PLASTIC` 分段线性屈服曲线、径向回映、等效塑性应变与不可压缩塑性应变、解析一致切线；无 NLGEOM 时采用小应变，含 NLGEOM 时采用总拉格朗日 Green-Lagrange 应变和第二 Piola-Kirchhoff 应力框架。
- 可压缩 Neo-Hooke 超弹性：`*HYPERELASTIC,NEO HOOKE`，由变形梯度计算第二 Piola-Kirchhoff 应力和关于 Green-Lagrange 应变的对称材料切线；要求与 `NLGEOM` 一起使用。
- 载荷历史：`*AMPLITUDE` 时间-比例曲线、`*CLOAD,AMPLITUDE=...` 与 `*DLOAD,AMPLITUDE=...`；增量目标被限制在振幅转折点，支持加载、卸载和再加载。
- 输入解析：`src/input.c` 增加 `*PLASTIC`、`*HYPERELASTIC`、`*AMPLITUDE` 及载荷 `AMPLITUDE` 选项，并对未支持的硬化类型、超弹性模型、温度相关数据和组合明确报错。
- 分析入口：`ccx_analyze_static` 在存在材料非线性材料时自动进入增量非线性求解；线性静力与模态/屈曲明确拒绝 `*AMPLITUDE` 或材料非线性组合。
- 结果数据：`CcxStaticResult` 增加 `is_material_nonlinear`、积分点工程塑性应变和等效塑性应变数组。
- 阶段6测试：`tests/test_material.c`，测试入口已加入 `Makefile`。

## 已知限制

完整限制见 `records/features.md` 的“阶段6暂不支持与限制”。交接时需要特别注意：

- 材料非线性只支持三维实体（C3D4/C3D8/C3D10/C3D20/C3D6/C3D15）；桁架、梁、壳和二维实体不支持塑性或超弹性。
- 塑性只实现 `*PLASTIC,HARDENING=ISOTROPIC` 的非软化分段线性曲线；支持无温度依赖数据，不支持随动/组合硬化、Johnson-Cook、循环硬化、温度相关硬化或 SDV/PEEQ 文件输出。
- 含 NLGEOM 的 J2 塑性采用总拉格朗日 Green-Lagrange 应变/第二 Piola-Kirchhoff 应力下的加法塑性分解，不等同于 CalculiX 的乘法有限应变塑性；大变形结果可能与官方程序明显不同（自建单轴立方体试算：本实现端部位移约 0.04814，旧程序约 0.08652）。
- 超弹性只支持可压缩 Neo-Hooke，D1 必须为正，不含不可压缩/混合单元和其他超弹性模型；必须启用 `NLGEOM`。
- 材料非线性静力仍不支持温度载荷、`*EQUATION`、`*COUPLING`/`*KINEMATIC`、非零指定位移、接触、非线性后接模态/屈曲或第二分析步；未启用 `NLGEOM` 的材料非线性路径只接受三维实体单元。
- 模态/屈曲和线性静力仅支持线弹性；使用 `*PLASTIC` 或 `*HYPERELASTIC` 的模型不能进行模态/屈曲计算。
- `*AMPLITUDE` 必须位于 `*STEP` 之前，只接受 `TIME=STEP TIME` 或 `TIME=TOTAL TIME`；因当前只支持单个分析步，两者等价。振幅只用于增量非线性静力，线性静力和模态/屈曲明确拒绝。
- 塑性/超弹性结果只在最终收敛状态写出 `.dat`/`.frd`；积分点塑性应变和等效塑性应变目前只在 `CcxStaticResult` 中提供，尚未写入 DAT/FRD 的 SDV/PEEQ 输出块。
- 阶段5既有限制继续有效：几何非线性暂不支持二维实体、多点约束、运动耦合、温度载荷、非零指定位移；梁/壳数值切线和结果输出限制不变。

## 下一会话接续建议

1. 先阅读 `CCX_C_REWRITE_PLAN.md`、本文件和 `records/tests.md`。
2. 检查 `git status`，确认阶段6改动在工作区且工作区只包含本阶段文件；未收到提交要求前保持不提交。
3. 等待检查者确认后再开始阶段7“接触非线性”；在确认前保持工作区不再改动。
4. 若进入阶段7，建议先在现有增量静力框架中加入绑定约束和一种接触公式，并评估材料状态提交/回滚与接触状态更新之间的耦合。
