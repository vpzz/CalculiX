# 阶段状态与交接说明

## 当前状态

- 阶段1至阶段8功能、阶段9“总体验证”已完成；阶段10扩展功能、阶段11材料非线性扩展（J2 随动/混合硬化与 `*CYCLIC HARDENING`、Ogden N=1 到 3、完整和减缩高阶多项式 N=1 到 3）、阶段12单点减缩积分与沙漏控制扩展（`CPS4R`、`CPE4R`、`C3D8R`）以及阶段13轴对称实体单元扩展（`CAX3`、`CAX4`、`CAX6`、`CAX8`）均已实现并通过当前工作区完整测试。
- 当前分支为 `main`；阶段9至阶段11已提交为 `c52ac79` 并同步到 `origin/main`；阶段12提交为 `89f79f8`；阶段13代码、测试和记录已通过完整验证并随功能包提交到 `main`、推送到 `origin/main`（提交哈希见 `git log`）。
- 按本次任务约定，功能包完整验证且 records 更新后由执行代理判断是否创建提交或推送；不使用 reset/checkout 丢弃未完成改动。
- 阶段10扩展覆盖非零指定位移、非线性静力温度、`*STATIC,DIRECT`/静态 `*STEP,INC`、非线性齐次多点约束/运动耦合、`PIPE`/`BOX` 梁截面、`B31R`/`B32R`、`C3D20R`、扩展超弹性模型、HARD/EXPONENTIAL 接触、`*TIE,ADJUST=YES`、线性桁架/梁/壳温度、非线性增量历史和 `*EL PRINT,PEEQ`。
- 阶段11覆盖 J2 `HARDENING=KINEMATIC`/`HARDENING=COMBINED` 与 `*CYCLIC HARDENING` 各向同性曲线、随动背应力历史、混合硬化解析解验证，以及 `*HYPERELASTIC,OGDEN,N=1..3`、`POLYNOMIAL,N=2..3` 和 `REDUCED POLYNOMIAL,N=2..3`（N=1 保持既有别名）。
- 阶段12覆盖 `CPS4R`、`CPE4R`、`C3D8R` 单点减缩积分、正交沙漏模态与稳定刚度、减缩单元质量和体力完全积分、单点结果常值外推以及 `C3D8R` 非线性沙漏内力/切线。
- 阶段13覆盖 `CAX3`、`CAX4`、`CAX6`、`CAX8` 轴对称实体：环向应变、`2*pi*r` 体积/质量/体力和边压力积分、三维各向同性本构、热载荷、柱坐标初始应力几何刚度、二维结果输出和轴对称可选厚度截面行。

## 最近一次验证

从工程根目录执行：

```sh
make -C CalculiX/ccx_2.22/ccx_c clean
make -C CalculiX/ccx_2.22/ccx_c test
```

结果：

- 自建测试断言：`test_core` 116、`test_solids` 4626、`test_structures` 8125、`test_eigen` 1239、`test_nlgeom` 175、`test_material` 1119、`test_contact` 198、`test_dynamics` 75，共 15673 次；独立测试 `test_beam_section` 78 项、`test_hyperelastic` 1604 项，全部通过。合计 17355 次自建断言。
- 官方算例：既有 12 个算例 27 项比较全部通过；新增 `simplebeampipe1`、`simplebeampipe2`、`simplebeampipe3` 三个 PIPE/B32R 算例共 8 项比较全部通过（2% 容差），当前合计 15 个官方算例、35 项比较全部通过。
- 阶段9集成检查 `tests/check_phase9_integration.py` 的 4 组检查全部通过；该脚本由 `make test` 调用，不计入 C 断言次数。
- 额外执行 ASan/UBSan（`CC="cc -fsanitize=address,undefined -fno-omit-frame-pointer"`、`CFLAGS="-O1 -g"`）下的完整 `make test`，全部通过，未报告内存或未定义行为错误。

## 阶段10扩展功能

- 非零指定位移（线性静力）：`CcxConstraint` 保存各自由度指定位移和振幅索引；线性静力在自由方程右端扣除 `K_fp u_p`，求解后把指定值写入固定自由度，反力仍按 `K u - F_ext` 计算；`*BOUNDARY,AMPLITUDE` 可记录振幅索引，但线性静力仍按既有规则拒绝任何 `*AMPLITUDE`。
- 非零指定位移（非线性静力）：无振幅时按 `t/T` 从 0 线性加载到目标值，带边界振幅时按曲线缩放；每个 Newton 迭代把固定指定值写入整体位移，并进行自由方程残差与切线装配。非零指定位移与 `*EQUATION`/运动耦合组合仍明确报错。
- 非线性静力温度：三维实体支持按分析步时间线性增至 `*TEMPERATURE` 目标温度，积分点温差按形函数插值；小应变和总拉格朗日 StVK/J2 路径从总应变扣除 `αΔT` 热应变；超弹性、非实体单元和温度相关材料仍拒绝。线性静力温度扩展到桁架、B31/B32/B31R/B32R 梁和平壳，结果应力扣除热应变。
- `*STATIC,DIRECT`：非线性静力固定使用初始增量，不自动增大或回退；线性静力单增量忽略该选项。`*STEP,INC` 现同时限制动态和非线性静力增量数，达到上限且未完成时明确报错；模态/屈曲仍拒绝。
- 非线性齐次多点约束/运动耦合：`src/nlgeom.c` 增加依赖自由度展开、`A^T F`、`A^T f_int` 和 `A^T K A` 投影；支持链式依赖和接触/绑定共同装配；非齐次、`REMOVE`、`*DISTRIBUTING`、`*RIGID BODY` 仍不支持。
- `PIPE`/`BOX` 梁截面：`src/beam_section.c` 新增截面几何性质模块；`PIPE` 用外半径和壁厚，`BOX` 用六参数薄壁公式（扭转用 Bredt 公式，剪切系数 0.5）；`B31R`/`B32R` 按 `B31/B32` 梁力学近似。修复了 B32 旋转质量临时数组越界。
- `C3D20R`：新增 8 点减缩积分、2x2x2 积分规则、三线性外推基和 FRD 类型映射；不需要沙漏控制。
- 超弹性：阶段10新增 Mooney-Rivlin、Yeoh、Arruda-Boyce；一阶 POLYNOMIAL 和 REDUCED POLYNOMIAL 分别映射为 Mooney-Rivlin 和 Neo-Hooke；高阶多项式和 Ogden 已由阶段11补充（见下节），不可压缩和温度相关仍未实现。
- 接触：`*SURFACE BEHAVIOR` 支持 LINEAR/HARD/EXPONENTIAL；HARD 按首个弹性材料 50E 取等效罚刚度；EXPONENTIAL 为 `p=p0 exp(-beta g)`、`beta=ln(100)/c0`，作用域 `g<=c0`；`*TIE,ADJUST=YES` 在绑定约束中加入主面投影点减从节点参考坐标的初始偏移。
- 增量历史：非线性静力每个收敛增量记录到 `CcxStaticResult.history_*`，`.sta` 和 `.cvg` 逐增量写出时间、迭代数和相对残差；`.dat`/`.frd` 仍只写最终状态。
- `*EL PRINT,PEEQ`：按单元积分点写出等效塑性应变块，线性结果按零输出；`*EL FILE` PEEQ/SDV 仍未实现。

## 阶段11材料非线性扩展

- J2 塑性硬化类型：`*PLASTIC` 现接受 `HARDENING=ISOTROPIC`（默认）、`KINEMATIC`、`COMBINED`；`HARDENING=USER`、`JOHNSON COOK` 等仍明确报错。
- `*CYCLIC HARDENING`：为 `HARDENING=COMBINED` 材料定义各向同性屈服半径曲线，支持多行屈服应力-等效塑性应变数据；必须位于同一材料 `*PLASTIC,HARDENING=COMBINED` 之后，非混合硬化、重复定义、温度依赖、首点非零、应变非递增和软化曲线均明确报错。
- 随动/混合硬化材料点更新：`CcxMaterialHistory` 新增背应力六分量；`KINEMATIC` 用 `*PLASTIC` 曲线作为背应力演化曲线并保持初始屈服半径，`COMBINED` 由 `*PLASTIC` 曲线定义随动部分、`*CYCLIC HARDENING` 定义各向同性屈服半径；采用径向回映和一致性参数二分求解，随动/混合切线由应力对总应变中心差分并对称化。
- 超弹性：`*HYPERELASTIC` 支持 `OGDEN,N=1/2/3`（μ1,α1,...，D1..）以及 `POLYNOMIAL,N=2/3`、`REDUCED POLYNOMIAL,N=2/3`；N=3 数据行可分成两行累计解析；Ogden 通过 3x3 对称矩阵 Jacobi 特征分解在主伸长空间解析求应力；高阶多项式通过完整 C_ij 系数和 D_i 解析求能量、应力和体积项；仍要求可压缩 `D_i>0`。

## 阶段12单点减缩积分与沙漏控制

- 新增单元类型 `CPS4R`、`CPE4R`、`C3D8R`：单点积分规则、类型表项和 FRD 类型映射；二维平面应力/平面应变判断统一包含 `CPE4R`。
- `src/solid.c` 新增正交沙漏模态和稳定刚度：模态由自然坐标乘积生成，对物理线性场作归一化 Gram-Schmidt 正交化；按剪切模量与物理梯度积分构造稳定刚度，系数 0.01；超弹性材料使用各模型初始剪切模量。`ccx_solid_hourglass_stiffness` 为公开接口，`ccx_solid_stiffness` 自动累加沙漏项。
- 减缩单元质量和体力使用完全积分规则；热载荷使用减缩单点规则；积分点应力和应变只在中心点输出，节点外推复制常值。
- `src/nlgeom.c` 的 `nl_solid_internal` 为 `C3D8R` 在参考构型上加入沙漏内力和切线；`C3D8R` 可用于几何非线性、J2 塑性和超弹性三维实体；二维非线性实体仍拒绝。
- 新增测试覆盖：`test_solids` 增加 370 项、`test_nlgeom` 增加 11 项、`test_material` 增加 12 项；`test_core` 将未支持单元测试改为 `C3D8I` 保持 116 项。阶段12自建断言合计 16314 项。

## 阶段13轴对称实体单元

- 新增单元类型 `CAX3`、`CAX4`、`CAX6`、`CAX8`：`include/element_types.h`/`src/element_types.c` 增加类型表项和 `ccx_element_type_is_axisymmetric`，`src/output.c` 增加 FRD 二维类型映射。轴对称单元在全局 x-y 平面内以 x 为径向、y 为轴向，每节点 2 个平移自由度。
- `src/solid.c` 新增轴对称积分测度、材料矩阵选择、B 矩阵环向应变 `N_i/r`、`2*pi*r` 质量/体力/热载荷/压力积分、柱坐标初始应力几何刚度和结果输出。`CAX3`/`CAX6` 使用 3 点三角形积分，`CAX4` 使用 2x2，`CAX8` 使用 3x3；`CAX3` 采用 3 点积分以保持环向项满秩。
- `src/input.c` 允许轴对称 `*SOLID SECTION` 省略厚度数据行（按 1 占位），存在一行时校验为正且计算中忽略；超过一行明确报错。
- 新增测试覆盖：`test_solids` 增加 1041 项（由 3585 增至 4626），覆盖类型表、形状函数、刚度、常应变场、热/体力/质量/压力解析合力、几何刚度、四种类型自由热膨胀整体输入、`CAX4`/`CAX8` 厚壁圆筒内压整体位移与 Lamé 解比较以及未支持类型和负半径错误；阶段13自建断言合计 17355 项。
- 旧程序手工基线：自建厚壁圆筒内压算例与旧 CalculiX 2.22 位移最大相对差 `CAX4` 约 0.024%、`CAX8` 约 0.016%；固定底边 `CAX4` 模态算例前 4 阶频率相对差小于 0.05%。

## 已知限制

阶段1至阶段13的完整合并限制见 `records/limitations.md`（阶段10至阶段13扩展后的当前有效限制在第 1 节，下文为阶段1至阶段9历史基线）；按模块登记的限制见 `records/features.md`。交接时需要特别注意：

- 最多仍为两个分析步；非线性、接触、模态、屈曲或动力步后不能继续第二分析步；不支持重启。
- 非零指定位移与多点约束/运动耦合仍不能组合；非线性静力仅支持齐次多点约束；非线性温度仅支持三维实体。
- 梁/壳仍为简化力学模型，`B31R/B32R` 和 `PIPE/BOX` 与官方三维扩张存在差异；梁/壳非线性温度、壳非线性/非平面/复合材料等仍未实现。
- 材料非线性仅三维实体；J2 现支持非软化各向同性、随动和混合硬化，仍不支持 `USER`/`JOHNSON COOK`、温度相关、软化曲线和累计/背应力 `SDV` 输出；超弹性现支持 4 种原有模型、Ogden（N=1..3）和高阶多项式（N=1..3），仍不支持不可压缩 `D_i=0`、混合单元和温度相关；随动/混合切线和超弹性切线均为数值中心差分；仍无 `*CREEP`、法向/切向接触阻尼、面面接触和接触输出卡片。
- 单元扩展新增 `CPS4R`、`CPE4R`、`C3D8R` 单点减缩积分与正交沙漏控制，以及 `CAX3`、`CAX4`、`CAX6`、`CAX8` 轴对称实体；轴对称支持线性静力、自由热膨胀、压力、体力、温度、结果和位移约束，模态频率已手工核对；仍不支持 `CAX4R`/`CAX8R`、非协调单元、二维实体非线性、轴对称非线性/接触、减缩单元几何刚度沙漏项、沙漏能量输出和减缩/轴对称专用官方算例比较。
- 动力学仍为线性弹性直接积分；无模态叠加、频响、谱分析等；动力输出仍不支持 S/E/PEEQ。
- 输出仍不写节点转角；无 `SDV`/`*EL FILE,PEEQ`；非线性 `.dat`/`.frd` 仍只写最终状态。

## 下一会话接续建议

1. 先阅读 `CCX_C_REWRITE_PLAN.md`、本文件和 `records/tests.md`。
2. 检查 `git status`，确认阶段12改动是否已提交；提交前保持完整测试通过。
3. 确认工作区没有需要保留的临时 `.verify/` 或 `tests/output/` 结果后再继续。
4. 阶段13之后可优先考虑：`*CREEP` 与温度相关材料、超弹性不可压缩/混合单元、面面接触和 `*MODEL CHANGE`、多分析步/重启、模态叠加与频响、动力 S/E 输出、节点转角输出和 `SDV` 输出；轴对称减缩单元和轴对称非线性/接触可按需扩展。
