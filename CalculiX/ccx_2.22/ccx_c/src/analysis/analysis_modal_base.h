/*
 * 模态动力基础激励模块内部头文件。
 * 声明模态动力 *BASE MOTION（TYPE=DISPLACEMENT）和步内带 AMPLITUDE 的
 * *BOUNDARY 指定位移覆盖使用的单位边界静态场、质量投影、时间幅值导数
 * 等效力与基础激励状态接口，仅供 analysis_modal.c 及本模块源文件调用。
 */

#ifndef ANALYSIS_MODAL_BASE_H
#define ANALYSIS_MODAL_BASE_H

#include "dynamics_internal.h"

/*
 * 单个模态动力基础激励基向量。
 * kind 为 0 表示 *BASE MOTION 基础运动基，为 1 表示步内
 * *BOUNDARY,AMPLITUDE 指定位移覆盖基；dof 为基础运动方向 1..3（覆盖基为
 * 0）；amplitude_index 为步前定义的时间振幅曲线索引；
 * static_total 为长度 global_dof_count 的单位边界静态场 u_p+u_0（固定
 * 自由度含边界位移值，自由与依赖自由度含静力特解及多点约束偏移；覆盖基
 * 在所选固定自由度位置填入 value，时间函数取 amplitude(t)）；
 * mass_projection 为长度 mode_count 的模态质量投影 A_i=phi_i^T M u_p
 * （固定边界质量耦合按旧程序约定省略，多点约束依赖偏移计入质量场）。
 * stiffness_projection 为长度 mode_count 的刚度投影
 * K_i=phi_i^T K u_p，用于 Rayleigh 刚度比例阻尼的基础激励等效力
 * （与旧程序 dynboun 中 K*(beta*bv) 的处理一致）。
 */
typedef struct CcxModalBaseBasis {
    int kind;                         /* 0 基础运动，1 步内指定位移覆盖。 */
    int dof;                          /* 基础运动方向自由度 1..3。 */
    ccx_int amplitude_index;          /* 时间振幅曲线索引。 */
    double *static_total;             /* 单位边界静态场 u_p+u_0。 */
    double *mass_projection;          /* 模态质量投影 A_i。 */
    double *stiffness_projection;     /* 模态刚度投影 K_i。 */
} CcxModalBaseBasis;

/*
 * 模态动力基础激励基向量集合。
 * items 为基向量数组，count 为基向量数量（每个基础运动方向最多一个，
 * 每个指定位移覆盖振幅曲线最多一个分组基向量）。
 */
typedef struct CcxModalBaseBases {
    CcxModalBaseBasis *items;         /* 基向量数组。 */
    int count;                        /* 基向量数量。 */
} CcxModalBaseBases;

void ccx_modal_base_bases_init(CcxModalBaseBases *bases);
void ccx_modal_base_bases_free(CcxModalBaseBases *bases);
int ccx_modal_build_base_bases(const CcxModel *model,
                               const CcxAnalysisSpec *spec,
                               const CcxDynamicSystem *system,
                               const CcxEigenResult *modes,
                               size_t global_dof_count, size_t mode_count,
                               CcxModalBaseBases *bases, CcxError *error);
int ccx_modal_base_force(const CcxModel *model,
                         const CcxModalBaseBases *bases,
                         const CcxEigenResult *modes, const double *omega,
                         const double *zeta, int rayleigh_damping,
                         double rayleigh_alpha, double rayleigh_beta,
                         double time, double step, int initial,
                         double *forces, CcxError *error);
int ccx_modal_base_state(const CcxModel *model,
                         const CcxModalBaseBases *bases,
                         size_t global_dof_count, double time, double step,
                         int initial, double *u_static, double *v_static,
                         double *a_static, CcxError *error);

#endif /* ANALYSIS_MODAL_BASE_H */
