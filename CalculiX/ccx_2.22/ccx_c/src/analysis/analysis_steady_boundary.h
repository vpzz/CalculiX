/*
 * 稳态频响指定位移边界模块内部头文件。
 * 声明稳态分析使用的指定位移覆盖构造、零阶边界场、静力特解、质量投影
 * 与阻尼器静态位移投影接口，仅供 analysis_steady.c 调用。
 */

#ifndef ANALYSIS_STEADY_BOUNDARY_H
#define ANALYSIS_STEADY_BOUNDARY_H

#include "dynamics_internal.h"

int ccx_steady_build_displacement_boundary(const CcxModel *model,
                                           const CcxAnalysisSpec *spec,
                                           size_t global_dof_count,
                                           double **ub_out, CcxError *error);
int ccx_steady_build_static_field(const CcxModel *model, const double *ub,
                                  size_t global_dof_count, double **u0_out,
                                  CcxError *error);
int ccx_steady_solve_static_particular(const CcxModel *model,
                                       const CcxDynamicSystem *system,
                                       const double *ub,
                                       size_t global_dof_count,
                                       double **u_global_out,
                                       CcxError *error);
int ccx_steady_project_mass_vector(const CcxModel *model,
                                   const CcxEigenResult *modes,
                                   const double *x, size_t global_dof_count,
                                   size_t mode_count,
                                   double **projection_out,
                                   CcxError *error);
int ccx_steady_dashpot_displacement_vector(const CcxModel *model,
                                           const CcxEigenResult *modes,
                                           const double *displacement,
                                           double frequency, double *c_proj,
                                           CcxError *error);

/*
 * 稳态频响边界激励线性基向量（常值步内 *BOUNDARY 覆盖或单位基础运动）。
 * kind=0 表示阶段65常值指定位移覆盖基，dof=0、amplitude_index=-1；
 * kind=1 表示 *BASE MOTION 基础运动基，dof 为方向 1..3，amplitude_index
 * 为振幅曲线索引，acceleration 为 1（加速度）或 0（位移）。
 * static_total 为 u_p+u_0 整体向量（长度 global_dof_count）；
 * mass_projection 为质量投影 A_i=phi_i^T M u_p（含依赖偏移，长度
 * mode_count）；dashpot_projection 为常值阻尼器静态位移投影（长度
 * mode_count，仅常值阻尼器存在时预计算，否则为 NULL）。
 */
typedef struct CcxSteadyBoundaryBasis {
    int kind;                         /* 0 常值指定位移覆盖，1 基础运动。 */
    int dof;                          /* 基础运动方向自由度 1..3。 */
    ccx_int amplitude_index;          /* 基础运动振幅曲线索引。 */
    int acceleration;                 /* 1 加速度，0 位移。 */
    double *static_total;             /* u_p+u_0 整体静态场。 */
    double *mass_projection;          /* 质量投影 A_i。 */
    double *dashpot_projection;       /* 常值阻尼器静态位移投影。 */
} CcxSteadyBoundaryBasis;

/*
 * 稳态频响边界激励基向量集合。
 * items 为基向量数组，count 为基向量数量（最多为 1 个常值覆盖基
 * 加 3 个不同方向的基础运动基）。
 */
typedef struct CcxSteadyBoundaryBases {
    CcxSteadyBoundaryBasis *items;    /* 基向量数组。 */
    int count;                        /* 基向量数量。 */
} CcxSteadyBoundaryBases;

void ccx_steady_boundary_bases_init(CcxSteadyBoundaryBases *bases);
void ccx_steady_boundary_bases_free(CcxSteadyBoundaryBases *bases);
int ccx_steady_build_boundary_bases(const CcxModel *model,
                                    const CcxAnalysisSpec *spec,
                                    const CcxDynamicSystem *system,
                                    const CcxEigenResult *modes,
                                    size_t global_dof_count,
                                    size_t mode_count, int has_dashpot,
                                    int dashpot_frequency_dependent,
                                    CcxSteadyBoundaryBases *bases,
                                    CcxError *error);
int ccx_steady_build_nonharmonic_boundary_bases(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxDynamicSystem *system, const CcxEigenResult *modes,
    size_t global_dof_count, size_t mode_count, int has_dashpot,
    int dashpot_frequency_dependent, CcxSteadyBoundaryBases *bases,
    CcxError *error);
int ccx_steady_evaluate_boundary_coefficients(
    const CcxModel *model, const CcxSteadyBoundaryBases *bases, double omega,
    double frequency_cycles, double *coefficients, CcxError *error);
int ccx_steady_combine_boundary_bases(
    const CcxSteadyBoundaryBases *bases, const double *coefficients,
    size_t global_dof_count, size_t mode_count, int include_dashpot,
    double *static_total, double *mass_projection, double *dashpot_projection,
    CcxError *error);

#endif /* ANALYSIS_STEADY_BOUNDARY_H */
