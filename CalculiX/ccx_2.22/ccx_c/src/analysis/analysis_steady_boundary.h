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

#endif /* ANALYSIS_STEADY_BOUNDARY_H */
