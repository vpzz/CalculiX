/*
 * 稳态频响分析模块内部共享声明。
 * 供 HARMONIC=YES 与 HARMONIC=NO 两条求解路径共用系统构造、阻尼、
 * 频率点构造、复数求解、阻尼器模态矩阵与刚度内力计算接口。
 */

#ifndef ANALYSIS_STEADY_INTERNAL_H
#define ANALYSIS_STEADY_INTERNAL_H

#include "dynamics_internal.h"

int steady_model_has_dashpot(const CcxModel *model);
int steady_model_has_imaginary_load(const CcxModel *model);
int steady_complex_solve(ccx_int n, double *a_re, double *a_im,
                         double *b_re, double *b_im, double *x_re,
                         double *x_im, CcxError *error);
int steady_dashpot_modal_matrix(const CcxModel *model,
                                const CcxEigenResult *modes,
                                double frequency, double *c_modal,
                                int *nonzero, CcxError *error);
void steady_clear_frequency_outputs(CcxAnalysisSpec *spec);
int steady_build_system(const CcxModel *model,
                        const CcxAnalysisSpec *spec,
                        CcxDynamicSystem *system, CcxError *error);
void steady_project_forces(const CcxEigenResult *modes,
                           const double *external, ccx_int mode_count,
                           size_t global_dof_count, double *forces);
int steady_build_frequency_list(const CcxEigenResult *modes,
                                double lower, double upper,
                                ccx_int points, double bias,
                                double **frequencies, ccx_int *count,
                                CcxError *error);
int steady_build_damping(const CcxAnalysisSpec *spec,
                         const CcxEigenResult *modes, double *fric,
                         double *structural, CcxError *error);
int steady_add_internal_force(const CcxModel *model,
                              const double *displacement,
                              double *reaction, double *stiffness,
                              ccx_int *global_dof, CcxError *error);
int ccx_analyze_steady_state_nonharmonic(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         CcxSteadyStateResult *result,
                                         CcxEigenResult *modes,
                                         CcxError *error);

#endif /* ANALYSIS_STEADY_INTERNAL_H */
