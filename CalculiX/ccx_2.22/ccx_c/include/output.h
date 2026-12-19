#ifndef CCX_C_OUTPUT_H
#define CCX_C_OUTPUT_H

#include "analysis.h"
#include "model.h"

/*
 * 根据基础输出路径写出 .dat、.frd、.sta 和 .cvg 结果文件。
 * output_base 不含扩展名。
 */
int ccx_output_write_results(const CcxModel *model, const CcxAnalysisSpec *spec,
                             const CcxStaticResult *result, const char *output_base,
                             CcxError *error);
int ccx_output_write_two_static_results(const CcxModel *model,
                                        const CcxAnalysisSpec *spec,
                                        const CcxStaticResult *first,
                                        const CcxStaticResult *second,
                                        const char *output_base,
                                        CcxError *error);
int ccx_output_write_geometric_two_step_results(const CcxModel *model,
                                                const CcxAnalysisSpec *spec,
                                                const CcxStaticResult *first,
                                                const CcxStaticResult *second,
                                                const char *output_base,
                                                CcxError *error);
int ccx_output_write_static_explicit_results(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *first, const CcxStaticResult *second,
    const char *output_base, CcxError *error);
int ccx_output_write_geometric_three_step_results(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *first, const CcxStaticResult *second,
    const CcxStaticResult *third, const char *output_base,
    CcxError *error);
int ccx_output_write_geometric_multi_step_results(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *const *results, const char *output_base,
    CcxError *error);
int ccx_output_write_eigen_results(const CcxModel *model,
                                   const CcxAnalysisSpec *spec,
                                   const CcxEigenResult *result,
                                   const char *output_base, CcxError *error);
int ccx_output_write_modal_dynamic_results(const CcxModel *model,
                                           const CcxAnalysisSpec *spec,
                                           const CcxStaticResult *result,
                                           const CcxEigenResult *modes,
                                           const char *output_base,
                                           CcxError *error);
int ccx_output_write_steady_state_results(const CcxModel *model,
                                          const CcxAnalysisSpec *spec,
                                          const CcxSteadyStateResult *result,
                                          const CcxEigenResult *modes,
                                          const char *output_base,
                                          CcxError *error);
int ccx_output_write_heat_results(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxHeatResult *result,
                                  const char *output_base, CcxError *error);
int ccx_output_write_coupled_results(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     const CcxCoupledResult *result,
                                     const char *output_base,
                                     CcxError *error);
int ccx_output_write_coupled_steady_results(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxCoupledSteadyResult *result, const char *output_base,
    CcxError *error);

#endif
