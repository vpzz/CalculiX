#ifndef CCX_C_DYNAMICS_H
#define CCX_C_DYNAMICS_H

#include "analysis.h"

int ccx_analyze_dynamic(const CcxModel *model, const CcxAnalysisSpec *spec,
                        CcxStaticResult *result, CcxError *error);
int ccx_analyze_static_explicit_two_step(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    CcxStaticResult *static_result, CcxStaticResult *dynamic_result,
    CcxError *error);

#endif
