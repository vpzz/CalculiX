#ifndef CCX_C_OUTPUT_H
#define CCX_C_OUTPUT_H

#include "analysis.h"
#include "model.h"

int ccx_output_write_results(const CcxModel *model, const CcxAnalysisSpec *spec,
                             const CcxStaticResult *result, const char *output_base,
                             CcxError *error);

#endif
