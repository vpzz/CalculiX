#ifndef CCX_C_INPUT_H
#define CCX_C_INPUT_H

#include "analysis.h"
#include "model.h"

int ccx_input_parse_file(const char *path, CcxModel *model, CcxAnalysisSpec *spec,
                         CcxError *error);

#endif
