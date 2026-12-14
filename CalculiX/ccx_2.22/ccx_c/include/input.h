#ifndef CCX_C_INPUT_H
#define CCX_C_INPUT_H

#include "analysis.h"
#include "model.h"

/*
 * 解析输入文件并填充调用方提供的模型和分析请求。
 * 返回 CCX_OK 表示语法和阶段范围内语义检查通过。
 */
int ccx_input_parse_file(const char *path, CcxModel *model, CcxAnalysisSpec *spec,
                         CcxError *error);

#endif
