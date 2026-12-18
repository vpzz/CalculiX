/*
 * 模型数据模块内部头文件。
 * 声明拆分后的模块内部共享类型、常量和跨源文件辅助函数，不对外公开。
 */

#ifndef MODEL_INTERNAL_H
#define MODEL_INTERNAL_H

#include "model.h"
#include "beam_section.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 模块内部跨文件函数声明。 */
int reserve_array(void **data, size_t *capacity, size_t needed, size_t element_size, const char *what, CcxError *error);
int model_add_equation_with_kind(CcxModel *model, const CcxMpcTerm *terms,
                                 int term_count, int mpc_kind,
                                 ccx_int mpc_group, ccx_int mpc_target_node,
                                 CcxError *error);
ccx_int ccx_model_find_element(const CcxModel *model, ccx_int id);
ccx_int ccx_model_find_material(const CcxModel *model, const char *name);
ccx_int ccx_model_find_element_set(const CcxModel *model, const char *name);

#endif /* MODEL_INTERNAL_H */
