/*
 * 梁单元模块内部头文件。
 * 声明拆分后的模块内部共享类型、常量和跨源文件辅助函数，不对外公开。
 */

#ifndef BEAM_INTERNAL_H
#define BEAM_INTERNAL_H

#include "beam.h"
#include "beam_section.h"
#include "material.h"
#include <math.h>
#include <string.h>

#define CCX_BEAM_GAUSS_POINT 0.57735026918962576451
#define CCX_BEAM_MAX_DOFS 18

/* 模块内部跨文件函数声明。 */
int beam_section_properties(const CcxSection *section, const CcxMaterial *material, double *area, double *inertia1, double *inertia2, double *torsion, double *shear_area, CcxError *error);
int beam_centroid_offset(const CcxSection *section, double *r1, double *r2, CcxError *error);
int beam_apply_offset_load(const CcxSection *section, int node_count, double *load, CcxError *error);
void ccx_beam_local_to_global(const CcxBeamGeometry *geometry, const double *local_values, double *global_values);

#endif /* BEAM_INTERNAL_H */
