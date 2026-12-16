/*
 * 接触与绑定模块内部头文件。
 * 声明拆分后的模块内部共享类型、常量和跨源文件辅助函数，不对外公开。
 */

#ifndef CONTACT_INTERNAL_H
#define CONTACT_INTERNAL_H

#include "contact.h"
#include "analysis.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* 模块内部跨文件函数声明。 */
double contact_norm3(const double vector[3]);
int contact_project_surface(const CcxSurface *surface, const CcxModel *model, const double *u_global, const double point[3], CcxContactProjection *projection, CcxError *error);
int contact_validate_surface(const CcxModel *model, const CcxSurface *surface, int is_master, CcxError *error);
int contact_surface_planar_dimension(const CcxModel *model, const CcxSurface *surface, int *planar, int *axisymmetric, int *determined, CcxError *error);
int contact_compute_slave_areas(const CcxModel *model, CcxContactPairCache *cache, CcxError *error);
int contact_update_slave_areas(const CcxModel *model, CcxContactPairCache *cache, const double *u_global, CcxError *error);
int contact_build_tie_cache(CcxTieCache *cache, const CcxModel *model, const CcxSurface *slave_surface, const CcxSurface *master_surface, double tolerance, int adjust_offset, CcxError *error);

#endif /* CONTACT_INTERNAL_H */
