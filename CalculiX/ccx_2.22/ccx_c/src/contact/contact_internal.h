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
int contact_surface_face_shape(int node_count, double r, double s,
                               double weights[CCX_CONTACT_MAX_FACE_NODES],
                               double dr[CCX_CONTACT_MAX_FACE_NODES],
                               double ds[CCX_CONTACT_MAX_FACE_NODES]);
int contact_surface_line_shape(int node_count, double r,
                               double weights[CCX_CONTACT_MAX_FACE_NODES],
                               double dr[CCX_CONTACT_MAX_FACE_NODES]);
double contact_normal_activation_tolerance(int pressure_law,
                                           double exponential_c0,
                                           double linear_c0, double area,
                                           double point_norm);
void contact_normal_law_values(int pressure_law, double normal_stiffness,
                               double exponential_beta,
                               double exponential_p0, double linear_epsilon,
                               const CcxContactTabularPoint *tabular_points,
                               ccx_int tabular_count, double gap,
                               double *pressure,
                               double *tangent_stiffness,
                               double *energy_density);
int contact_s2s_validate_pair(const CcxModel *model,
                              CcxContactPairCache *cache, CcxError *error);
int contact_s2s_build_patches(const CcxModel *model,
                              CcxContactPairCache *cache, CcxError *error);
int contact_s2s_assemble_pair(CcxContactWorkspace *workspace,
                              CcxContactPairCache *cache,
                              const double *u_global, int tangent_needed,
                              CcxContactForceSink force_sink,
                              CcxContactEntrySink entry_sink,
                              void *sink_context, CcxError *error);
int contact_s2s_prepare_ramp(CcxContactWorkspace *workspace,
                             CcxContactPairCache *cache,
                             const double *u_global, CcxError *error);
int contact_mortar_prepare_pair(const CcxModel *model,
                                CcxContactPairCache *cache,
                                CcxError *error);
int contact_mortar_build_pair(const CcxModel *model,
                              CcxContactPairCache *cache,
                              CcxError *error);
int contact_mortar_assemble_pair(CcxContactWorkspace *workspace,
                                 CcxContactPairCache *cache,
                                 const double *u_global, int tangent_needed,
                                 CcxContactForceSink force_sink,
                                 CcxContactEntrySink entry_sink,
                                 void *sink_context, CcxError *error);
int contact_project_surface(const CcxSurface *surface, const CcxModel *model, const double *u_global, const double point[3], CcxContactProjection *projection, CcxError *error);
int contact_validate_surface(const CcxModel *model, const CcxSurface *surface, int is_master, CcxError *error);
int contact_surface_planar_dimension(const CcxModel *model, const CcxSurface *surface, int *planar, int *axisymmetric, int *determined, CcxError *error);
int contact_face_area_geometry(const CcxSurfaceFace *face,
                               const CcxModel *model, const double *u_global,
                               double *area, double normal[3],
                               CcxError *error);
int contact_compute_slave_areas_3d(const CcxModel *model,
                                   CcxContactPairCache *cache,
                                   const double *u_global, CcxError *error);
int contact_master_fallback_area(const CcxModel *model,
                                 const CcxContactProjection *projection,
                                 const double *u_global, double *area,
                                 CcxError *error);
int contact_compute_slave_areas(const CcxModel *model, CcxContactPairCache *cache, CcxError *error);
int contact_update_slave_areas(const CcxModel *model, CcxContactPairCache *cache, const double *u_global, CcxError *error);
int contact_build_tie_cache(CcxTieCache *cache, const CcxModel *model, const CcxSurface *slave_surface, const CcxSurface *master_surface, double tolerance, int adjust_offset, CcxError *error);

#endif /* CONTACT_INTERNAL_H */
