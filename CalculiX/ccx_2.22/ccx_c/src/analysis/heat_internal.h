/*
 * 热传导模块内部头文件。
 * 声明稳态与瞬态热传导共享的装配辅助函数及瞬态校验/求解入口。
 */

#ifndef HEAT_INTERNAL_H
#define HEAT_INTERNAL_H

#include "analysis_internal.h"
#include "../elements/solid_face.h"

int ccx_heat_append_entry(CcxSolverEntry **entries, size_t *count,
                          size_t *capacity, ccx_int row, ccx_int col,
                          double value, CcxError *error);
int ccx_heat_face_point_data(const CcxModel *model,
                             const CcxElement *element, int face,
                             const CcxSolidFacePoint *points, int point,
                             double shape[8], double *weight,
                             CcxError *error);
int ccx_heat_add_face_load(const CcxModel *model, const CcxElement *element,
                           int face, double value, double *load,
                           CcxError *error);
int ccx_heat_integration_weight(const CcxSolidGeometry *geometry,
                                const CcxSolidShape *shape,
                                double rule_weight, double *weight,
                                CcxError *error);
int ccx_heat_type_supported(CcxElementType type);
int ccx_heat_element_node_count(const CcxElement *element);
int ccx_heat_node_has_temperature_boundary(const CcxAnalysisSpec *spec,
                                           ccx_int node_index);
int ccx_heat_validate_transient(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxError *error);
int ccx_heat_solve_transient(const CcxModel *model,
                             const CcxAnalysisSpec *spec,
                             CcxHeatResult *result, CcxError *error);
int ccx_heat_validate_contact(const CcxModel *model, CcxError *error);
int ccx_heat_contact_entries(const CcxModel *model,
                             CcxSolverEntry **entries, size_t *count,
                             size_t *capacity, CcxError *error);

#endif /* HEAT_INTERNAL_H */
