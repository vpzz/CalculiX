/*
 * 线性静力、模态与屈曲分析模块内部头文件。
 * 声明拆分后的模块内部共享类型、常量和跨源文件辅助函数，不对外公开。
 */

#ifndef ANALYSIS_INTERNAL_H
#define ANALYSIS_INTERNAL_H

#include "analysis.h"
#include "beam.h"
#include "connection.h"
#include "element.h"
#include "material.h"
#include "material_nl.h"
#include "mass.h"
#include "membrane.h"
#include "shell.h"
#include "solver.h"
#include "static_energy.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 一个依赖自由度展开式中的单项。
 * index 为自由方程索引；coefficient 为对应系数。
 */
typedef struct CcxDofTerm {
    ccx_int index;                    /* 自由方程索引。 */
    double coefficient;               /* 展开系数。 */
} CcxDofTerm;

/*
 * 依赖自由度相对于基本自由方程的稀疏展开式。
 */
typedef struct CcxDofExpansion {
    int count;                        /* 非零项数量。 */
    int capacity;                     /* 已分配容量。 */
    CcxDofTerm *terms;                /* 展开项数组。 */
} CcxDofExpansion;

/* 模块内部跨文件函数声明。 */
void ccx_static_result_init(CcxStaticResult *result);
void ccx_static_result_free(CcxStaticResult *result);
void ccx_eigen_result_init(CcxEigenResult *result);
void ccx_eigen_result_free(CcxEigenResult *result);
void element_global_dofs(const CcxElement *element, ccx_int *global_dof);
int analysis_validate_transforms(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 int eigen_mode, CcxError *error);
int analysis_validate_transform_active_dofs(const CcxModel *model,
                                            const unsigned char *active,
                                            CcxError *error);
void analysis_rotate_element_matrix(const CcxModel *model,
                                    const CcxElement *element,
                                    int dof_per_node, double *matrix,
                                    int local_dof_count);
void analysis_rotate_element_vector_to_local(const CcxModel *model,
                                             const CcxElement *element,
                                             int dof_per_node, double *vector,
                                             int local_dof_count);
void analysis_rotate_node_values_local_to_global(const CcxModel *model,
                                                 double *values,
                                                 size_t node_count,
                                                 size_t stride,
                                                 size_t offset);
void analysis_rotate_node_values_global_to_local(const CcxModel *model,
                                                 double *values,
                                                 size_t node_count,
                                                 size_t stride,
                                                 size_t offset);
int build_solid_geometry(const CcxModel *model, const CcxElement *element, const CcxSection *section, CcxSolidGeometry *geometry, CcxError *error);
int analysis_set_solid_temperature(const CcxModel *model, const CcxElement *element, const double *total_temperature, CcxSolidGeometry *geometry, CcxError *error);
int analysis_resolve_element_material(const CcxModel *model, const CcxElement *element, const CcxMaterial *material, const double *total_temperature, CcxMaterial *resolved, CcxError *error);
int build_beam_geometry(const CcxModel *model, const CcxElement *element, const CcxSection *section, CcxBeamGeometry *geometry, CcxError *error);
int build_shell_geometry(const CcxModel *model, const CcxElement *element, const CcxSection *section, CcxShellGeometry *geometry, CcxError *error);
int build_shell_geometry_temperature(const CcxModel *model, const CcxElement *element, const CcxSection *section, const double *total_temperature, CcxShellGeometry *geometry, CcxError *error);
int build_membrane_geometry(const CcxModel *model, const CcxElement *element, const CcxSection *section, CcxMembraneGeometry *geometry, CcxError *error);
void element_coordinates(const CcxModel *model, const CcxElement *element, double coordinates[CCX_MAX_ELEMENT_NODES][3]);
int ccx_analysis_validate_model(const CcxModel *model, const CcxAnalysisSpec *spec, CcxError *error);
int analysis_validate_distributing_spec(const CcxModel *model, const CcxAnalysisSpec *spec, CcxError *error);
int ccx_analysis_build_active_mask(const CcxModel *model, unsigned char **active, CcxError *error);
int resolve_dependent_dof(const CcxModel *model, ccx_int dof, const ccx_int *dep_equation, const ccx_int *free_index, const unsigned char *active, const unsigned char *fixed, const double *prescribed_value, double *constant, CcxDofExpansion *expansions, unsigned char *state, CcxError *error);
int analysis_expansion_add(CcxDofExpansion *expansion, ccx_int index, double coefficient, CcxError *error);
int analysis_resolve_dependency_system_general(const CcxModel *model, const ccx_int *dep_equation, const ccx_int *free_index, const unsigned char *active, const unsigned char *fixed, const double *prescribed_value, CcxDofExpansion *expansions, double *constant, CcxError *error);
void scatter_internal_vector(const ccx_int *global_dof, const double *local_internal, int local_dof_count, double *free_internal, const ccx_int *free_index, const CcxDofExpansion *expansions);
int assemble_element_stiffness(const double *element_stiffness, int local_dof_count, const ccx_int *global_dof, const ccx_int *free_index, const CcxDofExpansion *expansions, CcxSolverEntry **entries, size_t *entry_count, size_t *entry_capacity, double *diagonal, CcxError *error);
int analysis_collect_linear_results(const CcxModel *model, const double *global_solution, const double *temperature_change, const double *temperature_total, double *reaction_global, double *free_internal, const ccx_int *free_index, const CcxDofExpansion *expansions, int transform_variables, int compute_section_forces, CcxStaticResult *result, CcxError *error);
int ccx_analyze_static(const CcxModel *model, const CcxAnalysisSpec *spec, CcxStaticResult *result, CcxError *error);
void expand_free_vector(const double *free_vector, const ccx_int *free_index, const CcxDofExpansion *expansions, size_t global_dof_count, double *global_vector);
void ccx_analysis_apply_preload_equations(const CcxAnalysisSpec *spec, CcxModel *preload_model);
void ccx_analysis_apply_preload_constraints(const CcxAnalysisSpec *spec, CcxModel *preload_model);
int ccx_eigen_preload_nlgeom_tangent(const CcxModel *model,
                                     ccx_int element_index,
                                     const CcxAnalysisSpec *spec,
                                     const CcxStaticResult *pre_result,
                                     const double *temperature_total,
                                     double *stiffness, CcxError *error);
int ccx_eigen_validate_contact_frequency(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         CcxError *error);
int ccx_eigen_assemble_contact_tangent(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *preload_result, const ccx_int *free_index,
    const CcxDofExpansion *expansions, size_t free_count,
    CcxSolverEntry **entries, size_t *entry_count, size_t *entry_capacity,
    double *diagonal, CcxError *error);

#endif /* ANALYSIS_INTERNAL_H */
