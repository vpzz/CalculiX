#include "analysis.h"

#include "element.h"
#include "solver.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 初始化分析请求结构，设置默认步时间和输出标记。
 * spec：待初始化的分析请求。
 */
void ccx_analysis_spec_init(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    memset(spec, 0, sizeof(*spec));
    spec->step_time = 1.0;
    spec->el_print_frequency = 1.0;
    spec->node_print_frequency = 1.0;
}

/*
 * 初始化静力结果结构，所有指针置空。
 * result：待初始化的结果结构。
 */
void ccx_static_result_init(CcxStaticResult *result)
{
    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
}

/*
 * 释放静力结果结构占用的全部数组并清零。
 * result：待释放的结果结构，允许为 NULL。
 */
void ccx_static_result_free(CcxStaticResult *result)
{
    if (result == NULL) {
        return;
    }
    free(result->displacements);
    free(result->reactions);
    free(result->element_stress);
    free(result->element_axial_stress);
    free(result->element_axial_force);
    free(result->nodal_stress);
    ccx_static_result_init(result);
}

/*
 * 在装配过程中追加一个稀疏矩阵条目并按需扩展数组。
 * entries：条目数组地址；count：当前条目数地址；capacity：容量地址；
 * row、col：方程行列索引，0 基；value：条目值；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int append_solver_entry(CcxSolverEntry **entries, size_t *count,
                               size_t *capacity, ccx_int row, ccx_int col,
                               double value, CcxError *error)
{
    CcxSolverEntry *new_entries;
    size_t new_capacity;

    if (value == 0.0) {
        return CCX_OK;
    }
    if (*count == *capacity) {
        new_capacity = (*capacity == 0) ? 256 : *capacity * 2;
        if (new_capacity < *capacity ||
            new_capacity > SIZE_MAX / sizeof(**entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "稀疏矩阵条目过多");
            return error->code;
        }
        new_entries = (CcxSolverEntry *)realloc(
            *entries, new_capacity * sizeof(**entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配稀疏矩阵条目失败");
            return error->code;
        }
        *entries = new_entries;
        *capacity = new_capacity;
    }
    (*entries)[*count].row = row;
    (*entries)[*count].col = col;
    (*entries)[*count].value = value;
    ++*count;
    return CCX_OK;
}

/*
 * 校验模型在静力分析前的完整性，包括材料、截面、几何和载荷引用。
 * model：模型；error：错误对象。
 * 返回值：模型有效返回 CCX_OK，否则返回相应错误码。
 */
static int validate_model(const CcxModel *model, CcxError *error)
{
    size_t i;
    CcxTrussGeometry geometry;
    CcxError geometry_error;
    const CcxElement *element;
    const CcxSection *section;

    if (model->node_count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "模型中没有节点");
        return error->code;
    }
    if (model->element_count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "模型中没有单元");
        return error->code;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        if (!model->materials[i].elastic_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "材料缺少 *ELASTIC：%s",
                          model->materials[i].name);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        if (element->section_index < 0 ||
            element->section_index >= model->section_count) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元缺少截面：%" PRId64,
                          element->id);
            return error->code;
        }
        section = &model->sections[element->section_index];
        if (section->material_index < 0 ||
            section->material_index >= model->material_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "截面引用了不存在的材料");
            return error->code;
        }
        if (!model->materials[section->material_index].elastic_defined ||
            !(section->area > 0.0)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元截面或材料参数无效：%" PRId64,
                          element->id);
            return error->code;
        }
        ccx_error_init(&geometry_error);
        if (ccx_truss_geometry(model->nodes[element->node_index[0]].xyz,
                               model->nodes[element->node_index[1]].xyz,
                               &geometry, &geometry_error) != CCX_OK) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "单元 %" PRId64 " 几何无效：%s",
                          element->id, geometry_error.message);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->load_count; ++i) {
        if (model->loads[i].node_index < 0 ||
            model->loads[i].node_index >= model->node_count ||
            model->loads[i].dof < 1 || model->loads[i].dof > 3 ||
            !isfinite(model->loads[i].value)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "集中力记录无效");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 执行一个线性静力分析步，装配总刚、施加固定约束、调用求解器并计算应力与反力。
 * model：已解析并校验的模型；spec：分析请求；result：调用前已初始化且调用后拥有
 * 新结果数组的结果对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_analyze_static(const CcxModel *model, const CcxAnalysisSpec *spec,
                       CcxStaticResult *result, CcxError *error)
{
    int status;
    size_t node_dof_count;
    size_t i;
    size_t j;
    size_t entry_count = 0;
    size_t entry_capacity = 0;
    size_t free_count = 0;
    ccx_int *dof_map = NULL;
    double *diagonal = NULL;
    double *rhs = NULL;
    double *free_solution = NULL;
    CcxSolverEntry *entries = NULL;
    double *node_weights = NULL;
    double geometry_direction[3];
    CcxTrussGeometry geometry;
    const CcxElement *element;
    const CcxSection *section;
    double stiffness[36];
    ccx_int global_dof[6];
    ccx_int mapped[6];
    int a;
    int b;
    double max_diagonal = 0.0;
    double diag_limit;
    CcxSolverInfo solver_info;
    double local_displacement[6];
    double axial_strain;
    double axial_stress;
    double axial_force;
    double stress[6];
    double end_force[3];
    double force_scale;

    (void)spec;
    status = validate_model(model, error);
    if (status != CCX_OK) {
        return status;
    }
    node_dof_count = (size_t)model->node_count * 3;
    dof_map = (ccx_int *)malloc(node_dof_count * sizeof(*dof_map));
    if (dof_map == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配自由度映射失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            if (ccx_model_constrained(model, (ccx_int)i, (int)j + 1)) {
                dof_map[i * 3 + j] = CCX_INDEX_NONE;
            } else {
                dof_map[i * 3 + j] = (ccx_int)free_count++;
            }
        }
    }
    diagonal = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                sizeof(*diagonal));
    rhs = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                           sizeof(*rhs));
    free_solution = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                     sizeof(*free_solution));
    if (diagonal == NULL || rhs == NULL || free_solution == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配自由度向量失败");
        status = error->code;
        goto cleanup;
    }

    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        section = &model->sections[element->section_index];
        status = ccx_truss_geometry(model->nodes[element->node_index[0]].xyz,
                                    model->nodes[element->node_index[1]].xyz,
                                    &geometry, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = ccx_truss_stiffness(&geometry,
                                     &model->materials[section->material_index],
                                     section->area, stiffness, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (a = 0; a < 2; ++a) {
            for (b = 0; b < 3; ++b) {
                global_dof[a * 3 + b] = element->node_index[a] * 3 + b;
            }
        }
        for (a = 0; a < 6; ++a) {
            mapped[a] = dof_map[global_dof[a]];
        }
        for (a = 0; a < 6; ++a) {
            if (mapped[a] == CCX_INDEX_NONE) {
                continue;
            }
            diagonal[mapped[a]] += stiffness[a * 6 + a];
            for (b = 0; b < 6; ++b) {
                if (mapped[b] == CCX_INDEX_NONE) {
                    continue;
                }
                status = append_solver_entry(&entries, &entry_count,
                                             &entry_capacity, mapped[a], mapped[b],
                                             stiffness[a * 6 + b], error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        }
    }
    for (i = 0; i < free_count; ++i) {
        if (fabs(diagonal[i]) > max_diagonal) {
            max_diagonal = fabs(diagonal[i]);
        }
    }
    diag_limit = max_diagonal * 1.0e-14;
    if (max_diagonal == 0.0) {
        diag_limit = 0.0;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            ccx_int map = dof_map[i * 3 + j];
            if (map != CCX_INDEX_NONE &&
                fabs(diagonal[map]) <= diag_limit) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "悬空自由度：节点 %" PRId64 " 的第 %zu 自由度",
                              model->nodes[i].id, j + 1);
                status = error->code;
                goto cleanup;
            }
        }
    }

    for (i = 0; i < (size_t)model->load_count; ++i) {
        ccx_int map = dof_map[model->loads[i].node_index * 3 +
                              (size_t)(model->loads[i].dof - 1)];
        if (map != CCX_INDEX_NONE) {
            rhs[map] += model->loads[i].value;
        }
    }

    memset(&solver_info, 0, sizeof(solver_info));
    if (free_count > 0) {
        status = ccx_solver_spooles_solve((ccx_int)free_count, entries,
                                          entry_count, rhs, free_solution,
                                          &solver_info, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    result->free_dof_count = (ccx_int)free_count;
    result->displacements = (double *)calloc(node_dof_count,
                                              sizeof(*result->displacements));
    result->reactions = (double *)calloc(node_dof_count,
                                         sizeof(*result->reactions));
    result->element_stress = (double *)calloc(model->element_count * 6,
                                              sizeof(*result->element_stress));
    result->element_axial_stress =
        (double *)calloc(model->element_count,
                         sizeof(*result->element_axial_stress));
    result->element_axial_force =
        (double *)calloc(model->element_count,
                         sizeof(*result->element_axial_force));
    result->nodal_stress = (double *)calloc(model->node_count * 6,
                                            sizeof(*result->nodal_stress));
    node_weights = (double *)calloc(model->node_count, sizeof(*node_weights));
    if (result->displacements == NULL || result->reactions == NULL ||
        result->element_stress == NULL ||
        result->element_axial_stress == NULL ||
        result->element_axial_force == NULL ||
        result->nodal_stress == NULL || node_weights == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配静力结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < node_dof_count; ++i) {
        if (dof_map[i] != CCX_INDEX_NONE) {
            result->displacements[i] = free_solution[dof_map[i]];
        }
    }
    for (i = 0; i < (size_t)model->load_count; ++i) {
        ccx_int dof = model->loads[i].node_index * 3 +
                      (ccx_int)(model->loads[i].dof - 1);
        result->reactions[dof] -= model->loads[i].value;
    }

    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        section = &model->sections[element->section_index];
        status = ccx_truss_geometry(model->nodes[element->node_index[0]].xyz,
                                    model->nodes[element->node_index[1]].xyz,
                                    &geometry, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (a = 0; a < 2; ++a) {
            for (b = 0; b < 3; ++b) {
                global_dof[a * 3 + b] = element->node_index[a] * 3 + b;
                local_displacement[a * 3 + b] =
                    result->displacements[global_dof[a * 3 + b]];
            }
        }
        axial_strain = 0.0;
        for (a = 0; a < 3; ++a) {
            geometry_direction[a] =
                (local_displacement[3 + a] - local_displacement[a]) *
                geometry.direction[a];
            axial_strain += geometry_direction[a];
        }
        axial_strain /= geometry.length;
        status = ccx_truss_stress(&geometry,
                                  &model->materials[section->material_index],
                                  axial_strain, stress, &axial_stress, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        axial_force = axial_stress * section->area;
        result->element_axial_stress[i] = axial_stress;
        result->element_axial_force[i] = axial_force;
        for (a = 0; a < 6; ++a) {
            result->element_stress[i * 6 + (size_t)a] = stress[a];
        }
        for (a = 0; a < 3; ++a) {
            end_force[a] = axial_force * geometry.direction[a];
        }
        for (a = 0; a < 2; ++a) {
            double sign = (a == 0) ? -1.0 : 1.0;
            ccx_int node_index = element->node_index[a];
            for (b = 0; b < 3; ++b) {
                result->reactions[node_index * 3 + b] +=
                    sign * end_force[b];
            }
            for (b = 0; b < 6; ++b) {
                result->nodal_stress[node_index * 6 + (size_t)b] += stress[b];
            }
            node_weights[node_index] += 1.0;
        }
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (node_weights[i] > 0.0) {
            for (a = 0; a < 6; ++a) {
                result->nodal_stress[i * 6 + (size_t)a] /= node_weights[i];
            }
        }
    }
    result->max_free_residual = 0.0;
    for (i = 0; i < node_dof_count; ++i) {
        if (dof_map[i] != CCX_INDEX_NONE) {
            force_scale = fabs(result->reactions[i]);
            if (force_scale > result->max_free_residual) {
                result->max_free_residual = force_scale;
            }
        }
    }
    status = CCX_OK;

cleanup:
    free(node_weights);
    free(entries);
    free(free_solution);
    free(rhs);
    free(diagonal);
    free(dof_map);
    if (status != CCX_OK) {
        ccx_static_result_free(result);
    }
    return status;
}
