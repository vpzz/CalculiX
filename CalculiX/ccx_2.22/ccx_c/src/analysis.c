#include "analysis.h"

#include "element.h"
#include "material.h"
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
 * 释放分析请求拥有的温度记录数组并清零。
 * spec：待释放的分析请求，允许为 NULL。
 */
void ccx_analysis_spec_free(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    free(spec->temperatures);
    ccx_analysis_spec_init(spec);
}

/*
 * 向分析请求追加一条当前步的节点温度记录。
 * spec：分析请求；node_index：节点索引；value：温度值；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_analysis_spec_add_temperature(CcxAnalysisSpec *spec, ccx_int node_index,
                                      double value, CcxError *error)
{
    CcxTemperatureEntry *new_entries;
    size_t new_capacity;

    if (!isfinite(value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "温度值必须为有限数");
        return error->code;
    }
    if ((size_t)spec->temperature_count == spec->temperature_capacity) {
        new_capacity = (spec->temperature_capacity == 0)
                           ? 16
                           : spec->temperature_capacity * 2;
        new_entries = (CcxTemperatureEntry *)realloc(
            spec->temperatures, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配温度记录数组失败");
            return error->code;
        }
        spec->temperatures = new_entries;
        spec->temperature_capacity = new_capacity;
    }
    spec->temperatures[spec->temperature_count].node_index = node_index;
    spec->temperatures[spec->temperature_count].value = value;
    ++spec->temperature_count;
    return CCX_OK;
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
    free(result->element_strain);
    free(result->element_axial_stress);
    free(result->element_axial_force);
    free(result->nodal_stress);
    free(result->nodal_strain);
    free(result->element_ip_offset);
    free(result->element_ip_count);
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
 * 由模型节点和截面构造当前实体单元的局部几何对象。
 * model：模型；element：实体单元；section：所属截面；geometry：输出几何；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int build_solid_geometry(const CcxModel *model, const CcxElement *element,
                                const CcxSection *section,
                                CcxSolidGeometry *geometry, CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    const double (*coordinate_view)[3];
    int i;

    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
    }
    coordinate_view = (const double (*)[3])coordinates;
    return ccx_solid_geometry_init(element->type, coordinate_view,
                                   element->node_count, section->area,
                                   geometry, error);
}

/*
 * 计算单元局部自由度对应的整体 3 自由度节点索引。
 * element：单元；global_dof：输出长度不超过 60 的数组。
 */
static void element_global_dofs(const CcxElement *element, ccx_int *global_dof)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    int i;
    int j;

    for (i = 0; i < element->node_count; ++i) {
        for (j = 0; j < info->dof_per_node; ++j) {
            global_dof[i * info->dof_per_node + j] =
                element->node_index[i] * 3 + j;
        }
    }
}

/*
 * 校验模型在静力分析前的完整性，包括材料、截面、几何、载荷和温度引用。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：模型有效返回 CCX_OK，否则返回相应错误码。
 */
static int validate_model(const CcxModel *model, const CcxAnalysisSpec *spec,
                          CcxError *error)
{
    size_t i;
    CcxTrussGeometry truss_geometry;
    CcxSolidGeometry solid_geometry;
    const CcxElement *element;
    const CcxSection *section;
    const CcxElementTypeInfo *info;
    const CcxMaterial *material;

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
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            return error->code;
        }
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
        if (section->dimension != info->dimension) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "单元 %" PRId64 " 与截面维数不一致", element->id);
            return error->code;
        }
        material = &model->materials[section->material_index];
        if (!material->elastic_defined) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元材料无效：%" PRId64,
                          element->id);
            return error->code;
        }
        if (element->type == CCX_ELEMENT_T3D2) {
            if (!(section->area > 0.0)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架截面面积无效");
                return error->code;
            }
            if (ccx_truss_geometry(model->nodes[element->node_index[0]].xyz,
                                   model->nodes[element->node_index[1]].xyz,
                                   &truss_geometry, error) != CCX_OK) {
                return error->code;
            }
        } else {
            if (build_solid_geometry(model, element, section, &solid_geometry,
                                     error) != CCX_OK) {
                return error->code;
            }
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
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *load = &model->dloads[i];
        if (load->element_index < 0 ||
            load->element_index >= model->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷单元索引无效");
            return error->code;
        }
        element = &model->elements[load->element_index];
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->dimension < 2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "分布载荷只作用于实体单元");
            return error->code;
        }
        if (load->kind == CCX_DLOAD_PRESSURE) {
            if (load->face < 1 || load->face > info->face_count ||
                !isfinite(load->magnitude)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0, "压力载荷记录无效");
                return error->code;
            }
        } else if (load->kind == CCX_DLOAD_GRAVITY) {
            section = &model->sections[element->section_index];
            material = &model->materials[section->material_index];
            if (!material->density_defined || !(material->density > 0.0) ||
                !isfinite(load->magnitude)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "GRAV 体力需要材料定义 *DENSITY");
                return error->code;
            }
        } else {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷类型无效");
            return error->code;
        }
    }
    for (i = 0; i < (size_t)spec->temperature_count; ++i) {
        if (spec->temperatures[i].node_index < 0 ||
            spec->temperatures[i].node_index >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "温度载荷引用了不存在的节点");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 为单元自由度建立整体自由方程映射，2D 单元的 z 自由度视为不活动。
 * model：模型；dof_map：输出长度 3*node_count 的映射数组；free_count：输出方程数；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int build_dof_map(const CcxModel *model, ccx_int **dof_map,
                         size_t *free_count, CcxError *error)
{
    unsigned char *active_mask;
    size_t i;
    const CcxElementTypeInfo *info;
    const CcxElement *element;

    active_mask = (unsigned char *)calloc((size_t)model->node_count,
                                          sizeof(*active_mask));
    if (active_mask == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配自由度活动掩码失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        info = ccx_element_type_info(element->type);
        for (int local = 0; local < element->node_count; ++local) {
            active_mask[element->node_index[local]] |=
                (info->dof_per_node == 2) ? 0x03U : 0x07U;
        }
    }
    *dof_map = (ccx_int *)malloc((size_t)model->node_count * 3 *
                                 sizeof(**dof_map));
    if (*dof_map == NULL) {
        free(active_mask);
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配自由度映射失败");
        return error->code;
    }
    *free_count = 0;
    for (i = 0; i < (size_t)model->node_count; ++i) {
        for (int dof = 0; dof < 3; ++dof) {
            if ((active_mask[i] & (1U << dof)) == 0 ||
                ccx_model_constrained(model, (ccx_int)i, dof + 1)) {
                (*dof_map)[i * 3 + (size_t)dof] = CCX_INDEX_NONE;
            } else {
                (*dof_map)[i * 3 + (size_t)dof] = (ccx_int)(*free_count);
                ++*free_count;
            }
        }
    }
    free(active_mask);
    return CCX_OK;
}

/*
 * 把局部载荷向量转换到整体自由方程右端，或整体节点外力数组。
 * local_load：载荷向量；global_dof：局部自由度对应整体节点自由度；
 * local_dof_count：局部自由度数量；dof_map：自由度映射；rhs：方程右端；
 * external：整体节点外力数组，允许为 NULL。
 */
static void scatter_load_vector(const double *local_load,
                                const ccx_int *global_dof,
                                int local_dof_count, const ccx_int *dof_map,
                                double *rhs, double *external)
{
    int i;
    ccx_int global;
    ccx_int mapped;

    for (i = 0; i < local_dof_count; ++i) {
        global = global_dof[i];
        if (external != NULL) {
            external[global] += local_load[i];
        }
        mapped = dof_map[global];
        if (mapped != CCX_INDEX_NONE) {
            rhs[mapped] += local_load[i];
        }
    }
}

/*
 * 执行一个线性静力分析步，装配总刚、施加机械与温度载荷、求解并提取结果。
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
    size_t total_ip = 0;
    ccx_int *dof_map = NULL;
    double *diagonal = NULL;
    double *rhs = NULL;
    double *free_solution = NULL;
    double *external = NULL;
    double *temperature_change = NULL;
    double *node_weights = NULL;
    CcxSolverEntry *entries = NULL;
    double *stiffness = NULL;
    double *local_load = NULL;
    CcxSolidPointResult points[27];
    double point_stress_values[27 * CCX_SOLID_COMPONENTS];
    double point_strain_values[27 * CCX_SOLID_COMPONENTS];
    double local_nodal_stress[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double local_nodal_strain[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double nodal_temperature[CCX_MAX_ELEMENT_NODES];
    double local_displacement[CCX_MAX_ELEMENT_DOFS];
    double local_internal[CCX_MAX_ELEMENT_DOFS];
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    const CcxElement *element;
    const CcxSection *section;
    const CcxElementTypeInfo *info;
    const CcxMaterial *material;
    CcxTrussGeometry truss_geometry;
    CcxSolidGeometry solid_geometry;
    double truss_stiffness[36];
    double max_diagonal = 0.0;
    double diag_limit;
    double end_force[3];
    int dof_per_node;
    int local_dof_count;
    int a;
    int b;
    int c;
    int ip;
    int ip_count;
    int any_temperature;
    CcxSolverInfo solver_info;
    double axial_strain;
    double axial_stress;
    double axial_force;
    double stress[6];

    status = validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    node_dof_count = (size_t)model->node_count * 3;
    status = build_dof_map(model, &dof_map, &free_count, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    diagonal = (double *)calloc(free_count > 0 ? free_count : 1,
                                sizeof(*diagonal));
    rhs = (double *)calloc(free_count > 0 ? free_count : 1, sizeof(*rhs));
    free_solution = (double *)calloc(free_count > 0 ? free_count : 1,
                                     sizeof(*free_solution));
    external = (double *)calloc(node_dof_count > 0 ? node_dof_count : 1,
                                sizeof(*external));
    stiffness = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                                 CCX_MAX_ELEMENT_DOFS * sizeof(*stiffness));
    local_load = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_load));
    if (diagonal == NULL || rhs == NULL || free_solution == NULL ||
        external == NULL || stiffness == NULL || local_load == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配分析工作数组失败");
        status = error->code;
        goto cleanup;
    }
    temperature_change = (double *)calloc((size_t)model->node_count,
                                          sizeof(*temperature_change));
    if (temperature_change == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配温度数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        temperature_change[i] = 0.0;
    }
    for (i = 0; i < (size_t)spec->temperature_count; ++i) {
        ccx_int node = spec->temperatures[i].node_index;
        temperature_change[node] =
            spec->temperatures[i].value -
            model->nodes[node].initial_temperature;
    }

    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        info = ccx_element_type_info(element->type);
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
        dof_per_node = info->dof_per_node;
        local_dof_count = element->node_count * dof_per_node;
        element_global_dofs(element, global_dof);
        memset(stiffness, 0,
               (size_t)local_dof_count * (size_t)local_dof_count *
                   sizeof(*stiffness));
        if (element->type == CCX_ELEMENT_T3D2) {
            status = ccx_truss_geometry(model->nodes[element->node_index[0]].xyz,
                                        model->nodes[element->node_index[1]].xyz,
                                        &truss_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = ccx_truss_stiffness(&truss_geometry, material, section->area,
                                         truss_stiffness, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            memcpy(stiffness, truss_stiffness, 36 * sizeof(*stiffness));
        } else {
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = ccx_solid_stiffness(&solid_geometry, material, stiffness,
                                         error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        for (a = 0; a < local_dof_count; ++a) {
            ccx_int map_a = dof_map[global_dof[a]];
            if (map_a == CCX_INDEX_NONE) {
                continue;
            }
            diagonal[map_a] += stiffness[a * local_dof_count + a];
            for (b = 0; b < local_dof_count; ++b) {
                ccx_int map_b = dof_map[global_dof[b]];
                if (map_b == CCX_INDEX_NONE) {
                    continue;
                }
                status = append_solver_entry(
                    &entries, &entry_count, &entry_capacity, map_a, map_b,
                    stiffness[a * local_dof_count + b], error);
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
            if (map != CCX_INDEX_NONE && fabs(diagonal[map]) <= diag_limit) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "悬空自由度：节点 %" PRId64 " 的第 %zu 自由度",
                              model->nodes[i].id, j + 1);
                status = error->code;
                goto cleanup;
            }
        }
    }

    for (i = 0; i < (size_t)model->load_count; ++i) {
        ccx_int dof = model->loads[i].node_index * 3 +
                      (ccx_int)(model->loads[i].dof - 1);
        external[dof] += model->loads[i].value;
        if (dof_map[dof] != CCX_INDEX_NONE) {
            rhs[dof_map[dof]] += model->loads[i].value;
        }
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];
        element = &model->elements[dload->element_index];
        info = ccx_element_type_info(element->type);
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
        status = build_solid_geometry(model, element, section, &solid_geometry,
                                      error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        local_dof_count = element->node_count * info->dof_per_node;
        element_global_dofs(element, global_dof);
        memset(local_load, 0,
               (size_t)local_dof_count * sizeof(*local_load));
        if (dload->kind == CCX_DLOAD_PRESSURE) {
            status = ccx_solid_pressure_load(&solid_geometry, dload->face,
                                             dload->magnitude, local_load,
                                             error);
        } else {
            double acceleration[3];

            for (a = 0; a < 3; ++a) {
                acceleration[a] = dload->magnitude * dload->direction[a];
            }
            status = ccx_solid_body_load(&solid_geometry, material->density,
                                         acceleration, local_load, error);
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
        scatter_load_vector(local_load, global_dof, local_dof_count, dof_map,
                            rhs, external);
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        info = ccx_element_type_info(element->type);
        if (element->type == CCX_ELEMENT_T3D2) {
            any_temperature = 0;
            for (a = 0; a < element->node_count; ++a) {
                if (temperature_change[element->node_index[a]] != 0.0) {
                    any_temperature = 1;
                }
            }
            if (any_temperature) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "阶段2温度载荷尚未用于 T3D2 单元");
                status = error->code;
                goto cleanup;
            }
            continue;
        }
        any_temperature = 0;
        for (a = 0; a < element->node_count; ++a) {
            nodal_temperature[a] =
                temperature_change[element->node_index[a]];
            if (nodal_temperature[a] != 0.0) {
                any_temperature = 1;
            }
        }
        if (!any_temperature) {
            continue;
        }
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
        status = build_solid_geometry(model, element, section, &solid_geometry,
                                      error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        local_dof_count = element->node_count * info->dof_per_node;
        element_global_dofs(element, global_dof);
        memset(local_load, 0,
               (size_t)local_dof_count * sizeof(*local_load));
        status = ccx_solid_thermal_load(&solid_geometry, material,
                                        nodal_temperature, local_load, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        scatter_load_vector(local_load, global_dof, local_dof_count, dof_map,
                            rhs, NULL);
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
    result->nodal_stress = (double *)calloc((size_t)model->node_count * 6,
                                            sizeof(*result->nodal_stress));
    result->nodal_strain = (double *)calloc((size_t)model->node_count * 6,
                                            sizeof(*result->nodal_strain));
    result->element_axial_stress =
        (double *)calloc((size_t)model->element_count,
                         sizeof(*result->element_axial_stress));
    result->element_axial_force =
        (double *)calloc((size_t)model->element_count,
                         sizeof(*result->element_axial_force));
    result->element_ip_offset =
        (ccx_int *)calloc((size_t)model->element_count + 1,
                          sizeof(*result->element_ip_offset));
    result->element_ip_count =
        (int *)calloc((size_t)model->element_count,
                      sizeof(*result->element_ip_count));
    node_weights = (double *)calloc((size_t)model->node_count,
                                    sizeof(*node_weights));
    if (result->displacements == NULL || result->reactions == NULL ||
        result->nodal_stress == NULL || result->nodal_strain == NULL ||
        result->element_axial_stress == NULL ||
        result->element_axial_force == NULL ||
        result->element_ip_offset == NULL ||
        result->element_ip_count == NULL || node_weights == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配静力结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        info = ccx_element_type_info(element->type);
        ip_count = (element->type == CCX_ELEMENT_T3D2)
                       ? 1
                       : info->integration_point_count;
        result->element_ip_offset[i] = (ccx_int)total_ip;
        result->element_ip_count[i] = ip_count;
        total_ip += (size_t)ip_count;
    }
    result->element_ip_offset[model->element_count] = (ccx_int)total_ip;
    result->element_stress =
        (double *)calloc(total_ip * 6, sizeof(*result->element_stress));
    result->element_strain =
        (double *)calloc(total_ip * 6, sizeof(*result->element_strain));
    if (result->element_stress == NULL || result->element_strain == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配单元积分点结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < node_dof_count; ++i) {
        if (dof_map[i] != CCX_INDEX_NONE) {
            result->displacements[i] = free_solution[dof_map[i]];
        }
        result->reactions[i] = -external[i];
    }

    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        info = ccx_element_type_info(element->type);
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
        dof_per_node = info->dof_per_node;
        local_dof_count = element->node_count * dof_per_node;
        element_global_dofs(element, global_dof);
        for (a = 0; a < local_dof_count; ++a) {
            local_displacement[a] = result->displacements[global_dof[a]];
        }
        for (a = 0; a < element->node_count; ++a) {
            nodal_temperature[a] = temperature_change[element->node_index[a]];
        }
        if (element->type == CCX_ELEMENT_T3D2) {
            status = ccx_truss_geometry(model->nodes[element->node_index[0]].xyz,
                                        model->nodes[element->node_index[1]].xyz,
                                        &truss_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            axial_strain = 0.0;
            for (a = 0; a < 3; ++a) {
                axial_strain +=
                    (local_displacement[3 + a] - local_displacement[a]) *
                    truss_geometry.direction[a];
            }
            axial_strain /= truss_geometry.length;
            status = ccx_truss_stress(&truss_geometry, material, axial_strain,
                                      stress, &axial_stress, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            axial_force = axial_stress * section->area;
            result->element_axial_stress[i] = axial_stress;
            result->element_axial_force[i] = axial_force;
            ip = (int)result->element_ip_offset[i];
            for (a = 0; a < 6; ++a) {
                static const int pair_i[6] = {0, 1, 2, 0, 0, 1};
                static const int pair_j[6] = {0, 1, 2, 1, 2, 2};
                result->element_stress[(size_t)ip * 6 + (size_t)a] = stress[a];
                result->element_strain[(size_t)ip * 6 + (size_t)a] =
                    axial_strain * truss_geometry.direction[pair_i[a]] *
                    truss_geometry.direction[pair_j[a]];
            }
            for (a = 0; a < 3; ++a) {
                end_force[a] = axial_force * truss_geometry.direction[a];
            }
            for (a = 0; a < 2; ++a) {
                double sign = (a == 0) ? -1.0 : 1.0;
                ccx_int node_index = element->node_index[a];
                for (b = 0; b < 3; ++b) {
                    result->reactions[node_index * 3 + b] +=
                        sign * end_force[b];
                }
                for (b = 0; b < 6; ++b) {
                    result->nodal_stress[node_index * 6 + (size_t)b] +=
                        stress[b];
                    result->nodal_strain[node_index * 6 + (size_t)b] +=
                        result->element_strain[(size_t)ip * 6 + (size_t)b];
                }
                node_weights[node_index] += 1.0;
            }
        } else {
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            ip = 0;
            status = ccx_solid_integration_results(
                &solid_geometry, material, local_displacement, nodal_temperature,
                points, 27, &ip, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (b = 0; b < ip; ++b) {
                for (c = 0; c < 6; ++c) {
                    point_stress_values[b * 6 + c] = points[b].stress[c];
                    point_strain_values[b * 6 + c] = points[b].strain[c];
                }
            }
            status = ccx_solid_extrapolate_to_nodes(
                &solid_geometry, point_stress_values, ip,
                local_nodal_stress, 6, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = ccx_solid_extrapolate_to_nodes(
                &solid_geometry, point_strain_values, ip,
                local_nodal_strain, 6, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_nodal_stress[a * 6 + c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_nodal_strain[a * 6 + c];
                }
                node_weights[node_index] += 1.0;
            }
            ip_count = (int)result->element_ip_offset[i];
            for (b = 0; b < ip; ++b) {
                for (c = 0; c < 6; ++c) {
                    result->element_stress[((size_t)ip_count + (size_t)b) * 6 +
                                           (size_t)c] = points[b].stress[c];
                    result->element_strain[((size_t)ip_count + (size_t)b) * 6 +
                                           (size_t)c] = points[b].strain[c];
                }
            }
            status = ccx_solid_stiffness(&solid_geometry, material, stiffness,
                                         error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            memset(local_internal, 0,
                   (size_t)local_dof_count * sizeof(*local_internal));
            for (a = 0; a < local_dof_count; ++a) {
                for (b = 0; b < local_dof_count; ++b) {
                    local_internal[a] +=
                        stiffness[a * local_dof_count + b] *
                        local_displacement[b];
                }
            }
            any_temperature = 0;
            for (a = 0; a < element->node_count; ++a) {
                if (nodal_temperature[a] != 0.0) {
                    any_temperature = 1;
                }
            }
            if (any_temperature) {
                memset(local_load, 0,
                       (size_t)local_dof_count * sizeof(*local_load));
                status = ccx_solid_thermal_load(
                    &solid_geometry, material, nodal_temperature, local_load,
                    error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                for (a = 0; a < local_dof_count; ++a) {
                    local_internal[a] -= local_load[a];
                }
            }
            for (a = 0; a < local_dof_count; ++a) {
                result->reactions[global_dof[a]] += local_internal[a];
            }
        }
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (node_weights[i] > 0.0) {
            for (j = 0; j < 6; ++j) {
                result->nodal_stress[i * 6 + j] /= node_weights[i];
                result->nodal_strain[i * 6 + j] /= node_weights[i];
            }
        }
    }
    result->max_free_residual = 0.0;
    for (i = 0; i < node_dof_count; ++i) {
        if (dof_map[i] != CCX_INDEX_NONE &&
            fabs(result->reactions[i]) > result->max_free_residual) {
            result->max_free_residual = fabs(result->reactions[i]);
        }
    }
    status = CCX_OK;

cleanup:
    free(node_weights);
    free(local_load);
    free(stiffness);
    free(entries);
    free(temperature_change);
    free(external);
    free(free_solution);
    free(rhs);
    free(diagonal);
    free(dof_map);
    if (status != CCX_OK) {
        ccx_static_result_free(result);
    }
    return status;
}
