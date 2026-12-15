#include "analysis.h"

#include "beam.h"
#include "connection.h"
#include "element.h"
#include "material.h"
#include "material_nl.h"
#include "shell.h"
#include "solver.h"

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
    spec->static_initial_increment = 1.0;
    spec->static_time_period = 1.0;
    spec->static_min_increment = 1.0e-6;
    spec->static_max_increment = 1.0;
    spec->dynamic_alpha = -0.05;
    spec->dynamic_initial_increment = 1.0;
    spec->dynamic_time_period = 1.0;
    spec->dynamic_min_increment = 1.0e-10;
    spec->dynamic_max_increment = 1.0;
    spec->el_print_frequency = 1.0;
    spec->node_print_frequency = 1.0;
    spec->node_file_frequency = 1;
    spec->el_file_frequency = 1;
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
    free(spec->preload_loads);
    free(spec->preload_dloads);
    free(spec->preload_temperatures);
    free(spec->initial_displacements);
    free(spec->initial_velocities);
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
 * 向分析请求追加一条动力学初始位移或初始速度记录。
 * spec：分析请求；node_index：节点索引；dof：1 到 6 的整体自由度；
 * value：初始值；velocity：1 表示初始速度，0 表示初始位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效或内存不足返回相应错误码。
 */
static int analysis_spec_add_initial_condition(CcxAnalysisSpec *spec,
                                               ccx_int node_index, int dof,
                                               double value, int velocity,
                                               CcxError *error)
{
    CcxInitialCondition **entries;
    ccx_int *count;
    size_t *capacity;
    CcxInitialCondition *new_entries;
    size_t new_capacity;

    if (node_index < 0 || dof < 1 || dof > 6 || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "初始条件记录无效");
        return error->code;
    }
    if (velocity) {
        entries = &spec->initial_velocities;
        count = &spec->initial_velocity_count;
        capacity = &spec->initial_velocity_capacity;
    } else {
        entries = &spec->initial_displacements;
        count = &spec->initial_displacement_count;
        capacity = &spec->initial_displacement_capacity;
    }
    if ((size_t)*count == *capacity) {
        new_capacity = (*capacity == 0) ? 16 : *capacity * 2;
        new_entries = (CcxInitialCondition *)realloc(
            *entries, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配动力学初始条件数组失败");
            return error->code;
        }
        *entries = new_entries;
        *capacity = new_capacity;
    }
    (*entries)[*count].node_index = node_index;
    (*entries)[*count].dof = dof;
    (*entries)[*count].value = value;
    ++*count;
    return CCX_OK;
}

/*
 * 向分析请求追加一条初始位移记录。
 * spec：分析请求；node_index：节点索引；dof：整体自由度；value：初始位移；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analysis_spec_add_initial_displacement(CcxAnalysisSpec *spec,
                                               ccx_int node_index, int dof,
                                               double value, CcxError *error)
{
    return analysis_spec_add_initial_condition(spec, node_index, dof, value, 0,
                                               error);
}

/*
 * 向分析请求追加一条初始速度记录。
 * spec：分析请求；node_index：节点索引；dof：整体自由度；value：初始速度；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analysis_spec_add_initial_velocity(CcxAnalysisSpec *spec,
                                           ccx_int node_index, int dof,
                                           double value, CcxError *error)
{
    return analysis_spec_add_initial_condition(spec, node_index, dof, value, 1,
                                               error);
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
    free(result->rotations);
    free(result->reactions);
    free(result->reaction_moments);
    free(result->element_stress);
    free(result->element_strain);
    free(result->element_plastic_strain);
    free(result->element_equivalent_plastic_strain);
    free(result->element_axial_stress);
    free(result->element_axial_force);
    free(result->nodal_stress);
    free(result->nodal_strain);
    free(result->nodal_equivalent_plastic_strain);
    free(result->contact_statuses);
    free(result->element_ip_offset);
    free(result->element_ip_count);
    free(result->history_increments);
    free(result->history_times);
    free(result->history_iterations);
    free(result->history_residuals);
    free(result->dynamic_increments);
    free(result->dynamic_times);
    free(result->dynamic_displacements);
    free(result->dynamic_velocities);
    free(result->dynamic_accelerations);
    free(result->dynamic_reactions);
    free(result->dynamic_energies);
    ccx_static_result_init(result);
}

/*
 * 初始化模态或屈曲结果结构，所有指针置空。
 * result：待初始化的结果结构。
 */
void ccx_eigen_result_init(CcxEigenResult *result)
{
    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
}

/*
 * 释放模态或屈曲结果拥有的全部数组并清零。
 * result：待释放的结果结构，允许为 NULL。
 */
void ccx_eigen_result_free(CcxEigenResult *result)
{
    if (result == NULL) {
        return;
    }
    free(result->eigenvalues);
    free(result->omegas);
    free(result->frequencies);
    free(result->mode_shapes);
    ccx_eigen_result_init(result);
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
 * 计算单元局部自由度对应的整体 6 自由度节点索引。
 * element：单元；global_dof：输出局部自由度到整体自由度的映射。
 */
static void element_global_dofs(const CcxElement *element, ccx_int *global_dof)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    int i;
    int j;

    for (i = 0; i < element->node_count; ++i) {
        for (j = 0; j < info->dof_per_node; ++j) {
            global_dof[i * info->dof_per_node + j] =
                element->node_index[i] * 6 + j;
        }
    }
}

/*
 * 由模型节点和截面构造当前实体单元的局部几何对象。
 * model：模型；element：实体单元；section：所属截面；geometry：输出几何；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int build_solid_geometry(const CcxModel *model, const CcxElement *element,
                                const CcxSection *section,
                                CcxSolidGeometry *geometry, CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    double temperatures[CCX_MAX_ELEMENT_NODES];
    int status;
    int i;

    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
        temperatures[i] = model->nodes[element->node_index[i]]
                              .initial_temperature;
    }
    status = ccx_solid_geometry_init(element->type,
                                     (const double (*)[3])coordinates,
                                     element->node_count, section->area,
                                     geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_solid_geometry_set_temperature(geometry, temperatures,
                                              element->node_count, error);
}

/*
 * 用节点总温度数组覆盖实体单元几何的节点温度。
 * model：模型；element：实体单元；total_temperature：长度 node_count 的节点总
 * 温度数组，传 NULL 时取模型节点的初始温度；geometry：目标几何；error：错误
 * 对象。返回值：成功返回 CCX_OK，节点温度无效返回相应错误码。
 */
static int analysis_set_solid_temperature(const CcxModel *model,
                                          const CcxElement *element,
                                          const double *total_temperature,
                                          CcxSolidGeometry *geometry,
                                          CcxError *error)
{
    double temperatures[CCX_MAX_ELEMENT_NODES];
    int i;

    for (i = 0; i < element->node_count; ++i) {
        temperatures[i] =
            (total_temperature != NULL)
                ? total_temperature[element->node_index[i]]
                : model->nodes[element->node_index[i]].initial_temperature;
    }
    return ccx_solid_geometry_set_temperature(geometry, temperatures,
                                              element->node_count, error);
}

/*
 * 按单元平均温度解析非实体单元材料常值字段。
 * model：模型；element：单元；material：原始材料；total_temperature：长度
 * node_count 的节点总温度数组，传 NULL 时使用初始温度；resolved：输出只读浅
 * 拷贝；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料温度插值失败返回相应错误码。
 * 温度平均权重与单元热载荷一致：B32 按 (1,4,1)/6 加权，其余单元按节点算术
 * 平均；温度相关热膨胀系数转换为该平均温度区间上的 secant 等效系数，使既有
 * 温差热载荷接口可直接使用。
 */
static int analysis_resolve_element_material(const CcxModel *model,
                                             const CcxElement *element,
                                             const CcxMaterial *material,
                                             const double *total_temperature,
                                             CcxMaterial *resolved,
                                             CcxError *error)
{
    double current_temperature = 0.0;
    double initial_temperature = 0.0;
    double alpha_current;
    double alpha_initial;
    double thermal;
    double delta;
    double weight;
    int i;
    int status;

    for (i = 0; i < element->node_count; ++i) {
        if ((element->type == CCX_ELEMENT_B32 ||
             element->type == CCX_ELEMENT_B32R) &&
            element->node_count == 3) {
            weight = (i == 1) ? (4.0 / 6.0) : (1.0 / 6.0);
        } else {
            weight = 1.0 / (double)element->node_count;
        }
        current_temperature +=
            weight *
            ((total_temperature != NULL)
                 ? total_temperature[element->node_index[i]]
                 : model->nodes[element->node_index[i]].initial_temperature);
        initial_temperature +=
            weight * model->nodes[element->node_index[i]].initial_temperature;
    }
    status = ccx_material_resolve_temperature(
        material, current_temperature, resolved, error);
    if (status != CCX_OK) {
        return status;
    }
    if (material->expansion_defined &&
        material->expansion_temperature_dependent) {
        status = ccx_material_expansion_coefficient(
            material, current_temperature, &alpha_current, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_material_expansion_coefficient(
            material, initial_temperature, &alpha_initial, error);
        if (status != CCX_OK) {
            return status;
        }
        thermal = alpha_current *
                      (current_temperature - material->expansion_zero) -
                  alpha_initial *
                      (initial_temperature - material->expansion_zero);
        delta = current_temperature - initial_temperature;
        resolved->expansion = (delta != 0.0) ? (thermal / delta)
                                             : alpha_current;
    }
    return CCX_OK;
}

/*
 * 由模型节点、梁截面和材料构造当前梁单元的几何对象。
 * model：模型；element：梁单元；section：梁截面；geometry：输出几何；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int build_beam_geometry(const CcxModel *model, const CcxElement *element,
                               const CcxSection *section,
                               CcxBeamGeometry *geometry, CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    int i;

    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
    }
    return ccx_beam_geometry(element->type,
                             (const double (*)[3])coordinates,
                             element->node_count, section->beam_axis,
                             geometry, error);
}

/*
 * 由模型节点和壳截面构造当前壳单元的几何对象。
 * model：模型；element：壳单元；section：壳截面；geometry：输出几何；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int build_shell_geometry(const CcxModel *model, const CcxElement *element,
                                const CcxSection *section,
                                CcxShellGeometry *geometry, CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    double nodal_thickness[CCX_MAX_ELEMENT_NODES];
    int status;
    int i;

    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
    }
    if (section->nodal_thickness) {
        status = ccx_model_element_nodal_thickness(model, element,
                                                   nodal_thickness, error);
        if (status != CCX_OK) {
            return status;
        }
        return ccx_shell_geometry_init_nodal(
            element->type, (const double (*)[3])coordinates,
            element->node_count, section->area, nodal_thickness, geometry,
            error);
    }
    return ccx_shell_geometry_init(element->type,
                                   (const double (*)[3])coordinates,
                                   element->node_count, section->area,
                                   geometry, error);
}

/*
 * 取当前单元节点整体坐标数组。
 * model：模型；element：单元；coordinates：输出坐标数组。
 */
static void element_coordinates(const CcxModel *model, const CcxElement *element,
                                double coordinates[CCX_MAX_ELEMENT_NODES][3])
{
    int i;
    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
    }
}

/*
 * 校验模型在静力分析前的完整性，包括材料、截面、几何、载荷和连接定义。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：模型有效返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analysis_validate_model(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxError *error)
{
    size_t i;
    CcxTrussGeometry truss_geometry;
    CcxSolidGeometry solid_geometry;
    CcxBeamGeometry beam_geometry;
    CcxShellGeometry shell_geometry;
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
        if (!model->materials[i].elastic_defined &&
            !model->materials[i].hyperelastic_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "材料缺少 *ELASTIC 或 *HYPERELASTIC：%s",
                          model->materials[i].name);
            return error->code;
        }
        if (model->materials[i].plastic_defined &&
            model->materials[i].plastic_hardening ==
                CCX_PLASTIC_HARDENING_COMBINED &&
            (model->materials[i].cyclic_point_count == 0 ||
             model->materials[i].cyclic_points == NULL)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "HARDENING=COMBINED 需要 *CYCLIC HARDENING 曲线：%s",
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
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            if (info->category == CCX_CATEGORY_SPRING && !element->spring_defined) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "弹簧单元缺少 *SPRING 定义：%" PRId64, element->id);
                return error->code;
            }
            if (info->category == CCX_CATEGORY_DASHPOT && !element->dashpot_defined) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "阻尼器单元缺少 *DASHPOT 定义：%" PRId64, element->id);
                return error->code;
            }
            if (element->type == CCX_ELEMENT_SPRINGA ||
                element->type == CCX_ELEMENT_DASHPOTA) {
                double dx = model->nodes[element->node_index[1]].xyz[0] -
                            model->nodes[element->node_index[0]].xyz[0];
                double dy = model->nodes[element->node_index[1]].xyz[1] -
                            model->nodes[element->node_index[0]].xyz[1];
                double dz = model->nodes[element->node_index[1]].xyz[2] -
                            model->nodes[element->node_index[0]].xyz[2];
                if (!(dx * dx + dy * dy + dz * dz > 0.0)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "轴向弹簧或阻尼器长度为零：%" PRId64, element->id);
                    return error->code;
                }
            }
            continue;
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
        material = &model->materials[section->material_index];
        if (!material->elastic_defined && !material->hyperelastic_defined) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元材料无效：%" PRId64,
                          element->id);
            return error->code;
        }
        if (info->category == CCX_CATEGORY_TRUSS) {
            if (section->kind != CCX_SECTION_SOLID ||
                section->dimension != info->dimension ||
                !(section->area > 0.0)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架截面类型或面积无效");
                return error->code;
            }
            if (ccx_truss_geometry(model->nodes[element->node_index[0]].xyz,
                                   model->nodes[element->node_index[1]].xyz,
                                   &truss_geometry, error) != CCX_OK) {
                return error->code;
            }
        } else if (info->category == CCX_CATEGORY_SOLID) {
            if (section->kind != CCX_SECTION_SOLID ||
                section->dimension != info->dimension) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "单元 %" PRId64 " 与截面类别或维数不一致", element->id);
                return error->code;
            }
            if (build_solid_geometry(model, element, section, &solid_geometry,
                                     error) != CCX_OK) {
                return error->code;
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            if (section->kind != CCX_SECTION_BEAM) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "梁单元缺少梁截面：%" PRId64, element->id);
                return error->code;
            }
            if (build_beam_geometry(model, element, section, &beam_geometry,
                                    error) != CCX_OK) {
                return error->code;
            }
        } else if (info->category == CCX_CATEGORY_SHELL) {
            if (section->kind != CCX_SECTION_SHELL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "壳单元缺少壳截面：%" PRId64, element->id);
                return error->code;
            }
            if (build_shell_geometry(model, element, section, &shell_geometry,
                                     error) != CCX_OK) {
                return error->code;
            }
        } else {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "单元类别不支持");
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->load_count; ++i) {
        if (model->loads[i].node_index < 0 ||
            model->loads[i].node_index >= model->node_count ||
            model->loads[i].dof < 1 || model->loads[i].dof > 6 ||
            !isfinite(model->loads[i].value)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "集中载荷记录无效");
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
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷单元类型无效");
            return error->code;
        }
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
        if (load->kind == CCX_DLOAD_PRESSURE) {
            if (info->category != CCX_CATEGORY_SOLID ||
                load->face < 1 || load->face > info->face_count ||
                !isfinite(load->magnitude)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0, "实体压力载荷记录无效");
                return error->code;
            }
        } else if (load->kind == CCX_DLOAD_SHELL_PRESSURE) {
            if (info->category != CCX_CATEGORY_SHELL ||
                !isfinite(load->magnitude)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0, "壳压力载荷记录无效");
                return error->code;
            }
        } else if (load->kind == CCX_DLOAD_BEAM_PRESSURE) {
            if (info->category != CCX_CATEGORY_BEAM ||
                (load->face != 1 && load->face != 2) ||
                !isfinite(load->magnitude)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0, "梁分布载荷记录无效");
                return error->code;
            }
        } else if (load->kind == CCX_DLOAD_GRAVITY) {
            if (info->category != CCX_CATEGORY_SOLID &&
                info->category != CCX_CATEGORY_BEAM &&
                info->category != CCX_CATEGORY_SHELL) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "GRAV 体力只作用于实体、梁和壳单元");
                return error->code;
            }
            if (!material->density_defined || !(material->density > 0.0) ||
                !isfinite(load->magnitude)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "GRAV 体力需要材料定义 *DENSITY");
                return error->code;
            }
        } else if (load->kind == CCX_DLOAD_CENTRIF) {
            double norm;
            double ax[3];
            int k;
            size_t j;

            if (info->category != CCX_CATEGORY_SOLID &&
                info->category != CCX_CATEGORY_TRUSS &&
                info->category != CCX_CATEGORY_BEAM &&
                info->category != CCX_CATEGORY_SHELL) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "CENTRIF 离心载荷只作用于实体、桁架、梁和壳单元");
                return error->code;
            }
            if (!material->density_defined || !(material->density > 0.0) ||
                !isfinite(material->density)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "CENTRIF 载荷需要材料定义正的 *DENSITY");
                return error->code;
            }
            if (!isfinite(load->omega_squared) ||
                !(load->omega_squared > 0.0)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "CENTRIF 的 ω² 必须为正的有限数");
                return error->code;
            }
            norm = 0.0;
            for (k = 0; k < 3; ++k) {
                if (!isfinite(load->center[k]) ||
                    !isfinite(load->axis[k])) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "CENTRIF 轴上点和轴向分量必须为有限数");
                    return error->code;
                }
                norm += load->axis[k] * load->axis[k];
            }
            norm = sqrt(norm);
            if (!isfinite(norm) || !(norm > CCX_CENTRIF_AXIS_NORM_TOL)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "CENTRIF 旋转轴向量长度必须大于 1e-14");
                return error->code;
            }
            for (k = 0; k < 3; ++k) {
                ax[k] = load->axis[k] / norm;
            }
            if (info->category == CCX_CATEGORY_SOLID &&
                info->dimension == 2) {
                if (ccx_element_type_is_axisymmetric(element->type)) {
                    if (fabs(ax[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                        fabs(ax[2]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                      "轴对称单元 CENTRIF 旋转轴必须平行全局 y 轴");
                        return error->code;
                    }
                    if (fabs(load->center[0]) >
                        CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                        ccx_error_set(error, CCX_ERR_INPUT, 0,
                                      "轴对称单元 CENTRIF 旋转轴必须通过 r=0");
                        return error->code;
                    }
                } else if (fabs(ax[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                           fabs(ax[1]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "平面单元 CENTRIF 旋转轴必须平行全局 z 轴");
                    return error->code;
                }
            }
            for (j = 0; j < i; ++j) {
                if (model->dloads[j].kind == CCX_DLOAD_CENTRIF &&
                    model->dloads[j].element_index == load->element_index) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "同一单元不能定义多个 CENTRIF 载荷");
                    return error->code;
                }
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
 * 根据单元类别和引用自由度建立全局 6 自由度活动掩码。
 * model：模型；active：输出长度 6*node_count 的掩码数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int ccx_analysis_build_active_mask(const CcxModel *model,
                                   unsigned char **active,
                                   CcxError *error)
{
    size_t global_dof = (size_t)model->node_count * 6;
    unsigned char *mask;
    size_t i;
    int j;

    mask = (unsigned char *)calloc(global_dof > 0 ? global_dof : 1, sizeof(*mask));
    if (mask == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配自由度活动掩码失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            int first = (info->category == CCX_CATEGORY_SPRING)
                            ? element->spring_dof1 : element->dashpot_dof1;
            int second = (info->category == CCX_CATEGORY_SPRING)
                             ? element->spring_dof2 : element->dashpot_dof2;
            if (element->type == CCX_ELEMENT_SPRINGA ||
                element->type == CCX_ELEMENT_DASHPOTA) {
                for (j = 0; j < element->node_count; ++j) {
                    int k;
                    for (k = 0; k < 3; ++k) {
                        mask[element->node_index[j] * 6 + k] = 1;
                    }
                }
            } else if (element->type == CCX_ELEMENT_SPRING1 ||
                       element->type == CCX_ELEMENT_DASHPOT1) {
                if (first >= 1 && first <= 6) {
                    mask[element->node_index[0] * 6 + first - 1] = 1;
                }
            } else {
                if (first >= 1 && first <= 6) {
                    mask[element->node_index[0] * 6 + first - 1] = 1;
                }
                if (second >= 1 && second <= 6) {
                    mask[element->node_index[1] * 6 + second - 1] = 1;
                }
            }
            continue;
        }
        for (j = 0; j < element->node_count; ++j) {
            size_t base = (size_t)element->node_index[j] * 6;
            if (info->category == CCX_CATEGORY_SOLID) {
                if (info->dimension == 2) {
                    mask[base + 0] = 1;
                    mask[base + 1] = 1;
                } else {
                    mask[base + 0] = 1;
                    mask[base + 1] = 1;
                    mask[base + 2] = 1;
                }
            } else if (info->category == CCX_CATEGORY_TRUSS) {
                mask[base + 0] = 1;
                mask[base + 1] = 1;
                mask[base + 2] = 1;
            } else {
                int k;
                for (k = 0; k < 6; ++k) {
                    mask[base + k] = 1;
                }
            }
        }
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        int t;
        for (t = 0; t < model->equations[i].term_count; ++t) {
            const CcxMpcTerm *term = &model->equations[i].terms[t];
            mask[term->node_index * 6 + (term->dof - 1)] = 1;
        }
    }
    *active = mask;
    return CCX_OK;
}

/*
 * 向展开式加入一项，已有同一自由方程索引时累加系数。
 * expansion：目标展开式；index：自由方程索引；coefficient：系数；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int expansion_add(CcxDofExpansion *expansion, ccx_int index,
                         double coefficient, CcxError *error)
{
    int i;
    CcxDofTerm *new_terms;
    int new_capacity;

    if (coefficient == 0.0) {
        return CCX_OK;
    }
    for (i = 0; i < expansion->count; ++i) {
        if (expansion->terms[i].index == index) {
            expansion->terms[i].coefficient += coefficient;
            return CCX_OK;
        }
    }
    if (expansion->count == expansion->capacity) {
        new_capacity = (expansion->capacity == 0) ? 4 : expansion->capacity * 2;
        new_terms = (CcxDofTerm *)realloc(
            expansion->terms, (size_t)new_capacity * sizeof(*new_terms));
        if (new_terms == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配多点约束展开项失败");
            return error->code;
        }
        expansion->terms = new_terms;
        expansion->capacity = new_capacity;
    }
    expansion->terms[expansion->count].index = index;
    expansion->terms[expansion->count].coefficient = coefficient;
    ++expansion->count;
    return CCX_OK;
}

/*
 * 递归消去依赖自由度，生成其相对于基本自由方程的展开式。
 * model：模型；dof：当前全局自由度；dep_equation：自由度到方程索引映射；
 * free_index：基本自由方程映射；active、fixed：活动与固定掩码；
 * expansions：全部依赖自由度展开式；state：递归状态数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，循环依赖或内存不足返回相应错误码。
 */
static int resolve_dependent_dof(const CcxModel *model, ccx_int dof,
                                 const ccx_int *dep_equation,
                                 const ccx_int *free_index,
                                 const unsigned char *active,
                                 const unsigned char *fixed,
                                 CcxDofExpansion *expansions,
                                 unsigned char *state, CcxError *error)
{
    ccx_int equation_index;
    const CcxMpcEquation *equation;
    double dependent_coefficient;
    int i;
    int j;
    int status;

    if (state[dof] == 2) {
        return CCX_OK;
    }
    if (state[dof] == 1) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束形成循环依赖");
        return error->code;
    }
    state[dof] = 1;
    equation_index = dep_equation[dof];
    if (equation_index < 0 || equation_index >= model->equation_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束方程索引无效");
        return error->code;
    }
    equation = &model->equations[equation_index];
    dependent_coefficient = equation->terms[0].coefficient;
    for (i = 1; i < equation->term_count; ++i) {
        ccx_int other = equation->terms[i].node_index * 6 +
                        (equation->terms[i].dof - 1);
        double coefficient = -equation->terms[i].coefficient /
                             dependent_coefficient;
        if (coefficient == 0.0 || fixed[other]) {
            continue;
        }
        if (!active[other]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束引用了不活动的自由度");
            return error->code;
        }
        if (dep_equation[other] == -1) {
            status = expansion_add(&expansions[dof], free_index[other],
                                   coefficient, error);
            if (status != CCX_OK) {
                return status;
            }
        } else {
            status = resolve_dependent_dof(model, other, dep_equation,
                                           free_index, active, fixed,
                                           expansions, state, error);
            if (status != CCX_OK) {
                return status;
            }
            for (j = 0; j < expansions[other].count; ++j) {
                status = expansion_add(&expansions[dof],
                                       expansions[other].terms[j].index,
                                       coefficient *
                                           expansions[other].terms[j].coefficient,
                                       error);
                if (status != CCX_OK) {
                    return status;
                }
            }
        }
    }
    state[dof] = 2;
    return CCX_OK;
}

/*
 * 取一个全局自由度在基本自由方程上的展开项。
 * free_index：基本自由方程映射；expansions：依赖展开式；dof：全局自由度；
 * single：用于直接自由度的单元素存储；terms：输出展开项指针；count：输出项数。
 * 返回值：无。固定或不活动自由度返回 0 项。
 */
static void dof_terms(const ccx_int *free_index,
                      const CcxDofExpansion *expansions, ccx_int dof,
                      CcxDofTerm *single, const CcxDofTerm **terms, int *count)
{
    if (free_index[dof] != CCX_INDEX_NONE) {
        single->index = free_index[dof];
        single->coefficient = 1.0;
        *terms = single;
        *count = 1;
    } else if (expansions[dof].count > 0) {
        *terms = expansions[dof].terms;
        *count = expansions[dof].count;
    } else {
        *terms = NULL;
        *count = 0;
    }
}

/*
 * 把整体坐标载荷向量按多点约束变换到基本自由方程右端，同时记录外力。
 * local_load：局部载荷向量；global_dof：局部到整体自由度映射；
 * local_dof_count：局部自由度数；external：整体节点外力数组；rhs：自由方程右端；
 * free_index、expansions：自由度映射；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int scatter_load_vector(const double *local_load,
                               const ccx_int *global_dof,
                               int local_dof_count,
                               double *external, double *rhs,
                               const ccx_int *free_index,
                               const CcxDofExpansion *expansions,
                               CcxError *error)
{
    int i;
    int j;
    CcxDofTerm single;
    const CcxDofTerm *terms;
    int count;

    (void)error;
    for (i = 0; i < local_dof_count; ++i) {
        ccx_int global = global_dof[i];
        if (local_load[i] == 0.0) {
            continue;
        }
        if (external != NULL) {
            external[global] += local_load[i];
        }
        dof_terms(free_index, expansions, global, &single, &terms, &count);
        for (j = 0; j < count; ++j) {
            rhs[terms[j].index] += terms[j].coefficient * local_load[i];
        }
    }
    return CCX_OK;
}

/*
 * 把整体节点内力投影到基本自由方程空间。
 * global_dof：局部到整体自由度映射；local_internal：局部内力向量；
 * local_dof_count：局部自由度数；free_internal：自由方程空间内力；
 * free_index、expansions：自由度映射。
 */
static void scatter_internal_vector(const ccx_int *global_dof,
                                    const double *local_internal,
                                    int local_dof_count,
                                    double *free_internal,
                                    const ccx_int *free_index,
                                    const CcxDofExpansion *expansions)
{
    int i;
    int j;
    CcxDofTerm single;
    const CcxDofTerm *terms;
    int count;

    for (i = 0; i < local_dof_count; ++i) {
        dof_terms(free_index, expansions, global_dof[i], &single, &terms, &count);
        for (j = 0; j < count; ++j) {
            free_internal[terms[j].index] +=
                terms[j].coefficient * local_internal[i];
        }
    }
}

/*
 * 装配一个单元刚度矩阵到全局自由方程空间并累积对角线。
 * element_stiffness：整体坐标局部刚度；local_dof_count：局部自由度数；
 * global_dof：局部自由度映射；free_index、expansions：受约束自由度映射；
 * entries、entry_count、entry_capacity：稀疏条目数组及容量；
 * diagonal：自由方程空间对角线；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int assemble_element_stiffness(const double *element_stiffness,
                                      int local_dof_count,
                                      const ccx_int *global_dof,
                                      const ccx_int *free_index,
                                      const CcxDofExpansion *expansions,
                                      CcxSolverEntry **entries,
                                      size_t *entry_count, size_t *entry_capacity,
                                      double *diagonal, CcxError *error)
{
    int a;
    int b;
    int ia;
    int ib;
    CcxDofTerm single_a;
    CcxDofTerm single_b;
    const CcxDofTerm *terms_a;
    const CcxDofTerm *terms_b;
    int count_a;
    int count_b;
    int status;
    double value;

    for (a = 0; a < local_dof_count; ++a) {
        dof_terms(free_index, expansions, global_dof[a], &single_a,
                  &terms_a, &count_a);
        if (count_a == 0) {
            continue;
        }
        for (b = 0; b < local_dof_count; ++b) {
            value = element_stiffness[a * local_dof_count + b];
            if (value == 0.0) {
                continue;
            }
            dof_terms(free_index, expansions, global_dof[b], &single_b,
                      &terms_b, &count_b);
            if (count_b == 0) {
                continue;
            }
            for (ia = 0; ia < count_a; ++ia) {
                for (ib = 0; ib < count_b; ++ib) {
                    double transformed = value * terms_a[ia].coefficient *
                                         terms_b[ib].coefficient;
                    status = append_solver_entry(
                        entries, entry_count, entry_capacity,
                        terms_a[ia].index, terms_b[ib].index,
                        transformed, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                    if (terms_a[ia].index == terms_b[ib].index) {
                        diagonal[terms_a[ia].index] += transformed;
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 用给定整体位移计算线性静力各单元的积分点应力、总应变和节点平均结果。
 * model：模型；global_solution：长度 6*node_count 的整体位移向量；
 * temperature_change：节点温度增量数组；temperature_total：节点总温度数组；
 * reaction_global：长度 6*node_count 的整体反力数组，供静力求解累加；
 * free_internal：自由方程内力数组；free_index、expansions：自由度映射；
 * result：已分配结果数组的静力结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或材料求值失败返回相应错误码。
 */
static int analysis_collect_linear_results(
    const CcxModel *model,
    const double *global_solution,
    const double *temperature_change,
    const double *temperature_total,
    double *reaction_global,
    double *free_internal,
    const ccx_int *free_index,
    const CcxDofExpansion *expansions,
    CcxStaticResult *result,
    CcxError *error)
{
    size_t i;
    size_t j;
    double *node_weights = NULL;
    double *stiffness = NULL;
    double *local_load = NULL;
    double *local_displacement = NULL;
    double *local_internal = NULL;
    double *global_displacement = NULL;
    CcxSolidPointResult points[27];
    double point_stress_values[27 * CCX_SOLID_COMPONENTS];
    double point_strain_values[27 * CCX_SOLID_COMPONENTS];
    double local_nodal_stress[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double local_nodal_strain[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double nodal_temperature[CCX_MAX_ELEMENT_NODES];
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    const CcxElement *element;
    const CcxSection *section;
    const CcxElementTypeInfo *info;
    const CcxMaterial *material;
    CcxMaterial resolved_material;
    CcxTrussGeometry truss_geometry;
    CcxSolidGeometry solid_geometry;
    CcxBeamGeometry beam_geometry;
    CcxShellGeometry shell_geometry;
    double end_force[3];
    int dof_per_node;
    int local_dof_count;
    int a;
    int b;
    int c;
    int ip;
    int ip_count;
    int any_temperature;
    double axial_strain;
    double axial_stress;
    double axial_force;
    double stress[6];
    double strain[6];
    double thermal_strain[6];
    int status = CCX_OK;

    node_weights = (double *)calloc((size_t)model->node_count,
                                    sizeof(*node_weights));
    stiffness = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                                 CCX_MAX_ELEMENT_DOFS * sizeof(*stiffness));
    local_load = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_load));
    local_displacement = (double *)calloc(CCX_MAX_ELEMENT_DOFS,
                                          sizeof(*local_displacement));
    local_internal = (double *)calloc(CCX_MAX_ELEMENT_DOFS,
                                      sizeof(*local_internal));
    global_displacement = (double *)calloc(CCX_MAX_ELEMENT_DOFS,
                                           sizeof(*global_displacement));
    if (node_weights == NULL || stiffness == NULL || local_load == NULL ||
        local_displacement == NULL || local_internal == NULL ||
        global_displacement == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配线性单元结果工作数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        info = ccx_element_type_info(element->type);
        dof_per_node = info->dof_per_node;
        local_dof_count = element->node_count * dof_per_node;
        element_global_dofs(element, global_dof);
        for (a = 0; a < local_dof_count; ++a) {
            global_displacement[a] = global_solution[global_dof[a]];
        }
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            if (info->category == CCX_CATEGORY_DASHPOT) {
                continue;
            }
            {
                double coordinates[CCX_MAX_ELEMENT_NODES][3];
                element_coordinates(model, element, coordinates);
                status = ccx_connection_stiffness(
                    element, (const double (*)[3])coordinates, stiffness, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
            for (a = 0; a < local_dof_count; ++a) {
                local_internal[a] = 0.0;
                for (b = 0; b < local_dof_count; ++b) {
                    local_internal[a] +=
                        stiffness[a * local_dof_count + b] *
                        global_displacement[b];
                }
                reaction_global[global_dof[a]] += local_internal[a];
            }
            scatter_internal_vector(global_dof, local_internal, local_dof_count,
                                    free_internal, free_index, expansions);
            continue;
        }
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
        for (a = 0; a < element->node_count; ++a) {
            nodal_temperature[a] = temperature_change[element->node_index[a]];
        }
        if (info->category != CCX_CATEGORY_SOLID) {
            status = analysis_resolve_element_material(
                model, element, material, temperature_total,
                &resolved_material, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            material = &resolved_material;
        }
        if (info->category == CCX_CATEGORY_TRUSS) {
            status = ccx_truss_geometry(
                model->nodes[element->node_index[0]].xyz,
                model->nodes[element->node_index[1]].xyz,
                &truss_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            axial_strain = 0.0;
            for (a = 0; a < 3; ++a) {
                axial_strain +=
                    (global_displacement[3 + a] - global_displacement[a]) *
                    truss_geometry.direction[a];
            }
            axial_strain /= truss_geometry.length;
            {
                double delta_temperature =
                    0.5 * (nodal_temperature[0] + nodal_temperature[1]);
                double mechanical_axial_strain = axial_strain;
                status = ccx_elastic_thermal_strain(
                    material, delta_temperature, thermal_strain, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                mechanical_axial_strain -= thermal_strain[0];
                status = ccx_truss_stress(&truss_geometry, material,
                                          mechanical_axial_strain, stress,
                                          &axial_stress, error);
            }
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
            memset(local_internal, 0, (size_t)local_dof_count * sizeof(*local_internal));
            for (a = 0; a < 3; ++a) {
                end_force[a] = axial_force * truss_geometry.direction[a];
            }
            for (a = 0; a < 2; ++a) {
                double sign = (a == 0) ? -1.0 : 1.0;
                ccx_int node_index = element->node_index[a];
                for (b = 0; b < 3; ++b) {
                    local_internal[a * 3 + b] = sign * end_force[b];
                    reaction_global[node_index * 6 + b] += sign * end_force[b];
                }
                for (b = 0; b < 6; ++b) {
                    result->nodal_stress[node_index * 6 + (size_t)b] += stress[b];
                    result->nodal_strain[node_index * 6 + (size_t)b] +=
                        result->element_strain[(size_t)ip * 6 + (size_t)b];
                }
                node_weights[node_index] += 1.0;
            }
            scatter_internal_vector(global_dof, local_internal, local_dof_count,
                                    free_internal, free_index, expansions);
        } else if (info->category == CCX_CATEGORY_BEAM) {
            status = build_beam_geometry(model, element, section,
                                         &beam_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            {
                double local_u[CCX_MAX_ELEMENT_DOFS];
                double delta_temperature;
                double thermal_axial_strain = 0.0;
                ccx_beam_global_to_local(&beam_geometry, global_displacement,
                                         local_u);
                if (element->node_count == 2) {
                    delta_temperature =
                        0.5 * (nodal_temperature[0] +
                               nodal_temperature[1]);
                } else {
                    delta_temperature = (nodal_temperature[0] +
                                         4.0 * nodal_temperature[1] +
                                         nodal_temperature[2]) / 6.0;
                }
                status = ccx_elastic_thermal_strain(
                    material, delta_temperature, thermal_strain, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                thermal_axial_strain = thermal_strain[0];
                status = ccx_beam_axial_results(element->type, &beam_geometry,
                                                section, material, local_u,
                                                thermal_axial_strain,
                                                stress, strain, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
            ip = (int)result->element_ip_offset[i];
            for (a = 0; a < 6; ++a) {
                result->element_stress[(size_t)ip * 6 + (size_t)a] = stress[a];
                result->element_strain[(size_t)ip * 6 + (size_t)a] = strain[a];
            }
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (b = 0; b < 6; ++b) {
                    result->nodal_stress[node_index * 6 + (size_t)b] += stress[b];
                    result->nodal_strain[node_index * 6 + (size_t)b] += strain[b];
                }
                node_weights[node_index] += 1.0;
            }
            status = ccx_beam_stiffness(element->type, &beam_geometry, section,
                                        material, stiffness, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            memset(local_internal, 0, (size_t)local_dof_count * sizeof(*local_internal));
            for (a = 0; a < local_dof_count; ++a) {
                for (b = 0; b < local_dof_count; ++b) {
                    local_internal[a] +=
                        stiffness[a * local_dof_count + b] *
                        global_displacement[b];
                }
                reaction_global[global_dof[a]] += local_internal[a];
            }
            scatter_internal_vector(global_dof, local_internal, local_dof_count,
                                    free_internal, free_index, expansions);
        } else if (info->category == CCX_CATEGORY_SHELL) {
            double local_u[CCX_MAX_ELEMENT_DOFS];
            int shell_ip = 0;
            status = build_shell_geometry(model, element, section,
                                          &shell_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            ccx_shell_global_to_local(&shell_geometry, global_displacement,
                                      local_u);
            status = ccx_shell_integration_results(&shell_geometry, material,
                                                   local_u, nodal_temperature,
                                                   points, 27,
                                                   &shell_ip, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            ip = (int)result->element_ip_offset[i];
            memset(local_nodal_stress, 0, sizeof(local_nodal_stress));
            memset(local_nodal_strain, 0, sizeof(local_nodal_strain));
            for (b = 0; b < shell_ip; ++b) {
                for (c = 0; c < 6; ++c) {
                    result->element_stress[((size_t)ip + (size_t)b) * 6 +
                                           (size_t)c] = points[b].stress[c];
                    result->element_strain[((size_t)ip + (size_t)b) * 6 +
                                           (size_t)c] = points[b].strain[c];
                    local_nodal_stress[c] += points[b].stress[c];
                    local_nodal_strain[c] += points[b].strain[c];
                }
            }
            for (c = 0; c < 6; ++c) {
                local_nodal_stress[c] /= (double)shell_ip;
                local_nodal_strain[c] /= (double)shell_ip;
            }
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_nodal_stress[c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_nodal_strain[c];
                }
                node_weights[node_index] += 1.0;
            }
            status = ccx_shell_stiffness(&shell_geometry, material, stiffness,
                                         error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            memset(local_internal, 0, (size_t)local_dof_count * sizeof(*local_internal));
            for (a = 0; a < local_dof_count; ++a) {
                for (b = 0; b < local_dof_count; ++b) {
                    local_internal[a] +=
                        stiffness[a * local_dof_count + b] *
                        global_displacement[b];
                }
                reaction_global[global_dof[a]] += local_internal[a];
            }
            scatter_internal_vector(global_dof, local_internal, local_dof_count,
                                    free_internal, free_index, expansions);
        } else {
            for (a = 0; a < local_dof_count; ++a) {
                local_displacement[a] = global_displacement[a];
            }
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = analysis_set_solid_temperature(
                model, element, temperature_total, &solid_geometry, error);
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
                reaction_global[global_dof[a]] += local_internal[a];
            }
            scatter_internal_vector(global_dof, local_internal, local_dof_count,
                                    free_internal, free_index, expansions);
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

    status = CCX_OK;

cleanup:
    free(global_displacement);
    free(local_internal);
    free(local_displacement);
    free(local_load);
    free(stiffness);
    free(node_weights);
    return status;
}

/*
 * 由给定整体位移计算线性静力单元应力/应变和节点平均结果。
 * model：模型；spec：分析请求（提供温度覆盖）；global_solution：长度
 * 6*node_count 的整体位移向量；result：调用前已初始化且为空的结果结构，调用后
 * 拥有单元和节点结果数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败释放已分配结果数组并返回相应错误码。
 * 该函数复用线性静力单元结果和节点聚合逻辑，供动力学快照单元输出调用。
 */
int ccx_analysis_evaluate_linear_results(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         const double *global_solution,
                                         CcxStaticResult *result,
                                         CcxError *error)
{
    size_t global_dof_count;
    size_t total_ip = 0;
    size_t alloc_ip;
    size_t i;
    double *temperature_change = NULL;
    double *temperature_total = NULL;
    double *dummy_reaction = NULL;
    double *dummy_free = NULL;
    ccx_int *dummy_index = NULL;
    CcxDofExpansion *dummy_expansions = NULL;
    int status = CCX_OK;

    if (model == NULL || spec == NULL || global_solution == NULL ||
        result == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "线性单元结果计算参数为空");
        return error->code;
    }
    if (result->element_stress != NULL || result->nodal_stress != NULL ||
        result->element_ip_offset != NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "线性单元结果计算要求结果结构已初始化且为空");
        return error->code;
    }
    global_dof_count = (size_t)model->node_count * 6;
    temperature_change = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*temperature_change));
    temperature_total = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*temperature_total));
    dummy_reaction = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*dummy_reaction));
    dummy_free = (double *)calloc(1, sizeof(*dummy_free));
    dummy_index = (ccx_int *)malloc(
        (global_dof_count > 0 ? global_dof_count : 1) * sizeof(*dummy_index));
    dummy_expansions = (CcxDofExpansion *)calloc(
        global_dof_count > 0 ? global_dof_count : 1,
        sizeof(*dummy_expansions));
    result->element_ip_offset = (ccx_int *)calloc(
        (size_t)model->element_count + 1, sizeof(*result->element_ip_offset));
    result->element_ip_count = (int *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*result->element_ip_count));
    result->element_axial_stress = (double *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*result->element_axial_stress));
    result->element_axial_force = (double *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*result->element_axial_force));
    result->nodal_stress = (double *)calloc(
        (size_t)model->node_count * 6 > 0 ? (size_t)model->node_count * 6 : 1,
        sizeof(*result->nodal_stress));
    result->nodal_strain = (double *)calloc(
        (size_t)model->node_count * 6 > 0 ? (size_t)model->node_count * 6 : 1,
        sizeof(*result->nodal_strain));
    if (temperature_change == NULL || temperature_total == NULL ||
        dummy_reaction == NULL || dummy_free == NULL || dummy_index == NULL ||
        dummy_expansions == NULL || result->element_ip_offset == NULL ||
        result->element_ip_count == NULL ||
        result->element_axial_stress == NULL ||
        result->element_axial_force == NULL ||
        result->nodal_stress == NULL || result->nodal_strain == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配线性单元结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < global_dof_count; ++i) {
        dummy_index[i] = CCX_INDEX_NONE;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        temperature_total[i] = model->nodes[i].initial_temperature;
    }
    for (i = 0; i < (size_t)spec->temperature_count; ++i) {
        ccx_int node = spec->temperatures[i].node_index;
        temperature_total[node] = spec->temperatures[i].value;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        temperature_change[i] =
            temperature_total[i] - model->nodes[i].initial_temperature;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int ip_count;
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            status = error->code;
            goto cleanup;
        }
        if (info->category == CCX_CATEGORY_TRUSS ||
            info->category == CCX_CATEGORY_BEAM) {
            ip_count = 1;
        } else if (info->category == CCX_CATEGORY_SOLID ||
                   info->category == CCX_CATEGORY_SHELL) {
            ip_count = info->integration_point_count;
        } else {
            ip_count = 0;
        }
        result->element_ip_offset[i] = (ccx_int)total_ip;
        result->element_ip_count[i] = ip_count;
        total_ip += (size_t)ip_count;
    }
    result->element_ip_offset[model->element_count] = (ccx_int)total_ip;
    alloc_ip = total_ip > 0 ? total_ip : 1;
    result->element_stress = (double *)calloc(
        alloc_ip * 6, sizeof(*result->element_stress));
    result->element_strain = (double *)calloc(
        alloc_ip * 6, sizeof(*result->element_strain));
    if (result->element_stress == NULL || result->element_strain == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配线性单元积分点结果数组失败");
        status = error->code;
        goto cleanup;
    }
    status = analysis_collect_linear_results(
        model, global_solution, temperature_change, temperature_total,
        dummy_reaction, dummy_free, dummy_index, dummy_expansions, result,
        error);

cleanup:
    free(dummy_expansions);
    free(dummy_index);
    free(dummy_free);
    free(dummy_reaction);
    free(temperature_total);
    free(temperature_change);
    if (status != CCX_OK) {
        ccx_static_result_free(result);
    }
    return status;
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
    size_t global_dof_count;
    size_t i;
    size_t j;
    size_t entry_count = 0;
    size_t entry_capacity = 0;
    size_t free_count = 0;
    size_t total_ip = 0;
    ccx_int *free_index = NULL;
    ccx_int *dep_equation = NULL;
    CcxDofExpansion *expansions = NULL;
    unsigned char *state = NULL;
    unsigned char *active = NULL;
    unsigned char *fixed = NULL;
    double *diagonal = NULL;
    double *rhs = NULL;
    double *rhs_mechanical = NULL;
    double *free_size_solution = NULL;
    double *global_solution = NULL;
    double *external = NULL;
    double *prescribed_value = NULL;
    double *free_internal = NULL;
    double *reaction_global = NULL;
    double *temperature_change = NULL;
    double *temperature_total = NULL;
    CcxSolverEntry *entries = NULL;
    double *stiffness = NULL;
    double *local_load = NULL;
    double nodal_temperature[CCX_MAX_ELEMENT_NODES];
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    const CcxElement *element;
    const CcxSection *section;
    const CcxElementTypeInfo *info;
    const CcxMaterial *material;
    CcxMaterial resolved_material;
    CcxTrussGeometry truss_geometry;
    CcxSolidGeometry solid_geometry;
    CcxBeamGeometry beam_geometry;
    CcxShellGeometry shell_geometry;
    double truss_stiffness[36];
    double max_diagonal = 0.0;
    double diag_limit;
    int dof_per_node;
    int local_dof_count;
    int a;
    int b;
    int ip_count;
    int any_temperature;
    CcxSolverInfo solver_info;

    if (spec->nlgeom || ccx_model_has_material_nonlinearity(model) ||
        model->contact_pair_count > 0 || model->tie_count > 0) {
        return ccx_analyze_geometric_static(model, spec, result, error);
    }
    if (model->amplitude_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*AMPLITUDE 仅支持几何/材料非线性增量静力分析");
        return error->code;
    }
    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    if (model->equation_count > 0 && ccx_model_has_nonzero_constraint(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非零指定位移暂不支持与多点约束或运动耦合同时使用");
        return error->code;
    }
    node_dof_count = (size_t)model->node_count * 3;
    global_dof_count = (size_t)model->node_count * 6;
    status = ccx_analysis_build_active_mask(model, &active, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    fixed = (unsigned char *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                    sizeof(*fixed));
    prescribed_value = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*prescribed_value));
    free_index = (ccx_int *)malloc((global_dof_count > 0 ? global_dof_count : 1) *
                                   sizeof(*free_index));
    dep_equation = (ccx_int *)malloc((global_dof_count > 0 ? global_dof_count : 1) *
                                     sizeof(*dep_equation));
    expansions = (CcxDofExpansion *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*expansions));
    state = (unsigned char *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                    sizeof(*state));
    if (fixed == NULL || prescribed_value == NULL || free_index == NULL ||
        dep_equation == NULL ||
        expansions == NULL || state == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配自由度映射数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        ccx_int node = model->constraints[i].node_index;
        for (a = 0; a < 6; ++a) {
            if ((model->constraints[i].dof_mask & (1U << (unsigned int)a)) != 0) {
                size_t global = (size_t)node * 6 + (size_t)a;
                fixed[(size_t)node * 6 + (size_t)a] = 1;
                prescribed_value[global] =
                    model->constraints[i].prescribed[a];
                if (!active[global] &&
                    model->constraints[i].prescribed[a] != 0.0) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "非零指定位移作用在非活动的自由度：节点 %" PRId64
                                  " 第 %d 自由度",
                                  model->nodes[node].id, a + 1);
                    status = error->code;
                    goto cleanup;
                }
            }
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        free_index[i] = CCX_INDEX_NONE;
        dep_equation[i] = -1;
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        ccx_int dependent;
        if (model->equations[i].term_count < 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束方程项数无效");
            status = error->code;
            goto cleanup;
        }
        dependent = model->equations[i].terms[0].node_index * 6 +
                    (model->equations[i].terms[0].dof - 1);
        if (dependent < 0 || (size_t)dependent >= global_dof_count ||
            !active[dependent]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度不活动或不存在");
            status = error->code;
            goto cleanup;
        }
        if (fixed[dependent]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度同时被 *BOUNDARY 固定");
            status = error->code;
            goto cleanup;
        }
        if (dep_equation[dependent] != -1) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "多点约束依赖自由度重复定义");
            status = error->code;
            goto cleanup;
        }
        for (a = 1; a < model->equations[i].term_count; ++a) {
            ccx_int other = model->equations[i].terms[a].node_index * 6 +
                            (model->equations[i].terms[a].dof - 1);
            if (other < 0 || (size_t)other >= global_dof_count ||
                !active[other]) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "多点约束引用了不活动的自由度");
                status = error->code;
                goto cleanup;
            }
        }
        dep_equation[dependent] = (ccx_int)i;
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (active[i] && !fixed[i] && dep_equation[i] == -1) {
            free_index[i] = (ccx_int)free_count++;
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (dep_equation[i] != -1) {
            status = resolve_dependent_dof(model, (ccx_int)i, dep_equation,
                                           free_index, active, fixed,
                                           expansions, state, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    for (i = 0; i < (size_t)model->load_count; ++i) {
        ccx_int g = model->loads[i].node_index * 6 +
                    (ccx_int)(model->loads[i].dof - 1);
        if (!active[g]) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "集中载荷作用在非活动的自由度上");
            status = error->code;
            goto cleanup;
        }
    }
    diagonal = (double *)calloc(free_count > 0 ? free_count : 1,
                                sizeof(*diagonal));
    rhs = (double *)calloc(free_count > 0 ? free_count : 1, sizeof(*rhs));
    rhs_mechanical = (double *)calloc(free_count > 0 ? free_count : 1,
                                      sizeof(*rhs_mechanical));
    free_size_solution = (double *)calloc(free_count > 0 ? free_count : 1,
                                          sizeof(*free_size_solution));
    global_solution = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                       sizeof(*global_solution));
    external = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                sizeof(*external));
    free_internal = (double *)calloc(free_count > 0 ? free_count : 1,
                                     sizeof(*free_internal));
    reaction_global = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                       sizeof(*reaction_global));
    stiffness = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                                 CCX_MAX_ELEMENT_DOFS * sizeof(*stiffness));
    local_load = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_load));
    if (diagonal == NULL || rhs == NULL || rhs_mechanical == NULL ||
        free_size_solution == NULL ||
        global_solution == NULL || external == NULL || free_internal == NULL ||
        reaction_global == NULL || stiffness == NULL || local_load == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配分析工作数组失败");
        status = error->code;
        goto cleanup;
    }
    temperature_change = (double *)calloc((size_t)model->node_count,
                                          sizeof(*temperature_change));
    temperature_total = (double *)calloc((size_t)model->node_count,
                                         sizeof(*temperature_total));
    if (temperature_change == NULL || temperature_total == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配温度数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        temperature_total[i] = model->nodes[i].initial_temperature;
    }
    for (i = 0; i < (size_t)spec->temperature_count; ++i) {
        ccx_int node = spec->temperatures[i].node_index;
        temperature_total[node] = spec->temperatures[i].value;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        temperature_change[i] =
            temperature_total[i] - model->nodes[i].initial_temperature;
    }

    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        info = ccx_element_type_info(element->type);
        dof_per_node = info->dof_per_node;
        local_dof_count = element->node_count * dof_per_node;
        element_global_dofs(element, global_dof);
        memset(stiffness, 0,
               (size_t)local_dof_count * (size_t)local_dof_count *
                   sizeof(*stiffness));
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            double coordinates[CCX_MAX_ELEMENT_NODES][3];
            element_coordinates(model, element, coordinates);
            status = ccx_connection_stiffness(element,
                                              (const double (*)[3])coordinates,
                                              stiffness, error);
        } else {
            section = &model->sections[element->section_index];
            material = &model->materials[section->material_index];
            if (info->category == CCX_CATEGORY_TRUSS) {
                status = analysis_resolve_element_material(
                    model, element, material, temperature_total,
                    &resolved_material, error);
                if (status == CCX_OK) {
                    status = ccx_truss_geometry(
                        model->nodes[element->node_index[0]].xyz,
                        model->nodes[element->node_index[1]].xyz,
                        &truss_geometry, error);
                }
                if (status == CCX_OK) {
                    status = ccx_truss_stiffness(&truss_geometry,
                                                 &resolved_material,
                                                 section->area,
                                                 truss_stiffness, error);
                }
                if (status == CCX_OK) {
                    memcpy(stiffness, truss_stiffness, 36 * sizeof(*stiffness));
                }
            } else if (info->category == CCX_CATEGORY_BEAM) {
                status = analysis_resolve_element_material(
                    model, element, material, temperature_total,
                    &resolved_material, error);
                if (status == CCX_OK) {
                    status = build_beam_geometry(model, element, section,
                                                 &beam_geometry, error);
                }
                if (status == CCX_OK) {
                    status = ccx_beam_stiffness(element->type, &beam_geometry,
                                                section, &resolved_material,
                                                stiffness, error);
                }
            } else if (info->category == CCX_CATEGORY_SHELL) {
                status = analysis_resolve_element_material(
                    model, element, material, temperature_total,
                    &resolved_material, error);
                if (status == CCX_OK) {
                    status = build_shell_geometry(model, element, section,
                                                  &shell_geometry, error);
                }
                if (status == CCX_OK) {
                    status = ccx_shell_stiffness(&shell_geometry,
                                                 &resolved_material,
                                                 stiffness, error);
                }
            } else {
                status = build_solid_geometry(model, element, section,
                                              &solid_geometry, error);
                if (status == CCX_OK) {
                    status = analysis_set_solid_temperature(
                        model, element, temperature_total, &solid_geometry,
                        error);
                }
                if (status == CCX_OK) {
                    status = ccx_solid_stiffness(&solid_geometry, material,
                                                 stiffness, error);
                }
            }
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = assemble_element_stiffness(stiffness, local_dof_count,
                                            global_dof, free_index, expansions,
                                            &entries, &entry_count,
                                            &entry_capacity, diagonal, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (a = 0; a < local_dof_count; ++a) {
            ccx_int free_row = free_index[global_dof[a]];
            if (free_row == CCX_INDEX_NONE) {
                continue;
            }
            for (b = 0; b < local_dof_count; ++b) {
                ccx_int column_dof = global_dof[b];
                double fixed_value;
                if (fixed[column_dof] == 0 ||
                    dep_equation[column_dof] != -1) {
                    continue;
                }
                fixed_value = prescribed_value[column_dof];
                if (fixed_value == 0.0) {
                    continue;
                }
                rhs[free_row] -=
                    stiffness[a * local_dof_count + b] * fixed_value;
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
    for (i = 0; i < global_dof_count; ++i) {
        if (free_index[i] != CCX_INDEX_NONE &&
            fabs(diagonal[free_index[i]]) <= diag_limit) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "悬空自由度：节点 %" PRId64 " 的第 %d 自由度",
                          model->nodes[i / 6].id,
                          (int)(i % 6) + 1);
            status = error->code;
            goto cleanup;
        }
    }

    for (i = 0; i < (size_t)model->load_count; ++i) {
        ccx_int dof = model->loads[i].node_index * 6 +
                      (ccx_int)(model->loads[i].dof - 1);
        double local_value[1];
        ccx_int local_dof[1];
        local_value[0] = model->loads[i].value;
        local_dof[0] = dof;
        scatter_load_vector(local_value, local_dof, 1, external, rhs,
                            free_index, expansions, error);
        scatter_load_vector(local_value, local_dof, 1, NULL, rhs_mechanical,
                            free_index, expansions, error);
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];
        element = &model->elements[dload->element_index];
        info = ccx_element_type_info(element->type);
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
        local_dof_count = element->node_count * info->dof_per_node;
        element_global_dofs(element, global_dof);
        memset(local_load, 0,
               (size_t)local_dof_count * sizeof(*local_load));
        status = CCX_OK;
        if (dload->kind == CCX_DLOAD_PRESSURE) {
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            if (status == CCX_OK) {
                status = ccx_solid_pressure_load(&solid_geometry, dload->face,
                                                 dload->magnitude, local_load,
                                                 error);
            }
        } else if (dload->kind == CCX_DLOAD_SHELL_PRESSURE) {
            status = build_shell_geometry(model, element, section,
                                          &shell_geometry, error);
            if (status == CCX_OK) {
                status = ccx_shell_pressure_load(&shell_geometry,
                                                 dload->magnitude, local_load,
                                                 error);
            }
        } else if (dload->kind == CCX_DLOAD_BEAM_PRESSURE) {
            status = build_beam_geometry(model, element, section,
                                         &beam_geometry, error);
            if (status == CCX_OK) {
                status = ccx_beam_distributed_load(
                    element->type, &beam_geometry, dload->face,
                    dload->magnitude, local_load, error);
            }
        } else if (dload->kind == CCX_DLOAD_CENTRIF) {
            double coordinates[CCX_MAX_ELEMENT_NODES][3];
            element_coordinates(model, element, coordinates);
            if (info->category == CCX_CATEGORY_TRUSS) {
                status = ccx_truss_geometry(
                    model->nodes[element->node_index[0]].xyz,
                    model->nodes[element->node_index[1]].xyz,
                    &truss_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_truss_centrifugal_load(
                        (const double (*)[3])coordinates, &truss_geometry,
                        material, section->area, dload->omega_squared,
                        dload->center, dload->axis, local_load, error);
                }
            } else if (info->category == CCX_CATEGORY_BEAM) {
                status = build_beam_geometry(model, element, section,
                                             &beam_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_beam_centrifugal_load(
                        element->type, &beam_geometry, section,
                        (const double (*)[3])coordinates, material->density,
                        dload->omega_squared, dload->center, dload->axis,
                        local_load, error);
                }
            } else if (info->category == CCX_CATEGORY_SHELL) {
                status = build_shell_geometry(model, element, section,
                                              &shell_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_shell_centrifugal_load(
                        &shell_geometry, material->density,
                        dload->omega_squared, dload->center, dload->axis,
                        local_load, error);
                }
            } else {
                status = build_solid_geometry(model, element, section,
                                              &solid_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_solid_centrifugal_load(
                        &solid_geometry, material->density,
                        dload->omega_squared, dload->center, dload->axis,
                        local_load, error);
                }
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            double acceleration[3];
            status = build_beam_geometry(model, element, section,
                                         &beam_geometry, error);
            for (a = 0; a < 3 && status == CCX_OK; ++a) {
                acceleration[a] = dload->magnitude * dload->direction[a];
            }
            if (status == CCX_OK) {
                status = ccx_beam_gravity_load(
                    element->type, &beam_geometry, section, material->density,
                    acceleration, local_load, error);
            }
        } else if (info->category == CCX_CATEGORY_SHELL) {
            double acceleration[3];
            status = build_shell_geometry(model, element, section,
                                          &shell_geometry, error);
            for (a = 0; a < 3 && status == CCX_OK; ++a) {
                acceleration[a] = dload->magnitude * dload->direction[a];
            }
            if (status == CCX_OK) {
                status = ccx_shell_gravity_load(
                    &shell_geometry, material->density, acceleration,
                    local_load, error);
            }
        } else {
            double acceleration[3];
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            for (a = 0; a < 3 && status == CCX_OK; ++a) {
                acceleration[a] = dload->magnitude * dload->direction[a];
            }
            if (status == CCX_OK) {
                status = ccx_solid_body_load(&solid_geometry, material->density,
                                             acceleration, local_load, error);
            }
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
        scatter_load_vector(local_load, global_dof, local_dof_count,
                            external, rhs, free_index, expansions, error);
        scatter_load_vector(local_load, global_dof, local_dof_count, NULL,
                            rhs_mechanical, free_index, expansions, error);
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        info = ccx_element_type_info(element->type);
        any_temperature = 0;
        for (a = 0; a < element->node_count; ++a) {
            nodal_temperature[a] = temperature_change[element->node_index[a]];
            if (nodal_temperature[a] != 0.0) {
                any_temperature = 1;
            }
        }
        if (!any_temperature) {
            continue;
        }
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            continue;
        }
        if (info->category != CCX_CATEGORY_SOLID &&
            info->category != CCX_CATEGORY_TRUSS &&
            info->category != CCX_CATEGORY_BEAM &&
            info->category != CCX_CATEGORY_SHELL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "温度载荷只支持实体、桁架、梁和壳单元");
            status = error->code;
            goto cleanup;
        }
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
        local_dof_count = element->node_count * info->dof_per_node;
        element_global_dofs(element, global_dof);
        memset(local_load, 0,
               (size_t)local_dof_count * sizeof(*local_load));
        if (info->category == CCX_CATEGORY_SOLID) {
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            if (status == CCX_OK) {
                status = analysis_set_solid_temperature(
                    model, element, temperature_total, &solid_geometry,
                    error);
            }
            if (status == CCX_OK) {
                status = ccx_solid_thermal_load(&solid_geometry, material,
                                                nodal_temperature, local_load,
                                                error);
            }
        } else if (info->category == CCX_CATEGORY_TRUSS) {
            status = analysis_resolve_element_material(
                model, element, material, temperature_total,
                &resolved_material, error);
            if (status == CCX_OK) {
                status = ccx_truss_geometry(
                    model->nodes[element->node_index[0]].xyz,
                    model->nodes[element->node_index[1]].xyz,
                    &truss_geometry, error);
            }
            if (status == CCX_OK) {
                status = ccx_truss_thermal_load(
                    &truss_geometry, &resolved_material, section->area,
                    nodal_temperature, local_load, error);
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            status = analysis_resolve_element_material(
                model, element, material, temperature_total,
                &resolved_material, error);
            if (status == CCX_OK) {
                status = build_beam_geometry(model, element, section,
                                             &beam_geometry, error);
            }
            if (status == CCX_OK) {
                status = ccx_beam_thermal_load(
                    element->type, &beam_geometry, section,
                    &resolved_material,
                    nodal_temperature, local_load, error);
            }
        } else {
            status = analysis_resolve_element_material(
                model, element, material, temperature_total,
                &resolved_material, error);
            if (status == CCX_OK) {
                status = build_shell_geometry(model, element, section,
                                              &shell_geometry, error);
            }
            if (status == CCX_OK) {
                status = ccx_shell_thermal_load(
                    &shell_geometry, &resolved_material, nodal_temperature,
                    local_load, error);
            }
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
        scatter_load_vector(local_load, global_dof, local_dof_count,
                            NULL, rhs, free_index, expansions, error);
    }

    memset(&solver_info, 0, sizeof(solver_info));
    if (free_count > 0) {
        status = ccx_solver_spooles_solve((ccx_int)free_count, entries,
                                          entry_count, rhs,
                                          free_size_solution, &solver_info,
                                          error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (free_index[i] != CCX_INDEX_NONE) {
            global_solution[i] = free_size_solution[free_index[i]];
        } else if (expansions[i].count > 0) {
            double value = 0.0;
            for (j = 0; j < (size_t)expansions[i].count; ++j) {
                value += expansions[i].terms[j].coefficient *
                         free_size_solution[expansions[i].terms[j].index];
            }
            global_solution[i] = value;
        } else if (fixed[i]) {
            global_solution[i] = prescribed_value[i];
        }
    }
    result->free_dof_count = (ccx_int)free_count;
    result->displacements = (double *)calloc(node_dof_count > 0 ? node_dof_count : 1,
                                              sizeof(*result->displacements));
    result->rotations = (double *)calloc(node_dof_count > 0 ? node_dof_count : 1,
                                         sizeof(*result->rotations));
    result->reactions = (double *)calloc(node_dof_count > 0 ? node_dof_count : 1,
                                         sizeof(*result->reactions));
    result->reaction_moments =
        (double *)calloc(node_dof_count > 0 ? node_dof_count : 1,
                         sizeof(*result->reaction_moments));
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
    if (result->displacements == NULL || result->rotations == NULL ||
        result->reactions == NULL || result->reaction_moments == NULL ||
        result->nodal_stress == NULL || result->nodal_strain == NULL ||
        result->element_axial_stress == NULL ||
        result->element_axial_force == NULL ||
        result->element_ip_offset == NULL ||
        result->element_ip_count == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配静力结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        info = ccx_element_type_info(element->type);
        if (info->category == CCX_CATEGORY_TRUSS) {
            ip_count = 1;
        } else if (info->category == CCX_CATEGORY_BEAM) {
            ip_count = 1;
        } else if (info->category == CCX_CATEGORY_SOLID ||
                   info->category == CCX_CATEGORY_SHELL) {
            ip_count = info->integration_point_count;
        } else {
            ip_count = 0;
        }
        result->element_ip_offset[i] = (ccx_int)total_ip;
        result->element_ip_count[i] = ip_count;
        total_ip += (size_t)ip_count;
    }
    result->element_ip_offset[model->element_count] = (ccx_int)total_ip;
    {
        size_t alloc_ip = total_ip > 0 ? total_ip : 1;
        result->element_stress =
            (double *)calloc(alloc_ip * 6, sizeof(*result->element_stress));
        result->element_strain =
            (double *)calloc(alloc_ip * 6, sizeof(*result->element_strain));
    }
    if (result->element_stress == NULL || result->element_strain == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配单元积分点结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < global_dof_count; ++i) {
        reaction_global[i] = -external[i];
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            result->displacements[i * 3 + j] = global_solution[i * 6 + j];
            result->rotations[i * 3 + j] = global_solution[i * 6 + 3 + j];
        }
    }

    status = analysis_collect_linear_results(
        model, global_solution, temperature_change, temperature_total,
        reaction_global, free_internal, free_index, expansions, result, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            result->reactions[i * 3 + j] = reaction_global[i * 6 + j];
            result->reaction_moments[i * 3 + j] =
                reaction_global[i * 6 + 3 + j];
        }
    }
    result->max_free_residual = 0.0;
    result->is_nonlinear = 0;
    result->increment_count = 1;
    result->iteration_count = 0;
    result->final_load_factor = 1.0;
    for (i = 0; i < free_count; ++i) {
        double residual = free_internal[i] - rhs_mechanical[i];
        if (fabs(residual) > result->max_free_residual) {
            result->max_free_residual = fabs(residual);
        }
    }
    status = CCX_OK;

cleanup:
    free(local_load);
    free(stiffness);
    free(entries);
    free(reaction_global);
    free(free_internal);
    free(external);
    free(global_solution);
    free(free_size_solution);
    free(rhs);
    free(rhs_mechanical);
    free(prescribed_value);
    free(diagonal);
    if (expansions != NULL) {
        for (i = 0; i < global_dof_count; ++i) {
            free(expansions[i].terms);
        }
        free(expansions);
    }
    free(state);
    free(dep_equation);
    free(free_index);
    free(fixed);
    free(active);
    free(temperature_change);
    free(temperature_total);
    if (status != CCX_OK) {
        ccx_static_result_free(result);
    }
    return status;
}

/*
 * 把一个自由方程向量通过约束和多点约束消元展开为整体自由度向量。
 * free_vector：长度 free_count 的自由向量；free_index、expansions：
 * 自由度映射；global_dof_count：整体自由度数；global_vector：输出向量。
 */
static void expand_free_vector(const double *free_vector,
                               const ccx_int *free_index,
                               const CcxDofExpansion *expansions,
                               size_t global_dof_count,
                               double *global_vector)
{
    size_t i;
    size_t j;

    for (i = 0; i < global_dof_count; ++i) {
        if (free_index[i] != CCX_INDEX_NONE) {
            global_vector[i] = free_vector[free_index[i]];
        } else if (expansions[i].count > 0) {
            double value = 0.0;
            for (j = 0; j < (size_t)expansions[i].count; ++j) {
                value += expansions[i].terms[j].coefficient *
                         free_vector[expansions[i].terms[j].index];
            }
            global_vector[i] = value;
        } else {
            global_vector[i] = 0.0;
        }
    }
}

/*
 * 运行模态或线性屈曲特征值分析。
 * model：已解析模型，当前步载荷保存在 model 中；spec：分析请求；
 * result：调用前已初始化、调用后拥有新数组的结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 频率问题求解 (K+Kgeo_pre)phi=omega^2*M*phi；
 * 屈曲问题求解 (K+Kgeo_pre)phi=lambda*(-Kgeo_ref)*phi。
 */
int ccx_analyze_eigen(const CcxModel *model, const CcxAnalysisSpec *spec,
                      CcxEigenResult *result, CcxError *error)
{
    size_t node_dof_count;
    size_t global_dof_count;
    size_t free_count = 0;
    size_t i;
    size_t j;
    size_t entry_count_a = 0;
    size_t entry_capacity_a = 0;
    size_t entry_count_b = 0;
    size_t entry_capacity_b = 0;
    ccx_int *free_index = NULL;
    ccx_int *dep_equation = NULL;
    CcxDofExpansion *expansions = NULL;
    unsigned char *state = NULL;
    unsigned char *active = NULL;
    unsigned char *fixed = NULL;
    double *diagonal_a = NULL;
    double *diagonal_b = NULL;
    CcxSolverEntry *entries_a = NULL;
    CcxSolverEntry *entries_b = NULL;
    CcxStaticResult pre_result;
    CcxStaticResult ref_result;
    ccx_int raw_mode_count = 0;
    ccx_int requested_eigen_count;
    double *requested_values = NULL;
    double *requested_vectors = NULL;
    double *stiffness = NULL;
    double *mass = NULL;
    double *geometric = NULL;
    double *final_mode_shapes = NULL;
    double *final_values = NULL;
    double *final_omegas = NULL;
    double *final_frequencies = NULL;
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    CcxTrussGeometry truss_geometry;
    CcxSolidGeometry solid_geometry;
    CcxBeamGeometry beam_geometry;
    CcxShellGeometry shell_geometry;
    CcxMaterial eigen_material;
    int is_buckling;
    int status;
    int a;
    int b;
    size_t accepted = 0;
    double max_lambda = 0.0;

    ccx_eigen_result_init(result);
    ccx_static_result_init(&pre_result);
    ccx_static_result_init(&ref_result);
    is_buckling = spec->has_buckle;
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态或屈曲暂不支持材料非线性模型");
        return error->code;
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态或屈曲暂不支持接触或绑定模型");
        return error->code;
    }
    if (ccx_model_has_nonzero_constraint(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非零指定位移仅支持静力分析，模态或屈曲只支持固定零位移");
        return error->code;
    }
    if (model->amplitude_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态或屈曲暂不支持 *AMPLITUDE");
        return error->code;
    }
    if (!spec->has_frequency && !spec->has_buckle) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "缺少模态或屈曲分析请求");
        return error->code;
    }
    if (spec->has_frequency && spec->has_buckle) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "同一分析步不能同时定义模态和屈曲");
        return error->code;
    }
    if (spec->eigen_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "请求的特征值数量必须为正整数");
        return error->code;
    }
    if (spec->node_print_u || spec->node_print_rot ||
        spec->node_print_nt || spec->node_print_rf || spec->el_print_s ||
        spec->el_print_e || spec->el_print_peeq || spec->el_print_cent) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "阶段4尚未支持模态或屈曲步的 DAT 分量打印");
        return error->code;
    }
    if (spec->el_file_s || spec->el_file_e || spec->el_file_peeq ||
        spec->node_file_rf || spec->node_file_rot) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "阶段4只支持模态振型的节点位移 FRD 输出");
        return error->code;
    }
    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    node_dof_count = (size_t)model->node_count * 3;
    global_dof_count = (size_t)model->node_count * 6;
    status = ccx_analysis_build_active_mask(model, &active, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    fixed = (unsigned char *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*fixed));
    free_index = (ccx_int *)malloc(
        (global_dof_count > 0 ? global_dof_count : 1) * sizeof(*free_index));
    dep_equation = (ccx_int *)malloc(
        (global_dof_count > 0 ? global_dof_count : 1) * sizeof(*dep_equation));
    expansions = (CcxDofExpansion *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*expansions));
    state = (unsigned char *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*state));
    if (fixed == NULL || free_index == NULL || dep_equation == NULL ||
        expansions == NULL || state == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配特征值自由度映射失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        ccx_int node = model->constraints[i].node_index;
        for (a = 0; a < 6; ++a) {
            if ((model->constraints[i].dof_mask & (1U << (unsigned int)a)) != 0) {
                fixed[(size_t)node * 6 + (size_t)a] = 1;
            }
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        free_index[i] = CCX_INDEX_NONE;
        dep_equation[i] = -1;
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        ccx_int dependent;
        if (model->equations[i].term_count < 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束方程项数无效");
            status = error->code;
            goto cleanup;
        }
        dependent = model->equations[i].terms[0].node_index * 6 +
                    (model->equations[i].terms[0].dof - 1);
        if (dependent < 0 || (size_t)dependent >= global_dof_count ||
            !active[dependent]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度不活动或不存在");
            status = error->code;
            goto cleanup;
        }
        if (fixed[dependent]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度同时被 *BOUNDARY 固定");
            status = error->code;
            goto cleanup;
        }
        if (dep_equation[dependent] != -1) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "多点约束依赖自由度重复定义");
            status = error->code;
            goto cleanup;
        }
        for (a = 1; a < model->equations[i].term_count; ++a) {
            ccx_int other = model->equations[i].terms[a].node_index * 6 +
                            (model->equations[i].terms[a].dof - 1);
            if (other < 0 || (size_t)other >= global_dof_count ||
                !active[other]) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "多点约束引用了不活动的自由度");
                status = error->code;
                goto cleanup;
            }
        }
        dep_equation[dependent] = (ccx_int)i;
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (active[i] && !fixed[i] && dep_equation[i] == -1) {
            free_index[i] = (ccx_int)free_count++;
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (dep_equation[i] != -1) {
            status = resolve_dependent_dof(model, (ccx_int)i, dep_equation,
                                           free_index, active, fixed,
                                           expansions, state, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    if (free_count == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "模型没有自由自由度");
        status = error->code;
        goto cleanup;
    }
    requested_eigen_count = spec->eigen_count;
    if (requested_eigen_count > (ccx_int)free_count) {
        requested_eigen_count = (ccx_int)free_count;
    }
    if (spec->has_preload) {
        CcxModel preload_model = *model;
        CcxAnalysisSpec preload_spec = *spec;
        preload_model.loads = spec->preload_loads;
        preload_model.load_count = spec->preload_load_count;
        preload_model.dloads = spec->preload_dloads;
        preload_model.dload_count = spec->preload_dload_count;
        preload_spec.temperatures = spec->preload_temperatures;
        preload_spec.temperature_count = spec->preload_temperature_count;
        status = ccx_analyze_static(&preload_model, &preload_spec,
                                    &pre_result, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    if (is_buckling) {
        if (model->load_count == 0 && model->dload_count == 0) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "屈曲分析步缺少参考载荷");
            status = error->code;
            goto cleanup;
        }
        status = ccx_analyze_static(model, spec, &ref_result, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    } else if (model->load_count != 0 || model->dload_count != 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "频率分析步不接受新增 *CLOAD 或 *DLOAD");
        status = error->code;
        goto cleanup;
    }

    diagonal_a = (double *)calloc(free_count, sizeof(*diagonal_a));
    diagonal_b = (double *)calloc(free_count, sizeof(*diagonal_b));
    stiffness = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*stiffness));
    mass = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*mass));
    geometric = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*geometric));
    requested_values = (double *)calloc((size_t)requested_eigen_count,
                                        sizeof(*requested_values));
    requested_vectors = (double *)calloc(
        free_count * (size_t)requested_eigen_count, sizeof(*requested_vectors));
    if (diagonal_a == NULL || diagonal_b == NULL || stiffness == NULL ||
        mass == NULL || geometric == NULL || requested_values == NULL ||
        requested_vectors == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配特征值装配数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        const CcxSection *section = NULL;
        const CcxMaterial *material = NULL;
        size_t dof_size;
        int local_dof_count;
        int point_count;

        local_dof_count = element->node_count * info->dof_per_node;
        dof_size = (size_t)local_dof_count * (size_t)local_dof_count;
        element_global_dofs(element, global_dof);
        memset(stiffness, 0, dof_size * sizeof(*stiffness));
        memset(mass, 0, dof_size * sizeof(*mass));
        memset(geometric, 0, dof_size * sizeof(*geometric));
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            double coordinates[CCX_MAX_ELEMENT_NODES][3];
            element_coordinates(model, element, coordinates);
            status = ccx_connection_stiffness(
                element, (const double (*)[3])coordinates, stiffness, error);
        } else {
            section = &model->sections[element->section_index];
            material = &model->materials[section->material_index];
            if (info->category != CCX_CATEGORY_SOLID) {
                status = analysis_resolve_element_material(
                    model, element, material, NULL, &eigen_material, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                material = &eigen_material;
            }
            if (info->category == CCX_CATEGORY_TRUSS) {
                status = ccx_truss_geometry(
                    model->nodes[element->node_index[0]].xyz,
                    model->nodes[element->node_index[1]].xyz,
                    &truss_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_truss_stiffness(&truss_geometry, material,
                                                 section->area, stiffness,
                                                 error);
                }
            } else if (info->category == CCX_CATEGORY_BEAM) {
                status = build_beam_geometry(model, element, section,
                                             &beam_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_beam_stiffness(element->type, &beam_geometry,
                                                section, material, stiffness,
                                                error);
                }
            } else if (info->category == CCX_CATEGORY_SHELL) {
                status = build_shell_geometry(model, element, section,
                                              &shell_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_shell_stiffness(&shell_geometry, material,
                                                 stiffness, error);
                }
            } else {
                status = build_solid_geometry(model, element, section,
                                              &solid_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_solid_stiffness(&solid_geometry, material,
                                                 stiffness, error);
                }
            }
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = assemble_element_stiffness(
            stiffness, local_dof_count, global_dof, free_index, expansions,
            &entries_a, &entry_count_a, &entry_capacity_a, diagonal_a, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (!is_buckling) {
            if (info->category == CCX_CATEGORY_TRUSS) {
                status = ccx_truss_mass(&truss_geometry, material,
                                        section->area, mass, error);
            } else if (info->category == CCX_CATEGORY_BEAM) {
                status = ccx_beam_mass(element->type, &beam_geometry, section,
                                       material, mass, error);
            } else if (info->category == CCX_CATEGORY_SHELL) {
                status = ccx_shell_mass(&shell_geometry, material, mass,
                                        error);
            } else if (info->category == CCX_CATEGORY_SOLID) {
                status = ccx_solid_mass(&solid_geometry, material, mass,
                                        error);
            } else {
                status = CCX_OK;
            }
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = assemble_element_stiffness(
                mass, local_dof_count, global_dof, free_index, expansions,
                &entries_b, &entry_count_b, &entry_capacity_b, diagonal_b,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (info->category != CCX_CATEGORY_SPRING &&
            info->category != CCX_CATEGORY_DASHPOT) {
            if (spec->has_preload) {
                memset(geometric, 0, dof_size * sizeof(*geometric));
                if (info->category == CCX_CATEGORY_TRUSS) {
                    status = ccx_truss_geometric_stiffness(
                        &truss_geometry, pre_result.element_axial_force[i],
                        geometric, error);
                } else if (info->category == CCX_CATEGORY_BEAM) {
                    size_t ip = (size_t)pre_result.element_ip_offset[i];
                    status = ccx_beam_geometric_stiffness(
                        element->type, &beam_geometry, section, material,
                        &pre_result.element_stress[ip * 6], geometric, error);
                } else if (info->category == CCX_CATEGORY_SHELL) {
                    size_t ip = (size_t)pre_result.element_ip_offset[i];
                    point_count = pre_result.element_ip_count[i];
                    status = ccx_shell_geometric_stiffness(
                        &shell_geometry, material,
                        &pre_result.element_stress[ip * 6], point_count,
                        geometric, error);
                } else {
                    size_t ip = (size_t)pre_result.element_ip_offset[i];
                    point_count = pre_result.element_ip_count[i];
                    status = ccx_solid_geometric_stiffness(
                        &solid_geometry, &pre_result.element_stress[ip * 6],
                        point_count, geometric, error);
                }
                if (status != CCX_OK) {
                    goto cleanup;
                }
                status = assemble_element_stiffness(
                    geometric, local_dof_count, global_dof, free_index,
                    expansions, &entries_a, &entry_count_a,
                    &entry_capacity_a, diagonal_a, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
            if (is_buckling) {
                memset(geometric, 0, dof_size * sizeof(*geometric));
                if (info->category == CCX_CATEGORY_TRUSS) {
                    status = ccx_truss_geometric_stiffness(
                        &truss_geometry, ref_result.element_axial_force[i],
                        geometric, error);
                } else if (info->category == CCX_CATEGORY_BEAM) {
                    size_t ip = (size_t)ref_result.element_ip_offset[i];
                    status = ccx_beam_geometric_stiffness(
                        element->type, &beam_geometry, section, material,
                        &ref_result.element_stress[ip * 6], geometric, error);
                } else if (info->category == CCX_CATEGORY_SHELL) {
                    size_t ip = (size_t)ref_result.element_ip_offset[i];
                    point_count = ref_result.element_ip_count[i];
                    status = ccx_shell_geometric_stiffness(
                        &shell_geometry, material,
                        &ref_result.element_stress[ip * 6], point_count,
                        geometric, error);
                } else {
                    size_t ip = (size_t)ref_result.element_ip_offset[i];
                    point_count = ref_result.element_ip_count[i];
                    status = ccx_solid_geometric_stiffness(
                        &solid_geometry, &ref_result.element_stress[ip * 6],
                        point_count, geometric, error);
                }
                if (status != CCX_OK) {
                    goto cleanup;
                }
                for (a = 0; a < local_dof_count; ++a) {
                    for (b = 0; b < local_dof_count; ++b) {
                        geometric[(size_t)a * (size_t)local_dof_count +
                                  (size_t)b] =
                            -geometric[(size_t)a * (size_t)local_dof_count +
                                       (size_t)b];
                    }
                }
                status = assemble_element_stiffness(
                    geometric, local_dof_count, global_dof, free_index,
                    expansions, &entries_b, &entry_count_b,
                    &entry_capacity_b, diagonal_b, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        }
    }
    if (entry_count_a == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "特征值问题刚度矩阵为空");
        status = error->code;
        goto cleanup;
    }
    if (entry_count_b == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      is_buckling ? "参考载荷未产生几何刚度矩阵"
                                  : "模型质量矩阵为空");
        status = error->code;
        goto cleanup;
    }
    if (!is_buckling) {
        double max_mass = 0.0;
        for (i = 0; i < free_count; ++i) {
            if (fabs(diagonal_b[i]) > max_mass) {
                max_mass = fabs(diagonal_b[i]);
            }
        }
        for (i = 0; i < free_count; ++i) {
            if (fabs(diagonal_b[i]) <= max_mass * 1.0e-14) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "模态分析中存在无质量自由度");
                status = error->code;
                goto cleanup;
            }
        }
    }
    status = ccx_solver_arpack_generalized(
        (ccx_int)free_count, entries_a, entry_count_a, entries_b,
        entry_count_b, requested_eigen_count,
        is_buckling ? spec->buckle_tolerance : 1.0e-10, requested_values,
        requested_vectors, &raw_mode_count, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (i = 0; i < (size_t)raw_mode_count; ++i) {
        if (isfinite(requested_values[i]) && requested_values[i] > max_lambda) {
            max_lambda = requested_values[i];
        }
    }
    {
        typedef struct CcxEigenCandidate {
            double value;
            double frequency;
            ccx_int raw_index;
        } CcxEigenCandidate;
        CcxEigenCandidate *candidates;

        candidates = (CcxEigenCandidate *)calloc(
            (size_t)raw_mode_count, sizeof(*candidates));
        if (candidates == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配特征值候选数组失败");
            status = error->code;
            goto cleanup;
        }
        for (i = 0; i < (size_t)raw_mode_count; ++i) {
            double lambda = requested_values[i];
            double omega;
            double frequency;
            if (!isfinite(lambda)) {
                continue;
            }
            if (lambda < 0.0 &&
                fabs(lambda) <= 1.0e-10 * fmax(max_lambda, 1.0)) {
                lambda = 0.0;
            }
            if (is_buckling) {
                if (!(lambda > 0.0)) {
                    continue;
                }
                omega = 0.0;
                frequency = 0.0;
            } else {
                if (lambda < 0.0) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "模态分析得到负特征值");
                    free(candidates);
                    status = error->code;
                    goto cleanup;
                }
                omega = sqrt(lambda);
                frequency = omega / (2.0 * 3.14159265358979323846);
                if (frequency + 1.0e-12 < spec->frequency_lower ||
                    (spec->frequency_upper > 0.0 &&
                     frequency - 1.0e-12 > spec->frequency_upper)) {
                    continue;
                }
            }
            candidates[accepted].value = lambda;
            candidates[accepted].frequency = frequency;
            candidates[accepted].raw_index = (ccx_int)i;
            ++accepted;
        }
        if (accepted == 0) {
            free(candidates);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          is_buckling ? "没有正的屈曲因子"
                                      : "指定频率范围内没有特征模态");
            status = error->code;
            goto cleanup;
        }
        for (i = 1; i < accepted; ++i) {
            CcxEigenCandidate key = candidates[i];
            j = i;
            while (j > 0 && candidates[j - 1].value > key.value) {
                candidates[j] = candidates[j - 1];
                --j;
            }
            candidates[j] = key;
        }
        final_values = (double *)calloc(accepted, sizeof(*final_values));
        final_omegas = (double *)calloc(accepted, sizeof(*final_omegas));
        final_frequencies = (double *)calloc(accepted, sizeof(*final_frequencies));
        final_mode_shapes = (double *)calloc(
            accepted * global_dof_count, sizeof(*final_mode_shapes));
        if (final_values == NULL || final_omegas == NULL ||
            final_frequencies == NULL || final_mode_shapes == NULL) {
            free(candidates);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配模态或屈曲结果数组失败");
            status = error->code;
            goto cleanup;
        }
        for (i = 0; i < accepted; ++i) {
            const double *free_vector =
                &requested_vectors[(size_t)candidates[i].raw_index *
                                   free_count];
            final_values[i] = candidates[i].value;
            if (!is_buckling) {
                final_omegas[i] = sqrt(candidates[i].value);
                final_frequencies[i] = candidates[i].frequency;
            }
            expand_free_vector(free_vector, free_index, expansions,
                               global_dof_count,
                               &final_mode_shapes[i * global_dof_count]);
        }
        free(candidates);
    }
    result->is_buckling = is_buckling;
    result->mode_count = (ccx_int)accepted;
    result->free_dof_count = (ccx_int)free_count;
    result->eigenvalues = final_values;
    result->omegas = final_omegas;
    result->frequencies = final_frequencies;
    result->mode_shapes = final_mode_shapes;
    final_values = NULL;
    final_omegas = NULL;
    final_frequencies = NULL;
    final_mode_shapes = NULL;
    status = CCX_OK;
    (void)node_dof_count;
    (void)requested_values;

cleanup:
    free(final_values);
    free(final_omegas);
    free(final_frequencies);
    free(final_mode_shapes);
    free(requested_vectors);
    free(requested_values);
    free(geometric);
    free(mass);
    free(stiffness);
    free(entries_b);
    free(entries_a);
    free(diagonal_b);
    free(diagonal_a);
    ccx_static_result_free(&ref_result);
    ccx_static_result_free(&pre_result);
    if (expansions != NULL) {
        for (i = 0; i < global_dof_count; ++i) {
            free(expansions[i].terms);
        }
        free(expansions);
    }
    free(state);
    free(dep_equation);
    free(free_index);
    free(fixed);
    free(active);
    if (status != CCX_OK) {
        ccx_eigen_result_free(result);
    }
    return status;
}
