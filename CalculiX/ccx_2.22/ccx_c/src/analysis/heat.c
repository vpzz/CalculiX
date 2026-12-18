/*
 * 稳态热传导分析：heat 源文件。
 * 实现三维实体常值各向同性导热刚度装配、*BOUNDARY 自由度 11 固定温度、
 * *DFLUX、*CFLUX、*FILM 热载荷与对流边界、SPOOLES 求解、节点热生成 RFL 与
 * 积分点热流 HFL 结果收集。
 */

#include "analysis_internal.h"
#include "../elements/solid_face.h"

/*
 * 初始化稳态热传导结果结构并清零。
 * result：待初始化的结果结构。
 */
void ccx_heat_result_init(CcxHeatResult *result)
{
    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
}

/*
 * 释放稳态热传导结果拥有的动态数组并清零。
 * result：待释放的结果结构，允许为 NULL。
 */
void ccx_heat_result_free(CcxHeatResult *result)
{
    if (result == NULL) {
        return;
    }
    free(result->temperatures);
    free(result->heat_generation);
    free(result->element_fluxes);
    free(result->element_ip_offset);
    free(result->element_ip_count);
    ccx_heat_result_init(result);
}

/*
 * 向动态记录数组追加一条记录，必要时扩展容量。
 * data：数组地址；capacity：容量地址；count：记录数量地址；element_size：
 * 单条记录字节数；what：错误说明类别；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int heat_reserve_records(void **data, size_t *capacity, size_t needed,
                                size_t element_size, const char *what,
                                CcxError *error)
{
    size_t new_capacity;
    void *new_data;

    if (needed <= *capacity) {
        return CCX_OK;
    }
    new_capacity = (*capacity == 0) ? 8 : *capacity * 2;
    while (new_capacity < needed) {
        if (new_capacity > SIZE_MAX / 2) {
            new_capacity = needed;
            break;
        }
        new_capacity *= 2;
    }
    if (new_capacity > SIZE_MAX / element_size) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "%s数量过多", what);
        return error->code;
    }
    new_data = realloc(*data, new_capacity * element_size);
    if (new_data == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配%s失败", what);
        return error->code;
    }
    *data = new_data;
    *capacity = new_capacity;
    return CCX_OK;
}

/*
 * 设置热分析步内节点温度边界；同一节点重复定义时覆盖先前值。
 * spec：分析请求；node_index：节点数组索引；value：指定温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_set_thermal_boundary(CcxAnalysisSpec *spec,
                                           ccx_int node_index, double value,
                                           CcxError *error)
{
    ccx_int i;
    int status;

    if (spec == NULL || node_index < 0 || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热温度边界记录无效");
        return error->code;
    }
    for (i = 0; i < spec->thermal_boundary_count; ++i) {
        if (spec->thermal_boundaries[i].node_index == node_index) {
            spec->thermal_boundaries[i].value = value;
            return CCX_OK;
        }
    }
    status = heat_reserve_records(
        (void **)&spec->thermal_boundaries, &spec->thermal_boundary_capacity,
        (size_t)spec->thermal_boundary_count + 1,
        sizeof(*spec->thermal_boundaries), "热温度边界记录", error);
    if (status != CCX_OK) {
        return status;
    }
    spec->thermal_boundaries[spec->thermal_boundary_count].node_index =
        node_index;
    spec->thermal_boundaries[spec->thermal_boundary_count].value = value;
    ++spec->thermal_boundary_count;
    return CCX_OK;
}

/*
 * 清空热温度边界记录并保留已分配容量。
 * spec：分析请求，允许为 NULL。
 */
void ccx_analysis_spec_clear_thermal_boundaries(CcxAnalysisSpec *spec)
{
    if (spec != NULL) {
        spec->thermal_boundary_count = 0;
    }
}

/*
 * 向热分析请求追加一个单元面分布热流记录。
 * spec：分析请求；element_index：单元数组索引；face：面编号；value：热流值；
 * error：错误对象。返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
int ccx_analysis_spec_add_thermal_dflux(CcxAnalysisSpec *spec,
                                        ccx_int element_index, int face,
                                        double value, CcxError *error)
{
    int status;

    if (spec == NULL || element_index < 0 || face < 1 || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热分布热流记录无效");
        return error->code;
    }
    status = heat_reserve_records(
        (void **)&spec->thermal_dfluxes, &spec->thermal_dflux_capacity,
        (size_t)spec->thermal_dflux_count + 1, sizeof(*spec->thermal_dfluxes),
        "热分布热流记录", error);
    if (status != CCX_OK) {
        return status;
    }
    spec->thermal_dfluxes[spec->thermal_dflux_count].element_index =
        element_index;
    spec->thermal_dfluxes[spec->thermal_dflux_count].face = face;
    spec->thermal_dfluxes[spec->thermal_dflux_count].value = value;
    ++spec->thermal_dflux_count;
    return CCX_OK;
}

/*
 * 向热分析请求累加一个节点的集中热流；多行相同节点叠加数值。
 * spec：分析请求；node_index：节点数组索引；value：热流值；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_add_thermal_cflux(CcxAnalysisSpec *spec,
                                        ccx_int node_index, double value,
                                        CcxError *error)
{
    ccx_int i;
    int status;

    if (spec == NULL || node_index < 0 || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热集中热流记录无效");
        return error->code;
    }
    for (i = 0; i < spec->thermal_cflux_count; ++i) {
        if (spec->thermal_cfluxes[i].node_index == node_index) {
            spec->thermal_cfluxes[i].value += value;
            if (!isfinite(spec->thermal_cfluxes[i].value)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "热集中热流累加结果不是有限数");
                return error->code;
            }
            return CCX_OK;
        }
    }
    status = heat_reserve_records(
        (void **)&spec->thermal_cfluxes, &spec->thermal_cflux_capacity,
        (size_t)spec->thermal_cflux_count + 1, sizeof(*spec->thermal_cfluxes),
        "热集中热流记录", error);
    if (status != CCX_OK) {
        return status;
    }
    spec->thermal_cfluxes[spec->thermal_cflux_count].node_index = node_index;
    spec->thermal_cfluxes[spec->thermal_cflux_count].value = value;
    ++spec->thermal_cflux_count;
    return CCX_OK;
}

/*
 * 向热分析请求追加一个单元面 *FILM 对流边界记录。
 * spec：分析请求；element_index：单元数组索引；face：面编号；
 * sink_temperature：环境温度；coefficient：膜系数；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_add_thermal_film(CcxAnalysisSpec *spec,
                                       ccx_int element_index, int face,
                                       double sink_temperature,
                                       double coefficient, CcxError *error)
{
    int status;

    if (spec == NULL || element_index < 0 || face < 1 ||
        !isfinite(sink_temperature) || !isfinite(coefficient) ||
        coefficient < 0.0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热对流边界记录无效");
        return error->code;
    }
    status = heat_reserve_records(
        (void **)&spec->thermal_films, &spec->thermal_film_capacity,
        (size_t)spec->thermal_film_count + 1, sizeof(*spec->thermal_films),
        "热对流边界记录", error);
    if (status != CCX_OK) {
        return status;
    }
    spec->thermal_films[spec->thermal_film_count].element_index =
        element_index;
    spec->thermal_films[spec->thermal_film_count].face = face;
    spec->thermal_films[spec->thermal_film_count].sink_temperature =
        sink_temperature;
    spec->thermal_films[spec->thermal_film_count].coefficient = coefficient;
    ++spec->thermal_film_count;
    return CCX_OK;
}

/*
 * 释放热分析请求的动态记录数组并清零热输出标志。
 * spec：分析请求，允许为 NULL。
 */
void ccx_analysis_spec_clear_thermal(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    free(spec->thermal_boundaries);
    free(spec->thermal_dfluxes);
    free(spec->thermal_cfluxes);
    free(spec->thermal_films);
    spec->thermal_boundaries = NULL;
    spec->thermal_boundary_count = 0;
    spec->thermal_boundary_capacity = 0;
    spec->thermal_dfluxes = NULL;
    spec->thermal_dflux_count = 0;
    spec->thermal_dflux_capacity = 0;
    spec->thermal_cfluxes = NULL;
    spec->thermal_cflux_count = 0;
    spec->thermal_cflux_capacity = 0;
    spec->thermal_films = NULL;
    spec->thermal_film_count = 0;
    spec->thermal_film_capacity = 0;
    spec->node_print_rfl = 0;
    spec->el_print_hfl = 0;
}

/*
 * 向稀疏矩阵条目数组追加一项，必要时扩展容量。
 * entries：条目数组地址；count：条目数量地址；capacity：容量地址；
 * row、col：方程行列索引；value：条目值；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int heat_append_entry(CcxSolverEntry **entries, size_t *count,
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
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "热分析稀疏条目过多");
            return error->code;
        }
        new_entries = (CcxSolverEntry *)realloc(
            *entries, new_capacity * sizeof(**entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配热分析稀疏条目失败");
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
 * 计算三维实体面在给定面自然坐标处的形状函数、切向量和面测度权重。
 * model：模型；element：单元；face：面编号；points：面积分点数组；point：
 * 积分点索引；shape：输出面形函数（至少 8 项）；weight：输出面测度权重。
 * 返回值：成功返回 CCX_OK，面节点数无效或测度非正返回相应错误码。
 */
static int heat_face_point_data(const CcxModel *model,
                                const CcxElement *element, int face,
                                const CcxSolidFacePoint *points, int point,
                                double shape[8], double *weight,
                                CcxError *error)
{
    ccx_int face_nodes[CCX_MAX_ELEMENT_NODES];
    int face_count = 0;
    double dshape_r[8];
    double dshape_s[8];
    double tangent_r[3] = {0.0, 0.0, 0.0};
    double tangent_s[3] = {0.0, 0.0, 0.0};
    double cross[3];
    double jacobian;
    int status;
    int i;

    status = ccx_model_element_face_nodes(model, element, face, face_nodes,
                                          &face_count, error);
    if (status != CCX_OK) {
        return status;
    }
    if (face_count != 3 && face_count != 4 && face_count != 6 &&
        face_count != 8) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "热面载荷仅支持 3、4、6、8 节点面：%" PRId64,
                      element->id);
        return error->code;
    }
    if (!ccx_solid_face_shape(face_count, points[point].r,
                              points[point].s, shape, dshape_r,
                              dshape_s)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热面形函数计算失败");
        return error->code;
    }
    for (i = 0; i < face_count; ++i) {
        const CcxNode *node = &model->nodes[face_nodes[i]];
        int d;

        for (d = 0; d < 3; ++d) {
            tangent_r[d] += dshape_r[i] * node->xyz[d];
            tangent_s[d] += dshape_s[i] * node->xyz[d];
        }
    }
    cross[0] = tangent_r[1] * tangent_s[2] - tangent_r[2] * tangent_s[1];
    cross[1] = tangent_r[2] * tangent_s[0] - tangent_r[0] * tangent_s[2];
    cross[2] = tangent_r[0] * tangent_s[1] - tangent_r[1] * tangent_s[0];
    jacobian = sqrt(cross[0] * cross[0] + cross[1] * cross[1] +
                    cross[2] * cross[2]);
    if (!(jacobian > 0.0) || !isfinite(jacobian)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "热面载荷积分点面测度必须为正有限数：%" PRId64,
                      element->id);
        return error->code;
    }
    *weight = points[point].weight * jacobian;
    return CCX_OK;
}

/*
 * 把一个单元面上的面载荷积分到节点载荷向量。
 * model：模型；element：单元；face：面编号；value：面热流值；load：长度
 * node_count 的节点载荷数组。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int heat_add_face_load(const CcxModel *model, const CcxElement *element,
                              int face, double value, double *load,
                              CcxError *error)
{
    const CcxSolidFacePoint *points = NULL;
    int point_count = 0;
    ccx_int face_nodes[CCX_MAX_ELEMENT_NODES];
    int face_count = 0;
    double shape[8];
    double weight;
    int status;
    int point;
    int i;

    status = ccx_model_element_face_nodes(model, element, face, face_nodes,
                                          &face_count, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_solid_face_rule(element->type, face_count, &points,
                                 &point_count, "热面载荷", error);
    if (status != CCX_OK) {
        return status;
    }
    for (point = 0; point < point_count; ++point) {
        status = heat_face_point_data(model, element, face, points, point,
                                      shape, &weight, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < face_count; ++i) {
            load[face_nodes[i]] += value * shape[i] * weight;
        }
    }
    return CCX_OK;
}

/*
 * 把一个单元面 *FILM 对流边界贡献装配到导热方程。
 * model：模型；element：单元；face：面编号；sink：环境温度；coefficient：
 * 膜系数；fixed、temperature、free_index：节点固定掩码、固定温度与自由方程
 * 映射；load：节点外载数组；rhs：自由方程右端；entries、entry_count、
 * entry_capacity、diagonal：稀疏矩阵与对角记录；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int heat_add_film(const CcxModel *model, const CcxElement *element,
                         int face, double sink, double coefficient,
                         const unsigned char *fixed, const double *temperature,
                         const ccx_int *free_index, double *load, double *rhs,
                         CcxSolverEntry **entries, size_t *entry_count,
                         size_t *entry_capacity, double *diagonal,
                         CcxError *error)
{
    const CcxSolidFacePoint *points = NULL;
    int point_count = 0;
    ccx_int face_nodes[CCX_MAX_ELEMENT_NODES];
    int face_count = 0;
    double shape[8];
    double weight;
    int status;
    int point;
    int i;
    int j;

    status = ccx_model_element_face_nodes(model, element, face, face_nodes,
                                          &face_count, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_solid_face_rule(element->type, face_count, &points,
                                 &point_count, "热对流边界", error);
    if (status != CCX_OK) {
        return status;
    }
    for (point = 0; point < point_count; ++point) {
        status = heat_face_point_data(model, element, face, points, point,
                                      shape, &weight, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < face_count; ++i) {
            ccx_int node_i = face_nodes[i];

            if (coefficient != 0.0) {
                load[node_i] +=
                    coefficient * sink * shape[i] * weight;
            }
            if (coefficient == 0.0 || fixed[node_i]) {
                continue;
            }
            for (j = 0; j < face_count; ++j) {
                ccx_int node_j = face_nodes[j];
                double value = coefficient * shape[i] * shape[j] * weight;
                ccx_int row = free_index[node_i];

                if (value == 0.0) {
                    continue;
                }
                if (!fixed[node_j]) {
                    status = heat_append_entry(
                        entries, entry_count, entry_capacity, row,
                        free_index[node_j], value, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                    if (node_i == node_j) {
                        diagonal[row] += value;
                    }
                } else {
                    rhs[row] -= value * temperature[node_j];
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 判断单元类型是否为稳态热传导支持的三维实体。
 * type：单元类型。返回值：支持返回 1，否则返回 0。
 */
static int heat_type_supported(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_C3D4:
    case CCX_ELEMENT_C3D6:
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8R:
    case CCX_ELEMENT_C3D10:
    case CCX_ELEMENT_C3D15:
    case CCX_ELEMENT_C3D20:
    case CCX_ELEMENT_C3D20R:
        return 1;
    default:
        return 0;
    }
}

/*
 * 校验稳态热传导分析的模型、载荷、材料和输出约束。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：满足本阶段范围返回 CCX_OK，否则返回相应错误码并写入明确说明。
 */
int ccx_analysis_validate_heat(const CcxModel *model,
                               const CcxAnalysisSpec *spec,
                               CcxError *error)
{
    ccx_int i;

    if (spec == NULL || !spec->has_heat) {
        return CCX_OK;
    }
    if (!spec->heat_steady_state) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "瞬态热传导尚未支持，仅支持 *HEAT TRANSFER,STEADY STATE");
        return error->code;
    }
    if (spec->step_count != 1 || spec->has_static || spec->has_dynamic ||
        spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state ||
        spec->has_visco || spec->nlgeom || spec->perturbation ||
        spec->has_preload || spec->static_two_step) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态热传导仅支持单分析步，不能与静力、动力、模态、"
                      "屈曲、稳态频响、*VISCO、NLGEOM、预载或扰动组合");
        return error->code;
    }
    if (model == NULL || model->node_count <= 0 ||
        model->element_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "稳态热传导模型缺少节点或单元");
        return error->code;
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0 ||
        model->pretension.defined || model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        ccx_model_has_transforms(model) || model->equation_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态热传导不支持接触、绑定、预紧、刚性体、耦合、"
                      "*TRANSFORM 或 *EQUATION 组合");
        return error->code;
    }
    if (model->amplitude_count > 0 || spec->temperature_count > 0 ||
        model->load_count > 0 || model->dload_count > 0 ||
        model->constraint_count > 0 ||
        model->initial_plastic_strain_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态热传导不支持振幅、*TEMPERATURE、机械 *CLOAD/"
                      "*DLOAD、机械位移约束或初始塑性应变");
        return error->code;
    }
    if (spec->node_file_u || spec->node_file_rot || spec->node_file_nt ||
        spec->node_file_rf || spec->node_file_pu || spec->node_file_v ||
        spec->el_file_s || spec->el_file_section_forces ||
        spec->el_file_e || spec->el_file_the || spec->el_file_me ||
        spec->el_file_phs || spec->el_file_peeq || spec->el_file_sdv ||
        spec->el_file_ener || spec->el_file_noe) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态热传导尚未支持 *NODE FILE/*EL FILE 热结果输出");
        return error->code;
    }
    if (spec->node_print_u || spec->node_print_rot ||
        spec->node_print_rf || spec->node_print_v ||
        spec->node_print_totals != 0 || spec->node_print_global != 0 ||
        spec->el_print_s || spec->el_print_e || spec->el_print_me ||
        spec->el_print_peeq || spec->el_print_cent ||
        spec->el_print_coord || spec->el_print_ener ||
        spec->el_print_else || spec->el_print_elke ||
        spec->el_print_evol || spec->el_print_totals != 0 ||
        spec->el_print_global != 0 || spec->contact_print_cdis ||
        spec->contact_print_cstr || spec->contact_print_cels ||
        spec->contact_print_cnum || spec->contact_print_cf ||
        spec->contact_print_cfn || spec->contact_print_cfs ||
        spec->contact_file_cdisp || spec->contact_file_cstress ||
        spec->contact_file_cels ||
        spec->section_print_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态热传导仅支持 *NODE PRINT 的 NT/RFL 与 *EL PRINT "
                      "的 HFL 输出，不支持机械输出或二者混用");
        return error->code;
    }
    if (spec->thermal_boundary_count <= 0 ||
        spec->thermal_boundaries == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "稳态热传导缺少温度边界约束（*BOUNDARY 自由度 11）");
        return error->code;
    }
    for (i = 0; i < spec->thermal_boundary_count; ++i) {
        const CcxThermalBoundary *boundary = &spec->thermal_boundaries[i];

        if (boundary->node_index < 0 ||
            boundary->node_index >= model->node_count ||
            !isfinite(boundary->value)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热温度边界引用了无效节点或温度值");
            return error->code;
        }
    }
    for (i = 0; i < (ccx_int)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (!material->conductivity_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "稳态热传导材料缺少 *CONDUCTIVITY：%s",
                          material->name);
            return error->code;
        }
        if (!(material->conductivity > 0.0) ||
            !isfinite(material->conductivity)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "材料导热系数必须为正有限数：%s", material->name);
            return error->code;
        }
        if (material->plastic_defined || material->creep_defined ||
            material->hyperelastic_defined || material->hyperfoam_defined ||
            material->mohr_coulomb_defined ||
            material->johnson_cook_defined ||
            material->cyclic_point_count > 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "稳态热传导不支持材料非线性材料：%s",
                          material->name);
            return error->code;
        }
        if (material->elastic_temperature_dependent ||
            material->expansion_temperature_dependent ||
            material->density_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "稳态热传导不支持温度相关材料属性：%s",
                          material->name);
            return error->code;
        }
    }
    for (i = 0; i < model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);

        if (element->type == CCX_ELEMENT_C3D8I) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "稳态热传导尚未支持 C3D8I 不协调模式单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (element->removed || info == NULL ||
            info->category != CCX_CATEGORY_SOLID || info->dimension != 3 ||
            !heat_type_supported(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "稳态热传导仅支持三维实体单元 "
                          "C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R："
                          "%" PRId64, element->id);
            return error->code;
        }
        if (element->section_index < 0 ||
            element->section_index >= model->section_count) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热分析单元缺少截面：%" PRId64, element->id);
            return error->code;
        }
        if (model->sections[element->section_index].material_index < 0 ||
            model->sections[element->section_index].material_index >=
                model->material_count) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热分析单元截面材料无效：%" PRId64, element->id);
            return error->code;
        }
    }
    for (i = 0; i < spec->thermal_dflux_count; ++i) {
        const CcxThermalDflux *record = &spec->thermal_dfluxes[i];
        const CcxElementTypeInfo *info;

        if (record->element_index < 0 ||
            record->element_index >= model->element_count ||
            !isfinite(record->value)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热分布热流记录引用无效单元或数值");
            return error->code;
        }
        info = ccx_element_type_info(
            model->elements[record->element_index].type);
        if (info == NULL || record->face < 1 ||
            record->face > info->face_count) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热分布热流记录面编号无效");
            return error->code;
        }
    }
    for (i = 0; i < spec->thermal_film_count; ++i) {
        const CcxThermalFilm *record = &spec->thermal_films[i];
        const CcxElementTypeInfo *info;

        if (record->element_index < 0 ||
            record->element_index >= model->element_count ||
            !isfinite(record->sink_temperature) ||
            !isfinite(record->coefficient) || record->coefficient < 0.0) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热对流边界记录引用无效单元或数值");
            return error->code;
        }
        info = ccx_element_type_info(
            model->elements[record->element_index].type);
        if (info == NULL || record->face < 1 ||
            record->face > info->face_count) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热对流边界记录面编号无效");
            return error->code;
        }
    }
    for (i = 0; i < spec->thermal_cflux_count; ++i) {
        const CcxThermalCflux *record = &spec->thermal_cfluxes[i];

        if (record->node_index < 0 ||
            record->node_index >= model->node_count ||
            !isfinite(record->value)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热集中热流记录引用无效节点或数值");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 求解单分析步三维实体稳态线性热传导。
 * model：模型；spec：分析请求；result：调用前已初始化的结果结构；error：
 * 错误对象。
 * 返回值：成功返回 CCX_OK 并填充节点温度、节点热生成和积分点热流；失败
 * 释放已分配结果并返回相应错误码。
 */
int ccx_analyze_heat(const CcxModel *model, const CcxAnalysisSpec *spec,
                     CcxHeatResult *result, CcxError *error)
{
    size_t node_count;
    size_t element_count;
    size_t free_count = 0;
    size_t entry_count = 0;
    size_t entry_capacity = 0;
    size_t total_ip = 0;
    ccx_int *free_index = NULL;
    unsigned char *fixed = NULL;
    double *temperature = NULL;
    double *load = NULL;
    double *rhs = NULL;
    double *free_solution = NULL;
    double *diagonal = NULL;
    CcxSolverEntry *entries = NULL;
    CcxSolidGeometry geometry;
    CcxSolverInfo solver_info;
    int status;
    size_t i;

    if (result == NULL || model == NULL || spec == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热分析输入为空");
        return error->code;
    }
    ccx_heat_result_init(result);
    status = ccx_analysis_validate_heat(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    node_count = (size_t)model->node_count;
    element_count = (size_t)model->element_count;
    free_index = (ccx_int *)malloc(node_count * sizeof(*free_index));
    fixed = (unsigned char *)calloc(node_count, sizeof(*fixed));
    temperature = (double *)calloc(node_count, sizeof(*temperature));
    load = (double *)calloc(node_count, sizeof(*load));
    diagonal = (double *)calloc(node_count, sizeof(*diagonal));
    if (free_index == NULL || fixed == NULL || temperature == NULL ||
        load == NULL || diagonal == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配热分析节点数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < node_count; ++i) {
        free_index[i] = CCX_INDEX_NONE;
    }
    for (i = 0; i < (size_t)spec->thermal_boundary_count; ++i) {
        const CcxThermalBoundary *boundary = &spec->thermal_boundaries[i];

        fixed[boundary->node_index] = 1;
        temperature[boundary->node_index] = boundary->value;
    }
    for (i = 0; i < node_count; ++i) {
        if (!fixed[i]) {
            free_index[i] = (ccx_int)free_count++;
        }
    }
    rhs = (double *)calloc(free_count > 0 ? free_count : 1, sizeof(*rhs));
    free_solution =
        (double *)calloc(free_count > 0 ? free_count : 1,
                         sizeof(*free_solution));
    if (rhs == NULL || free_solution == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配热分析方程向量失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxSection *section = &model->sections[element->section_index];
        const CcxMaterial *material =
            &model->materials[section->material_index];
        const CcxQuadratureRule *rule =
            ccx_solid_quadrature(element->type);
        double conductivity = material->conductivity;
        int point;

        status = build_solid_geometry(model, element, section, &geometry,
                                      error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (rule == NULL || rule->point_count <= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "热分析单元缺少积分规则：%" PRId64, element->id);
            status = error->code;
            goto cleanup;
        }
        for (point = 0; point < rule->point_count; ++point) {
            CcxSolidShape shape;
            double weight;
            int node_a;
            int node_b;

            status = ccx_solid_shape_evaluate(
                &geometry, &rule->points[point], &shape, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            weight = rule->points[point].weight * shape.jacobian_det;
            for (node_a = 0; node_a < element->node_count; ++node_a) {
                ccx_int global_a = element->node_index[node_a];

                if (fixed[global_a]) {
                    continue;
                }
                for (node_b = 0; node_b < element->node_count; ++node_b) {
                    ccx_int global_b = element->node_index[node_b];
                    double dot = 0.0;
                    double value;
                    int d;

                    for (d = 0; d < 3; ++d) {
                        dot += shape.derivative_global[node_a][d] *
                               shape.derivative_global[node_b][d];
                    }
                    value = conductivity * weight * dot;
                    if (value == 0.0) {
                        continue;
                    }
                    if (!fixed[global_b]) {
                        status = heat_append_entry(
                            &entries, &entry_count, &entry_capacity,
                            free_index[global_a], free_index[global_b],
                            value, error);
                        if (status != CCX_OK) {
                            goto cleanup;
                        }
                        if (global_a == global_b) {
                            diagonal[free_index[global_a]] += value;
                        }
                    } else {
                        rhs[free_index[global_a]] -=
                            value * temperature[global_b];
                    }
                }
            }
        }
    }
    for (i = 0; i < (size_t)spec->thermal_dflux_count; ++i) {
        const CcxThermalDflux *record = &spec->thermal_dfluxes[i];
        const CcxElement *element =
            &model->elements[record->element_index];

        status = heat_add_face_load(model, element, record->face,
                                    record->value, load, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    for (i = 0; i < (size_t)spec->thermal_film_count; ++i) {
        const CcxThermalFilm *record = &spec->thermal_films[i];
        const CcxElement *element =
            &model->elements[record->element_index];

        status = heat_add_film(model, element, record->face,
                               record->sink_temperature,
                               record->coefficient, fixed, temperature,
                               free_index, load, rhs, &entries, &entry_count,
                               &entry_capacity, diagonal, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    for (i = 0; i < (size_t)spec->thermal_cflux_count; ++i) {
        const CcxThermalCflux *record = &spec->thermal_cfluxes[i];

        load[record->node_index] += record->value;
    }
    for (i = 0; i < node_count; ++i) {
        if (!fixed[i]) {
            rhs[free_index[i]] += load[i];
        }
    }
    if (free_count > 0) {
        double max_diagonal = 0.0;
        double limit;

        for (i = 0; i < free_count; ++i) {
            double value = fabs(diagonal[i]);

            if (value > max_diagonal) {
                max_diagonal = value;
            }
        }
        limit = max_diagonal * 1.0e-14;
        for (i = 0; i < node_count; ++i) {
            if (!fixed[i] &&
                fabs(diagonal[free_index[i]]) <= limit) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "热分析刚度矩阵奇异：存在未约束的温度自由度"
                              "（节点 %" PRId64 "），请检查 *BOUNDARY 自由度 11",
                              model->nodes[i].id);
                status = error->code;
                goto cleanup;
            }
        }
        memset(&solver_info, 0, sizeof(solver_info));
        status = ccx_solver_spooles_solve(
            (ccx_int)free_count, entries, entry_count, rhs, free_solution,
            &solver_info, error);
        if (status != CCX_OK) {
            if (error->code == CCX_ERR_SOLVER) {
                char original[512];

                snprintf(original, sizeof(original), "%.380s",
                         error->message);
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "热分析温度方程组奇异或无解：%s", original);
            }
            status = error->code;
            goto cleanup;
        }
        for (i = 0; i < node_count; ++i) {
            if (!fixed[i]) {
                temperature[i] = free_solution[free_index[i]];
                if (!isfinite(temperature[i])) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "热分析温度解包含非有限数");
                    status = error->code;
                    goto cleanup;
                }
            }
        }
    }
    result->temperatures =
        (double *)malloc((node_count > 0 ? node_count : 1) * sizeof(double));
    result->heat_generation =
        (double *)calloc(node_count > 0 ? node_count : 1, sizeof(double));
    result->element_ip_offset =
        (ccx_int *)calloc(element_count + 1, sizeof(ccx_int));
    result->element_ip_count =
        (int *)calloc(element_count > 0 ? element_count : 1, sizeof(int));
    if (result->temperatures == NULL || result->heat_generation == NULL ||
        result->element_ip_offset == NULL ||
        result->element_ip_count == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配热分析结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < node_count; ++i) {
        result->temperatures[i] = temperature[i];
    }
    for (i = 0; i < element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);

        result->element_ip_offset[i] = (ccx_int)total_ip;
        result->element_ip_count[i] = info->integration_point_count;
        total_ip += (size_t)info->integration_point_count;
    }
    result->element_ip_offset[element_count] = (ccx_int)total_ip;
    result->element_fluxes =
        (double *)calloc(total_ip > 0 ? total_ip * 3 : 1, sizeof(double));
    if (result->element_fluxes == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配热流结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxSection *section = &model->sections[element->section_index];
        const CcxMaterial *material =
            &model->materials[section->material_index];
        const CcxQuadratureRule *rule =
            ccx_solid_quadrature(element->type);
        double conductivity = material->conductivity;
        ccx_int offset = result->element_ip_offset[i];
        int point;
        int node;
        int d;

        status = build_solid_geometry(model, element, section, &geometry,
                                      error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (point = 0; point < rule->point_count; ++point) {
            CcxSolidShape shape;
            double gradient[3] = {0.0, 0.0, 0.0};
            double weight;

            status = ccx_solid_shape_evaluate(
                &geometry, &rule->points[point], &shape, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (node = 0; node < element->node_count; ++node) {
                double value =
                    temperature[element->node_index[node]];

                for (d = 0; d < 3; ++d) {
                    gradient[d] +=
                        shape.derivative_global[node][d] * value;
                }
            }
            for (d = 0; d < 3; ++d) {
                result->element_fluxes[(size_t)offset * 3 +
                                       (size_t)point * 3 + (size_t)d] =
                    -conductivity * gradient[d];
            }
            weight = rule->points[point].weight * shape.jacobian_det;
            for (node = 0; node < element->node_count; ++node) {
                double dot = 0.0;

                for (d = 0; d < 3; ++d) {
                    dot += shape.derivative_global[node][d] * gradient[d];
                }
                result->heat_generation[element->node_index[node]] +=
                    conductivity * weight * dot;
            }
        }
    }
    result->node_count = model->node_count;
    result->element_count = model->element_count;
    result->free_dof_count = (ccx_int)free_count;
    result->time = spec->step_time;
    result->max_free_residual = 0.0;
    if (free_count > 0) {
        double *residual =
            (double *)calloc(free_count, sizeof(*residual));

        if (residual == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配热分析残差数组失败");
            status = error->code;
            goto cleanup;
        }
        for (i = 0; i < entry_count; ++i) {
            residual[entries[i].row] +=
                entries[i].value * free_solution[entries[i].col];
        }
        for (i = 0; i < free_count; ++i) {
            double value = fabs(residual[i] - rhs[i]);

            if (value > result->max_free_residual) {
                result->max_free_residual = value;
            }
        }
        free(residual);
    }
    status = CCX_OK;

cleanup:
    free(free_index);
    free(fixed);
    free(temperature);
    free(load);
    free(diagonal);
    free(rhs);
    free(free_solution);
    free(entries);
    if (status != CCX_OK) {
        ccx_heat_result_free(result);
    }
    return status;
}
