/*
 * 稳态热传导分析：heat 源文件。
 * 实现三维实体常值各向同性导热刚度装配、*BOUNDARY 自由度 11 固定温度、
 * *DFLUX、*CFLUX、*FILM 热载荷与对流边界、SPOOLES 求解、节点热生成 RFL 与
 * 积分点热流 HFL 结果收集。
 */

#include "analysis_internal.h"
#include "heat_internal.h"
#include "../elements/solid_face.h"

/*
 * 向稀疏矩阵条目数组追加一项，必要时扩展容量。
 * entries：条目数组地址；count：条目数量地址；capacity：容量地址；
 * row、col：方程行列索引；value：条目值；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int ccx_heat_append_entry(CcxSolverEntry **entries, size_t *count,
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
int ccx_heat_face_point_data(const CcxModel *model,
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
int ccx_heat_add_face_load(const CcxModel *model, const CcxElement *element,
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
        status = ccx_heat_face_point_data(model, element, face, points, point,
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
        status = ccx_heat_face_point_data(model, element, face, points, point,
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
                    status = ccx_heat_append_entry(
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
 * 判断单元类型是否为稳态热传导支持的实体单元（三维或二维/轴对称）。
 * type：单元类型。返回值：支持返回 1，否则返回 0。
 */
int ccx_heat_type_supported(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_C3D4:
    case CCX_ELEMENT_C3D6:
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8R:
    case CCX_ELEMENT_C3D8I:
    case CCX_ELEMENT_C3D10:
    case CCX_ELEMENT_C3D15:
    case CCX_ELEMENT_C3D20:
    case CCX_ELEMENT_C3D20R:
    case CCX_ELEMENT_CPS3:
    case CCX_ELEMENT_CPE3:
    case CCX_ELEMENT_CPS4:
    case CCX_ELEMENT_CPE4:
    case CCX_ELEMENT_CPS4R:
    case CCX_ELEMENT_CPE4R:
    case CCX_ELEMENT_CPS6:
    case CCX_ELEMENT_CPE6:
    case CCX_ELEMENT_CPS8:
    case CCX_ELEMENT_CPE8:
    case CCX_ELEMENT_CPS8R:
    case CCX_ELEMENT_CPE8R:
    case CCX_ELEMENT_CAX3:
    case CCX_ELEMENT_CAX4:
    case CCX_ELEMENT_CAX4R:
    case CCX_ELEMENT_CAX6:
    case CCX_ELEMENT_CAX8:
    case CCX_ELEMENT_CAX8R:
        return 1;
    default:
        return 0;
    }
}

/*
 * 返回热分析单元实际参与热导/热容装配的节点数量。
 * element：单元记录。
 * 返回值：C3D8I 内部不协调模式节点不参与热分析，按 C3D8 角节点返回 8；
 * 其他单元返回输入节点数量。
 */
int ccx_heat_element_node_count(const CcxElement *element)
{
    if (element->type == CCX_ELEMENT_C3D8I) {
        return 8;
    }
    return element->node_count;
}

/* 圆周率常数，用于轴对称体积权重 2*pi*r。 */
static const double heat_pi = 3.14159265358979323846;

/*
 * 计算实体积分点热传导体积权重（三维体积、二维面积乘厚度或 2*pi*r）。
 * geometry：单元几何；shape：当前积分点形状函数；rule_weight：积分规则权重；
 * weight：输出体积权重；error：错误对象。
 * 返回值：成功返回 CCX_OK，轴对称半径或二维厚度非正非有限返回相应错误码。
 * 与既有二维/轴对称实体几何模块的体积测度约定一致。
 */
int ccx_heat_integration_weight(const CcxSolidGeometry *geometry,
                                const CcxSolidShape *shape,
                                double rule_weight, double *weight,
                                CcxError *error)
{
    double value = rule_weight * shape->jacobian_det;

    if (ccx_element_type_is_axisymmetric(geometry->type)) {
        double radius = 0.0;
        int i;

        for (i = 0; i < geometry->node_count; ++i) {
            radius += shape->shape[i] * geometry->node_coordinates[i][0];
        }
        if (!(radius > 0.0) || !isfinite(radius)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "轴对称单元积分点半径必须为正");
            return error->code;
        }
        value *= 2.0 * heat_pi * radius;
    } else if (geometry->dimension == 2) {
        double thickness = ccx_solid_shape_thickness(geometry, shape);

        if (!(thickness > 0.0) || !isfinite(thickness)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "二维实体积分点插值厚度必须为正的有限数");
            return error->code;
        }
        value *= thickness;
    }
    if (!(value > 0.0) || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "热分析积分点体积权重必须为正有限数");
        return error->code;
    }
    *weight = value;
    return CCX_OK;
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
        return ccx_heat_validate_transient(model, spec, error);
    }
    if (spec->step_count != 1 || spec->has_static || spec->has_dynamic ||
        spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state ||
        spec->has_visco || spec->perturbation ||
        spec->has_preload || spec->static_two_step) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态热传导仅支持单分析步，不能与静力、动力、模态、"
                      "屈曲、稳态频响、*VISCO、预载或扰动组合");
        return error->code;
    }
    if (model == NULL || model->node_count <= 0 ||
        model->element_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "稳态热传导模型缺少节点或单元");
        return error->code;
    }
    if (model->tie_count > 0 ||
        model->pretension.defined || model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        ccx_model_has_transforms(model) || model->equation_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态热传导不支持绑定、预紧、刚性体、耦合、"
                      "*TRANSFORM 或 *EQUATION 组合");
        return error->code;
    }
    if (ccx_heat_validate_contact(model, error) != CCX_OK) {
        return error->code;
    }
    if (model->amplitude_count > 0 || spec->temperature_count > 0 ||
        model->load_count > 0 || model->dload_count > 0 ||
        model->initial_plastic_strain_count > 0 ||
        model->initial_stress_defined ||
        model->initial_stress_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态热传导不支持振幅、*TEMPERATURE、机械 *CLOAD/"
                      "*DLOAD、初始塑性应变或初始应力（机械位移约束按纯热"
                      "分析忽略）");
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
    if (spec->thermal_radiate_count > 0) {
        if (!model->stefan_boltzmann_defined ||
            !model->absolute_zero_defined ||
            !(model->stefan_boltzmann > 0.0) ||
            !isfinite(model->stefan_boltzmann) ||
            !isfinite(model->absolute_zero)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*RADIATE 需要 *PHYSICAL CONSTANTS 给出正的 "
                          "STEFAN BOLTZMANN 与有限的 ABSOLUTE ZERO");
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
        if (material->specific_heat_defined &&
            (!(material->specific_heat > 0.0) ||
             !isfinite(material->specific_heat))) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "材料比热容必须为正有限数：%s", material->name);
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

        if (element->removed || info == NULL ||
            info->category != CCX_CATEGORY_SOLID ||
            (info->dimension != 3 && info->dimension != 2) ||
            !ccx_heat_type_supported(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "稳态热传导仅支持三维实体 C3D4/C3D6/C3D8/C3D8R/"
                          "C3D8I/"
                          "C3D10/C3D15/C3D20/C3D20R 与二维/轴对称实体 "
                          "CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R/CPS3/CPS4/CPS4R/"
                          "CPS6/CPS8/CPS8R/CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R："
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
        if (info == NULL || info->dimension != 3 ||
            record->face < 1 || record->face > info->face_count) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "热分布热流仅支持三维实体单元面或面编号无效");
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
        if (info == NULL || info->dimension != 3 ||
            record->face < 1 || record->face > info->face_count) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "热对流边界仅支持三维实体单元面或面编号无效");
            return error->code;
        }
        if (record->forced) {
            if (record->ambient_node_index < 0 ||
                record->ambient_node_index >= model->node_count) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "强制对流 *FILM 环境节点索引无效");
                return error->code;
            }
            if (!ccx_heat_node_has_temperature_boundary(
                    spec, record->ambient_node_index)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "强制对流 *FILM 环境节点必须通过 *BOUNDARY "
                              "自由度 11 指定固定温度");
                return error->code;
            }
        }
    }
    for (i = 0; i < spec->thermal_radiate_count; ++i) {
        const CcxThermalRadiate *record = &spec->thermal_radiates[i];
        const CcxElementTypeInfo *info;

        if (record->element_index < 0 ||
            record->element_index >= model->element_count ||
            !isfinite(record->sink_temperature) ||
            !isfinite(record->emissivity) || record->emissivity < 0.0) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热辐射边界记录引用无效单元或数值");
            return error->code;
        }
        info = ccx_element_type_info(
            model->elements[record->element_index].type);
        if (info == NULL || info->dimension != 3 ||
            record->face < 1 || record->face > info->face_count) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "热辐射边界仅支持三维实体单元面或面编号无效");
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
 * 装配一个单元面的 *RADIATE 残差与切线刚度贡献。
 * model：模型；element：单元；face：面编号；sink：环境温度；emissivity：
 * 发射率；stefan、absolute_zero：斯特藩-玻尔兹曼常数与绝对零度偏移；
 * temperature：当前全节点温度；fixed：固定掩码；free_index：自由方程映射；
 * residual：长度 free_count 的自由方程残差累加数组；rad_max：残差贡献最大
 * 绝对值累加尺度；entries、entry_count、entry_capacity：切线稀疏条目；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，数值非法或绝对温度非正返回相应错误码。
 */
static int heat_add_radiate(const CcxModel *model, const CcxElement *element,
                            int face, double sink, double emissivity,
                            double stefan, double absolute_zero,
                            const double *temperature,
                            const unsigned char *fixed,
                            const ccx_int *free_index, double *residual,
                            double *rad_max, CcxSolverEntry **entries,
                            size_t *entry_count, size_t *entry_capacity,
                            CcxError *error)
{
    const CcxSolidFacePoint *points = NULL;
    int point_count = 0;
    ccx_int face_nodes[CCX_MAX_ELEMENT_NODES];
    int face_count = 0;
    double shape[8];
    double weight;
    double sink_abs = sink - absolute_zero;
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
                                 &point_count, "热辐射边界", error);
    if (status != CCX_OK) {
        return status;
    }
    if (!(sink_abs > 0.0) || !isfinite(sink_abs)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*RADIATE 环境绝对温度必须为正有限数（请检查 "
                      "ABSOLUTE ZERO）");
        return error->code;
    }
    for (point = 0; point < point_count; ++point) {
        double temp_ip = 0.0;
        double temp_abs;
        double flux;
        double tangent;

        status = ccx_heat_face_point_data(model, element, face, points, point,
                                      shape, &weight, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < face_count; ++i) {
            temp_ip += shape[i] * temperature[face_nodes[i]];
        }
        temp_abs = temp_ip - absolute_zero;
        if (!(temp_abs > 0.0) || !isfinite(temp_abs)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*RADIATE 积分点绝对温度必须为正有限数（请检查 "
                          "ABSOLUTE ZERO 与温度边界）");
            return error->code;
        }
        flux = stefan * emissivity *
               (temp_abs * temp_abs * temp_abs * temp_abs -
                sink_abs * sink_abs * sink_abs * sink_abs);
        tangent = 4.0 * stefan * emissivity *
                  temp_abs * temp_abs * temp_abs;
        for (i = 0; i < face_count; ++i) {
            ccx_int node_i = face_nodes[i];
            double contribution;

            if (fixed[node_i]) {
                continue;
            }
            contribution = shape[i] * flux * weight;
            residual[free_index[node_i]] += contribution;
            if (fabs(contribution) > *rad_max) {
                *rad_max = fabs(contribution);
            }
            if (tangent == 0.0) {
                continue;
            }
            for (j = 0; j < face_count; ++j) {
                ccx_int node_j = face_nodes[j];
                double value;

                if (fixed[node_j]) {
                    continue;
                }
                value = shape[i] * shape[j] * tangent * weight;
                if (value == 0.0) {
                    continue;
                }
                status = ccx_heat_append_entry(
                    entries, entry_count, entry_capacity,
                    free_index[node_i], free_index[node_j], value, error);
                if (status != CCX_OK) {
                    return status;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 以 Newton 迭代求解含 *RADIATE 非线性辐射的稳态热传导方程组。
 * model：模型；spec：分析请求；free_index：自由方程映射；fixed：固定掩码；
 * temperature：全节点温度数组（固定节点已填入指定温度，自由节点初值参与
 * 迭代并更新为最终解）；rhs：线性导纳/对流/载荷右端；base_entries、
 * base_entry_count：常值线性刚度稀疏条目；free_count：自由方程数；
 * final_residual：输出最终自由方程最大绝对残差；error：错误对象。
 * 返回值：成功返回 CCX_OK，奇异、绝对温度非法或迭代不收敛返回相应错误码。
 */
static int heat_solve_radiation(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                const ccx_int *free_index,
                                const unsigned char *fixed,
                                double *temperature, const double *rhs,
                                const CcxSolverEntry *base_entries,
                                size_t base_entry_count, size_t free_count,
                                double *final_residual, CcxError *error)
{
    double *free_t = NULL;
    double *residual = NULL;
    double *delta_rhs = NULL;
    double *delta = NULL;
    CcxSolverEntry *work_entries = NULL;
    size_t work_count = 0;
    size_t work_capacity = 0;
    double stefan = model->stefan_boltzmann;
    double absolute_zero = model->absolute_zero;
    double max_residual = 0.0;
    int converged = 0;
    int iter;
    int status = CCX_OK;
    size_t i;
    ccx_int node;

    free_t = (double *)calloc(free_count > 0 ? free_count : 1,
                              sizeof(*free_t));
    residual = (double *)calloc(free_count > 0 ? free_count : 1,
                                sizeof(*residual));
    delta_rhs = (double *)calloc(free_count > 0 ? free_count : 1,
                                 sizeof(*delta_rhs));
    delta = (double *)calloc(free_count > 0 ? free_count : 1,
                             sizeof(*delta));
    if (free_t == NULL || residual == NULL || delta_rhs == NULL ||
        delta == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配辐射非线性求解数组失败");
        status = error->code;
        goto cleanup;
    }
    if (free_count == 0) {
        *final_residual = 0.0;
        status = CCX_OK;
        goto cleanup;
    }
    for (node = 0; node < model->node_count; ++node) {
        if (!fixed[node]) {
            free_t[free_index[node]] = temperature[node];
        }
    }
    for (iter = 0; iter < 50; ++iter) {
        double rad_max = 0.0;
        double scale;
        double max_res = 0.0;
        double max_delta = 0.0;
        double max_abs_t = 0.0;

        for (node = 0; node < model->node_count; ++node) {
            if (!fixed[node]) {
                temperature[node] = free_t[free_index[node]];
            }
        }
        memset(residual, 0, (free_count > 0 ? free_count : 1) *
                                sizeof(*residual));
        for (i = 0; i < base_entry_count; ++i) {
            residual[base_entries[i].row] +=
                base_entries[i].value * free_t[base_entries[i].col];
        }
        scale = 1.0;
        for (i = 0; i < free_count; ++i) {
            double base_value = fabs(residual[i]);
            double rhs_value = fabs(rhs[i]);

            residual[i] -= rhs[i];
            if (base_value > scale) {
                scale = base_value;
            }
            if (rhs_value > scale) {
                scale = rhs_value;
            }
        }
        work_capacity = base_entry_count > 0 ? base_entry_count : 1;
        work_entries = (CcxSolverEntry *)malloc(
            work_capacity * sizeof(*work_entries));
        if (work_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配辐射切线稀疏条目失败");
            status = error->code;
            goto cleanup;
        }
        if (base_entry_count > 0) {
            memcpy(work_entries, base_entries,
                   base_entry_count * sizeof(*work_entries));
        }
        work_count = base_entry_count;
        for (i = 0; i < (size_t)spec->thermal_radiate_count; ++i) {
            const CcxThermalRadiate *record = &spec->thermal_radiates[i];
            const CcxElement *element =
                &model->elements[record->element_index];

            status = heat_add_radiate(
                model, element, record->face, record->sink_temperature,
                record->emissivity, stefan, absolute_zero, temperature,
                fixed, free_index, residual, &rad_max, &work_entries,
                &work_count, &work_capacity, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (rad_max > scale) {
            scale = rad_max;
        }
        for (i = 0; i < free_count; ++i) {
            double value = fabs(residual[i]);

            if (value > max_res) {
                max_res = value;
            }
        }
        if (iter > 0 && max_res <= 1.0e-10 * scale) {
            converged = 1;
            max_residual = max_res;
            break;
        }
        for (i = 0; i < free_count; ++i) {
            delta_rhs[i] = -residual[i];
        }
        {
            CcxSolverInfo solver_info;

            memset(&solver_info, 0, sizeof(solver_info));
            status = ccx_solver_spooles_solve(
                (ccx_int)free_count, work_entries, work_count, delta_rhs,
                delta, &solver_info, error);
            if (status != CCX_OK) {
                if (error->code == CCX_ERR_SOLVER) {
                    char original[512];

                    snprintf(original, sizeof(original), "%.380s",
                             error->message);
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "辐射热分析温度方程组奇异或无解：%s",
                                  original);
                }
                status = error->code;
                goto cleanup;
            }
        }
        for (i = 0; i < free_count; ++i) {
            double value = fabs(delta[i]);

            if (value > max_delta) {
                max_delta = value;
            }
            free_t[i] += delta[i];
            if (!isfinite(free_t[i])) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "辐射热分析温度解包含非有限数");
                status = error->code;
                goto cleanup;
            }
            value = fabs(free_t[i]);
            if (value > max_abs_t) {
                max_abs_t = value;
            }
        }
        free(work_entries);
        work_entries = NULL;
        (void)max_delta;
        (void)max_abs_t;
    }
    if (!converged) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "辐射非线性热传导迭代 50 次未收敛");
        status = error->code;
        goto cleanup;
    }
    for (node = 0; node < model->node_count; ++node) {
        if (!fixed[node]) {
            temperature[node] = free_t[free_index[node]];
        }
    }
    *final_residual = max_residual;
    status = CCX_OK;

cleanup:
    free(free_t);
    free(residual);
    free(delta_rhs);
    free(delta);
    free(work_entries);
    return status;
}

/*
 * 求解单分析步实体稳态热传导（三维及二维/轴对称，含 *RADIATE 非线性）。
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
    CcxSolverEntry *contact_entries = NULL;
    size_t contact_count = 0;
    size_t contact_capacity = 0;
    CcxSolidGeometry geometry;
    CcxSolverInfo solver_info;
    double max_free_residual = 0.0;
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
    if (!spec->heat_steady_state) {
        status = ccx_heat_solve_transient(model, spec, result, error);
        if (status != CCX_OK) {
            ccx_heat_result_free(result);
        }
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
        if (model->nodes[i].internal) {
            fixed[i] = 1;
            temperature[i] = model->nodes[i].initial_temperature;
        }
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
            status = ccx_heat_integration_weight(
                &geometry, &shape, rule->points[point].weight, &weight,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (node_a = 0;
                 node_a < ccx_heat_element_node_count(element); ++node_a) {
                ccx_int global_a = element->node_index[node_a];

                if (fixed[global_a]) {
                    continue;
                }
                for (node_b = 0;
                     node_b < ccx_heat_element_node_count(element);
                     ++node_b) {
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
                        status = ccx_heat_append_entry(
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
    status = ccx_heat_contact_entries(model, &contact_entries, &contact_count,
                                      &contact_capacity, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (i = 0; i < contact_count; ++i) {
        ccx_int row = contact_entries[i].row;
        ccx_int col = contact_entries[i].col;
        double value = contact_entries[i].value;

        if (fixed[row]) {
            continue;
        }
        if (fixed[col]) {
            rhs[free_index[row]] -= value * temperature[col];
        } else {
            status = ccx_heat_append_entry(
                &entries, &entry_count, &entry_capacity, free_index[row],
                free_index[col], value, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            if (row == col) {
                diagonal[free_index[row]] += value;
            }
        }
    }
    for (i = 0; i < (size_t)spec->thermal_dflux_count; ++i) {
        const CcxThermalDflux *record = &spec->thermal_dfluxes[i];
        const CcxElement *element =
            &model->elements[record->element_index];

        status = ccx_heat_add_face_load(model, element, record->face,
                                    record->value, load, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    for (i = 0; i < (size_t)spec->thermal_film_count; ++i) {
        const CcxThermalFilm *record = &spec->thermal_films[i];
        const CcxElement *element =
            &model->elements[record->element_index];
        double sink =
            record->forced ? temperature[record->ambient_node_index]
                           : record->sink_temperature;

        status = heat_add_film(model, element, record->face, sink,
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
    }
    if (spec->thermal_radiate_count > 0) {
        for (i = 0; i < node_count; ++i) {
            if (!fixed[i]) {
                double initial = model->nodes[i].initial_temperature;

                if (!isfinite(initial)) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "辐射热分析初始温度不是有限数");
                    status = error->code;
                    goto cleanup;
                }
                temperature[i] = initial;
            }
        }
        status = heat_solve_radiation(model, spec, free_index, fixed,
                                      temperature, rhs, entries, entry_count,
                                      free_count, &max_free_residual, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    } else if (free_count > 0) {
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
            for (node = 0;
                 node < ccx_heat_element_node_count(element); ++node) {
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
            status = ccx_heat_integration_weight(
                &geometry, &shape, rule->points[point].weight, &weight,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (node = 0;
                 node < ccx_heat_element_node_count(element); ++node) {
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
    if (free_count > 0 && spec->thermal_radiate_count == 0) {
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

            if (value > max_free_residual) {
                max_free_residual = value;
            }
        }
        free(residual);
    }
    result->max_free_residual = max_free_residual;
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
    free(contact_entries);
    if (status != CCX_OK) {
        ccx_heat_result_free(result);
    }
    return status;
}
