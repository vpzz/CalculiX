/*
 * 瞬态热传导分析：heat_transient 源文件。
 * 实现 *HEAT TRANSFER 非稳态的校验、一致热容矩阵 C=∫ρc_p N N^T dV、
 * 隐式 backward Euler 时间积分、*STEP,AMPLITUDE=RAMP/STEP 载荷与温度边界
 * 时变、默认/自适应时间增量与多增量温度历史收集。
 */

#include "heat_internal.h"
#include "../elements/solid_face.h"

/*
 * 校验瞬态热传导分析的模型、材料、载荷、输出和时间增量约束。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：满足本阶段瞬态热传导范围返回 CCX_OK，否则写入明确错误并返回
 * 相应错误码。
 */
int ccx_heat_validate_transient(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxError *error)
{
    ccx_int i;
    int has_initial = 0;

    if (spec == NULL || model == NULL) {
        return CCX_OK;
    }
    if (spec->heat_steady_state || !spec->has_heat) {
        return CCX_OK;
    }
    if (spec->step_count != 1 || spec->has_static || spec->has_dynamic ||
        spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state ||
        spec->has_visco || spec->perturbation || spec->has_preload ||
        spec->static_two_step) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "瞬态热传导仅支持单分析步，不能与静力、动力、模态、"
                      "屈曲、稳态频响、*VISCO、多步、预载或扰动组合");
        return error->code;
    }
    if (spec->step_amplitude != 0 && spec->step_amplitude != 1 &&
        spec->step_amplitude != 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*STEP,AMPLITUDE 瞬态热传导仅支持 RAMP 或 STEP");
        return error->code;
    }
    if (model->node_count <= 0 || model->element_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "瞬态热传导模型缺少节点或单元");
        return error->code;
    }
    if (model->tie_count > 0 ||
        model->pretension.defined || model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        ccx_model_has_transforms(model) || model->equation_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "瞬态热传导不支持绑定、预紧、刚性体、耦合、"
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
                      "瞬态热传导仅支持 *STEP,AMPLITUDE=RAMP/STEP，不支持 "
                      "*AMPLITUDE、*TEMPERATURE、机械 *CLOAD/*DLOAD、"
                      "初始塑性应变或初始应力（机械位移约束按纯热分析"
                      "忽略）");
        return error->code;
    }
    if (spec->node_file_u || spec->node_file_rot || spec->node_file_nt ||
        spec->node_file_rf || spec->node_file_pu || spec->node_file_v ||
        spec->el_file_s || spec->el_file_section_forces ||
        spec->el_file_e || spec->el_file_the || spec->el_file_me ||
        spec->el_file_phs || spec->el_file_peeq || spec->el_file_sdv ||
        spec->el_file_ener || spec->el_file_noe) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "瞬态热传导尚未支持 *NODE FILE/*EL FILE 热结果输出");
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
                      "瞬态热传导仅支持 *NODE PRINT 的 NT/RFL 与 *EL PRINT "
                      "的 HFL 输出，不支持机械输出或二者混用");
        return error->code;
    }
    if (spec->heat_initial_increment <= 0.0 ||
        !isfinite(spec->heat_initial_increment) ||
        spec->heat_time_period <= 0.0 ||
        !isfinite(spec->heat_time_period) ||
        spec->heat_initial_increment > spec->heat_time_period) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "瞬态热传导初始增量与总时间必须为正有限数且初始增量"
                      "不大于总时间");
        return error->code;
    }
    if (!(spec->heat_min_increment > 0.0) ||
        !isfinite(spec->heat_min_increment) ||
        !(spec->heat_max_increment > 0.0) ||
        !isfinite(spec->heat_max_increment) ||
        spec->heat_max_increment < spec->heat_min_increment) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "瞬态热传导最小/最大时间增量必须为正有限数且最大"
                      "不小于最小");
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
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "瞬态热传导暂不支持 *RADIATE 辐射边界");
        return error->code;
    }
    for (i = 0; i < (ccx_int)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (!material->conductivity_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "瞬态热传导材料缺少 *CONDUCTIVITY：%s",
                          material->name);
            return error->code;
        }
        if (!(material->conductivity > 0.0) ||
            !isfinite(material->conductivity)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "材料导热系数必须为正有限数：%s", material->name);
            return error->code;
        }
        if (!material->specific_heat_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "瞬态热传导材料缺少 *SPECIFIC HEAT：%s",
                          material->name);
            return error->code;
        }
        if (!(material->specific_heat > 0.0) ||
            !isfinite(material->specific_heat)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "材料比热容必须为正有限数：%s", material->name);
            return error->code;
        }
        if (!material->density_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "瞬态热传导材料缺少 *DENSITY：%s",
                          material->name);
            return error->code;
        }
        if (!(material->density > 0.0) || !isfinite(material->density)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "材料密度必须为正有限数：%s", material->name);
            return error->code;
        }
        if (material->plastic_defined || material->creep_defined ||
            material->hyperelastic_defined || material->hyperfoam_defined ||
            material->mohr_coulomb_defined ||
            material->johnson_cook_defined || material->cyclic_point_count > 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "瞬态热传导不支持材料非线性材料：%s",
                          material->name);
            return error->code;
        }
        if (material->elastic_temperature_dependent ||
            material->expansion_temperature_dependent ||
            material->density_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "瞬态热传导不支持温度相关材料属性：%s",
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
                          "瞬态热传导仅支持三维实体 C3D4/C3D6/C3D8/C3D8R/"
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
    for (i = 0; i < model->node_count; ++i) {
        const CcxNode *node = &model->nodes[i];

        if (!isfinite(node->initial_temperature)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "初始温度不是有限数：节点 %" PRId64, node->id);
            return error->code;
        }
        if (node->initial_temperature_defined) {
            has_initial = 1;
        }
    }
    if (!has_initial) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "瞬态热传导需要 *INITIAL CONDITIONS,TYPE=TEMPERATURE "
                      "初始温度");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 向矩阵条目列表追加一项（对零值跳过）。
 * matrix：条目列表；row、col：节点索引；value：条目值；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int transient_matrix_add(CcxSolverEntry **entries, size_t *count,
                                size_t *capacity, ccx_int row, ccx_int col,
                                double value, CcxError *error)
{
    if (value == 0.0) {
        return CCX_OK;
    }
    return ccx_heat_append_entry(entries, count, capacity, row, col, value,
                                 error);
}

/*
 * 预装配瞬态热传导的常值导热/薄膜刚度条目与热容矩阵条目。
 * model：模型；spec：分析请求；k_entries/k_count/k_capacity：导热刚度条目；
 * c_entries/c_count/c_capacity：热容条目；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何/积分/面数据无效或内存不足返回相应错误码。
 */
static int transient_assemble_matrices(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       CcxSolverEntry **k_entries,
                                       size_t *k_count, size_t *k_capacity,
                                       CcxSolverEntry **c_entries,
                                       size_t *c_count, size_t *c_capacity,
                                       CcxError *error)
{
    size_t element_count = (size_t)model->element_count;
    size_t i;
    int status;

    for (i = 0; i < element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxSection *section = &model->sections[element->section_index];
        const CcxMaterial *material =
            &model->materials[section->material_index];
        const CcxQuadratureRule *rule =
            ccx_solid_quadrature(element->type);
        double conductivity = material->conductivity;
        double heat_capacity = material->density * material->specific_heat;
        CcxSolidGeometry geometry;
        int point;

        status = build_solid_geometry(model, element, section, &geometry,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
        if (rule == NULL || rule->point_count <= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "瞬态热传导单元缺少积分规则：%" PRId64,
                          element->id);
            return error->code;
        }
        for (point = 0; point < rule->point_count; ++point) {
            CcxSolidShape shape;
            double weight;
            int node_a;
            int node_b;

            status = ccx_solid_shape_evaluate(
                &geometry, &rule->points[point], &shape, error);
            if (status != CCX_OK) {
                return status;
            }
            status = ccx_heat_integration_weight(
                &geometry, &shape, rule->points[point].weight, &weight,
                error);
            if (status != CCX_OK) {
                return status;
            }
            for (node_a = 0;
                 node_a < ccx_heat_element_node_count(element); ++node_a) {
                ccx_int global_a = element->node_index[node_a];

                for (node_b = 0;
                     node_b < ccx_heat_element_node_count(element);
                     ++node_b) {
                    ccx_int global_b = element->node_index[node_b];
                    double dot = 0.0;
                    double value;
                    double mass;
                    int d;

                    for (d = 0; d < 3; ++d) {
                        dot += shape.derivative_global[node_a][d] *
                               shape.derivative_global[node_b][d];
                    }
                    value = conductivity * weight * dot;
                    status = transient_matrix_add(
                        k_entries, k_count, k_capacity, global_a, global_b,
                        value, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                    mass = heat_capacity * weight * shape.shape[node_a] *
                           shape.shape[node_b];
                    status = transient_matrix_add(
                        c_entries, c_count, c_capacity, global_a, global_b,
                        mass, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                }
            }
        }
    }
    for (i = 0; i < (size_t)spec->thermal_film_count; ++i) {
        const CcxThermalFilm *record = &spec->thermal_films[i];
        const CcxElement *element =
            &model->elements[record->element_index];
        const CcxSolidFacePoint *points = NULL;
        int point_count = 0;
        ccx_int face_nodes[CCX_MAX_ELEMENT_NODES];
        int face_count = 0;
        double shape[8];
        double weight;
        int point;
        int a;
        int b;

        status = ccx_model_element_face_nodes(model, element, record->face,
                                              face_nodes, &face_count, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_solid_face_rule(element->type, face_count, &points,
                                     &point_count, "热对流边界", error);
        if (status != CCX_OK) {
            return status;
        }
        for (point = 0; point < point_count; ++point) {
            status = ccx_heat_face_point_data(model, element, record->face,
                                              points, point, shape, &weight,
                                              error);
            if (status != CCX_OK) {
                return status;
            }
            for (a = 0; a < face_count; ++a) {
                for (b = 0; b < face_count; ++b) {
                    double value = record->coefficient * shape[a] * shape[b] *
                                   weight;

                    status = transient_matrix_add(
                        k_entries, k_count, k_capacity, face_nodes[a],
                        face_nodes[b], value, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                }
            }
        }
    }
    status = ccx_heat_contact_entries(model, k_entries, k_count, k_capacity,
                                      error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;
}

/*
 * 按时间点组装瞬态热传导载荷向量（不含热容历史项与固定温度消元项）。
 * model：模型；spec：分析请求；reltime：当前增量步时间比例（0 到 1）；
 * ramped：1 表示 *STEP,AMPLITUDE=RAMP，载荷/环境温度从步首零值线性增长；
 * load：输出长度 node_count 的节点热流向量；error：错误对象。
 * 返回值：成功返回 CCX_OK，面载荷积分或内存错误返回相应错误码。
 */
static int transient_assemble_loads(const CcxModel *model,
                                    const CcxAnalysisSpec *spec,
                                    double reltime, int ramped,
                                    const double *temperature, double *load,
                                    CcxError *error)
{
    size_t i;
    int status;

    for (i = 0; i < (size_t)spec->thermal_dflux_count; ++i) {
        const CcxThermalDflux *record = &spec->thermal_dfluxes[i];
        const CcxElement *element =
            &model->elements[record->element_index];
        double value = ramped ? record->value * reltime : record->value;

        status = ccx_heat_add_face_load(model, element, record->face, value,
                                        load, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    for (i = 0; i < (size_t)spec->thermal_cflux_count; ++i) {
        const CcxThermalCflux *record = &spec->thermal_cfluxes[i];
        double value = ramped ? record->value * reltime : record->value;

        load[record->node_index] += value;
    }
    for (i = 0; i < (size_t)spec->thermal_film_count; ++i) {
        const CcxThermalFilm *record = &spec->thermal_films[i];
        const CcxElement *element =
            &model->elements[record->element_index];
        const CcxSolidFacePoint *points = NULL;
        int point_count = 0;
        ccx_int face_nodes[CCX_MAX_ELEMENT_NODES];
        int face_count = 0;
        double shape[8];
        double weight;
        double sink = record->forced
                          ? temperature[record->ambient_node_index]
                          : (ramped ? record->sink_temperature * reltime
                                    : record->sink_temperature);
        int point;
        int a;

        status = ccx_model_element_face_nodes(model, element, record->face,
                                              face_nodes, &face_count, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_solid_face_rule(element->type, face_count, &points,
                                     &point_count, "热对流边界", error);
        if (status != CCX_OK) {
            return status;
        }
        for (point = 0; point < point_count; ++point) {
            status = ccx_heat_face_point_data(model, element, record->face,
                                              points, point, shape, &weight,
                                              error);
            if (status != CCX_OK) {
                return status;
            }
            for (a = 0; a < face_count; ++a) {
                load[face_nodes[a]] +=
                    record->coefficient * sink * shape[a] * weight;
            }
        }
    }
    return CCX_OK;
}

/*
 * 生成瞬态热传导的时间增量序列（旧程序自动增量规则）。
 * spec：分析请求；count_out：输出增量数；dt_out/time_out：输出增量步长与
 * 到达时间数组（调用者释放）；error：错误对象。
 * 返回值：成功返回 CCX_OK，增量低于最小值、超过 *STEP,INC 上限或内存不足
 * 返回相应错误码。
 */
static int transient_build_schedule(const CcxAnalysisSpec *spec,
                                    ccx_int *count_out, double **dt_out,
                                    double **time_out, CcxError *error)
{
    double period = spec->heat_time_period;
    double minimum = spec->heat_min_increment;
    double maximum = spec->heat_max_increment;
    ccx_int max_increments = spec->step_max_increments > 0
                                 ? spec->step_max_increments
                                 : 100;
    double ig = 4.5;
    double il = 10.5;
    double dd = 1.5;
    double db = 0.75;
    double time = 0.0;
    double dt = spec->heat_initial_increment;
    double tolerance = 1.0e-12 * period;
    ccx_int count = 0;
    size_t capacity = 16;
    double *dts = NULL;
    double *times = NULL;
    int istab = 0;

    if (spec->controls_time_incrementation) {
        if (spec->controls_integer[5] > 0) {
            ig = (double)spec->controls_integer[5] + 0.5;
        }
        if (spec->controls_integer[4] > 0) {
            il = (double)spec->controls_integer[4] + 0.5;
        }
        if (spec->controls_real[6] > 0.0) {
            dd = spec->controls_real[6];
        }
        if (spec->controls_real[2] > 0.0) {
            db = spec->controls_real[2];
        }
    }
    if (dt > maximum) {
        dt = maximum;
    }
    if (dt < minimum) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "瞬态热传导初始增量小于最小增量");
        return error->code;
    }
    dts = (double *)malloc(capacity * sizeof(*dts));
    times = (double *)malloc(capacity * sizeof(*times));
    if (dts == NULL || times == NULL) {
        free(dts);
        free(times);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配瞬态热传导时间增量数组失败");
        return error->code;
    }
    while (time < period - tolerance) {
        double remaining = period - time;
        double step = dt;
        double next_time;

        if (count >= max_increments) {
            free(dts);
            free(times);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "瞬态热传导达到 *STEP,INC 最大增量数 %" PRId64,
                          max_increments);
            return error->code;
        }
        if (step >= remaining - tolerance) {
            step = remaining;
        } else if (step < minimum) {
            free(dts);
            free(times);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "瞬态热传导时间增量小于最小增量");
            return error->code;
        }
        if ((size_t)count == capacity) {
            size_t new_capacity = capacity * 2;
            double *new_dts;
            double *new_times;

            if (new_capacity < capacity ||
                new_capacity > SIZE_MAX / sizeof(*dts)) {
                free(dts);
                free(times);
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "瞬态热传导增量数量过多");
                return error->code;
            }
            new_dts = (double *)realloc(dts, new_capacity * sizeof(*dts));
            if (new_dts == NULL) {
                free(dts);
                free(times);
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "扩展瞬态热传导时间数组失败");
                return error->code;
            }
            dts = new_dts;
            new_times =
                (double *)realloc(times, new_capacity * sizeof(*times));
            if (new_times == NULL) {
                free(dts);
                free(times);
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "扩展瞬态热传导时间数组失败");
                return error->code;
            }
            times = new_times;
            capacity = new_capacity;
        }
        next_time = time + step;
        if (step == remaining) {
            next_time = period;
        }
        dts[count] = step;
        times[count] = next_time;
        ++count;
        time = next_time;
        if (time >= period - tolerance) {
            break;
        }
        if (1.0 > il) {
            dt = dt * db;
            if (dt < minimum) {
                free(dts);
                free(times);
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "瞬态热传导时间增量小于最小增量");
                return error->code;
            }
        } else if (1.0 <= ig) {
            if (istab != 0) {
                dt = dt * dd;
            } else {
                istab = 1;
            }
        } else {
            istab = 0;
        }
        if (dt > maximum) {
            dt = maximum;
        }
        if (dt < minimum) {
            free(dts);
            free(times);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "瞬态热传导时间增量小于最小增量");
            return error->code;
        }
    }
    *count_out = count;
    *dt_out = dts;
    *time_out = times;
    return CCX_OK;
}

/*
 * 按给定节点温度计算积分点热流、节点热生成并写入历史数组。
 * model：模型；result：已填充积分点布局的结果结构；temperature：长度
 * node_count 的节点温度；inc_index：从 0 开始的增量序号；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何/积分/内存错误返回相应错误码。
 */
static int transient_compute_fields(const CcxModel *model,
                                    CcxHeatResult *result,
                                    const double *temperature,
                                    ccx_int inc_index, CcxError *error)
{
    size_t node_count = (size_t)model->node_count;
    size_t element_count = (size_t)model->element_count;
    double *hgen = result->increment_heat_generation +
                   (size_t)inc_index * node_count;
    size_t total_ip = (size_t)result->element_ip_offset[element_count];
    double *flux = result->increment_element_fluxes +
                   (size_t)inc_index * total_ip * 3;
    size_t i;
    int status;

    for (i = 0; i < element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxSection *section = &model->sections[element->section_index];
        const CcxMaterial *material =
            &model->materials[section->material_index];
        const CcxQuadratureRule *rule =
            ccx_solid_quadrature(element->type);
        double conductivity = material->conductivity;
        ccx_int offset = result->element_ip_offset[i];
        CcxSolidGeometry geometry;
        int point;
        int node;
        int d;

        status = build_solid_geometry(model, element, section, &geometry,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
        for (point = 0; point < rule->point_count; ++point) {
            CcxSolidShape shape;
            double gradient[3] = {0.0, 0.0, 0.0};
            double weight;

            status = ccx_solid_shape_evaluate(
                &geometry, &rule->points[point], &shape, error);
            if (status != CCX_OK) {
                return status;
            }
            for (node = 0;
                 node < ccx_heat_element_node_count(element); ++node) {
                double value = temperature[element->node_index[node]];

                for (d = 0; d < 3; ++d) {
                    gradient[d] +=
                        shape.derivative_global[node][d] * value;
                }
            }
            for (d = 0; d < 3; ++d) {
                flux[((size_t)offset + (size_t)point) * 3 + (size_t)d] =
                    -conductivity * gradient[d];
            }
            status = ccx_heat_integration_weight(
                &geometry, &shape, rule->points[point].weight, &weight,
                error);
            if (status != CCX_OK) {
                return status;
            }
            for (node = 0;
                 node < ccx_heat_element_node_count(element); ++node) {
                double dot = 0.0;

                for (d = 0; d < 3; ++d) {
                    dot += shape.derivative_global[node][d] * gradient[d];
                }
                hgen[element->node_index[node]] +=
                    conductivity * weight * dot;
            }
        }
    }
    return CCX_OK;
}

/*
 * 求解瞬态热传导 backward Euler 时间积分并保存全部增量历史。
 * model：模型；spec：分析请求（已通过校验）；result：已初始化的结果；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK 并填充结果及历史数组，失败返回相应错误码，
 * 结果中的动态数组由调用者通过 ccx_heat_result_free 释放。
 */
int ccx_heat_solve_transient(const CcxModel *model,
                             const CcxAnalysisSpec *spec,
                             CcxHeatResult *result, CcxError *error)
{
    size_t node_count = (size_t)model->node_count;
    size_t element_count = (size_t)model->element_count;
    int ramped = (spec->step_amplitude == 1) ? 1 : 0;
    ccx_int increment_count = 0;
    double *schedule_dt = NULL;
    double *schedule_time = NULL;
    ccx_int *free_index = NULL;
    unsigned char *fixed = NULL;
    double *temp_old = NULL;
    double *temp_new = NULL;
    double *load = NULL;
    double *rhs = NULL;
    double *free_solution = NULL;
    double *residual = NULL;
    double *diagonal = NULL;
    CcxSolverEntry *k_entries = NULL;
    size_t k_count = 0;
    size_t k_capacity = 0;
    CcxSolverEntry *c_entries = NULL;
    size_t c_count = 0;
    size_t c_capacity = 0;
    CcxSolverEntry *work_entries = NULL;
    size_t work_count = 0;
    size_t work_capacity = 0;
    ccx_int free_count = 0;
    size_t total_ip = 0;
    double max_residual = 0.0;
    int status;

    status = transient_build_schedule(spec, &increment_count, &schedule_dt,
                                      &schedule_time, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    free_index = (ccx_int *)malloc(node_count * sizeof(*free_index));
    fixed = (unsigned char *)calloc(node_count, sizeof(*fixed));
    temp_old = (double *)calloc(node_count, sizeof(*temp_old));
    temp_new = (double *)calloc(node_count, sizeof(*temp_new));
    load = (double *)calloc(node_count, sizeof(*load));
    if (free_index == NULL || fixed == NULL || temp_old == NULL ||
        temp_new == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配瞬态热传导节点数组失败");
        status = error->code;
        goto cleanup;
    }
    for (size_t i = 0; i < node_count; ++i) {
        free_index[i] = CCX_INDEX_NONE;
        temp_old[i] = model->nodes[i].initial_temperature;
        temp_new[i] = temp_old[i];
    }
    for (size_t i = 0; i < (size_t)spec->thermal_boundary_count; ++i) {
        const CcxThermalBoundary *boundary = &spec->thermal_boundaries[i];

        fixed[boundary->node_index] = 1;
    }
    for (size_t i = 0; i < node_count; ++i) {
        if (model->nodes[i].internal) {
            fixed[i] = 1;
        }
    }
    for (size_t i = 0; i < node_count; ++i) {
        if (!fixed[i]) {
            free_index[i] = free_count++;
        }
    }
    rhs = (double *)calloc(free_count > 0 ? (size_t)free_count : 1,
                           sizeof(*rhs));
    free_solution =
        (double *)calloc(free_count > 0 ? (size_t)free_count : 1,
                         sizeof(*free_solution));
    residual =
        (double *)calloc(free_count > 0 ? (size_t)free_count : 1,
                         sizeof(*residual));
    diagonal =
        (double *)calloc(free_count > 0 ? (size_t)free_count : 1,
                         sizeof(*diagonal));
    if (rhs == NULL || free_solution == NULL || residual == NULL ||
        diagonal == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配瞬态热传导方程向量失败");
        status = error->code;
        goto cleanup;
    }
    status = transient_assemble_matrices(
        model, spec, &k_entries, &k_count, &k_capacity, &c_entries, &c_count,
        &c_capacity, error);
    if (status != CCX_OK) {
        goto cleanup;
    }

    result->element_ip_offset =
        (ccx_int *)calloc(element_count + 1, sizeof(ccx_int));
    result->element_ip_count =
        (int *)calloc(element_count > 0 ? element_count : 1, sizeof(int));
    if (result->element_ip_offset == NULL ||
        result->element_ip_count == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配瞬态热传导结果布局失败");
        status = error->code;
        goto cleanup;
    }
    for (size_t i = 0; i < element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(model->elements[i].type);

        result->element_ip_offset[i] = (ccx_int)total_ip;
        result->element_ip_count[i] = info->integration_point_count;
        total_ip += (size_t)info->integration_point_count;
    }
    result->element_ip_offset[element_count] = (ccx_int)total_ip;
    if (total_ip > 0 &&
        (size_t)increment_count > SIZE_MAX / total_ip / 3) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "瞬态热传导积分点历史数量过多");
        status = error->code;
        goto cleanup;
    }
    if ((size_t)increment_count > SIZE_MAX / node_count) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "瞬态热传导增量历史数量过多");
        status = error->code;
        goto cleanup;
    }
    result->increment_times =
        (double *)calloc((size_t)increment_count, sizeof(double));
    result->increment_temperatures = (double *)calloc(
        (size_t)increment_count * node_count, sizeof(double));
    result->increment_heat_generation = (double *)calloc(
        (size_t)increment_count * node_count, sizeof(double));
    result->increment_element_fluxes = (double *)calloc(
        (size_t)increment_count * (total_ip > 0 ? total_ip * 3 : 1),
        sizeof(double));
    if (result->increment_times == NULL ||
        result->increment_temperatures == NULL ||
        result->increment_heat_generation == NULL ||
        result->increment_element_fluxes == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配瞬态热传导增量历史失败");
        status = error->code;
        goto cleanup;
    }
    result->transient = 1;
    result->increment_count = increment_count;
    result->node_count = model->node_count;
    result->element_count = model->element_count;
    result->free_dof_count = free_count;
    result->time = schedule_time[increment_count - 1];

    for (ccx_int inc = 0; inc < increment_count; ++inc) {
        double dt = schedule_dt[inc];
        double new_time = schedule_time[inc];
        double reltime = new_time / spec->heat_time_period;
        double max_for_step = 0.0;
        CcxSolverInfo solver_info;
        size_t ci;

        if (inc + 1 == increment_count) {
            reltime = 1.0;
        }
        memset(temp_new, 0, node_count * sizeof(*temp_new));
        for (size_t i = 0; i < (size_t)spec->thermal_boundary_count; ++i) {
            const CcxThermalBoundary *boundary =
                &spec->thermal_boundaries[i];
            double initial =
                model->nodes[boundary->node_index].initial_temperature;
            double value;

            if (ramped) {
                value = initial + (boundary->value - initial) * reltime;
            } else {
                value = boundary->value;
            }
            temp_new[boundary->node_index] = value;
        }
        memset(load, 0, node_count * sizeof(*load));
        status = transient_assemble_loads(model, spec, reltime, ramped,
                                          temp_new, load, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (free_count > 0) {
            memset(rhs, 0, (size_t)free_count * sizeof(*rhs));
            memset(residual, 0, (size_t)free_count * sizeof(*residual));
            for (size_t i = 0; i < node_count; ++i) {
                if (!fixed[i]) {
                    rhs[free_index[i]] = load[i];
                }
            }
        }
        work_count = 0;
        for (ci = 0; ci < k_count; ++ci) {
            ccx_int row = k_entries[ci].row;
            ccx_int col = k_entries[ci].col;
            double value = k_entries[ci].value;

            if (fixed[row]) {
                continue;
            }
            if (fixed[col]) {
                rhs[free_index[row]] -= value * temp_new[col];
            } else {
                status = transient_matrix_add(
                    &work_entries, &work_count, &work_capacity,
                    free_index[row], free_index[col], value, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        }
        for (ci = 0; ci < c_count; ++ci) {
            ccx_int row = c_entries[ci].row;
            ccx_int col = c_entries[ci].col;
            double cdt = c_entries[ci].value / dt;

            if (fixed[row]) {
                continue;
            }
            /*
             * 与旧程序自由/固定温度自由度质量耦合处理一致：固定温度
             * 自由度不参与热容矩阵历史项，也不将其耦合质量项移入右端。
             */
            if (fixed[col]) {
                continue;
            }
            rhs[free_index[row]] += cdt * temp_old[col];
            status = transient_matrix_add(
                &work_entries, &work_count, &work_capacity,
                free_index[row], free_index[col], cdt, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (free_count > 0) {
            double max_diag = 0.0;
            double limit_diag;

            memset(diagonal, 0, (size_t)free_count * sizeof(*diagonal));
            for (ci = 0; ci < work_count; ++ci) {
                if (work_entries[ci].row == work_entries[ci].col) {
                    diagonal[work_entries[ci].row] += work_entries[ci].value;
                }
            }
            for (size_t i = 0; i < (size_t)free_count; ++i) {
                double value = fabs(diagonal[i]);

                if (value > max_diag) {
                    max_diag = value;
                }
            }
            limit_diag = max_diag * 1.0e-14;
            for (size_t i = 0; i < node_count; ++i) {
                if (!fixed[i] &&
                    fabs(diagonal[free_index[i]]) <= limit_diag) {
                    ccx_error_set(
                        error, CCX_ERR_SOLVER, 0,
                        "瞬态热传导刚度矩阵奇异：存在未连接或零热容的"
                        "温度自由度（节点 %" PRId64 "）", model->nodes[i].id);
                    status = error->code;
                    goto cleanup;
                }
            }
            memset(&solver_info, 0, sizeof(solver_info));
            status = ccx_solver_spooles_solve(
                free_count, work_entries, work_count, rhs, free_solution,
                &solver_info, error);
            if (status != CCX_OK) {
                if (error->code == CCX_ERR_SOLVER) {
                    char original[512];

                    snprintf(original, sizeof(original), "%.380s",
                             error->message);
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "瞬态热传导温度方程组奇异或无解：%s",
                                  original);
                }
                status = error->code;
                goto cleanup;
            }
            for (size_t i = 0; i < node_count; ++i) {
                if (!fixed[i]) {
                    temp_new[i] = free_solution[free_index[i]];
                    if (!isfinite(temp_new[i])) {
                        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                      "瞬态热传导温度解包含非有限数");
                        status = error->code;
                        goto cleanup;
                    }
                }
            }
            memset(residual, 0, (size_t)free_count * sizeof(*residual));
            for (ci = 0; ci < work_count; ++ci) {
                residual[work_entries[ci].row] +=
                    work_entries[ci].value *
                    free_solution[work_entries[ci].col];
            }
            for (size_t i = 0; i < (size_t)free_count; ++i) {
                double value = fabs(residual[i] - rhs[i]);

                if (value > max_for_step) {
                    max_for_step = value;
                }
            }
            if (max_for_step > max_residual) {
                max_residual = max_for_step;
            }
        }
        memcpy(result->increment_temperatures +
                   (size_t)inc * node_count,
               temp_new, node_count * sizeof(*temp_new));
        result->increment_times[inc] = new_time;
        status = transient_compute_fields(model, result, temp_new, inc,
                                          error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        memcpy(temp_old, temp_new, node_count * sizeof(*temp_old));
    }
    result->max_free_residual = max_residual;
    result->temperatures =
        (double *)malloc(node_count * sizeof(*result->temperatures));
    result->heat_generation =
        (double *)calloc(node_count, sizeof(*result->heat_generation));
    result->element_fluxes =
        (double *)calloc(total_ip > 0 ? total_ip * 3 : 1,
                         sizeof(*result->element_fluxes));
    if (result->temperatures == NULL || result->heat_generation == NULL ||
        result->element_fluxes == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配瞬态热传导最终结果数组失败");
        status = error->code;
        goto cleanup;
    }
    memcpy(result->temperatures,
           result->increment_temperatures +
               (size_t)(increment_count - 1) * node_count,
           node_count * sizeof(*result->temperatures));
    memcpy(result->heat_generation,
           result->increment_heat_generation +
               (size_t)(increment_count - 1) * node_count,
           node_count * sizeof(*result->heat_generation));
    memcpy(result->element_fluxes,
           result->increment_element_fluxes +
               (size_t)(increment_count - 1) * total_ip * 3,
           total_ip * 3 * sizeof(*result->element_fluxes));
    status = CCX_OK;

cleanup:
    free(diagonal);
    free(work_entries);
    free(c_entries);
    free(k_entries);
    free(schedule_time);
    free(schedule_dt);
    free(residual);
    free(free_solution);
    free(rhs);
    free(load);
    free(temp_new);
    free(temp_old);
    free(fixed);
    free(free_index);
    return status;
}
