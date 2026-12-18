/*
 * 模态存储与模态动力分析：analysis_modal 源文件。
 * 该模块在 *FREQUENCY,STORAGE=YES 分析步之后读取存储的质量归一化特征模态，
 * 按模态坐标精确积分模态动力方程，并生成与既有动力学相同结构的时间快照结果。
 */

#include "dynamics_internal.h"
#include "analysis_modal_base.h"
#include "analysis_modal_internal.h"

/*
 * 判断模型中是否包含阻尼器单元。
 * model：模型。
 * 返回值：存在 DASHPOTA/DASHPOT1/DASHPOT2 时返回 1，否则返回 0。
 */
static int modal_model_has_dashpot(const CcxModel *model)
{
    size_t i;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(model->elements[i].type);
        if (info != NULL && info->category == CCX_CATEGORY_DASHPOT) {
            return 1;
        }
    }
    return 0;
}

/*
 * 清除频率存储步求解副本中的全部输出请求，避免模态动力步输出分量影响
 * 特征值求解（例如 V/RF/ENER 分量在模态步不支持）。
 * spec：待修改的分析请求副本；model：模型。
 */
static void modal_clear_frequency_outputs(CcxAnalysisSpec *spec,
                                          const CcxModel *model)
{
    (void)model;
    spec->node_file_u = 0;
    spec->node_file_rot = 0;
    spec->node_file_nt = 0;
    spec->node_file_rf = 0;
    spec->node_file_pu = 0;
    spec->node_file_v = 0;
    spec->node_file_frequency = 1;
    spec->node_file_nset[0] = '\0';
    spec->el_file_s = 0;
    spec->el_file_section_forces = 0;
    spec->el_file_e = 0;
    spec->el_file_the = 0;
    spec->el_file_me = 0;
    spec->el_file_phs = 0;
    spec->el_file_peeq = 0;
    spec->el_file_noe = 0;
    spec->el_file_ener = 0;
    spec->el_file_frequency = 1;
    spec->el_file_elset[0] = '\0';
    spec->el_file_nset[0] = '\0';
    spec->node_print_u = 0;
    spec->node_print_rot = 0;
    spec->node_print_nt = 0;
    spec->node_print_rf = 0;
    spec->node_print_totals = 0;
    spec->node_print_global = 0;
    spec->node_print_v = 0;
    spec->el_print_s = 0;
    spec->el_print_e = 0;
    spec->el_print_me = 0;
    spec->el_print_peeq = 0;
    spec->el_print_cent = 0;
    spec->el_print_coord = 0;
    spec->el_print_ener = 0;
    spec->el_print_else = 0;
    spec->el_print_elke = 0;
    spec->el_print_evol = 0;
    spec->el_print_totals = 0;
    spec->el_print_global = 0;
    spec->node_print_frequency = 1.0;
    spec->el_print_frequency = 1.0;
    spec->node_print_nset[0] = '\0';
    spec->node_print_timepoints[0] = '\0';
    spec->node_print_request_count = 0;
    spec->el_print_elset[0] = '\0';
    spec->contact_file_cdisp = 0;
    spec->contact_file_cstress = 0;
    spec->contact_file_cels = 0;
    spec->contact_file_frequency = 0.0;
    spec->contact_file_nset[0] = '\0';
    spec->contact_print_cdis = 0;
    spec->contact_print_cstr = 0;
    spec->contact_print_cels = 0;
    spec->contact_print_cnum = 0;
    spec->contact_print_cf = 0;
    spec->contact_print_cfn = 0;
    spec->contact_print_cfs = 0;
    spec->contact_print_totals = 0;
    spec->section_prints = NULL;
    spec->section_print_count = 0;
    spec->section_print_capacity = 0;
    spec->contact_print_frequency = 0.0;
    spec->contact_print_slave[0] = '\0';
    spec->contact_print_master[0] = '\0';
    spec->contact_print_nset[0] = '\0';
}

/*
 * 判断单元是否属于 *EL PRINT 总量输出的 ELSET 选择集合。
 * model：模型；spec：分析请求；element_index：单元索引；selected：输出是否选中；
 * error：错误对象。空 ELSET 选择全部单元，集合不存在时报错。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int modal_energy_element_selected(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         ccx_int element_index,
                                         int *selected, CcxError *error)
{
    ccx_int set_index;
    size_t i;

    if (spec->el_print_elset[0] == '\0') {
        *selected = 1;
        return CCX_OK;
    }
    set_index = ccx_model_find_element_set(model, spec->el_print_elset);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元打印集合不存在");
        return error->code;
    }
    *selected = 0;
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        if (model->elements[element_index].id ==
            model->element_sets[set_index].ids[i]) {
            *selected = 1;
            break;
        }
    }
    return CCX_OK;
}

/*
 * 计算一个时间快照下所选 ELSET 单元的逐单元与总内能、动能和体积。
 * 内能为 0.5*u^T*K_e*u，动能为 0.5*v^T*M_e*v，分别用单元局部刚度/一致
 * 质量矩阵积分；体积仅支持三维实体单元，按实体几何积分得到。逐单元数组
 * 可选（未请求对应项时为 NULL），未选中单元写 0；总量为选中单元之和。
 * model：模型；spec：分析请求；u、v：快照整体位移和速度，长度 6*node_count；
 * internal、kinetic、volume：输出总量；element_internal、element_kinetic、
 * element_volume：逐单元输出数组（长度 element_count，可为 NULL）；
 * stiffness、mass：局部矩阵工作缓冲；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int modal_snapshot_energy_totals(const CcxModel *model,
                                        const CcxAnalysisSpec *spec,
                                        const double *u, const double *v,
                                        double *internal, double *kinetic,
                                        double *volume,
                                        double *element_internal,
                                        double *element_kinetic,
                                        double *element_volume,
                                        double *stiffness, double *mass,
                                        CcxError *error)
{
    size_t i;
    int status;

    *internal = 0.0;
    *kinetic = 0.0;
    *volume = 0.0;
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int selected = 0;
        int local_count;
        int dof_per_node;
        int p;
        int q;

        if (info != NULL && info->category == CCX_CATEGORY_DCOUP) {
            if (element_internal != NULL) {
                element_internal[i] = 0.0;
            }
            if (element_kinetic != NULL) {
                element_kinetic[i] = 0.0;
            }
            if (element_volume != NULL) {
                element_volume[i] = 0.0;
            }
            continue;
        }
        status = modal_energy_element_selected(
            model, spec, (ccx_int)i, &selected, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!selected) {
            if (element_internal != NULL) {
                element_internal[i] = 0.0;
            }
            if (element_kinetic != NULL) {
                element_kinetic[i] = 0.0;
            }
            if (element_volume != NULL) {
                element_volume[i] = 0.0;
            }
            continue;
        }
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "总量输出遇到无效单元类型");
            return error->code;
        }
        dof_per_node = info->dof_per_node;
        local_count = element->node_count * dof_per_node;
        if (spec->el_print_else || spec->el_print_elke) {
            status = dyn_element_local_matrices(
                model, element, spec->el_print_else ? stiffness : NULL,
                spec->el_print_elke ? mass : NULL, NULL, 0, NULL, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (spec->el_print_else) {
            double energy = 0.0;

            for (p = 0; p < local_count; ++p) {
                ccx_int node = element->node_index[p / dof_per_node];
                ccx_int dof = node * 6 + (p % dof_per_node);
                double row = 0.0;
                double up = u[dof];

                for (q = 0; q < local_count; ++q) {
                    ccx_int node_q = element->node_index[q / dof_per_node];
                    ccx_int dof_q = node_q * 6 + (q % dof_per_node);
                    row += stiffness[p * local_count + q] * u[dof_q];
                }
                energy += up * row;
            }
            *internal += 0.5 * energy;
            if (element_internal != NULL) {
                element_internal[i] = 0.5 * energy;
            }
        }
        if (spec->el_print_elke) {
            double energy = 0.0;

            for (p = 0; p < local_count; ++p) {
                ccx_int node = element->node_index[p / dof_per_node];
                ccx_int dof = node * 6 + (p % dof_per_node);
                double row = 0.0;
                double vp = v[dof];

                for (q = 0; q < local_count; ++q) {
                    ccx_int node_q = element->node_index[q / dof_per_node];
                    ccx_int dof_q = node_q * 6 + (q % dof_per_node);
                    row += mass[p * local_count + q] * v[dof_q];
                }
                energy += vp * row;
            }
            *kinetic += 0.5 * energy;
            if (element_kinetic != NULL) {
                element_kinetic[i] = 0.5 * energy;
            }
        }
        if (spec->el_print_evol) {
            double coordinates[CCX_MAX_ELEMENT_NODES][3];
            CcxSolidGeometry geometry;
            const CcxQuadratureRule *rule;
            int node;
            size_t point;
            double element_value = 0.0;

            if (info->category != CCX_CATEGORY_SOLID ||
                info->dimension != 3 ||
                ccx_element_type_is_axisymmetric(info->type)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "EVOL 总体积仅支持三维实体单元：%" PRId64,
                              element->id);
                return error->code;
            }
            for (node = 0; node < element->node_count; ++node) {
                const CcxNode *model_node =
                    &model->nodes[element->node_index[node]];
                coordinates[node][0] = model_node->xyz[0];
                coordinates[node][1] = model_node->xyz[1];
                coordinates[node][2] = model_node->xyz[2];
            }
            status = ccx_solid_geometry_init(
                element->type, (const double (*)[3])coordinates,
                element->node_count, 1.0, &geometry, error);
            if (status != CCX_OK) {
                return status;
            }
            rule = ccx_solid_quadrature(element->type);
            if (rule == NULL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "实体单元积分规则缺失：%" PRId64, element->id);
                return error->code;
            }
            for (point = 0; point < (size_t)rule->point_count; ++point) {
                CcxSolidShape shape;

                status = ccx_solid_shape_evaluate(
                    &geometry, &rule->points[point], &shape, error);
                if (status != CCX_OK) {
                    return status;
                }
                element_value += rule->points[point].weight *
                                 shape.jacobian_det;
            }
            *volume += element_value;
            if (element_volume != NULL) {
                element_volume[i] = element_value;
            }
        }
    }
    return CCX_OK;
}

/*
 * 按快照所属模态动力步号选择该步的有效分析请求配置。
 * spec：完整分析请求（当前步字段保存最后一个模态动力步，存在
 * has_previous_modal_dynamic 时 previous_modal_dynamic 保存前一步）；
 * step_number：快照所属分析步号；effective：输出请求副本，调用者拥有。
 * 不修改 spec；未找到前一步时直接复制当前请求。
 */
static void modal_select_step_spec(const CcxAnalysisSpec *spec,
                                   int step_number,
                                   CcxAnalysisSpec *effective)
{
    *effective = *spec;
    if (spec->has_previous_modal_dynamic && step_number == 2) {
        ccx_analysis_modal_step_apply(effective,
                                      &spec->previous_modal_dynamic);
    }
}

/*
 * 为模态动力结果的全部快照填充所选 ELSET 的总内能、总动能和总体积数组，
 * 并在 TOTALS=YES 时同时填充逐单元数组（按快照连续存放，长度
 * element_count*dynamic_output_count；仅请求对应项时分配）。多步模态动力
 * 按各快照所属分析步选择该步的能量输出请求。
 * model：模型；spec：分析请求；result：模态动力结果；error：错误对象。
 * 未请求任何总量项时直接返回；内存不足或计算失败返回相应错误码。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int modal_fill_energy_totals(const CcxModel *model,
                                    const CcxAnalysisSpec *spec,
                                    CcxStaticResult *result,
                                    CcxError *error)
{
    size_t count = (size_t)result->dynamic_output_count;
    size_t element_count = (size_t)model->element_count;
    size_t element_total = count * element_count;
    size_t snapshot;
    size_t matrix_size = (size_t)CCX_MAX_ELEMENT_DOFS *
                         (size_t)CCX_MAX_ELEMENT_DOFS;
    double *stiffness = NULL;
    double *mass = NULL;
    int status = CCX_OK;
    int has_prev = spec->has_previous_modal_dynamic;
    int any_else = spec->el_print_else ||
                   (has_prev &&
                    spec->previous_modal_dynamic.el_print_else);
    int any_elke = spec->el_print_elke ||
                   (has_prev &&
                    spec->previous_modal_dynamic.el_print_elke);
    int any_evol = spec->el_print_evol ||
                   (has_prev &&
                    spec->previous_modal_dynamic.el_print_evol);
    int any_element_else =
        (spec->el_print_totals == 1 && spec->el_print_else) ||
        (has_prev && spec->previous_modal_dynamic.el_print_totals == 1 &&
         spec->previous_modal_dynamic.el_print_else);
    int any_element_elke =
        (spec->el_print_totals == 1 && spec->el_print_elke) ||
        (has_prev && spec->previous_modal_dynamic.el_print_totals == 1 &&
         spec->previous_modal_dynamic.el_print_elke);
    int any_element_evol =
        (spec->el_print_totals == 1 && spec->el_print_evol) ||
        (has_prev && spec->previous_modal_dynamic.el_print_totals == 1 &&
         spec->previous_modal_dynamic.el_print_evol);

    if (!any_else && !any_elke && !any_evol) {
        return CCX_OK;
    }
    if (result->dynamic_displacements == NULL ||
        result->dynamic_velocities == NULL ||
        result->dynamic_output_count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "模态动力快照缺失，无法计算总量输出");
        return error->code;
    }
    if (any_else) {
        result->dynamic_total_internal_energy =
            (double *)calloc(count, sizeof(double));
        if (result->dynamic_total_internal_energy == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配总内能数组失败");
            return error->code;
        }
    }
    if (any_elke) {
        result->dynamic_total_kinetic_energy =
            (double *)calloc(count, sizeof(double));
        if (result->dynamic_total_kinetic_energy == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配总动能数组失败");
            return error->code;
        }
    }
    if (any_evol) {
        result->dynamic_total_volume =
            (double *)calloc(count, sizeof(double));
        if (result->dynamic_total_volume == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配总体积数组失败");
            return error->code;
        }
    }
    if (any_element_else) {
        result->dynamic_element_internal_energy =
            (double *)calloc(element_total, sizeof(double));
        if (result->dynamic_element_internal_energy == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配逐单元内能数组失败");
            return error->code;
        }
    }
    if (any_element_elke) {
        result->dynamic_element_kinetic_energy =
            (double *)calloc(element_total, sizeof(double));
        if (result->dynamic_element_kinetic_energy == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配逐单元动能数组失败");
            return error->code;
        }
    }
    if (any_element_evol) {
        result->dynamic_element_volume =
            (double *)calloc(element_total, sizeof(double));
        if (result->dynamic_element_volume == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配逐单元体积数组失败");
            return error->code;
        }
    }
    if (any_else) {
        stiffness = (double *)malloc(matrix_size * sizeof(double));
        if (stiffness == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配总量刚度缓冲失败");
            return error->code;
        }
    }
    if (any_elke) {
        mass = (double *)malloc(matrix_size * sizeof(double));
        if (mass == NULL) {
            free(stiffness);
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配总量质量缓冲失败");
            return error->code;
        }
    }
    for (snapshot = 0; snapshot < count; ++snapshot) {
        size_t base = snapshot * (size_t)model->node_count * 6;
        size_t element_base = snapshot * element_count;
        double internal = 0.0;
        double kinetic = 0.0;
        double volume = 0.0;
        int step_number =
            (result->dynamic_step_numbers != NULL)
                ? result->dynamic_step_numbers[snapshot]
                : result->dynamic_step_number;
        CcxAnalysisSpec effective;

        modal_select_step_spec(spec, step_number, &effective);
        if (!effective.el_print_else && !effective.el_print_elke &&
            !effective.el_print_evol) {
            continue;
        }
        status = modal_snapshot_energy_totals(
            model, &effective, &result->dynamic_displacements[base],
            &result->dynamic_velocities[base], &internal, &kinetic, &volume,
            (result->dynamic_element_internal_energy != NULL &&
             effective.el_print_else && effective.el_print_totals == 1)
                ? &result->dynamic_element_internal_energy[element_base]
                : NULL,
            (result->dynamic_element_kinetic_energy != NULL &&
             effective.el_print_elke && effective.el_print_totals == 1)
                ? &result->dynamic_element_kinetic_energy[element_base]
                : NULL,
            (result->dynamic_element_volume != NULL &&
             effective.el_print_evol && effective.el_print_totals == 1)
                ? &result->dynamic_element_volume[element_base]
                : NULL,
            stiffness, mass, error);
        if (status != CCX_OK) {
            break;
        }
        if (result->dynamic_total_internal_energy != NULL) {
            result->dynamic_total_internal_energy[snapshot] = internal;
        }
        if (result->dynamic_total_kinetic_energy != NULL) {
            result->dynamic_total_kinetic_energy[snapshot] = kinetic;
        }
        if (result->dynamic_total_volume != NULL) {
            result->dynamic_total_volume[snapshot] = volume;
        }
    }
    free(mass);
    free(stiffness);
    return status;
}

/*
 * 构造模态动力所需的最小动力系统：活动自由度掩码、固定掩码、自由方程
 * 映射和按振幅分组的载荷向量；不装配全局刚度/质量稀疏矩阵。
 * model：模型；spec：分析请求；system：输出动力系统；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int modal_build_system(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              CcxDynamicSystem *system, CcxError *error)
{
    ccx_int global_dof_count = model->node_count * 6;
    size_t global_dof_size = (size_t)global_dof_count;
    size_t i;
    int a;
    int status;

    memset(system, 0, sizeof(*system));
    system->node_count = model->node_count;
    system->global_dof_count = global_dof_count;
    system->rayleigh_alpha = spec->rayleigh_alpha;
    system->rayleigh_beta = spec->rayleigh_beta;
    status = ccx_analysis_build_active_mask(model, &system->active, error);
    if (status != CCX_OK) {
        return status;
    }
    system->fixed = (unsigned char *)calloc(
        global_dof_size > 0 ? global_dof_size : 1, sizeof(*system->fixed));
    if (system->fixed == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配模态动力固定自由度掩码失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        ccx_int node = model->constraints[i].node_index;
        for (a = 0; a < 6; ++a) {
            if ((model->constraints[i].dof_mask &
                 (1U << (unsigned int)a)) != 0) {
                system->fixed[node * 6 + a] = 1;
            }
        }
    }
    status = dyn_build_dof_map(model, system->active, system->fixed,
                               &system->free_index, &system->expansions,
                               &system->free_count, error);
    if (status != CCX_OK) {
        return status;
    }
    status = dyn_build_load_set(model, system, &system->loads, error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;
}

/*
 * 用各单元局部一致质量矩阵计算整体向量 M*u0 与 M*v0。
 * model：模型；u0、v0：长度 6*node_count 的整体初始位移/速度；
 * mu、mv：输出长度 6*node_count 的整体质量乘积向量；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int modal_mass_times_vectors(const CcxModel *model, const double *u0,
                                    const double *v0, double *mu, double *mv,
                                    CcxError *error)
{
    size_t element_index;
    size_t matrix_size = (size_t)CCX_MAX_ELEMENT_DOFS *
                         (size_t)CCX_MAX_ELEMENT_DOFS;
    double *local_mass = NULL;
    double *local_u = NULL;
    double *local_v = NULL;
    ccx_int *global_dof = NULL;
    int status = CCX_OK;

    local_mass = (double *)malloc(matrix_size * sizeof(*local_mass));
    local_u = (double *)malloc((size_t)CCX_MAX_ELEMENT_DOFS * sizeof(*local_u));
    local_v = (double *)malloc((size_t)CCX_MAX_ELEMENT_DOFS * sizeof(*local_v));
    global_dof = (ccx_int *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                   sizeof(*global_dof));
    if (local_mass == NULL || local_u == NULL || local_v == NULL ||
        global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配模态动力初始质量投影数组失败");
        status = error->code;
        goto cleanup;
    }
    memset(mu, 0, (size_t)model->node_count * 6 * sizeof(*mu));
    memset(mv, 0, (size_t)model->node_count * 6 * sizeof(*mv));
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int local_count = element->node_count * info->dof_per_node;
        int p;
        int q;

        if (info->category == CCX_CATEGORY_DCOUP) {
            continue;
        }
        status = dyn_element_local_matrices(model, element, NULL, local_mass,
                                            NULL, 0, NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        dyn_element_global_dofs(element, global_dof);
        for (p = 0; p < local_count; ++p) {
            local_u[p] = u0[global_dof[p]];
            local_v[p] = v0[global_dof[p]];
        }
        for (p = 0; p < local_count; ++p) {
            double sum_u = 0.0;
            double sum_v = 0.0;
            for (q = 0; q < local_count; ++q) {
                double mass_value = local_mass[p * local_count + q];
                sum_u += mass_value * local_u[q];
                sum_v += mass_value * local_v[q];
            }
            mu[global_dof[p]] += sum_u;
            mv[global_dof[p]] += sum_v;
        }
    }
    status = CCX_OK;

cleanup:
    free(global_dof);
    free(local_v);
    free(local_u);
    free(local_mass);
    return status;
}

/*
 * 计算各阶模态坐标的初始位移和初始速度 q_i=phi_i^T M u0、qdot_i=phi_i^T M v0。
 * model：模型；spec：分析请求；system：动力系统；modes：质量归一化模态结果；
 * u_free、v_free：自由方程初始位移/速度；q、v：输出模态初始坐标和速度；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int modal_initial_coordinates(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     const CcxDynamicSystem *system,
                                     const CcxEigenResult *modes,
                                     double *u_free, double *v_free,
                                     double *q, double *v, CcxError *error)
{
    size_t global_dof_count = (size_t)model->node_count * 6;
    double *u0 = NULL;
    double *v0 = NULL;
    double *mu = NULL;
    double *mv = NULL;
    ccx_int mode;
    size_t d;
    int status;

    if (spec->initial_displacement_count == 0 &&
        spec->initial_velocity_count == 0) {
        memset(q, 0, (size_t)modes->mode_count * sizeof(*q));
        memset(v, 0, (size_t)modes->mode_count * sizeof(*v));
        return CCX_OK;
    }
    status = dyn_prepare_initial_state(model, spec, system, 0, u_free, v_free,
                                       error);
    if (status != CCX_OK) {
        return status;
    }
    u0 = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                          sizeof(*u0));
    v0 = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                          sizeof(*v0));
    mu = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                          sizeof(*mu));
    mv = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                          sizeof(*mv));
    if (u0 == NULL || v0 == NULL || mu == NULL || mv == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配模态初始坐标投影数组失败");
        status = error->code;
        goto cleanup;
    }
    dyn_expand_free_vector(system, u_free, u0);
    dyn_expand_free_vector(system, v_free, v0);
    status = modal_mass_times_vectors(model, u0, v0, mu, mv, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (mode = 0; mode < modes->mode_count; ++mode) {
        const double *shape =
            &modes->mode_shapes[(size_t)mode * global_dof_count];
        double sum_q = 0.0;
        double sum_v = 0.0;
        for (d = 0; d < global_dof_count; ++d) {
            sum_q += shape[d] * mu[d];
            sum_v += shape[d] * mv[d];
        }
        q[mode] = sum_q;
        v[mode] = sum_v;
    }
    status = CCX_OK;

cleanup:
    free(mv);
    free(mu);
    free(v0);
    free(u0);
    return status;
}

/*
 * 将整体外载荷向量投影到各阶质量归一化模态得到广义力 phi_i^T F。
 * modes：模态结果；external：长度 global_dof_count 的整体外载荷；
 * mode_count：模态数；global_dof_count：整体自由度数；forces：输出广义力。
 */
void ccx_modal_project_forces(const CcxEigenResult *modes,
                              const double *external, ccx_int mode_count,
                              size_t global_dof_count, double *forces)
{
    ccx_int mode;
    size_t d;

    for (mode = 0; mode < mode_count; ++mode) {
        const double *shape =
            &modes->mode_shapes[(size_t)mode * global_dof_count];
        double sum = 0.0;
        for (d = 0; d < global_dof_count; ++d) {
            sum += shape[d] * external[d];
        }
        forces[mode] = sum;
    }
}

/*
 * 对单阶模态在一个时间增量内做精确解析积分。
 * 当 omega=0 时按刚体模态 q''=F(t) 积分；当 zeta=0 时用无阻尼线性载荷
 * 精确解；当 0<zeta<1 时用欠阻尼线性载荷精确解；当 zeta 接近 1 时用临界
 * 阻尼线性载荷精确解；当 zeta>1 时用过阻尼线性载荷精确解；载荷在增量内
 * 按两端值线性变化。
 * omega：模态角频率；zeta：模态阻尼比；h：时间增量；f0、f1：增量起止时刻
 * 广义力；q、v：输入为增量起点的模态位移/速度，输出为终点的模态位移/速度；
 * a：输出终点模态加速度；error：错误对象。返回值：成功返回 CCX_OK。
 */
int ccx_modal_integrate_step(double omega, double zeta, double h, double f0,
                             double f1, double *q, double *v, double *a,
                             CcxError *error)
{
    double q0 = *q;
    double v0 = *v;
    double b = (f1 - f0) / h;
    double q1;
    double v1;

    if (!isfinite(zeta) || zeta < 0.0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "模态阻尼比无效");
        return error->code;
    }
    if (omega <= 1.0e-12) {
        q1 = q0 + v0 * h + h * h * (2.0 * f0 + f1) / 6.0;
        v1 = v0 + h * (f0 + 0.5 * (f1 - f0));
        *q = q1;
        *v = v1;
        *a = f1;
        return CCX_OK;
    }
    if (zeta <= 1.0e-15) {
        double omega2 = omega * omega;
        double ca = q0 - f0 / omega2;
        double cb = (v0 - b / omega2) / omega;
        double c = cos(omega * h);
        double s = sin(omega * h);
        q1 = f1 / omega2 + ca * c + cb * s;
        v1 = b / omega2 + omega * (-ca * s + cb * c);
        *q = q1;
        *v = v1;
        *a = f1 - omega2 * q1;
        return CCX_OK;
    }
    if (zeta < 1.0 - 1.0e-6) {
        double damping = zeta * omega;
        double omega_d = omega * sqrt(1.0 - zeta * zeta);
        double omega2 = omega * omega;
        double particular_b = b / omega2;
        double particular_a =
            f0 / omega2 - 2.0 * zeta * b / (omega2 * omega);
        double ca = q0 - particular_a;
        double cb = (v0 - particular_b + damping * ca) / omega_d;
        double c = cos(omega_d * h);
        double s = sin(omega_d * h);
        double decay = exp(-damping * h);
        double rdot;

        q1 = particular_a + particular_b * h + decay * (ca * c + cb * s);
        rdot = decay * ((-damping * ca + omega_d * cb) * c +
                        (-damping * cb - omega_d * ca) * s);
        v1 = particular_b + rdot;
        *q = q1;
        *v = v1;
        *a = f1 - 2.0 * damping * v1 - omega2 * q1;
        return CCX_OK;
    }
    if (zeta > 1.0 + 1.0e-6) {
        double damping = zeta * omega;
        double beta = omega * sqrt((zeta - 1.0) * (zeta + 1.0));
        double omega2 = omega * omega;
        double r2;
        double r1;
        double particular_b;
        double particular_a;
        double d0;
        double dv;
        double c1;
        double c2;
        double e1;
        double e2;

        if (!isfinite(damping) || !isfinite(beta) || !(beta > 0.0)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "模态过阻尼系数无效");
            return error->code;
        }
        r2 = -damping - beta;
        r1 = (r2 != 0.0) ? (omega2 / r2) : (-damping + beta);
        particular_b = b / omega2;
        particular_a =
            f0 / omega2 - 2.0 * damping * b / (omega2 * omega2);
        d0 = q0 - particular_a;
        dv = v0 - particular_b;
        c1 = (dv - r2 * d0) / (2.0 * beta);
        c2 = (r1 * d0 - dv) / (2.0 * beta);
        e1 = exp(r1 * h);
        e2 = exp(r2 * h);
        q1 = particular_a + particular_b * h + c1 * e1 + c2 * e2;
        v1 = particular_b + r1 * c1 * e1 + r2 * c2 * e2;
        *q = q1;
        *v = v1;
        *a = f1 - 2.0 * damping * v1 - omega2 * q1;
        return CCX_OK;
    }
    {
        double damping = omega;
        double omega2 = omega * omega;
        double particular_b = b / omega2;
        double particular_a =
            f0 / omega2 - 2.0 * b / (omega2 * omega);
        double c1 = q0 - particular_a;
        double c2 = v0 - particular_b + damping * c1;
        double decay = exp(-damping * h);

        q1 = particular_a + particular_b * h + (c1 + c2 * h) * decay;
        v1 = particular_b +
             (c2 - damping * c1 - damping * c2 * h) * decay;
        *q = q1;
        *v = v1;
        *a = f1 - 2.0 * damping * v1 - omega2 * q1;
        return CCX_OK;
    }
}

/*
 * 把各阶模态坐标合成为整体 6 自由度位移、速度和加速度向量。
 * modes：模态结果；mode_count：模态数；global_dof_count：整体自由度数；
 * q、v、a：模态位移、速度、加速度；u、vel、acc：输出整体状态向量。
 */
void ccx_modal_assemble_global(const CcxEigenResult *modes,
                               ccx_int mode_count, size_t global_dof_count,
                               const double *q, const double *v,
                               const double *a, double *u, double *vel,
                               double *acc)
{
    ccx_int mode;
    size_t d;

    memset(u, 0, global_dof_count * sizeof(*u));
    memset(vel, 0, global_dof_count * sizeof(*vel));
    memset(acc, 0, global_dof_count * sizeof(*acc));
    for (mode = 0; mode < mode_count; ++mode) {
        const double *shape =
            &modes->mode_shapes[(size_t)mode * global_dof_count];
        for (d = 0; d < global_dof_count; ++d) {
            double value = shape[d];
            u[d] += value * q[mode];
            vel[d] += value * v[mode];
            acc[d] += value * a[mode];
        }
    }
}

/*
 * 由整体状态提取自由方程向量（仅基本自由方程分量，约束依赖项由后续展开恢复）。
 * system：动力系统；global：整体向量；free_vector：输出自由方程向量。
 */
void ccx_modal_extract_free(const CcxDynamicSystem *system,
                            const double *global, double *free_vector)
{
    ccx_int g;

    for (g = 0; g < system->global_dof_count; ++g) {
        if (system->free_index[g] != CCX_INDEX_NONE) {
            free_vector[system->free_index[g]] = global[g];
        }
    }
}

/*
 * 按 *MODAL DAMPING、全局 *DAMPING Rayleigh 和模态频率确定各阶模态阻尼比。
 * 若当前步定义了 *MODAL DAMPING，则其 RAYLEIGH 数据行覆盖全局 *DAMPING，
 * 直接模态阻尼区间覆盖区间内模态、未覆盖模态阻尼比为零；若未定义
 * *MODAL DAMPING，则回退使用全局 *DAMPING 的 Rayleigh 系数。零频模态的
 * Rayleigh 阻尼比按零处理。
 * spec：分析请求；modes：频率模态结果；omega：各阶模态角频率；
 * zeta：输出长度 mode_count 的阻尼比数组；error：错误对象。
 * 返回值：成功返回 CCX_OK；直接阻尼模态号越界、阻尼比负或非有限、
 * Rayleigh 阻尼比无效或内存不足返回相应错误码。
 */
static int modal_build_damping(const CcxAnalysisSpec *spec,
                               const CcxEigenResult *modes,
                               const double *omega, double *zeta,
                               CcxError *error)
{
    ccx_int mode;

    if (spec->modal_damping_defined && !spec->modal_damping_rayleigh) {
        ccx_int range_index;

        for (mode = 0; mode < modes->mode_count; ++mode) {
            zeta[mode] = 0.0;
        }
        for (range_index = 0;
             range_index < spec->modal_damping_range_count; ++range_index) {
            const CcxModalDampingRange *range =
                &spec->modal_damping_ranges[range_index];
            ccx_int index;

            if (range->high_mode > modes->mode_count) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*MODAL DAMPING 模态号 %" PRId64
                              " 超过存储模态数量 %" PRId64,
                              range->high_mode, modes->mode_count);
                return error->code;
            }
            for (index = range->low_mode; index <= range->high_mode;
                 ++index) {
                zeta[index - 1] = range->zeta;
            }
        }
        for (mode = 0; mode < modes->mode_count; ++mode) {
            if (!isfinite(zeta[mode]) || zeta[mode] < 0.0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "模态阻尼比无效");
                return error->code;
            }
        }
        return CCX_OK;
    }
    {
        double alpha;
        double beta;

        if (spec->modal_damping_defined) {
            alpha = spec->modal_damping_alpha;
            beta = spec->modal_damping_beta;
        } else {
            alpha = spec->rayleigh_alpha;
            beta = spec->rayleigh_beta;
        }
        for (mode = 0; mode < modes->mode_count; ++mode) {
            double lambda = modes->eigenvalues[mode];
            double damping_ratio = 0.0;

            if (omega[mode] > 1.0e-12) {
                damping_ratio = (alpha + beta * lambda) / (2.0 * omega[mode]);
                if (!isfinite(damping_ratio) || damping_ratio < 0.0) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "模态 Rayleigh 阻尼比无效");
                    return error->code;
                }
            }
            zeta[mode] = damping_ratio;
        }
    }
    return CCX_OK;
}

/*
 * 校验模态动力模型与分析请求的公共前提条件。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：有效返回 CCX_OK，否则返回 CCX_ERR_UNSUPPORTED/模型错误。
 */
static int modal_validate_common(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 CcxError *error)
{
    int status;

    if (model == NULL || spec == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "模态动力分析参数为空");
        return error->code;
    }
    if (ccx_model_has_membrane(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "薄膜单元仅支持静力分析，暂不支持模态动力分析");
        return error->code;
    }
    if (ccx_model_has_c3d8i(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "C3D8I 不协调模式实体单元暂不支持模态动力分析");
        return error->code;
    }
    if (!spec->has_modal_dynamic) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "当前分析步不是 *MODAL DYNAMIC");
        return error->code;
    }
    if (!spec->previous_frequency_storage) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*MODAL DYNAMIC 需要前一个 *FREQUENCY,STORAGE=YES 分析步");
        return error->code;
    }
    if (spec->has_preload) {
        if (!spec->perturbation) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "模态动力暂不支持非扰动静力预载步作为初始状态");
            return error->code;
        }
    }
    if (spec->perturbation &&
        (spec->initial_displacement_count > 0 ||
         spec->initial_velocity_count > 0)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "扰动模态动力初始位移与速度取零，不支持 "
                      "*INITIAL CONDITIONS 位移/速度记录");
        return error->code;
    }
    if (spec->nlgeom) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态动力不支持 NLGEOM");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态动力不支持 *PLASTIC、*HYPERELASTIC 或 *HYPERFOAM");
        return error->code;
    }
    if (ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态动力不支持非线性弹簧 (*SPRING,NONLINEAR)");
        return error->code;
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态动力不支持接触或绑定");
        return error->code;
    }
    if (spec->temperature_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态动力不支持温度载荷");
        return error->code;
    }
    if (ccx_model_has_nonzero_constraint(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非零指定位移仅支持静力分析，模态动力只支持固定零位移");
        return error->code;
    }
    if (ccx_model_has_frequency_dependent_dashpot(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态动力不支持频率相关阻尼器表");
        return error->code;
    }
    if (modal_model_has_dashpot(model) &&
        (spec->steady_base_motion_count > 0 ||
         spec->steady_boundary_override_count > 0)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "阻尼器单元暂不支持与 *BASE MOTION 或步内 "
                      "*BOUNDARY,AMPLITUDE 组合");
        return error->code;
    }
    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;
}

/*
 * 为某一模态动力步新生成的快照记录所属分析步号并叠加总时间偏移。
 * result：模态动力结果；start_snapshot：本步开始前的快照数量；
 * time_offset：此前分析步累计总时间；step_number：本步分析步号；
 * error：错误对象。只修改本步新增快照的步号与显示时间。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int modal_annotate_snapshots(CcxStaticResult *result,
                                    ccx_int start_snapshot,
                                    double time_offset, int step_number,
                                    CcxError *error)
{
    ccx_int count = result->dynamic_output_count;
    ccx_int snapshot;
    int *new_numbers;

    if (count < start_snapshot) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "模态动力快照数量异常");
        return error->code;
    }
    if (count == start_snapshot) {
        return CCX_OK;
    }
    new_numbers = (int *)realloc(
        result->dynamic_step_numbers, (size_t)count * sizeof(*new_numbers));
    if (new_numbers == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "扩展模态动力快照步号数组失败");
        return error->code;
    }
    result->dynamic_step_numbers = new_numbers;
    for (snapshot = start_snapshot; snapshot < count; ++snapshot) {
        result->dynamic_step_numbers[snapshot] = step_number;
        result->dynamic_times[snapshot] += time_offset;
    }
    return CCX_OK;
}

/*
 * 执行一个模态动力分析步的精确模态坐标积分并追加结果快照。
 * model：本步模型副本（含本步载荷）；spec：本步有效分析请求；modes：频率步
 * 存储的模态结果；omega：各阶模态角频率；q、v：模态位移/速度坐标，第一步
 * 作为输出、后续步作为输入输出延续状态；time_offset：本步之前的累计总时间；
 * step_number：本步分析步号；use_initial_conditions：是否由初始条件计算模态
 * 初值；result：追加快照的模态动力结果；increment_out、min_step_out、
 * max_step_out：输出本步增量数及实际最小/最大时间步；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
/*
 * 判断分析请求当前模态动力步的节点打印块是否引用 TIME POINTS 集合。
 * spec：分析请求。返回值：存在引用返回 1，否则返回 0。
 */
static int modal_spec_has_timepoints(const CcxAnalysisSpec *spec)
{
    ccx_int i;

    if (spec->node_print_request_count > 0) {
        for (i = 0; i < spec->node_print_request_count; ++i) {
            if (spec->node_print_requests[i].timepoints[0] != '\0') {
                return 1;
            }
        }
        return 0;
    }
    return spec->node_print_timepoints[0] != '\0' ? 1 : 0;
}

/*
 * 判断模态动力步骤快照的节点打印请求是否引用 TIME POINTS 集合。
 * step：模态动力步骤快照。返回值：存在引用返回 1，否则返回 0。
 */
static int modal_step_has_timepoints(const CcxModalDynamicStep *step)
{
    ccx_int i;

    if (step->node_print_timepoints[0] != '\0') {
        return 1;
    }
    if (step->node_print_request_count > 0 &&
        step->node_print_requests != NULL) {
        for (i = 0; i < step->node_print_request_count; ++i) {
            if (step->node_print_requests[i].timepoints[0] != '\0') {
                return 1;
            }
        }
    }
    return 0;
}

/*
 * qsort 升序比较两个 double 时间值。
 * a、b：待比较元素地址。返回值：负数、零或正数。
 */
static int modal_compare_double(const void *a, const void *b)
{
    double va = *(const double *)a;
    double vb = *(const double *)b;

    if (va < vb) {
        return -1;
    }
    if (va > vb) {
        return 1;
    }
    return 0;
}

/*
 * 汇总当前分析请求所有节点打印块引用的 TIME POINTS 集合为升序去重时间点
 * 集合。单集合直接返回原集合指针；多集合合并到调用者提供的临时集合中。
 * spec：分析请求；out：输出时间点集合指针（可为 NULL）；temp：临时集合；
 * owned：输出 1 表示 temp.values 由调用者释放；error：错误对象。
 * 返回值：成功返回 CCX_OK，引用未知集合或内存不足返回相应错误码。
 */
static int modal_collect_timepoints(const CcxAnalysisSpec *spec,
                                    const CcxTimePointSet **out,
                                    CcxTimePointSet *temp, int *owned,
                                    CcxError *error)
{
    ccx_int i;
    ccx_int total = 0;
    ccx_int set_count = 0;
    const CcxTimePointSet *first = NULL;
    const CcxTimePointSet *sets[64];
    ccx_int set_indices[64];
    double *values = NULL;
    ccx_int unique = 0;

    memset(temp, 0, sizeof(*temp));
    *out = NULL;
    *owned = 0;
    if (spec->node_print_request_count > 0) {
        for (i = 0; i < spec->node_print_request_count; ++i) {
            const char *name = spec->node_print_requests[i].timepoints;
            ccx_int index;

            if (name[0] == '\0') {
                continue;
            }
            index = ccx_analysis_spec_find_time_point_set(spec, name);
            if (index == CCX_INDEX_NONE) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "模态动力引用了未知的时间点集");
                return error->code;
            }
            if (set_count >= 64) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "模态动力时间点集合数量过多");
                return error->code;
            }
            sets[set_count] = &spec->time_point_sets[index];
            set_indices[set_count] = index;
            total += sets[set_count]->count;
            ++set_count;
        }
    } else if (spec->node_print_timepoints[0] != '\0') {
        ccx_int index = ccx_analysis_spec_find_time_point_set(
            spec, spec->node_print_timepoints);

        if (index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "模态动力引用了未知的时间点集");
            return error->code;
        }
        sets[set_count] = &spec->time_point_sets[index];
        set_indices[set_count] = index;
        total = sets[set_count]->count;
        set_count = 1;
    }
    (void)set_indices;
    if (set_count == 0) {
        return CCX_OK;
    }
    first = sets[0];
    if (set_count == 1) {
        *out = first;
        return CCX_OK;
    }
    if (total <= 0) {
        *out = first;
        return CCX_OK;
    }
    values = (double *)malloc((size_t)total * sizeof(*values));
    if (values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配模态动力合并时间点数组失败");
        return error->code;
    }
    total = 0;
    for (i = 0; i < set_count; ++i) {
        ccx_int j;

        for (j = 0; j < sets[i]->count; ++j) {
            values[total++] = sets[i]->values[j];
        }
    }
    qsort(values, (size_t)total, sizeof(*values), modal_compare_double);
    for (i = 0; i < total; ++i) {
        if (unique == 0 || values[i] != values[unique - 1]) {
            values[unique++] = values[i];
        }
    }
    temp->values = values;
    temp->count = unique;
    temp->capacity = (size_t)total;
    snprintf(temp->name, sizeof(temp->name), "COMBINED");
    *out = temp;
    *owned = 1;
    return CCX_OK;
}

static int modal_run_step(const CcxModel *model,
                          const CcxAnalysisSpec *spec,
                          const CcxEigenResult *modes,
                          double *omega,
                          double *q, double *v,
                          double time_offset, int step_number,
                          int use_initial_conditions,
                          CcxStaticResult *result,
                          ccx_int *increment_out,
                          double *min_step_out,
                          double *max_step_out,
                          CcxError *error)
{
    CcxDynamicSystem system;
    CcxModalBaseBases base_bases;
    double *u_free = NULL;
    double *v_free = NULL;
    double *a_free = NULL;
    double *u_global = NULL;
    double *v_global = NULL;
    double *a_global = NULL;
    double *base_u = NULL;
    double *base_v = NULL;
    double *base_a = NULL;
    double *external = NULL;
    double *f0 = NULL;
    double *f1 = NULL;
    double *a = NULL;
    double *zeta = NULL;
    double *c_modal = NULL;
    int has_c_modal = 0;
    ccx_int mode_count;
    size_t global_dof_count;
    ccx_int free_count;
    ccx_int mode;
    ccx_int increment = 0;
    ccx_int start_snapshot = result->dynamic_output_count;
    double time = 0.0;
    double initial_step;
    double period;
    double min_step = 0.0;
    double max_step = 0.0;
    ccx_int max_increments;
    ccx_int stride;
    int store_energy;
    const CcxTimePointSet *timepoints = NULL;
    CcxTimePointSet temp_timepoints;
    int timepoints_owned = 0;
    int has_base_motion;
    int base_rayleigh_damping = 1;
    double base_rayleigh_alpha = 0.0;
    double base_rayleigh_beta = 0.0;
    int status = CCX_OK;

    memset(&system, 0, sizeof(system));
    ccx_modal_base_bases_init(&base_bases);
    if (spec->modal_dynamic_initial_increment <= 0.0 ||
        spec->modal_dynamic_time_period <= 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MODAL DYNAMIC 初始增量和总时间必须为正");
        return error->code;
    }
    initial_step = spec->modal_dynamic_initial_increment;
    period = spec->modal_dynamic_time_period;
    if (initial_step > period) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MODAL DYNAMIC 初始增量不能大于总时间");
        return error->code;
    }
    if (spec->modal_dynamic_min_increment > 0.0 &&
        spec->modal_dynamic_max_increment > 0.0 &&
        spec->modal_dynamic_min_increment >
            spec->modal_dynamic_max_increment) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MODAL DYNAMIC 最小增量不能大于最大增量");
        return error->code;
    }
    if (spec->modal_dynamic_steady &&
        (!(spec->modal_dynamic_precision > 0.0) ||
         !isfinite(spec->modal_dynamic_precision))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MODAL DYNAMIC,STEADY STATE 的相对位移精度必须为正"
                      "有限数");
        return error->code;
    }
    if (spec->modal_dynamic_direct == 0 &&
        (!(spec->modal_dynamic_deltmx > 0.0) ||
         !isfinite(spec->modal_dynamic_deltmx))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MODAL DYNAMIC,DIRECT=NO 的 DELTMX 必须为正有限数");
        return error->code;
    }
    status = modal_build_system(model, spec, &system, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    mode_count = modes->mode_count;
    free_count = system.free_count;
    global_dof_count = (size_t)system.global_dof_count;
    result->free_dof_count = free_count;

    u_free = (double *)calloc((size_t)free_count, sizeof(*u_free));
    v_free = (double *)calloc((size_t)free_count, sizeof(*v_free));
    a_free = (double *)calloc((size_t)free_count, sizeof(*a_free));
    u_global = (double *)calloc(global_dof_count, sizeof(*u_global));
    v_global = (double *)calloc(global_dof_count, sizeof(*v_global));
    a_global = (double *)calloc(global_dof_count, sizeof(*a_global));
    external = (double *)calloc(global_dof_count, sizeof(*external));
    f0 = (double *)calloc((size_t)mode_count, sizeof(*f0));
    f1 = (double *)calloc((size_t)mode_count, sizeof(*f1));
    a = (double *)calloc((size_t)mode_count, sizeof(*a));
    zeta = (double *)calloc((size_t)mode_count, sizeof(*zeta));
    if (u_free == NULL || v_free == NULL || a_free == NULL ||
        u_global == NULL || v_global == NULL || a_global == NULL ||
        external == NULL || f0 == NULL || f1 == NULL || a == NULL ||
        zeta == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配模态动力工作数组失败");
        status = error->code;
        goto cleanup;
    }
    status = modal_build_damping(spec, modes, omega, zeta, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    if (modal_model_has_dashpot(model)) {
        size_t c_matrix_size;

        if ((size_t)mode_count > SIZE_MAX / (size_t)mode_count) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "模态动力阻尼器模态矩阵尺寸溢出");
            status = error->code;
            goto cleanup;
        }
        c_matrix_size = (size_t)mode_count * (size_t)mode_count;
        if (c_matrix_size > SIZE_MAX / sizeof(*c_modal)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "模态动力阻尼器模态矩阵尺寸溢出");
            status = error->code;
            goto cleanup;
        }
        c_modal = (double *)calloc(c_matrix_size, sizeof(*c_modal));
        if (c_modal == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配模态动力阻尼器模态矩阵失败");
            status = error->code;
            goto cleanup;
        }
        status = ccx_modal_dashpot_matrix(model, modes, c_modal,
                                          &has_c_modal, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    if (spec->modal_damping_defined) {
        if (spec->modal_damping_rayleigh) {
            base_rayleigh_damping = 1;
            base_rayleigh_alpha = spec->modal_damping_alpha;
            base_rayleigh_beta = spec->modal_damping_beta;
        } else {
            base_rayleigh_damping = 0;
            base_rayleigh_alpha = 0.0;
            base_rayleigh_beta = 0.0;
        }
    } else {
        base_rayleigh_damping = 1;
        base_rayleigh_alpha = spec->rayleigh_alpha;
        base_rayleigh_beta = spec->rayleigh_beta;
    }
    has_base_motion = (spec->steady_base_motion_count > 0 ||
                       spec->steady_boundary_override_count > 0)
                          ? 1
                          : 0;
    if (has_base_motion &&
        (spec->modal_dynamic_direct == 0 || spec->modal_dynamic_steady)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*MODAL DYNAMIC,DIRECT=NO 或 STEADY STATE 暂不支持与 "
                      "*BASE MOTION 或步内 *BOUNDARY,AMPLITUDE 组合");
        status = error->code;
        goto cleanup;
    }
    if (has_base_motion) {
        status = ccx_modal_build_base_bases(model, spec, &system, modes,
                                            global_dof_count,
                                            (size_t)mode_count, &base_bases,
                                            error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        base_u = (double *)calloc(global_dof_count, sizeof(*base_u));
        base_v = (double *)calloc(global_dof_count, sizeof(*base_v));
        base_a = (double *)calloc(global_dof_count, sizeof(*base_a));
        if (base_u == NULL || base_v == NULL || base_a == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配模态动力基础运动状态数组失败");
            status = error->code;
            goto cleanup;
        }
    }
    if (use_initial_conditions) {
        status = modal_initial_coordinates(model, spec, &system, modes,
                                           u_free, v_free, q, v, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    system.loads.total_time_offset = time_offset;
    dyn_evaluate_load_vector(model, &system.loads, 0.0, free_count,
                             (ccx_int)global_dof_count, NULL, external);
    ccx_modal_project_forces(modes, external, mode_count, global_dof_count,
                             f0);
    if (has_base_motion) {
        status = ccx_modal_base_force(model, &base_bases, modes, omega, zeta,
                                      base_rayleigh_damping,
                                      base_rayleigh_alpha,
                                      base_rayleigh_beta, 0.0, initial_step,
                                      1, f0, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    max_increments = spec->step_max_increments > 0
                         ? spec->step_max_increments
                         : 100000;
    stride = dyn_output_stride(spec);
    store_energy = spec->el_file_ener;
    status = modal_collect_timepoints(spec, &timepoints, &temp_timepoints,
                                      &timepoints_owned, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    if (timepoints != NULL && timepoints->count > 0 &&
        (spec->modal_dynamic_direct != 0 || spec->modal_dynamic_steady)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "时间点输出仅支持 *MODAL DYNAMIC,DIRECT=NO");
        status = error->code;
        goto cleanup;
    }
    if (spec->modal_dynamic_direct == 0 || spec->modal_dynamic_steady) {
        CcxModalLoopContext loop;

        memset(&loop, 0, sizeof(loop));
        loop.model = model;
        loop.spec = spec;
        loop.system = &system;
        loop.modes = modes;
        loop.result = result;
        loop.u_free = u_free;
        loop.v_free = v_free;
        loop.a_free = a_free;
        loop.u_global = u_global;
        loop.v_global = v_global;
        loop.a_global = a_global;
        loop.external = external;
        loop.f0 = f0;
        loop.f1 = f1;
        loop.q = q;
        loop.v = v;
        loop.a = a;
        loop.omega = omega;
        loop.zeta = zeta;
        loop.c_modal = c_modal;
        loop.has_c_modal = has_c_modal;
        loop.mode_count = mode_count;
        loop.free_count = free_count;
        loop.max_increments = max_increments;
        loop.stride = stride;
        loop.global_dof_count = global_dof_count;
        loop.store_energy = store_energy;
        loop.initial_step = initial_step;
        loop.period = period;
        loop.timepoints = timepoints;
        status = ccx_modal_run_variable_loop(&loop, &increment, &min_step,
                                             &max_step, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    } else {
    while (time < period - 1.0e-12 * period) {
        double remaining = period - time;
        double step = (remaining < initial_step) ? remaining : initial_step;
        double t_new;

        if (increment >= max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "模态动力达到 *STEP,INC 增量上限");
            status = error->code;
            goto cleanup;
        }
        if (increment == 0 || step < min_step) {
            min_step = step;
        }
        if (step > max_step) {
            max_step = step;
        }
        t_new = time + step;
        if (step == remaining) {
            t_new = period;
        }
        dyn_evaluate_load_vector(model, &system.loads, t_new, free_count,
                                 (ccx_int)global_dof_count, NULL, external);
        ccx_modal_project_forces(modes, external, mode_count,
                                 global_dof_count, f1);
        if (has_base_motion) {
            status = ccx_modal_base_force(model, &base_bases, modes, omega,
                                          zeta, base_rayleigh_damping,
                                          base_rayleigh_alpha,
                                          base_rayleigh_beta, t_new, step, 0,
                                          f1, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (has_c_modal) {
            status = ccx_modal_integrate_coupled(
                mode_count, omega, zeta, c_modal, step, f0, f1, q, v, a,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        } else {
            for (mode = 0; mode < mode_count; ++mode) {
                status = ccx_modal_integrate_step(
                    omega[mode], zeta[mode], step, f0[mode], f1[mode],
                    &q[mode], &v[mode], &a[mode], error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        }
        ccx_modal_assemble_global(modes, mode_count, global_dof_count, q, v,
                                  a, u_global, v_global, a_global);
        time = t_new;
        ++increment;
        if ((stride > 0 && (increment % stride) == 0) ||
            time >= period - 1.0e-12 * period) {
            if (!has_base_motion) {
                ccx_modal_extract_free(&system, u_global, u_free);
                ccx_modal_extract_free(&system, v_global, v_free);
                ccx_modal_extract_free(&system, a_global, a_free);
                status = dyn_store_snapshot(model, &system, result, u_free,
                                            v_free, a_free, time, increment,
                                            store_energy, error);
            } else {
                size_t d;

                status = ccx_modal_base_state(
                    model, &base_bases, global_dof_count, time, step, 0,
                    base_u, base_v, base_a, error);
                if (status == CCX_OK) {
                    for (d = 0; d < global_dof_count; ++d) {
                        u_global[d] += base_u[d];
                        v_global[d] += base_v[d];
                        a_global[d] += base_a[d];
                        if (!isfinite(u_global[d]) ||
                            !isfinite(v_global[d]) ||
                            !isfinite(a_global[d])) {
                            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                          "模态动力总位移/速度/加速度非有限");
                            status = error->code;
                            break;
                        }
                    }
                }
                if (status == CCX_OK) {
                    status = dyn_store_snapshot_global(
                        model, &system, result, u_global, v_global, a_global,
                        time, increment, store_energy, error);
                }
            }
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        {
            double *swap = f0;

            f0 = f1;
            f1 = swap;
        }
    }
    }
    status = modal_annotate_snapshots(result, start_snapshot, time_offset,
                                      step_number, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    *increment_out = increment;
    *min_step_out = min_step;
    *max_step_out = max_step;
    status = CCX_OK;

cleanup:
    if (timepoints_owned) {
        free(temp_timepoints.values);
    }
    free(c_modal);
    free(zeta);
    free(a);
    free(f1);
    free(f0);
    free(external);
    free(a_global);
    free(v_global);
    free(u_global);
    free(a_free);
    free(v_free);
    free(u_free);
    free(base_a);
    free(base_v);
    free(base_u);
    ccx_modal_base_bases_free(&base_bases);
    dyn_system_free(&system);
    return status;
}

/*
 * 执行模态叠加动力分析：先求解并存储前一步的频率特征模态，再按模态坐标
 * 方程 q'' + 2*zeta*omega*q' + omega^2*q = phi^T*F(t) 精确积分。支持单模态
 * 动力步，也支持在频率存储步后连续两个模态动力步，第二步从前一步末模态
 * 坐标与速度继续并累计总时间。
 * model：已解析模型（含最后模态动力步载荷）；spec：分析请求；result：输出
 * 动力结果（与既有动力学相同快照结构）；modes：输出前一频率步的特征模态
 * 结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_analyze_modal_dynamic(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              CcxStaticResult *result,
                              CcxEigenResult *modes, CcxError *error)
{
    CcxAnalysisSpec frequency_spec;
    CcxModel frequency_model;
    double *q = NULL;
    double *v = NULL;
    double *omega = NULL;
    ccx_int mode_count;
    ccx_int mode;
    ccx_int total_increment = 0;
    ccx_int step_increment = 0;
    double step_min = 0.0;
    double step_max = 0.0;
    double min_time_step = 0.0;
    double max_time_step = 0.0;
    double time_offset = 0.0;
    size_t global_dof_count;
    size_t i;
    int final_step_number = 2;
    int status = CCX_OK;

    if (ccx_model_has_transforms(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持 *MODAL DYNAMIC 分析");
        return error->code;
    }
    status = modal_validate_common(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    frequency_spec = *spec;
    frequency_spec.has_frequency = 1;
    frequency_spec.has_buckle = 0;
    frequency_spec.has_static = 0;
    frequency_spec.has_dynamic = 0;
    frequency_spec.has_modal_dynamic = 0;
    frequency_spec.has_previous_modal_dynamic = 0;
    frequency_spec.has_preload = spec->has_preload;
    frequency_spec.nlgeom = 0;
    frequency_spec.frequency_storage = 1;
    frequency_spec.step_max_increments = 0;
    frequency_spec.steady_base_motion_count = 0;
    frequency_spec.steady_base_motions = NULL;
    frequency_spec.steady_base_motion_capacity = 0;
    frequency_spec.steady_boundary_override_count = 0;
    frequency_spec.steady_boundary_overrides = NULL;
    frequency_spec.steady_boundary_override_capacity = 0;
    modal_clear_frequency_outputs(&frequency_spec, model);
    frequency_model = *model;
    frequency_model.loads = NULL;
    frequency_model.load_count = 0;
    frequency_model.dloads = NULL;
    frequency_model.dload_count = 0;
    status = ccx_analyze_eigen(&frequency_model, &frequency_spec, modes,
                               error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    mode_count = modes->mode_count;
    if (mode_count <= 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "频率存储步没有可用特征模态");
        status = error->code;
        goto cleanup;
    }
    if (modes->mode_shapes == NULL) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "频率存储步缺少模态振型");
        status = error->code;
        goto cleanup;
    }
    q = (double *)calloc((size_t)mode_count, sizeof(*q));
    v = (double *)calloc((size_t)mode_count, sizeof(*v));
    omega = (double *)calloc((size_t)mode_count, sizeof(*omega));
    if (q == NULL || v == NULL || omega == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配模态动力模态坐标数组失败");
        status = error->code;
        goto cleanup;
    }
    for (mode = 0; mode < mode_count; ++mode) {
        double lambda = modes->eigenvalues[mode];

        if (!isfinite(lambda) || lambda < 0.0) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "模态动力收到无效特征值");
            status = error->code;
            goto cleanup;
        }
        omega[mode] = sqrt(lambda);
    }
    global_dof_count = (size_t)model->node_count * 6;
    if (spec->has_previous_modal_dynamic) {
        const CcxModalDynamicStep *previous =
            &spec->previous_modal_dynamic;
        CcxAnalysisSpec previous_spec;
        CcxModel previous_model;

        if (spec->modal_dynamic_direct == 0 || spec->modal_dynamic_steady ||
            spec->steady_base_motion_count > 0 ||
            spec->steady_boundary_override_count > 0 ||
            modal_spec_has_timepoints(spec)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "多步模态动力的第二个模态动力步仅支持固定步长且"
                          "不支持 *BASE MOTION、步内 *BOUNDARY,AMPLITUDE 或 "
                          "TIMEPOINTS");
            status = error->code;
            goto cleanup;
        }
        if (previous->modal_dynamic_direct == 0 ||
            previous->modal_dynamic_steady ||
            previous->steady_base_motion_count > 0 ||
            previous->steady_boundary_override_count > 0 ||
            modal_step_has_timepoints(previous)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "多步模态动力的第一个模态动力步仅支持固定步长且"
                          "不支持 *BASE MOTION、步内 *BOUNDARY,AMPLITUDE 或 "
                          "TIMEPOINTS");
            status = error->code;
            goto cleanup;
        }
        previous_spec = *spec;
        ccx_analysis_modal_step_apply(&previous_spec, previous);
        previous_spec.has_previous_modal_dynamic = 0;
        previous_model = *model;
        previous_model.loads = previous->loads;
        previous_model.load_count = previous->load_count;
        previous_model.dloads = previous->dloads;
        previous_model.dload_count = previous->dload_count;
        status = modal_run_step(&previous_model, &previous_spec, modes,
                                omega, q, v, 0.0, 2, 1, result,
                                &step_increment, &step_min, &step_max,
                                error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        total_increment += step_increment;
        min_time_step = step_min;
        max_time_step = step_max;
        time_offset = previous_spec.modal_dynamic_time_period;
        status = modal_run_step(model, spec, modes, omega, q, v,
                                time_offset, 3, 0, result,
                                &step_increment, &step_min, &step_max,
                                error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        total_increment += step_increment;
        if (step_min > 0.0 &&
            (min_time_step <= 0.0 || step_min < min_time_step)) {
            min_time_step = step_min;
        }
        if (step_max > max_time_step) {
            max_time_step = step_max;
        }
        final_step_number = 3;
    } else {
        if (spec->has_preload) {
            double preload_offset = spec->preload_print.step_time;
            int use_initial = spec->perturbation ? 0 : 1;

            status = modal_run_step(model, spec, modes, omega, q, v,
                                    preload_offset, 3, use_initial, result,
                                    &step_increment, &step_min, &step_max,
                                    error);
            final_step_number = 3;
        } else {
            status = modal_run_step(model, spec, modes, omega, q, v, 0.0, 2,
                                    1, result, &step_increment, &step_min,
                                    &step_max, error);
            final_step_number = 2;
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
        total_increment = step_increment;
        min_time_step = step_min;
        max_time_step = step_max;
    }
    if (result->dynamic_output_count <= 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "模态动力分析没有生成结果快照");
        status = error->code;
        goto cleanup;
    }
    status = modal_fill_energy_totals(model, spec, result, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    result->dynamic_increment_count = total_increment;
    result->dynamic_min_time_step = min_time_step;
    result->dynamic_max_time_step = max_time_step;
    result->dynamic_critical_time_step = 0.0;
    result->displacements = (double *)calloc(
        (size_t)model->node_count * 3, sizeof(*result->displacements));
    result->rotations = (double *)calloc((size_t)model->node_count * 3,
                                         sizeof(*result->rotations));
    result->reactions = (double *)calloc((size_t)model->node_count * 3,
                                         sizeof(*result->reactions));
    result->reaction_moments = (double *)calloc(
        (size_t)model->node_count * 3, sizeof(*result->reaction_moments));
    if (result->displacements == NULL || result->rotations == NULL ||
        result->reactions == NULL || result->reaction_moments == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配模态动力最终结果数组失败");
        status = error->code;
        goto cleanup;
    }
    {
        ccx_int last = result->dynamic_output_count - 1;
        const double *u_last = &result->dynamic_displacements[
            (size_t)last * global_dof_count];
        const double *r_last = &result->dynamic_reactions[
            (size_t)last * global_dof_count];

        for (i = 0; i < (size_t)model->node_count; ++i) {
            int c;

            for (c = 0; c < 3; ++c) {
                result->displacements[i * 3 + (size_t)c] =
                    u_last[i * 6 + (size_t)c];
                result->rotations[i * 3 + (size_t)c] =
                    u_last[i * 6 + 3 + (size_t)c];
                result->reactions[i * 3 + (size_t)c] =
                    r_last[i * 6 + (size_t)c];
                result->reaction_moments[i * 3 + (size_t)c] =
                    r_last[i * 6 + 3 + (size_t)c];
            }
        }
    }
    result->max_free_residual = 0.0;
    result->is_dynamic = 1;
    result->is_explicit = 0;
    result->is_modal_dynamic = 1;
    result->dynamic_step_number = final_step_number;
    result->is_nonlinear = 0;
    result->is_material_nonlinear = 0;
    result->is_contact_nonlinear = 0;
    result->increment_count = total_increment;
    result->iteration_count = total_increment;
    result->final_load_factor = 1.0;
    status = CCX_OK;

cleanup:
    if (status != CCX_OK) {
        ccx_static_result_free(result);
        ccx_eigen_result_free(modes);
    }
    free(omega);
    free(v);
    free(q);
    return status;
}
