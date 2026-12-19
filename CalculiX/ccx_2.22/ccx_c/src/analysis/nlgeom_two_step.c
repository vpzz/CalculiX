/*
 * 几何非线性静力分析：两步状态延续与 *MPC,DIST 单边距离约束求解源文件。
 * 第一分析步从零位移开始，第二分析步继承第一分析步末总位移、载荷/边界
 * 快照及 DIST 激活状态；每一步按收敛增量保存完整结果快照并记录累计时间
 * 所需的步内时间历史。
 */

#include "nlgeom_internal.h"

/*
 * 判断模型是否包含 DIST 单边距离约束定义。
 * model：模型。
 * 返回值：存在返回该定义索引（仅允许一个），否则返回 CCX_INDEX_NONE。
 */
static ccx_int two_step_find_dist(const CcxModel *model)
{
    ccx_int i;

    if (model == NULL) {
        return CCX_INDEX_NONE;
    }
    for (i = 0; i < model->mpc_definition_count; ++i) {
        if (model->mpc_definitions[i].kind == CCX_MPC_CONSTRAINT_DIST) {
            return i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 判断模型是否定义 DIST 单边距离约束。
 * model：模型。
 * 返回值：存在返回 1，否则返回 0。
 */
int nl_model_has_dist_mpc(const CcxModel *model)
{
    return (two_step_find_dist(model) != CCX_INDEX_NONE) ? 1 : 0;
}

/*
 * 校验几何非线性静力序列各步分布载荷仅由三维实体面压力组成。
 * model：模型；spec：分析请求；step_count：步数；error：错误对象。
 * 返回值：合法返回 CCX_OK，否则返回 CCX_ERR_UNSUPPORTED。
 */
static int nl_validate_sequence_dloads(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       int step_count, CcxError *error)
{
    const CcxDistributedLoad *arrays[5];
    ccx_int counts[5];
    int array_count = 0;
    int a;
    ccx_int i;

    arrays[array_count] = spec->preload_dloads;
    counts[array_count] = spec->preload_dload_count;
    ++array_count;
    if (step_count >= 3) {
        arrays[array_count] = spec->second_dloads;
        counts[array_count] = spec->second_dload_count;
        ++array_count;
    }
    if (step_count >= 4) {
        arrays[array_count] = spec->nlgeom_extra_steps[0].dloads;
        counts[array_count] =
            spec->nlgeom_extra_steps[0].dload_count;
        ++array_count;
    }
    if (step_count >= 5) {
        arrays[array_count] = spec->nlgeom_extra_steps[1].dloads;
        counts[array_count] =
            spec->nlgeom_extra_steps[1].dload_count;
        ++array_count;
    }
    arrays[array_count] = model->dloads;
    counts[array_count] = model->dload_count;
    ++array_count;
    for (a = 0; a < array_count; ++a) {
        for (i = 0; i < counts[a]; ++i) {
            const CcxDistributedLoad *load = &arrays[a][i];
            const CcxElementTypeInfo *info;

            if (load->kind != CCX_DLOAD_PRESSURE ||
                load->pressure_node_index >= 0 ||
                (load->load_case != 0 && load->load_case != 1) ||
                load->element_index < 0 ||
                load->element_index >= model->element_count ||
                load->amplitude_index < -1 ||
                load->amplitude_index >= model->amplitude_count) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "几何非线性静力序列 *DLOAD 仅支持三维实体"
                              "面压力 P1 到 P6 及有效振幅索引");
                return error->code;
            }
            info = ccx_element_type_info(
                model->elements[load->element_index].type);
            if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
                info->dimension != 3 ||
                info->type == CCX_ELEMENT_C3D8I) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "几何非线性静力序列 *DLOAD 目标必须为三维"
                              "线弹性实体单元");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 校验两步至五步几何非线性静力序列的限定范围：常值各向同性线弹性三维实体、
 * 无接触/绑定/预紧/变换/刚性体/耦合/温度/振幅/材料非线性，允许实体面压力
 * 分布载荷，仅允许单一定义 DIST *MPC 或完全无 MPC。
 * model：模型；spec：分析请求；step_count：期望分析步数（2 到 5）；
 * error：错误对象。
 * 返回值：合法返回 CCX_OK，否则返回明确错误码。
 */
int nl_validate_nlgeom_sequence_model(const CcxModel *model,
                                      const CcxAnalysisSpec *spec,
                                      int step_count, CcxError *error)
{
    size_t i;
    int dist_count = 0;
    int other_count = 0;

    if (model == NULL || spec == NULL || error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "几何非线性静力序列参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    if (step_count == 2) {
        if (!spec->static_two_step_nlgeom || spec->static_three_step_nlgeom) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "两步几何非线性静力序列状态无效");
            return error->code;
        }
    } else if (step_count == 3) {
        if (!spec->static_three_step_nlgeom || spec->static_two_step_nlgeom) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "三步几何非线性静力序列状态无效");
            return error->code;
        }
    } else if (step_count == 4) {
        if (!spec->static_four_step_nlgeom ||
            spec->static_three_step_nlgeom || spec->static_two_step_nlgeom) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "四步几何非线性静力序列状态无效");
            return error->code;
        }
    } else if (step_count == 5) {
        if (!spec->static_five_step_nlgeom ||
            spec->static_four_step_nlgeom ||
            spec->static_three_step_nlgeom || spec->static_two_step_nlgeom) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "五步几何非线性静力序列状态无效");
            return error->code;
        }
    } else {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性静力序列只支持两步至五步");
        return error->code;
    }
    if (spec->step_count != step_count ||
        !spec->has_static || !spec->nlgeom || !spec->preload_from_static ||
        !spec->preload_nlgeom) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性静力序列状态无效");
        return error->code;
    }
    if (spec->perturbation || spec->has_visco || spec->has_dynamic ||
        spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state || spec->has_heat ||
        spec->static_two_step) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性静力不支持混合分析类型");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model) ||
        ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性静力不支持材料非线性或非线性弹簧");
        return error->code;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (!material->elastic_defined ||
            material->elastic_type != CCX_ELASTIC_ISOTROPIC ||
            material->elastic_temperature_dependent ||
            material->plastic_temperature_dependent ||
            material->creep_temperature_dependent ||
            material->expansion_temperature_dependent ||
            material->density_temperature_dependent ||
            material->plastic_defined || material->creep_defined ||
            material->hyperelastic_defined || material->hyperfoam_defined ||
            material->mohr_coulomb_defined ||
            material->mohr_hardening_defined ||
            material->johnson_cook_defined ||
            material->johnson_cook_rate_defined ||
            material->cyclic_point_count > 0 ||
            material->plastic_point_count > 0 ||
            material->creep_point_count > 0 ||
            material->mohr_point_count > 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "几何非线性静力只支持常值各向同性线弹性"
                          "材料：%s", material->name);
            return error->code;
        }
    }
    {
        int has_temperature =
            (spec->preload_temperature_count > 0 ||
             spec->second_temperature_count > 0 ||
             spec->temperature_count > 0)
                ? 1
                : 0;
        int contact_temperature_allowed =
            (model->contact_pair_count > 0 && model->tie_count == 0) ? 1 : 0;
        int contact_amplitude_allowed =
            (model->contact_pair_count > 0 && model->tie_count == 0) ? 1 : 0;

    if ((model->amplitude_count > 0 && !contact_amplitude_allowed) ||
        model->tie_count > 0 ||
        model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->pretension.defined || ccx_model_has_transforms(model) ||
        (has_temperature && !contact_temperature_allowed) ||
        spec->section_print_count > 0 ||
        spec->solid_section_change_count > 0 ||
        spec->initial_strain_increase_count > 0 ||
        model->initial_plastic_strain_defined ||
        model->initial_plastic_strain_count > 0 ||
        model->initial_stress_defined ||
        model->initial_stress_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性静力不支持的模型特性或载荷/输出组合");
        return error->code;
    }
    }
    if (model->amplitude_count > 0) {
        const CcxLoad *load_arrays[5];
        ccx_int load_counts[5];
        int load_array_count = 0;
        int a;

        for (i = 0; i < (size_t)model->amplitude_count; ++i) {
            if (model->amplitudes[i].point_count <= 0 ||
                model->amplitudes[i].points == NULL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "振幅曲线没有数据点");
                return error->code;
            }
        }
        load_arrays[load_array_count] = spec->preload_loads;
        load_counts[load_array_count] = spec->preload_load_count;
        ++load_array_count;
        if (step_count >= 3) {
            load_arrays[load_array_count] = spec->second_loads;
            load_counts[load_array_count] = spec->second_load_count;
            ++load_array_count;
        }
        if (step_count >= 4) {
            load_arrays[load_array_count] =
                spec->nlgeom_extra_steps[0].loads;
            load_counts[load_array_count] =
                spec->nlgeom_extra_steps[0].load_count;
            ++load_array_count;
        }
        if (step_count >= 5) {
            load_arrays[load_array_count] =
                spec->nlgeom_extra_steps[1].loads;
            load_counts[load_array_count] =
                spec->nlgeom_extra_steps[1].load_count;
            ++load_array_count;
        }
        load_arrays[load_array_count] = model->loads;
        load_counts[load_array_count] = model->load_count;
        ++load_array_count;
        for (a = 0; a < load_array_count; ++a) {
            ccx_int load_index;

            if (load_counts[a] > 0 && load_arrays[a] == NULL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "几何非线性静力集中载荷快照为空");
                return error->code;
            }
            for (load_index = 0; load_index < load_counts[a];
                 ++load_index) {
                ccx_int amplitude =
                    load_arrays[a][load_index].amplitude_index;

                if (amplitude < -1 ||
                    amplitude >= model->amplitude_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "几何非线性静力集中载荷振幅索引无效");
                    return error->code;
                }
            }
        }
    }
    {
        const CcxContactPairChange *arrays[5];
        ccx_int counts[5];
        int array_count = 0;
        int a;

        arrays[array_count] = spec->preload_contact_pair_changes;
        counts[array_count] = spec->preload_contact_pair_change_count;
        ++array_count;
        arrays[array_count] = spec->second_contact_pair_changes;
        counts[array_count] = spec->second_contact_pair_change_count;
        ++array_count;
        arrays[array_count] =
            spec->nlgeom_extra_steps[0].contact_pair_changes;
        counts[array_count] =
            spec->nlgeom_extra_steps[0].contact_pair_change_count;
        ++array_count;
        arrays[array_count] =
            spec->nlgeom_extra_steps[1].contact_pair_changes;
        counts[array_count] =
            spec->nlgeom_extra_steps[1].contact_pair_change_count;
        ++array_count;
        arrays[array_count] = spec->contact_pair_changes;
        counts[array_count] = spec->contact_pair_change_count;
        ++array_count;
        for (a = 0; a < array_count; ++a) {
            ccx_int change_index;

            if (counts[a] <= 0) {
                continue;
            }
            if (arrays[a] == NULL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "接触对模型变更记录数组为空");
                return error->code;
            }
            if (model->contact_pair_count <= 0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "接触对模型变更需要定义 *CONTACT PAIR");
                return error->code;
            }
            if (spec->preload_element_change_count > 0 ||
                spec->second_element_change_count > 0 ||
                spec->element_change_count > 0 ||
                spec->nlgeom_extra_steps[0].element_change_count > 0 ||
                spec->nlgeom_extra_steps[1].element_change_count > 0 ||
                spec->solid_section_change_count > 0 ||
                spec->initial_strain_increase_count > 0 ||
                spec->contact_behavior_change_count > 0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "接触对模型变更不能与元素、截面、初始应变或"
                              "接触行为/摩擦模型变更混用");
                return error->code;
            }
            for (change_index = 0; change_index < counts[a];
                 ++change_index) {
                if (arrays[a][change_index].pair_index < 0 ||
                    arrays[a][change_index].pair_index >=
                        model->contact_pair_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "接触对模型变更引用了不存在的接触对索引");
                    return error->code;
                }
            }
        }
    }
    if (spec->contact_behavior_change_count > 0) {
        ccx_int change_index;

        if (model->contact_pair_count <= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "接触行为/摩擦变更需要定义 *CONTACT PAIR");
            return error->code;
        }
        if (spec->preload_element_change_count > 0 ||
            spec->second_element_change_count > 0 ||
            spec->element_change_count > 0 ||
            spec->nlgeom_extra_steps[0].element_change_count > 0 ||
            spec->nlgeom_extra_steps[1].element_change_count > 0 ||
            spec->solid_section_change_count > 0 ||
            spec->initial_strain_increase_count > 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "接触行为/摩擦变更暂不支持与元素或截面模型变更组合");
            return error->code;
        }
        for (change_index = 0;
             change_index < spec->contact_behavior_change_count;
             ++change_index) {
            const CcxContactBehaviorChange *change =
                &spec->contact_behavior_changes[change_index];
            ccx_int pair_index;
            int used = 0;

            if (change->step_number < 1 ||
                change->step_number > step_count ||
                change->interaction_index < 0 ||
                change->interaction_index >= model->interaction_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "接触行为/摩擦变更记录无效");
                return error->code;
            }
            for (pair_index = 0;
                 pair_index < model->contact_pair_count; ++pair_index) {
                if (ccx_names_equal(
                        model->contact_pairs[pair_index].interaction,
                        model->interactions[change->interaction_index]
                            .name)) {
                    used = 1;
                    break;
                }
            }
            if (!used) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "接触变更引用的相互作用未被接触对引用");
                return error->code;
            }
        }
    }
    if (nl_validate_sequence_dloads(model, spec, step_count, error) !=
        CCX_OK) {
        return error->code;
    }
    if (spec->el_file_section_forces || spec->el_file_sdv ||
        spec->el_file_the || spec->el_file_me) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性静力不支持 SECTION FORCES、SDV、"
                      "ME 或 THE 文件输出");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 ||
            info->type == CCX_ELEMENT_C3D8I) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "几何非线性静力只支持三维线弹性实体单元："
                          "单元 %" PRId64, element->id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->mpc_definition_count; ++i) {
        if (model->mpc_definitions[i].kind == CCX_MPC_CONSTRAINT_DIST) {
            ++dist_count;
        } else {
            ++other_count;
        }
    }
    if (other_count > 0 || dist_count > 1 ||
        (dist_count > 0 && model->mpc_definition_count != 1)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性静力仅支持单一定义 DIST *MPC，且不支持"
                      "其他几何 MPC 或 *EQUATION");
        return error->code;
    }
    if (dist_count > 0 && (ccx_int)dist_count != model->equation_count) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性静力不支持用户 *EQUATION 与 *MPC 混合");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 把一条或多条接触对模型变更记录应用到累计禁用标志数组：REMOVE 置 1，
 * ADD 清 0，后续步沿用累计结果。
 * model：模型；pair_disabled：长度 contact_pair_count 的累计禁用标志；
 * changes：本步接触对变更记录；change_count：记录数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引无效返回 CCX_ERR_MODEL。
 */
int nl_apply_contact_pair_changes(const CcxModel *model,
                                  unsigned char *pair_disabled,
                                  const CcxContactPairChange *changes,
                                  ccx_int change_count, CcxError *error)
{
    ccx_int i;

    if (change_count <= 0) {
        return CCX_OK;
    }
    if (model == NULL || pair_disabled == NULL || changes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "接触对模型变更状态参数为空");
        return error->code;
    }
    if (model->contact_pair_count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "接触对模型变更需要接触对模型");
        return error->code;
    }
    for (i = 0; i < change_count; ++i) {
        ccx_int pair_index = changes[i].pair_index;

        if (pair_index < 0 || pair_index >= model->contact_pair_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触对模型变更引用了不存在的接触对索引");
            return error->code;
        }
        pair_disabled[pair_index] =
            changes[i].disabled ? (unsigned char)1 : (unsigned char)0;
    }
    return CCX_OK;
}

/*
 * 根据本分析步的接触对模型变更构造 ADD 激活标志数组：仅 ADD（启用）
 * 动作标记为 1，用于新启用接触对的初始间隙按步时间线性释放。
 * model：模型；pair_ramp：输出长度 contact_pair_count 的标志数组；
 * changes：本步接触对变更；change_count：变更数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引无效返回 CCX_ERR_MODEL。
 */
int nl_build_contact_pair_ramp(const CcxModel *model,
                               unsigned char *pair_ramp,
                               const CcxContactPairChange *changes,
                               ccx_int change_count, CcxError *error)
{
    ccx_int i;

    if (pair_ramp == NULL) {
        return CCX_OK;
    }
    if (model != NULL && model->contact_pair_count > 0) {
        memset(pair_ramp, 0, (size_t)model->contact_pair_count);
    }
    if (change_count <= 0) {
        return CCX_OK;
    }
    if (model == NULL || changes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "接触对激活标志参数为空");
        return error->code;
    }
    for (i = 0; i < change_count; ++i) {
        ccx_int pair_index = changes[i].pair_index;

        if (pair_index < 0 || pair_index >= model->contact_pair_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触对模型变更引用了不存在的接触对索引");
            return error->code;
        }
        pair_ramp[pair_index] = changes[i].disabled ? 0 : 1;
    }
    return CCX_OK;
}

/*
 * 分配并初始化节点总温度状态数组为各节点初始温度。
 * model：模型；state：输出数组地址，由调用方释放；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int nl_temperature_state_init(const CcxModel *model, double **state,
                              CcxError *error)
{
    size_t i;

    *state = NULL;
    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "温度状态初始化模型为空");
        return error->code;
    }
    *state = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(**state));
    if (*state == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配多步节点温度状态数组失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        (*state)[i] = model->nodes[i].initial_temperature;
    }
    return CCX_OK;
}

/*
 * 把本分析步 *TEMPERATURE 目标值写入节点温度状态数组，供后续分析步
 * 作为起始总温度延续。
 * state：节点温度状态数组；temperatures：本步温度记录；temperature_count：
 * 记录数量。
 */
void nl_temperature_state_advance(double *state,
                                  const CcxTemperatureEntry *temperatures,
                                  ccx_int temperature_count)
{
    ccx_int i;

    if (state == NULL || temperatures == NULL) {
        return;
    }
    for (i = 0; i < temperature_count; ++i) {
        if (temperatures[i].node_index >= 0) {
            state[temperatures[i].node_index] = temperatures[i].value;
        }
    }
}

/*
 * 计算 DIST 约束两节点当前距离平方。
 * model：模型；u_global：整体位移向量（每节点 6 自由度）；definition：DIST 定义。
 * 返回值：两节点当前距离平方。
 */
static double two_step_dist_sq(const CcxModel *model,
                               const double *u_global,
                               const CcxMpcDefinition *definition)
{
    ccx_int node_a = definition->node_indices[0];
    ccx_int node_b = definition->node_indices[1];
    double sum = 0.0;
    int d;

    for (d = 0; d < 3; ++d) {
        double dx = model->nodes[node_a].xyz[d] +
                    u_global[(size_t)node_a * 6 + (size_t)d] -
                    model->nodes[node_b].xyz[d] -
                    u_global[(size_t)node_b * 6 + (size_t)d];

        sum += dx * dx;
    }
    return sum;
}

/*
 * 在分析结果中追加一个增量完整结果快照。
 * result：所属分析步结果；capacity：快照容量地址；increment：快照序号（从 0 开始）；
 * workspace：已收敛求解工作区；local_time：步内局部时间；residual：收敛残差；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足或结果收集失败返回相应错误码。
 */
static int two_step_append_snapshot(CcxStaticResult *result,
                                    ccx_int *capacity,
                                    ccx_int increment,
                                    CcxNlWorkspace *workspace,
                                    double local_time,
                                    double residual,
                                    CcxError *error)
{
    CcxStaticResult *snapshot;
    CcxStaticResult *new_snapshots;
    double *new_times;
    ccx_int new_capacity;
    int status;

    if (increment >= *capacity) {
        new_capacity = (*capacity == 0) ? 16 : (*capacity * 2);
        if (new_capacity <= *capacity) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "两步几何非线性静力快照数量过多");
            return error->code;
        }
        new_snapshots = (CcxStaticResult *)realloc(
            result->nl_snapshots,
            (size_t)new_capacity * sizeof(*new_snapshots));
        if (new_snapshots == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配两步几何非线性静力快照数组失败");
            return error->code;
        }
        result->nl_snapshots = new_snapshots;
        memset(&result->nl_snapshots[*capacity], 0,
               (size_t)(new_capacity - *capacity) *
                   sizeof(*new_snapshots));
        new_times = (double *)realloc(
            result->nl_snapshot_times,
            (size_t)new_capacity * sizeof(*new_times));
        if (new_times == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配两步几何非线性静力快照时间数组失败");
            return error->code;
        }
        result->nl_snapshot_times = new_times;
        *capacity = new_capacity;
    }
    snapshot = &result->nl_snapshots[increment];
    ccx_static_result_init(snapshot);
    status = nl_prepare_result(workspace, snapshot, error);
    if (status != CCX_OK) {
        return status;
    }
    status = nl_collect_element_results(workspace, snapshot, error);
    if (status != CCX_OK) {
        ccx_static_result_free(snapshot);
        return status;
    }
    status = ccx_contact_fill_result(&workspace->contact, snapshot, error);
    if (status != CCX_OK) {
        ccx_static_result_free(snapshot);
        return status;
    }
    snapshot->max_free_residual = residual;
    snapshot->is_nonlinear = 1;
    snapshot->is_contact_nonlinear =
        (workspace->model->contact_pair_count > 0 ||
         workspace->model->tie_count > 0) ? 1 : 0;
    snapshot->increment_count = 1;
    snapshot->final_load_factor = local_time /
        (workspace->spec->static_time_period > 0.0
             ? workspace->spec->static_time_period
             : 1.0);
    result->nl_snapshot_times[increment] = local_time;
    result->nl_snapshot_count = increment + 1;
    return CCX_OK;
}

/*
 * 在结果中追加一条收敛增量历史记录。
 * result：结果结构；history_capacity：历史数组容量地址；increment：增量序号；
 * time：步内局部时间；iterations：该增量迭代次数；residual：相对残差；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int two_step_append_history(CcxStaticResult *result,
                                   ccx_int *history_capacity,
                                   ccx_int increment, double time,
                                   ccx_int iterations, double residual,
                                   CcxError *error)
{
    ccx_int new_capacity;
    ccx_int position = result->history_count;

    if (position >= *history_capacity) {
        new_capacity = (*history_capacity == 0) ? 16
                                                : (*history_capacity * 2);
        if (new_capacity <= *history_capacity) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "两步几何非线性静力历史记录过多");
            return error->code;
        }
        result->history_increments = (ccx_int *)realloc(
            result->history_increments,
            (size_t)new_capacity * sizeof(*result->history_increments));
        result->history_times = (double *)realloc(
            result->history_times,
            (size_t)new_capacity * sizeof(*result->history_times));
        result->history_iterations = (ccx_int *)realloc(
            result->history_iterations,
            (size_t)new_capacity * sizeof(*result->history_iterations));
        result->history_residuals = (double *)realloc(
            result->history_residuals,
            (size_t)new_capacity * sizeof(*result->history_residuals));
        if (result->history_increments == NULL ||
            result->history_times == NULL ||
            result->history_iterations == NULL ||
            result->history_residuals == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配两步几何非线性静力历史数组失败");
            return error->code;
        }
        *history_capacity = new_capacity;
    }
    result->history_increments[position] = increment;
    result->history_times[position] = time;
    result->history_iterations[position] = iterations;
    result->history_residuals[position] = residual;
    result->history_count = position + 1;
    return CCX_OK;
}

/*
 * 创建并初始化某分析步的自由态与激活态两个求解工作区。
 * base_model：本步共享模型（载荷/约束/方程已切换到本步快照）；
 * spec：本步分析请求；has_dist：模型是否含 DIST 约束；load_baseline、
 * prescribed_start、dload_baseline：本步集中载荷、指定位移与分布载荷起点
 * 数组，可为 NULL；
 * free_model、active_model：输出的模型浅复制（生命周期覆盖工作区）；
 * free_workspace、active_workspace：输出工作区；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int two_step_build_workspaces(
    const CcxModel *base_model, const CcxAnalysisSpec *spec, int has_dist,
    const double *load_baseline, const double *prescribed_start,
    const double *dload_baseline, const double *temperature_start,
    CcxModel *free_model, CcxModel *active_model,
    CcxNlWorkspace *free_workspace, CcxNlWorkspace *active_workspace,
    CcxError *error)
{
    int status;

    memset(free_workspace, 0, sizeof(*free_workspace));
    memset(active_workspace, 0, sizeof(*active_workspace));
    *free_model = *base_model;
    if (has_dist) {
        free_model->mpc_definition_count = 0;
        free_model->equation_count = 0;
    }
    status = nl_workspace_init(free_workspace, free_model, spec,
                               temperature_start, error);
    if (status != CCX_OK) {
        return status;
    }
    free_workspace->load_baseline = load_baseline;
    free_workspace->prescribed_start = prescribed_start;
    free_workspace->dload_baseline = dload_baseline;
    if (!has_dist) {
        return CCX_OK;
    }
    *active_model = *base_model;
    status = nl_workspace_init(active_workspace, active_model, spec,
                               temperature_start, error);
    if (status != CCX_OK) {
        nl_workspace_free(free_workspace);
        return status;
    }
    active_workspace->load_baseline = load_baseline;
    active_workspace->prescribed_start = prescribed_start;
    active_workspace->dload_baseline = dload_baseline;
    return CCX_OK;
}

/*
 * 运行一个几何非线性静力分析步：按固定或自适应增量求解，处理 DIST
 * 单边约束在增量开始的激活/释放切换，保存每增量完整结果快照与历史，
 * 并接续上一分析步末总位移；同时在本步起始按元素模型变更同步或计算
 * 应力-free 初始应变。
 * base_model：本步模型；spec：本步分析请求；has_dist：是否含 DIST；
 * definition：DIST 约束定义，可为 NULL；result：输出本步结果；
 * prev_u：输入上一增量/分析步末整体位移并输出本步末整体位移，长度
 * 6*node_count；dist_active、dist_force：DIST 激活状态与旧程序符号约束
 * 反力比（输入上步末值并输出本步末值）；load_baseline、prescribed_start、
 * dload_baseline：本分析步起点数组，可为 NULL；changes、change_count：本分析步元素模型
 * 变更记录与数量，可为空；strain_map：跨分析步初始应变映射，可为 NULL；
 * contact_store：跨分析步接触状态存储，可为 NULL；error：错误对象。
 * 返回值：成功返回 CCX_OK，不收敛、约束不可满足或内存不足返回相应错误码。
 */
int nl_run_analysis_step(
    const CcxModel *base_model, const CcxAnalysisSpec *spec, int has_dist,
    const CcxMpcDefinition *definition, CcxStaticResult *result,
    double *prev_u, int *dist_active, double *dist_force,
    const double *load_baseline, const double *prescribed_start,
    const double *dload_baseline,
    const CcxElementChange *changes, ccx_int change_count,
    NlInitialStrainMap *strain_map,
    CcxContactStateStore *contact_store,
    const unsigned char *pair_disabled,
    const unsigned char *pair_ramp,
    const double *temperature_start,
    CcxError *error)
{
    CcxModel free_model;
    CcxModel active_model;
    CcxNlWorkspace free_workspace;
    CcxNlWorkspace active_workspace;
    CcxNlWorkspace *last_workspace = NULL;
    CcxConstraint *resolved_constraints = NULL;
    CcxModel resolved_base;
    double period = spec->static_time_period;
    double min_delta = spec->static_min_increment;
    double max_delta = spec->static_max_increment;
    double delta = spec->static_initial_increment;
    double time = 0.0;
    double target;
    double final_residual = 0.0;
    ccx_int increment = 0;
    ccx_int total_iterations = 0;
    ccx_int snapshot_capacity = 0;
    ccx_int history_capacity = 0;
    int status;
    size_t global_dof_count;
    size_t i;

    if (base_model == NULL || spec == NULL || result == NULL ||
        error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "几何非线性静力分析步参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    global_dof_count = (size_t)base_model->node_count * 6;
    {
        int has_fixed = 0;
        size_t ci;
        int a;

        for (ci = 0; ci < (size_t)base_model->constraint_count; ++ci) {
            if (base_model->constraints[ci].fixed_mask != 0) {
                has_fixed = 1;
                break;
            }
        }
        if (has_fixed) {
            if (prev_u == NULL) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*BOUNDARY,FIXED 缺少上一分析步末位移");
                return error->code;
            }
            resolved_constraints = (CcxConstraint *)malloc(
                (size_t)base_model->constraint_count *
                sizeof(*resolved_constraints));
            if (resolved_constraints == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配 FIXED 约束解析副本失败");
                return error->code;
            }
            memcpy(resolved_constraints, base_model->constraints,
                   (size_t)base_model->constraint_count *
                       sizeof(*resolved_constraints));
            for (ci = 0; ci < (size_t)base_model->constraint_count; ++ci) {
                CcxConstraint *constraint = &resolved_constraints[ci];

                for (a = 0; a < 6; ++a) {
                    if ((constraint->fixed_mask &
                         (1U << (unsigned int)a)) != 0 &&
                        constraint->node_index >= 0 &&
                        constraint->node_index <
                            base_model->node_count) {
                        constraint->prescribed[a] =
                            prev_u[(size_t)constraint->node_index * 6 +
                                   (size_t)a];
                    }
                }
                constraint->fixed_mask = 0;
            }
            resolved_base = *base_model;
            resolved_base.constraints = resolved_constraints;
            base_model = &resolved_base;
        }
    }
    if (!(period > 0.0) || !isfinite(period)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "分析步总时间必须为正");
        free(resolved_constraints);
        return error->code;
    }
    if (!(min_delta > 0.0) || !isfinite(min_delta)) {
        min_delta = 1.0e-6;
    }
    if (!(max_delta > 0.0) || !isfinite(max_delta)) {
        max_delta = period;
    }
    if (min_delta > period) {
        min_delta = period;
    }
    if (max_delta > period) {
        max_delta = period;
    }
    if (max_delta < min_delta) {
        max_delta = min_delta;
    }
    if (!(delta > 0.0) || !isfinite(delta)) {
        delta = max_delta;
    }
    if (delta < min_delta) {
        delta = min_delta;
    }
    if (delta > max_delta) {
        delta = max_delta;
    }
    status = two_step_build_workspaces(
        base_model, spec, has_dist, load_baseline, prescribed_start,
        dload_baseline, temperature_start,
        &free_model, &active_model, &free_workspace, &active_workspace,
        error);
    if (status != CCX_OK) {
        free(resolved_constraints);
        return status;
    }
    if (pair_disabled != NULL) {
        ccx_int pair_index;

        for (pair_index = 0; pair_index < base_model->contact_pair_count;
             ++pair_index) {
            if (!pair_disabled[pair_index]) {
                continue;
            }
            status = ccx_contact_workspace_set_pair_disabled(
                &free_workspace.contact, pair_index, 1, error);
            if (status == CCX_OK && has_dist) {
                status = ccx_contact_workspace_set_pair_disabled(
                    &active_workspace.contact, pair_index, 1, error);
            }
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    if (pair_ramp != NULL) {
        ccx_int pair_index;

        for (pair_index = 0; pair_index < base_model->contact_pair_count;
             ++pair_index) {
            if (!pair_ramp[pair_index]) {
                continue;
            }
            status = ccx_contact_workspace_prepare_pair_ramp(
                &free_workspace.contact, pair_index, prev_u, error);
            if (status == CCX_OK && has_dist) {
                status = ccx_contact_workspace_prepare_pair_ramp(
                    &active_workspace.contact, pair_index, prev_u, error);
            }
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    if (contact_store != NULL && contact_store->pair_count > 0) {
        status = ccx_contact_workspace_import_state(
            &free_workspace.contact, contact_store, error);
        if (status == CCX_OK && has_dist) {
            status = ccx_contact_workspace_import_state(
                &active_workspace.contact, contact_store, error);
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    if (strain_map != NULL) {
        nl_initial_strain_sync_workspace(&free_workspace, strain_map);
        status = nl_initial_strain_apply_changes(
            &free_workspace, strain_map, prev_u, changes, change_count,
            error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (has_dist) {
            nl_initial_strain_sync_workspace(&active_workspace, strain_map);
        }
    }
    while (time < period - 1.0e-12 * period) {
        CcxNlWorkspace *workspace;
        double committed_residual = 0.0;
        double residual_norm = 0.0;
        double increment_time;
        int used_iterations = 0;
        int use_active = 0;
        int retry = 0;

        if (spec->step_max_increments > 0 &&
            increment >= spec->step_max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非线性静力达到 *STEP,INC 增量上限");
            status = error->code;
            goto cleanup;
        }
        target = time + delta;
        if (target > period) {
            target = period;
        }
        if (!(target > time + 1.0e-14 * period)) {
            target = period;
        }
        target = nl_next_amplitude_breakpoint(&free_workspace, time, target);
        if (!(target > time + 1.0e-14 * period)) {
            target = fmin(period, time + delta);
        }
        if (has_dist) {
            double limit_sq =
                definition->reference_length * definition->reference_length;
            double distance_sq =
                two_step_dist_sq(base_model, prev_u, definition);

            if (*dist_active == 0) {
                if (distance_sq >= limit_sq) {
                    *dist_active = 1;
                }
            } else if (*dist_force > 0.0) {
                *dist_active = 0;
                *dist_force = 0.0;
            }
            use_active = *dist_active;
        }
        workspace = (has_dist && use_active) ? &active_workspace
                                             : &free_workspace;
        workspace->committed_time = time;
        for (i = 0; i < global_dof_count; ++i) {
            ccx_int free_index = workspace->free_index[i];

            if (free_index != CCX_INDEX_NONE) {
                workspace->u_free[free_index] = prev_u[i];
            }
        }
        increment_time = target - time;
        (void)increment_time;
        status = nl_solve_increment(workspace, target, workspace->u_free,
                                    workspace->work_u, &used_iterations,
                                    error);
        if (status == CCX_OK) {
            status = nl_commit_trial_history(
                workspace, workspace->work_u, target, &committed_residual,
                error);
        }
        if (status != CCX_OK) {
            if (!spec->static_direct &&
                delta > min_delta * (1.0 + 1.0e-9)) {
                delta *= 0.5;
                if (delta < min_delta) {
                    delta = min_delta;
                }
                ccx_error_init(error);
                retry = 1;
            } else {
                ccx_error_set(error, status, 0,
                              spec->static_direct
                                  ? "两步几何非线性静力固定增量求解未收敛"
                                  : "两步几何非线性静力在最小增量下未收敛");
                goto cleanup;
            }
        }
        if (retry) {
            continue;
        }
        memcpy(workspace->u_free, workspace->work_u,
               workspace->free_count * sizeof(*workspace->u_free));
        workspace->committed_time = target;
        status = nl_assemble_system(workspace, workspace->u_free, target, 0,
                                    &residual_norm, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        memcpy(prev_u, workspace->u_global,
               global_dof_count * sizeof(*prev_u));
        final_residual = residual_norm;
        time = target;
        ++increment;
        total_iterations += used_iterations;
        if (has_dist) {
            if (use_active) {
                ccx_int node_a = definition->node_indices[0];
                ccx_int node_b = definition->node_indices[1];
                int dir = definition->jmax;
                double dx_j =
                    base_model->nodes[node_a].xyz[dir] +
                    prev_u[(size_t)node_a * 6 + (size_t)dir] -
                    base_model->nodes[node_b].xyz[dir] -
                    prev_u[(size_t)node_b * 6 + (size_t)dir];
                double a1 = 2.0 * dx_j;
                ccx_int dep_global = node_a * 6 + dir;

                if (fabs(a1) <= 1.0e-14) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "DIST *MPC 约束反力计算主导分量退化");
                    status = error->code;
                    goto cleanup;
                }
                *dist_force =
                    (workspace->internal_global[(size_t)dep_global] -
                     workspace->external_global[(size_t)dep_global]) /
                    a1;
            } else {
                *dist_force = 0.0;
            }
        }
        status = two_step_append_history(
            result, &history_capacity, increment, target,
            (ccx_int)(used_iterations > 0 ? used_iterations : 1),
            committed_residual, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = two_step_append_snapshot(
            result, &snapshot_capacity, increment - 1, workspace, target,
            residual_norm, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        last_workspace = workspace;
        if (!spec->static_direct && used_iterations <= 12) {
            delta = fmin(max_delta, delta * 1.5);
        } else if (!spec->static_direct && used_iterations >= 20) {
            delta = fmax(min_delta, delta * 0.75);
        }
        if (increment > 20000) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "两步几何非线性静力增量数量超过上限");
            status = error->code;
            goto cleanup;
        }
    }
    if (last_workspace == NULL) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "两步几何非线性静力未完成任何增量");
        status = error->code;
        goto cleanup;
    }
    status = nl_prepare_result(last_workspace, result, error);
    if (status == CCX_OK) {
        status = nl_collect_element_results(last_workspace, result, error);
    }
    if (status == CCX_OK) {
        status = ccx_contact_fill_result(&last_workspace->contact, result,
                                         error);
    }
    if (status == CCX_OK && contact_store != NULL) {
        status = ccx_contact_state_store_capture(
            contact_store, &last_workspace->contact, error);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }
    result->max_free_residual = final_residual;
    result->is_nonlinear = 1;
    result->is_material_nonlinear = 0;
    result->is_contact_nonlinear =
        (last_workspace->model->contact_pair_count > 0 ||
         last_workspace->model->tie_count > 0) ? 1 : 0;
    result->increment_count = increment;
    result->iteration_count = total_iterations;
    result->final_load_factor = 1.0;
    status = CCX_OK;

cleanup:
    nl_workspace_free(&free_workspace);
    if (has_dist) {
        nl_workspace_free(&active_workspace);
    }
    free(resolved_constraints);
    return status;
}

/*
 * 求解两步几何非线性静力序列：第一分析步使用预载快照载荷、约束和方程，
 * 第二分析步使用合并后的模型状态，从第一分析步末总位移继续并按其载荷
 * 与指定位移起点线性过渡到第二分析步值；两步各自保存逐增量结果快照。
 * model：解析后的模型；spec：解析后的两步分析请求；first、second：输出
 * 两步结果，调用前已初始化；error：错误对象。
 * 返回值：成功返回 CCX_OK，校验、求解或内存失败返回相应错误码。
 */
int ccx_analyze_geometric_static_two_step(const CcxModel *model,
                                          const CcxAnalysisSpec *spec,
                                          CcxStaticResult *first,
                                          CcxStaticResult *second,
                                          CcxError *error)
{
    CcxModel first_model;
    CcxAnalysisSpec first_spec;
    CcxAnalysisSpec second_spec;
    CcxModel second_model;
    ccx_int dist_index;
    int has_dist;
    const CcxMpcDefinition *definition = NULL;
    size_t global_dof_count;
    double *prev_u = NULL;
    double *load_baseline = NULL;
    double *prescribed_start = NULL;
    double *dload_baseline = NULL;
    unsigned char *element_states = NULL;
    unsigned char *pair_disabled = NULL;
    unsigned char *pair_ramp = NULL;
    double *temperature_state = NULL;
    CcxElement *first_elements = NULL;
    CcxElement *second_elements = NULL;
    CcxSurfaceInteraction *first_interactions = NULL;
    CcxSurfaceInteraction *second_interactions = NULL;
    ccx_int first_interaction_count = 0;
    ccx_int second_interaction_count = 0;
    CcxContactStateStore contact_store;
    NlInitialStrainMap strain_map;
    int strain_map_ready = 0;
    int dist_active = 0;
    double dist_force = 0.0;
    ccx_int i;
    ccx_int j;
    int status;

    ccx_contact_state_store_init(&contact_store);

    if (model == NULL || spec == NULL || first == NULL || second == NULL ||
        error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "两步几何非线性静力求解参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    status = nl_validate_nlgeom_sequence_model(model, spec, 2, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_analysis_element_change_states(
        model, spec->preload_element_changes,
        spec->preload_element_change_count, spec->element_changes,
        spec->element_change_count, &element_states, error);
    if (status != CCX_OK) {
        return status;
    }
    status = nl_initial_strain_map_init(model, &strain_map, error);
    if (status != CCX_OK) {
        free(element_states);
        return status;
    }
    strain_map_ready = 1;
    dist_index = two_step_find_dist(model);
    has_dist = (dist_index != CCX_INDEX_NONE) ? 1 : 0;
    if (has_dist) {
        definition = &model->mpc_definitions[dist_index];
    }
    global_dof_count = (size_t)model->node_count * 6;
    prev_u = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                              sizeof(*prev_u));
    prescribed_start =
        (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                         sizeof(*prescribed_start));
    if (prev_u == NULL || prescribed_start == NULL) {
        free(prev_u);
        free(prescribed_start);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配两步几何非线性静力初始状态数组失败");
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        return error->code;
    }
    first_model = *model;
    first_elements = (CcxElement *)calloc(
        (size_t)model->element_count > 0
            ? (size_t)model->element_count
            : 1,
        sizeof(*first_elements));
    if (first_elements == NULL) {
        free(element_states);
        free(prev_u);
        free(prescribed_start);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配第一分析步单元状态副本失败");
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        return error->code;
    }
    if (model->element_count > 0) {
        memcpy(first_elements, model->elements,
               (size_t)model->element_count * sizeof(*first_elements));
    }
    for (i = 0; i < model->element_count; ++i) {
        first_elements[i].removed = element_states[i] ? 0 : 1;
    }
    pair_disabled = (unsigned char *)calloc(
        model->contact_pair_count > 0
            ? (size_t)model->contact_pair_count
            : 1,
        sizeof(*pair_disabled));
    pair_ramp = (unsigned char *)calloc(
        model->contact_pair_count > 0
            ? (size_t)model->contact_pair_count
            : 1,
        sizeof(*pair_ramp));
    if (pair_disabled == NULL || pair_ramp == NULL ||
        nl_temperature_state_init(model, &temperature_state, error) !=
            CCX_OK) {
        if (pair_disabled == NULL || pair_ramp == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配接触对禁用或激活状态数组失败");
        }
        free(pair_disabled);
        free(pair_ramp);
        free(temperature_state);
        free(first_elements);
        free(element_states);
        free(prev_u);
        free(prescribed_start);
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        return error->code;
    }
    status = nl_apply_contact_pair_changes(
        model, pair_disabled, spec->preload_contact_pair_changes,
        spec->preload_contact_pair_change_count, error);
    if (status == CCX_OK) {
        status = nl_build_contact_pair_ramp(
            model, pair_ramp, spec->preload_contact_pair_changes,
            spec->preload_contact_pair_change_count, error);
    }
    if (status != CCX_OK) {
        free(pair_disabled);
        free(pair_ramp);
        free(temperature_state);
        free(first_elements);
        free(element_states);
        free(prev_u);
        free(prescribed_start);
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        return status;
    }
    first_model.elements = first_elements;
    first_model.element_capacity = (size_t)model->element_count;
    first_model.loads = spec->preload_loads;
    first_model.load_count = spec->preload_load_count;
    first_model.load_capacity =
        (spec->preload_load_count > 0) ? (size_t)spec->preload_load_count : 0;
    first_model.dloads = spec->preload_dloads;
    first_model.dload_count = spec->preload_dload_count;
    first_model.dload_capacity =
        (spec->preload_dload_count > 0) ? (size_t)spec->preload_dload_count : 0;
    first_model.constraints = spec->preload_constraints;
    first_model.constraint_count = spec->preload_constraint_count;
    first_model.constraint_capacity = spec->preload_constraint_capacity;
    first_model.equations = spec->preload_equations;
    first_model.equation_count = spec->preload_equation_count;
    first_model.equation_capacity =
        (spec->preload_equation_count > 0)
            ? (size_t)spec->preload_equation_count
            : 0;
    first_spec = *spec;
    first_spec.has_preload = 0;
    first_spec.static_two_step = 0;
    first_spec.static_two_step_nlgeom = 0;
    first_spec.preload_from_static = 0;
    first_spec.step_count = 1;
    first_spec.output_step_number = 1;
    first_spec.nlgeom = 1;
    first_spec.static_initial_increment = spec->preload_static_initial_increment;
    first_spec.static_time_period = spec->preload_static_time_period;
    first_spec.static_min_increment = spec->preload_static_min_increment;
    first_spec.static_max_increment = spec->preload_static_max_increment;
    first_spec.static_direct = spec->preload_static_direct;
    first_spec.step_max_increments = spec->preload_step_max_increments;
    first_spec.step_time = spec->preload_static_time_period;
    first_spec.amplitude_time_offset = 0.0;
    first_spec.temperatures = spec->preload_temperatures;
    first_spec.temperature_count = spec->preload_temperature_count;
    first_spec.temperature_capacity = spec->preload_temperature_capacity;
    first_spec.contact_pair_change_count = 0;
    status = ccx_analysis_build_step_interactions(
        model, spec, 1, &first_interactions, &first_interaction_count, error);
    if (status != CCX_OK) {
        free(first_elements);
        free(pair_disabled);
        free(pair_ramp);
        free(temperature_state);
        free(element_states);
        free(prev_u);
        free(prescribed_start);
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        ccx_contact_state_store_free(&contact_store);
        return status;
    }
    first_model.interactions = first_interactions;
    first_model.interaction_count = model->interaction_count;
    first_model.interaction_capacity =
        (first_interaction_count > 0) ? (size_t)first_interaction_count : 0;
    status = nl_run_analysis_step(
        &first_model, &first_spec, has_dist, definition, first, prev_u,
        &dist_active, &dist_force, NULL, NULL, NULL,
        spec->preload_element_changes, spec->preload_element_change_count,
        &strain_map, &contact_store, pair_disabled, pair_ramp, temperature_state,
        error);
    ccx_analysis_free_step_interactions(first_interactions,
                                        first_interaction_count);
    first_interactions = NULL;
    free(first_elements);
    first_elements = NULL;
    if (status != CCX_OK) {
        free(pair_disabled);
        free(pair_ramp);
        free(temperature_state);
        free(element_states);
        free(prev_u);
        free(prescribed_start);
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        ccx_contact_state_store_free(&contact_store);
        return status;
    }
    nl_temperature_state_advance(
        temperature_state, spec->preload_temperatures,
        spec->preload_temperature_count);
    second_model = *model;
    second_elements = (CcxElement *)calloc(
        (size_t)model->element_count > 0
            ? (size_t)model->element_count
            : 1,
        sizeof(*second_elements));
    if (second_elements == NULL) {
        free(pair_disabled);
        free(pair_ramp);
        free(temperature_state);
        free(element_states);
        free(prev_u);
        free(prescribed_start);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配第二分析步单元状态副本失败");
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        ccx_contact_state_store_free(&contact_store);
        return error->code;
    }
    if (model->element_count > 0) {
        memcpy(second_elements, model->elements,
               (size_t)model->element_count * sizeof(*second_elements));
    }
    for (i = 0; i < model->element_count; ++i) {
        second_elements[i].removed =
            element_states[(size_t)model->element_count + (size_t)i] ? 0 : 1;
    }
    second_model.elements = second_elements;
    second_model.element_capacity = (size_t)model->element_count;
    load_baseline = (double *)calloc(
        second_model.load_count > 0 ? (size_t)second_model.load_count : 1,
        sizeof(*load_baseline));
    if (load_baseline == NULL) {
        free(second_elements);
        free(pair_disabled);
        free(pair_ramp);
        free(temperature_state);
        free(element_states);
        free(prev_u);
        free(prescribed_start);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配第二分析步载荷起点数组失败");
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        ccx_contact_state_store_free(&contact_store);
        return error->code;
    }
    for (i = 0; i < second_model.load_count; ++i) {
        const CcxLoad *load = &second_model.loads[i];

        for (j = 0; j < spec->preload_load_count; ++j) {
            const CcxLoad *base = &spec->preload_loads[j];

            if (base->node_index == load->node_index &&
                base->dof == load->dof &&
                base->load_case == load->load_case) {
                load_baseline[i] = base->value;
                break;
            }
        }
    }
    dload_baseline = (double *)calloc(
        second_model.dload_count > 0 ? (size_t)second_model.dload_count : 1,
        sizeof(*dload_baseline));
    if (dload_baseline == NULL) {
        free(second_elements);
        free(pair_disabled);
        free(pair_ramp);
        free(temperature_state);
        free(element_states);
        free(prev_u);
        free(load_baseline);
        free(prescribed_start);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配第二分析步分布载荷起点数组失败");
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        ccx_contact_state_store_free(&contact_store);
        return error->code;
    }
    for (i = 0; i < second_model.dload_count; ++i) {
        const CcxDistributedLoad *load = &second_model.dloads[i];

        for (j = 0; j < spec->preload_dload_count; ++j) {
            const CcxDistributedLoad *base = &spec->preload_dloads[j];

            if (base->element_index == load->element_index &&
                base->kind == load->kind && base->face == load->face &&
                base->load_case == load->load_case) {
                dload_baseline[i] = base->magnitude;
                break;
            }
        }
    }
    for (i = 0; i < (ccx_int)spec->preload_constraint_count; ++i) {
        const CcxConstraint *constraint = &spec->preload_constraints[i];
        int a;

        if (constraint->node_index < 0 ||
            constraint->node_index >= model->node_count) {
            continue;
        }
        for (a = 0; a < 6; ++a) {
            if ((constraint->dof_mask & (1U << (unsigned int)a)) != 0) {
                prescribed_start[(size_t)constraint->node_index * 6 +
                                 (size_t)a] = constraint->prescribed[a];
            }
        }
    }
    second_spec = *spec;
    second_spec.output_step_number = 2;
    second_spec.step_time = spec->static_time_period;
    second_spec.amplitude_time_offset = spec->preload_static_time_period;
    second_spec.nlgeom = 1;
    second_spec.contact_pair_change_count = 0;
    status = nl_apply_contact_pair_changes(
        model, pair_disabled, spec->contact_pair_changes,
        spec->contact_pair_change_count, error);
    if (status == CCX_OK) {
        status = nl_build_contact_pair_ramp(
            model, pair_ramp, spec->contact_pair_changes,
            spec->contact_pair_change_count, error);
    }
    if (status != CCX_OK) {
        free(second_elements);
        free(pair_disabled);
        free(pair_ramp);
        free(temperature_state);
        free(element_states);
        free(load_baseline);
        free(dload_baseline);
        free(prev_u);
        free(prescribed_start);
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        ccx_contact_state_store_free(&contact_store);
        return status;
    }
    status = ccx_analysis_build_step_interactions(
        model, spec, 2, &second_interactions, &second_interaction_count,
        error);
    if (status != CCX_OK) {
        free(second_elements);
        free(pair_disabled);
        free(pair_ramp);
        free(temperature_state);
        free(element_states);
        free(load_baseline);
        free(dload_baseline);
        free(prev_u);
        free(prescribed_start);
        if (strain_map_ready) {
            nl_initial_strain_map_free(&strain_map);
        }
        ccx_contact_state_store_free(&contact_store);
        return status;
    }
    second_model.interactions = second_interactions;
    second_model.interaction_count = model->interaction_count;
    second_model.interaction_capacity =
        (second_interaction_count > 0)
            ? (size_t)second_interaction_count
            : 0;
    status = nl_run_analysis_step(
        &second_model, &second_spec, has_dist, definition, second, prev_u,
        &dist_active, &dist_force, load_baseline, prescribed_start,
        dload_baseline,
        spec->element_changes, spec->element_change_count, &strain_map,
        &contact_store, pair_disabled, pair_ramp, temperature_state, error);
    ccx_analysis_free_step_interactions(second_interactions,
                                        second_interaction_count);
    second_interactions = NULL;
    free(second_elements);
    free(pair_disabled);
    free(pair_ramp);
    free(temperature_state);
    free(element_states);
    free(load_baseline);
    free(dload_baseline);
    free(prev_u);
    free(prescribed_start);
    if (strain_map_ready) {
        nl_initial_strain_map_free(&strain_map);
    }
    ccx_contact_state_store_free(&contact_store);
    return status;
}

/*
 * 单分析步几何非线性静力分析中的 DIST 单边约束求解入口：复用两步
 * 分析的激活/自由工作区切换与逐增量快照机制，从零位移开始求解本步。
 * model：模型；spec：分析请求；result：输出结果（调用前已初始化）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int nl_analyze_dist_single_step(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxStaticResult *result, CcxError *error)
{
    ccx_int dist_index;
    const CcxMpcDefinition *definition;
    size_t global_dof_count;
    double *prev_u;
    int dist_active = 0;
    double dist_force = 0.0;
    int status;

    if (model == NULL || spec == NULL || result == NULL || error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "DIST 单步几何非线性求解参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    dist_index = two_step_find_dist(model);
    if (dist_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "DIST 单步几何非线性求解缺少 DIST 定义");
        return error->code;
    }
    definition = &model->mpc_definitions[dist_index];
    global_dof_count = (size_t)model->node_count * 6;
    prev_u = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                              sizeof(*prev_u));
    if (prev_u == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配 DIST 单步初始位移数组失败");
        return error->code;
    }
    status = nl_run_analysis_step(
        model, spec, 1, definition, result, prev_u, &dist_active,
        &dist_force, NULL, NULL, NULL, NULL, 0, NULL, NULL, NULL, NULL,
        NULL, error);
    free(prev_u);
    return status;
}
