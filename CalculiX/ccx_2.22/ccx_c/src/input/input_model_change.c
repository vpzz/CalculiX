/*
 * 输入解析：input_model_change 源文件。
 * 处理频率/扰动频率分析步内的 *MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE/ADD，
 * 以及两步几何非线性静力分析步内的 *MODEL CHANGE,TYPE=ELEMENT 元素移除
 * 与带应变重新激活（REMOVE、ADD=WITH STRAIN）。
 */

#include "input_internal.h"

/*
 * 把文本规范为大写并去除全部空白，用于接触模型变更选项和取值比较。
 * source：原始文本；destination：输出缓冲区；capacity：输出缓冲区容量。
 * 返回值：成功返回 1，输出超长返回 0。
 */
static int model_change_normalize(const char *source, char *destination,
                                  size_t capacity)
{
    size_t used = 0;

    while (*source != '\0') {
        unsigned char ch = (unsigned char)*source;

        if (isspace(ch)) {
            ++source;
            continue;
        }
        if (used + 1 >= capacity) {
            return 0;
        }
        destination[used++] = (char)toupper(ch);
        ++source;
    }
    destination[used] = '\0';
    return 1;
}

/*
 * 处理 *MODEL CHANGE 关键字：校验所在的未结束分析步和选项组合，
 * 记录接触对动作（REMOVE 禁用、ADD 启用）并开始单行数据块。
 * state：解析器状态；keyword：已解析的关键字选项和取值。
 * 返回值：成功返回 CCX_OK，位置、选项、取值或组合错误返回相应错误码。
 */
int handle_model_change(CcxParserState *state, const CcxKeyword *keyword)
{
    int type_kind = 0;
    int add = 0;
    int remove = 0;
    int add_with_strain = 0;
    int add_strainfree = 0;
    int mech_to_residual = 0;
    int mech_seen = 0;
    int i;

    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODEL CHANGE 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    for (i = 0; i < keyword->option_count; ++i) {
        char name[CCX_OPTION_NAME_MAX];
        char value[CCX_NAME_MAX];

        if (!model_change_normalize(keyword->option_name[i], name,
                                    sizeof(name)) ||
            !model_change_normalize(keyword->option_value[i], value,
                                    sizeof(value))) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODEL CHANGE 选项名称或取值过长");
            return state->error->code;
        }
        if (strcmp(name, "TYPE") == 0) {
            if (strcmp(value, "CONTACTPAIR") == 0) {
                type_kind = 1;
                continue;
            }
            if (strcmp(value, "ELEMENT") == 0) {
                type_kind = 2;
                continue;
            }
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "MODEL CHANGE 只支持 TYPE=CONTACT PAIR 或 "
                          "TYPE=ELEMENT");
            return state->error->code;
        } else if (strcmp(name, "ADD") == 0) {
            if (keyword->option_value[i][0] != '\0') {
                if (strcmp(value, "WITHSTRAIN") == 0) {
                    add_with_strain = 1;
                } else if (strcmp(value, "STRAINFREE") == 0) {
                    add_strainfree = 1;
                } else {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "MODEL CHANGE 的 ADD 选项不接受取值");
                    return state->error->code;
                }
            } else {
                add = 1;
            }
        } else if (strcmp(name, "REMOVE") == 0) {
            if (keyword->option_value[i][0] != '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "MODEL CHANGE 的 REMOVE 选项不接受取值");
                return state->error->code;
            }
            remove = 1;
        } else if (strcmp(name, "MECHSTRAINTORESIDUAL") == 0) {
            if (mech_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*MODEL CHANGE 的 MECHSTRAINTORESIDUAL 选项"
                              "重复");
                return state->error->code;
            }
            mech_seen = 1;
            mech_to_residual = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "关键字 *MODEL CHANGE 不支持选项 %s",
                          keyword->option_name[i]);
            return state->error->code;
        }
    }
    if (type_kind == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODEL CHANGE 需要 TYPE=CONTACT PAIR 或 TYPE=ELEMENT");
        return state->error->code;
    }
    if (type_kind == 1) {
        if (add_with_strain) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "MODEL CHANGE 暂不支持 ADD=WITH STRAIN");
            return state->error->code;
        }
        if (add_strainfree) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "MODEL CHANGE 暂不支持 ADD=STRAINFREE");
            return state->error->code;
        }
        if (mech_to_residual) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "MODEL CHANGE 暂不支持 MECHSTRAINTORESIDUAL");
            return state->error->code;
        }
    } else {
        if (mech_to_residual &&
            (add || add_with_strain || add_strainfree || remove)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODEL CHANGE 的 MECHSTRAINTORESIDUAL 不能与 "
                          "ADD 或 REMOVE 同时使用");
            return state->error->code;
        }
        if ((add && add_with_strain) || (add && add_strainfree) ||
            (add_with_strain && add_strainfree)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODEL CHANGE 的 ADD 动作不能重复或组合指定");
            return state->error->code;
        }
        if ((add || add_with_strain || add_strainfree) && remove) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODEL CHANGE 的 ADD 与 REMOVE 不能同时使用");
            return state->error->code;
        }
        if (!add && !add_with_strain && !add_strainfree && !remove &&
            !mech_to_residual) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODEL CHANGE,TYPE=ELEMENT 必须指定 REMOVE 或 "
                          "ADD/ADD=STRAINFREE/ADD=WITH STRAIN 或 "
                          "MECHSTRAINTORESIDUAL");
            return state->error->code;
        }
        state->model_change_element = 1;
        state->model_change_action =
            remove          ? CCX_ELEMENT_CHANGE_REMOVE
            : add_with_strain ? CCX_ELEMENT_CHANGE_ADD_WITH_STRAIN
            : (add || add_strainfree) ? CCX_ELEMENT_CHANGE_ADD
                                      : CCX_ELEMENT_CHANGE_MECH_TO_RESIDUAL;
        state->model_change_disabled = remove ? 1 : 0;
        begin_block(state, BLOCK_MODEL_CHANGE);
        return CCX_OK;
    }
    if (add && remove) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODEL CHANGE 的 ADD 与 REMOVE 不能同时使用");
        return state->error->code;
    }
    if (!add && !remove) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODEL CHANGE 必须指定 ADD 或 REMOVE");
        return state->error->code;
    }
    state->model_change_element = 0;
    state->model_change_disabled = remove ? 1 : 0;
    begin_block(state, BLOCK_MODEL_CHANGE);
    return CCX_OK;
}

/*
 * 解析元素模型变更数据行中的字段文本：正整数按单元号查找，其余文本按
 * 单元集合名称查找；展开后校验单元为三维实体（C3D8I 除外）并追加到当前
 * 分析步的元素模型变更记录。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；字段为空、单元/集合不存在、集合为空、单元
 * 类型不支持、重复定义或内存不足返回相应错误码。
 */
static int parse_model_change_element_field(CcxParserState *state,
                                            const char *field)
{
    ccx_int id = 0;
    ccx_int element_index;

    if (field[0] == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODEL CHANGE,TYPE=ELEMENT 的元素号或单元集合不能为空");
        return state->error->code;
    }
    if (ccx_parse_int64(field, &id)) {
        if (id <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODEL CHANGE,TYPE=ELEMENT 的元素号必须为正整数");
            return state->error->code;
        }
        element_index = ccx_model_find_element(state->model, id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "MODEL CHANGE,TYPE=ELEMENT 引用了不存在的单元：%"
                          PRId64, id);
            return state->error->code;
        }
        {
            const CcxElement *element =
                &state->model->elements[element_index];
            const CcxElementTypeInfo *info =
                ccx_element_type_info(element->type);

            if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
                info->dimension != 3 ||
                info->type == CCX_ELEMENT_C3D8I) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "MODEL CHANGE,TYPE=ELEMENT 只支持三维实体单元"
                              "（不含 C3D8I）：%" PRId64, id);
                return state->error->code;
            }
        }
        return ccx_analysis_spec_append_element_change(
            state->spec, element_index, state->model_change_action,
            state->error);
    }
    {
        ccx_int set_index =
            ccx_model_find_element_set(state->model, field);
        const CcxIdSet *set;
        ccx_int k;

        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "MODEL CHANGE,TYPE=ELEMENT 引用了不存在的单元或"
                          "单元集合：%s", field);
            return state->error->code;
        }
        set = &state->model->element_sets[set_index];
        if (set->count <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "MODEL CHANGE,TYPE=ELEMENT 引用的单元集合为空：%s",
                          field);
            return state->error->code;
        }
        for (k = 0; k < set->count; ++k) {
            char id_text[64];
            int status;

            snprintf(id_text, sizeof(id_text), "%" PRId64, set->ids[k]);
            status = parse_model_change_element_field(state, id_text);
            if (status != CCX_OK) {
                return status;
            }
        }
        return CCX_OK;
    }
}

/*
 * 解析 *MODEL CHANGE 的从面/主面数据行并按模型中已定义接触对匹配索引。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；重复数据行、字段数错误、面不存在、
 * 主从顺序反向、接触对未定义或记录分配失败返回相应错误码。
 */
int parse_model_change_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int slave_surface;
    ccx_int master_surface;
    ccx_int pair_index = CCX_INDEX_NONE;
    ccx_int reverse_index = CCX_INDEX_NONE;
    ccx_int i;
    int status;

    if (state->model_change_element) {
        int field_index;

        if (count <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODEL CHANGE,TYPE=ELEMENT 需要至少一个元素号或"
                          "单元集合");
            return state->error->code;
        }
        for (field_index = 0; field_index < count; ++field_index) {
            int status = parse_model_change_element_field(
                state, fields[field_index]);
            if (status != CCX_OK) {
                return status;
            }
        }
        return CCX_OK;
    }
    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODEL CHANGE 需要且只能有一行数据");
        return state->error->code;
    }
    if (count != 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODEL CHANGE 数据行需要 从面,主面 两个字段");
        return state->error->code;
    }
    if (fields[0][0] == '\0' || fields[1][0] == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODEL CHANGE 的从面或主面名称不能为空");
        return state->error->code;
    }
    slave_surface = ccx_model_find_surface(state->model, fields[0]);
    master_surface = ccx_model_find_surface(state->model, fields[1]);
    if (slave_surface == CCX_INDEX_NONE ||
        master_surface == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODEL CHANGE 引用了不存在的面：%s",
                      (slave_surface == CCX_INDEX_NONE) ? fields[0]
                                                        : fields[1]);
        return state->error->code;
    }
    for (i = 0; i < state->model->contact_pair_count; ++i) {
        const CcxContactPair *pair = &state->model->contact_pairs[i];

        if (pair->slave_surface == slave_surface &&
            pair->master_surface == master_surface) {
            pair_index = i;
            break;
        }
        if (pair->slave_surface == master_surface &&
            pair->master_surface == slave_surface) {
            reverse_index = i;
        }
    }
    if (pair_index == CCX_INDEX_NONE) {
        if (reverse_index != CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODEL CHANGE 的接触对主从顺序反了：从面必须在前、"
                          "主面在后");
        } else {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODEL CHANGE 未找到匹配的接触对：从面 %s，主面 %s",
                          fields[0], fields[1]);
        }
        return state->error->code;
    }
    status = ccx_analysis_spec_append_contact_change(
        state->spec, pair_index, state->model_change_disabled,
        state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
    }
    return status;
}

/*
 * 在当前分析步结束前校验接触对模型变更只用于频率/扰动频率分析步。
 * state：解析器状态。
 * 返回值：无变更或分析类型合法返回 CCX_OK，否则返回 CCX_ERR_UNSUPPORTED。
 */
int validate_model_change_step(CcxParserState *state)
{
    ccx_int i;

    if (state->spec->element_change_count > 0 &&
        state->spec->contact_pair_change_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "同一分析步不能混用 TYPE=ELEMENT 与 TYPE=CONTACT PAIR "
                      "的 *MODEL CHANGE");
        return state->error->code;
    }
    if (state->spec->element_change_count > 0) {
        if (!state->spec->has_static || !state->spec->nlgeom ||
            state->spec->perturbation || state->spec->has_visco ||
            state->spec->has_frequency || state->spec->has_buckle ||
            state->spec->has_dynamic || state->spec->has_modal_dynamic ||
            state->spec->has_steady_state || state->spec->has_heat) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "MODEL CHANGE,TYPE=ELEMENT 仅支持位于两步至五步"
                          "几何非线性静力分析步");
            return state->error->code;
        }
        if (state->spec->element_changes == NULL) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "元素模型变更记录数组为空");
            return state->error->code;
        }
        for (i = 0; i < state->spec->element_change_count; ++i) {
            ccx_int index =
                state->spec->element_changes[i].element_index;
            int action = state->spec->element_changes[i].action;

            if (index < 0 || index >= state->model->element_count) {
                ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                              "元素模型变更引用了不存在的单元索引");
                return state->error->code;
            }
            if (action == CCX_ELEMENT_CHANGE_MECH_TO_RESIDUAL) {
                ccx_int j;

                if (state->spec->step_count < 2 ||
                    !state->spec->has_preload ||
                    !state->spec->preload_nlgeom ||
                    !state->spec->preload_from_static) {
                    ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                                  state->line,
                                  "MECHSTRAINTORESIDUAL 仅支持多步几何非线性"
                                  "静力分析步且需要前一分析步");
                    return state->error->code;
                }
                for (j = 0; j < state->spec->element_change_count; ++j) {
                    if (state->spec->element_changes[j].action !=
                        CCX_ELEMENT_CHANGE_MECH_TO_RESIDUAL) {
                        ccx_error_set(state->error, CCX_ERR_INPUT,
                                      state->line,
                                      "*MODEL CHANGE 的 "
                                      "MECHSTRAINTORESIDUAL 不能与 ADD 或 "
                                      "REMOVE 在同一分析步混用");
                        return state->error->code;
                    }
                }
            }
        }
    }
    if (state->spec->contact_pair_change_count <= 0) {
        return CCX_OK;
    }
    if (!state->spec->has_frequency &&
        !(state->spec->has_static && state->spec->nlgeom &&
          !state->spec->perturbation && !state->spec->has_visco &&
          !state->spec->has_buckle && !state->spec->has_dynamic &&
          !state->spec->has_modal_dynamic &&
          !state->spec->has_steady_state && !state->spec->has_heat &&
          state->spec->step_count >= 1 &&
          state->spec->step_count <= 5 &&
          (state->spec->step_count == 1 ||
           (state->spec->preload_from_static &&
            state->spec->preload_nlgeom)) &&
          state->model->contact_pair_count > 0)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "MODEL CHANGE 仅支持频率/扰动频率分析步或两步至五步"
                      "几何非线性静力分析步");
        return state->error->code;
    }
    if (!state->spec->has_frequency) {
        ccx_int j;

        if (state->spec->contact_pair_changes == NULL) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "接触对模型变更记录数组为空");
            return state->error->code;
        }
        if (state->spec->contact_behavior_change_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "同一分析步不能混用 TYPE=CONTACT PAIR 模型变更与"
                          "*CHANGE SURFACE BEHAVIOR/*CHANGE FRICTION");
            return state->error->code;
        }
        for (i = 0; i < state->spec->contact_pair_change_count; ++i) {
            if (state->spec->contact_pair_changes[i].pair_index < 0 ||
                state->spec->contact_pair_changes[i].pair_index >=
                    state->model->contact_pair_count) {
                ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                              "接触对模型变更引用了不存在的接触对索引");
                return state->error->code;
            }
            for (j = i + 1; j < state->spec->contact_pair_change_count;
                 ++j) {
                if (state->spec->contact_pair_changes[j].pair_index ==
                    state->spec->contact_pair_changes[i].pair_index) {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "同一分析步对同一接触对重复或冲突指定 "
                                  "*MODEL CHANGE");
                    return state->error->code;
                }
            }
        }
        return CCX_OK;
    }
    if (state->spec->contact_pair_changes == NULL) {
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "接触对模型变更记录数组为空");
        return state->error->code;
    }
    for (i = 0; i < state->spec->contact_pair_change_count; ++i) {
        ccx_int pair_index =
            state->spec->contact_pair_changes[i].pair_index;

        if (pair_index < 0 ||
            pair_index >= state->model->contact_pair_count) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "接触对模型变更引用了不存在的接触对索引");
            return state->error->code;
        }
    }
    return CCX_OK;
}
