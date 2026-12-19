/*
 * 输入解析：*CHANGE SURFACE BEHAVIOR / *CHANGE FRICTION 步内接触变更源文件。
 * 解析关键字选项与目标相互作用，记录随后的 *SURFACE BEHAVIOR / *FRICTION
 * 数据行为跨分析步生效的参数变更，不修改模型原始相互作用定义。
 */

#include "input_internal.h"

/*
 * 复位解析器中的接触变更暂存状态并释放表格点数组。
 * state：解析器状态。
 */
void input_contact_change_reset(CcxParserState *state)
{
    if (state == NULL) {
        return;
    }
    free(state->contact_change_scratch.tabular_points);
    memset(&state->contact_change_scratch, 0,
           sizeof(state->contact_change_scratch));
    state->contact_change_tabular_capacity = 0;
    state->contact_change_kind = 0;
    state->contact_change_stage = 0;
    state->contact_change_interaction = CCX_INDEX_NONE;
    state->contact_change_step = 0;
}

/*
 * 判断指定相互作用是否被至少一个接触对引用。
 * model：模型；interaction_index：相互作用索引。
 * 返回值：被引用返回 1，否则返回 0。
 */
static int contact_change_interaction_used(const CcxModel *model,
                                           ccx_int interaction_index)
{
    const char *name;
    ccx_int i;

    if (model == NULL || interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        return 0;
    }
    name = model->interactions[interaction_index].name;
    for (i = 0; i < model->contact_pair_count; ++i) {
        if (ccx_names_equal(model->contact_pairs[i].interaction, name)) {
            return 1;
        }
    }
    return 0;
}

/*
 * 判断同一分析步内是否已记录同一相互作用同一类型的接触变更。
 * spec：分析请求；step_number：分析步号；interaction_index：相互作用索引；
 * kind：变更类型。返回值：存在返回 1，否则返回 0。
 */
static int contact_change_exists(const CcxAnalysisSpec *spec,
                                 int step_number,
                                 ccx_int interaction_index, int kind)
{
    ccx_int i;

    for (i = 0; i < spec->contact_behavior_change_count; ++i) {
        const CcxContactBehaviorChange *change =
            &spec->contact_behavior_changes[i];

        if (change->step_number == step_number &&
            change->interaction_index == interaction_index &&
            change->kind == kind) {
            return 1;
        }
    }
    return 0;
}

/*
 * 解析并校验 *CHANGE SURFACE BEHAVIOR / *CHANGE FRICTION 的共同部分：
 * 必须位于未结束分析步内，仅允许 INTERACTION 选项，相互作用须存在且被
 * 接触对引用，同一分析步同一相互作用同一类型不得重复。
 * state：解析器状态；keyword：关键字结构；kind：变更类型；keyword_name：
 * 错误信息中使用的关键字名称；interaction_index：输出相互作用索引。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int contact_change_parse_header(CcxParserState *state,
                                       const CcxKeyword *keyword, int kind,
                                       const char *keyword_name,
                                       ccx_int *interaction_index)
{
    static const char *const allowed[] = {"INTERACTION"};
    const char *name;
    ccx_int index;
    int status;

    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 必须位于未结束的 *STEP 内", keyword_name);
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    name = find_option(keyword, "INTERACTION");
    if (name == NULL || name[0] == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 缺少非空 INTERACTION 选项", keyword_name);
        return state->error->code;
    }
    index = ccx_model_find_interaction(state->model, name);
    if (index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 引用了不存在的相互作用：%s", keyword_name, name);
        return state->error->code;
    }
    if (!contact_change_interaction_used(state->model, index)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 的相互作用未被任何 *CONTACT PAIR 引用：%s",
                      keyword_name, name);
        return state->error->code;
    }
    if (contact_change_exists(state->spec, state->spec->step_count, index,
                              kind)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步重复定义 %s：%s", keyword_name, name);
        return state->error->code;
    }
    *interaction_index = index;
    return CCX_OK;
}

/*
 * 处理 *CHANGE SURFACE BEHAVIOR 关键字：校验步位置与 INTERACTION 选项，
 * 记录变更目标并等待紧随的 *SURFACE BEHAVIOR 重新定义压力-过盈行为。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_change_surface_behavior(CcxParserState *state,
                                   const CcxKeyword *keyword)
{
    ccx_int interaction_index = CCX_INDEX_NONE;
    int status;

    if (state->contact_change_kind != 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE 接触变更尚未完成或缺少数据关键字");
        return state->error->code;
    }
    status = contact_change_parse_header(
        state, keyword, CCX_CONTACT_CHANGE_BEHAVIOR,
        "*CHANGE SURFACE BEHAVIOR", &interaction_index);
    if (status != CCX_OK) {
        return status;
    }
    input_contact_change_reset(state);
    state->contact_change_kind = CCX_CONTACT_CHANGE_BEHAVIOR;
    state->contact_change_stage = 0;
    state->contact_change_interaction = interaction_index;
    state->contact_change_step = state->spec->step_count;
    state->contact_change_scratch.kind = CCX_CONTACT_CHANGE_BEHAVIOR;
    state->contact_change_scratch.step_number = state->spec->step_count;
    state->contact_change_scratch.interaction_index = interaction_index;
    begin_block(state, BLOCK_NONE);
    return CCX_OK;
}

/*
 * 处理 *CHANGE FRICTION 关键字：校验步位置与 INTERACTION 选项，记录变更
 * 目标并等待紧随的 *FRICTION 重新定义摩擦参数。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_change_friction(CcxParserState *state,
                           const CcxKeyword *keyword)
{
    ccx_int interaction_index = CCX_INDEX_NONE;
    int status;

    if (state->contact_change_kind != 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE 接触变更尚未完成或缺少数据关键字");
        return state->error->code;
    }
    status = contact_change_parse_header(
        state, keyword, CCX_CONTACT_CHANGE_FRICTION,
        "*CHANGE FRICTION", &interaction_index);
    if (status != CCX_OK) {
        return status;
    }
    input_contact_change_reset(state);
    state->contact_change_kind = CCX_CONTACT_CHANGE_FRICTION;
    state->contact_change_stage = 0;
    state->contact_change_interaction = interaction_index;
    state->contact_change_step = state->spec->step_count;
    state->contact_change_scratch.kind = CCX_CONTACT_CHANGE_FRICTION;
    state->contact_change_scratch.step_number = state->spec->step_count;
    state->contact_change_scratch.interaction_index = interaction_index;
    begin_block(state, BLOCK_NONE);
    return CCX_OK;
}

/*
 * 在数据块结束时完成当前接触变更：校验变更内容已定义并追加到分析请求，
 * 成功后释放暂存表格点并复位解析器状态。
 * state：解析器状态；line：数据块起始行号。
 * 返回值：成功返回 CCX_OK，内容不完整或追加失败返回相应错误码。
 */
int finish_contact_behavior_change(CcxParserState *state, size_t line)
{
    CcxContactBehaviorChange *change = &state->contact_change_scratch;
    int status;

    if (state->contact_change_kind == 0 ||
        state->contact_change_stage != 1) {
        return CCX_OK;
    }
    if (state->contact_change_kind == CCX_CONTACT_CHANGE_BEHAVIOR) {
        if (!change->behavior_defined ||
            (!change->behavior_linear && !change->behavior_hard &&
             !change->behavior_exponential && !change->behavior_tied &&
             !change->behavior_tabular)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*CHANGE SURFACE BEHAVIOR 缺少有效压力-过盈行为定义");
            return state->error->code;
        }
    } else if (state->contact_change_kind ==
               CCX_CONTACT_CHANGE_FRICTION) {
        if (!change->friction_defined) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*CHANGE FRICTION 缺少有效摩擦数据");
            return state->error->code;
        }
    } else {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "接触变更类型内部状态无效");
        return state->error->code;
    }
    change->step_number = state->contact_change_step;
    change->interaction_index = state->contact_change_interaction;
    status = ccx_analysis_spec_append_contact_behavior_change(
        state->spec, change, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    input_contact_change_reset(state);
    return CCX_OK;
}

/*
 * 把 *CHANGE CONTACT TYPE 的选项文本规范化为去除空白的大写形式。
 * source：原始选项名称或值；buffer：输出缓冲区；size：缓冲区大小。
 * 返回值：无；缓冲区始终以空字符结尾。
 */
static void contact_type_option_normalize(const char *source,
                                          char *buffer, size_t size)
{
    size_t used = 0;

    if (buffer == NULL || size == 0) {
        return;
    }
    buffer[0] = '\0';
    if (source == NULL) {
        return;
    }
    while (*source != '\0' && used + 1 < size) {
        unsigned char ch = (unsigned char)*source;

        if (!isspace(ch)) {
            buffer[used++] =
                (ch == '=') ? ' ' : (char)toupper(ch);
        }
        ++source;
    }
    buffer[used] = '\0';
}

/*
 * 处理 *CHANGE CONTACT TYPE 关键字：仅允许位于已打开的显式动力分析步
 * 内，解析并保存全局接触类型切换目标（TO NODE TO SURFACE 映射类型 1，
 * TO MASSLESS 映射类型 3）；空目标、未知或重复目标、静态步、分析步外、
 * 无接触对或同一步重复切换明确报错。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_change_contact_type(CcxParserState *state,
                               const CcxKeyword *keyword)
{
    char normalized[CCX_NAME_MAX * 2];
    char value_normalized[CCX_NAME_MAX * 2];
    const char *name;
    const char *value;
    int target_type = 0;
    ccx_int i;
    int status;

    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE CONTACT TYPE 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->has_static) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CHANGE CONTACT TYPE 仅支持显式动力分析步，"
                      "不能用于静力分析步");
        return state->error->code;
    }
    if (!state->spec->has_dynamic || !state->spec->dynamic_explicit) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CHANGE CONTACT TYPE 仅支持 *DYNAMIC,EXPLICIT "
                      "显式动力分析步");
        return state->error->code;
    }
    if (state->model->contact_pair_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE CONTACT TYPE 需要定义 *CONTACT PAIR");
        return state->error->code;
    }
    if (keyword->option_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE CONTACT TYPE 缺少目标类型"
                      "（TO NODE TO SURFACE 或 TO MASSLESS）");
        return state->error->code;
    }
    if (keyword->option_count > 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE CONTACT TYPE 只能指定一个目标类型");
        return state->error->code;
    }
    name = keyword->option_name[0];
    value = keyword->option_value[0];
    contact_type_option_normalize(name, normalized, sizeof(normalized));
    contact_type_option_normalize(value, value_normalized,
                                  sizeof(value_normalized));
    if (strcmp(normalized, "TO") == 0 && value_normalized[0] != '\0') {
        if (strcmp(value_normalized, "NODE TO SURFACE") == 0 ||
            strcmp(value_normalized, "NODETOSURFACE") == 0) {
            target_type = 1;
        } else if (strcmp(value_normalized, "MASSLESS") == 0) {
            target_type = 3;
        }
    } else if (strcmp(normalized, "TONODE TO SURFACE") == 0 ||
               strcmp(normalized, "TONODETOSURFACE") == 0 ||
               strcmp(normalized, "TO NODE TO SURFACE") == 0) {
        target_type = 1;
    } else if (strcmp(normalized, "TOMASSLESS") == 0 ||
               strcmp(normalized, "TO MASSLESS") == 0) {
        target_type = 3;
    }
    if (target_type == 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CHANGE CONTACT TYPE 目标类型不支持：%s"
                      "（仅支持 TO NODE TO SURFACE 或 TO MASSLESS）",
                      name != NULL ? name : "");
        return state->error->code;
    }
    for (i = 0; i < state->spec->contact_type_change_count; ++i) {
        if (state->spec->contact_type_changes[i].step_number ==
            state->spec->step_count) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "同一分析步重复定义 *CHANGE CONTACT TYPE");
            return state->error->code;
        }
    }
    status = ccx_analysis_spec_append_contact_type_change(
        state->spec, state->spec->step_count, target_type, state->error);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_NONE);
    return CCX_OK;
}
