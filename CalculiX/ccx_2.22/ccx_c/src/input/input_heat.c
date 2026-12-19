/*
 * 输入解析：input_heat 源文件。
 * 处理 *CONDUCTIVITY、*HEAT TRANSFER、*DFLUX、*CFLUX、*FILM 及热学关键字的
 * 明确拒绝。
 */

#include "input_internal.h"

/*
 * 判断当前分析步是否为未结束的稳态热传导步。
 * state：解析器状态。返回值：是返回 1，否则返回 0。
 */
static int in_open_heat_step(const CcxParserState *state)
{
    return state->spec->has_heat && state->spec->has_step &&
           !state->spec->step_closed;
}

/*
 * 判断单元类型是否为本阶段支持的稳态导热三维实体单元。
 * type：单元类型。返回值：支持返回 1，否则返回 0。
 */
static int heat_solid_type_supported(CcxElementType type)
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
        return 1;
    default:
        return 0;
    }
}

/*
 * 校验热载荷目标单元为受支持的三维实体并检查面编号。
 * state：解析器状态；element_index：单元数组索引；face：面编号（小于 0
 * 表示仅检查单元不检查面）；context：调用上下文名称。
 * 返回值：成功返回 CCX_OK，越界或类型不支持返回相应错误码。
 */
static int heat_check_element_face(CcxParserState *state,
                                   ccx_int element_index, int face,
                                   const char *context)
{
    const CcxModel *model = state->model;
    const CcxElement *element;
    const CcxElementTypeInfo *info;

    if (element_index < 0 || element_index >= model->element_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 引用了不存在的单元", context);
        return state->error->code;
    }
    element = &model->elements[element_index];
    if (element->removed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 引用了已移除单元：%" PRId64, context, element->id);
        return state->error->code;
    }
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 3 || !heat_solid_type_supported(element->type)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "%s 仅支持三维实体单元：%" PRId64, context, element->id);
        return state->error->code;
    }
    if (face >= 0 && (face < 1 || face > info->face_count)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 面编号超出单元面范围：%" PRId64 " 面 %d",
                      context, element->id, face);
        return state->error->code;
    }
    return CCX_OK;
}

/*
 * 解析面标签 S1..S9 或 F1..F9 的数字部分。
 * label：标签文本；prefix：期望前缀字符（'S' 或 'F'）；face：输出面编号。
 * 返回值：合法返回 1，否则返回 0。
 */
static int heat_parse_face_label(const char *label, char prefix, int *face)
{
    char uppercase[8];
    size_t i;

    if (label == NULL) {
        return 0;
    }
    for (i = 0; i + 1 < sizeof(uppercase) && label[i] != '\0'; ++i) {
        uppercase[i] = (char)toupper((unsigned char)label[i]);
    }
    uppercase[i] = '\0';
    if (uppercase[0] != prefix || uppercase[1] < '1' ||
        uppercase[1] > '9' || uppercase[2] != '\0') {
        return 0;
    }
    *face = uppercase[1] - '0';
    return 1;
}

/*
 * 解析强制对流面标签 F1FC..F9FC 的数字部分。
 * label：标签文本；face：输出面编号。
 * 返回值：合法返回 1，否则返回 0。
 */
static int heat_parse_forced_face_label(const char *label, int *face)
{
    char uppercase[8];
    size_t i;

    if (label == NULL) {
        return 0;
    }
    for (i = 0; i + 1 < sizeof(uppercase) && label[i] != '\0'; ++i) {
        uppercase[i] = (char)toupper((unsigned char)label[i]);
    }
    uppercase[i] = '\0';
    if (uppercase[0] != 'F' || uppercase[1] < '1' ||
        uppercase[1] > '9' || uppercase[2] != 'F' ||
        uppercase[3] != 'C' || uppercase[4] != '\0') {
        return 0;
    }
    *face = uppercase[1] - '0';
    return 1;
}

/*
 * 向热载荷目标展开前的单元列表逐单元调用面载荷添加回调逻辑。
 * state：解析器状态；target：单元号或单元集合名；face：面编号；value：
 * 热流值，或 sink/coefficient（由 film 标志决定）；film：0 添加 DFLUX，
 * 1 添加 FILM；forced：1 表示添加 F#FC 强制对流薄膜；ambient_node_index：
 * 强制对流环境节点数组索引；sink：环境温度；coefficient：膜系数；
 * context：上下文。
 * 返回值：成功返回 CCX_OK，目标未知或单元无效返回相应错误码。
 */
static int heat_add_element_face_target(CcxParserState *state,
                                        const char *target, int face,
                                        double value, int film, int forced,
                                        ccx_int ambient_node_index,
                                        double sink,
                                        double coefficient, const char *context)
{
    ccx_int token_id;
    ccx_int element_index;
    ccx_int set_index;
    ccx_int i;
    int status;

    if (ccx_parse_int64(target, &token_id)) {
        element_index = ccx_model_find_element(state->model, token_id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "%s 引用了不存在的单元：%" PRId64, context,
                          token_id);
            return state->error->code;
        }
        status = heat_check_element_face(state, element_index, face, context);
        if (status != CCX_OK) {
            return status;
        }
        if (film && forced) {
            return ccx_analysis_spec_add_thermal_film_forced(
                state->spec, element_index, face, ambient_node_index,
                coefficient, state->error);
        }
        if (film) {
            return ccx_analysis_spec_add_thermal_film(
                state->spec, element_index, face, sink, coefficient,
                state->error);
        }
        return ccx_analysis_spec_add_thermal_dflux(
            state->spec, element_index, face, value, state->error);
    }
    set_index = ccx_model_find_element_set(state->model, target);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 引用了不存在的单元集合：%s", context, target);
        return state->error->code;
    }
    if (state->model->element_sets[set_index].count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 引用的单元集合为空：%s", context, target);
        return state->error->code;
    }
    for (i = 0; i < state->model->element_sets[set_index].count; ++i) {
        ccx_int element_id =
            state->model->element_sets[set_index].ids[i];

        element_index = ccx_model_find_element(state->model, element_id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "%s 引用的单元集合含未知单元：%" PRId64, context,
                          element_id);
            return state->error->code;
        }
        status = heat_check_element_face(state, element_index, face, context);
        if (status != CCX_OK) {
            return status;
        }
        if (film && forced) {
            status = ccx_analysis_spec_add_thermal_film_forced(
                state->spec, element_index, face, ambient_node_index,
                coefficient, state->error);
        } else if (film) {
            status = ccx_analysis_spec_add_thermal_film(
                state->spec, element_index, face, sink, coefficient,
                state->error);
        } else {
            status = ccx_analysis_spec_add_thermal_dflux(
                state->spec, element_index, face, value, state->error);
        }
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 处理 *CONDUCTIVITY 关键字：校验材料上下文、步前位置与 TYPE=ISO 选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、重复定义或上下文错误返回相应错误码。
 */
int handle_conductivity(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"TYPE"};
    const char *type;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    if (state->spec->has_step || state->spec->step_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONDUCTIVITY 必须位于所有 *STEP 之前");
        return state->error->code;
    }
    if (state->active_material == CCX_INDEX_NONE ||
        state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONDUCTIVITY 必须位于 *MATERIAL 材料数据块内");
        return state->error->code;
    }
    type = find_option(keyword, "TYPE");
    if (type != NULL) {
        if (!ccx_names_equal(type, "ISO")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*CONDUCTIVITY 仅支持 TYPE=ISO 各向同性导热，"
                          "TYPE=%s 尚未支持", type);
            return state->error->code;
        }
    }
    if (state->model->materials[state->active_material].conductivity_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料 *CONDUCTIVITY 重复定义：%s",
                      state->model->materials[state->active_material].name);
        return state->error->code;
    }
    begin_block(state, BLOCK_CONDUCTIVITY);
    return CCX_OK;
}

/*
 * 解析一行 *CONDUCTIVITY 数据：k,温度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数、非数值、非有限、非正 k 或多行数据返回
 * 相应错误码。
 */
int parse_conductivity_data(CcxParserState *state, char *fields[], int count)
{
    double conductivity;
    double temperature;
    int status;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CONDUCTIVITY 仅支持单行常值各向同性导热，"
                      "不接受温度相关多行数据");
        return state->error->code;
    }
    if (count < 1 || count > 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONDUCTIVITY 数据行需要一个或两个字段"
                      "（导热系数[,温度]）");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &conductivity) ||
        !isfinite(conductivity) || !(conductivity > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONDUCTIVITY 导热系数必须为正的有限数");
        return state->error->code;
    }
    if (count == 2 &&
        (!ccx_parse_double(fields[1], &temperature) ||
         !isfinite(temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONDUCTIVITY 温度列必须为有限数");
        return state->error->code;
    }
    status = ccx_model_set_conductivity(state->model, state->active_material,
                                        conductivity, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 处理 *HEAT TRANSFER 关键字：支持 STEADY STATE 稳态与缺省瞬态热传导，
 * 拒绝 TIME RESET/FREQUENCY/MODAL DYNAMIC 等未支持选项并开始数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、重复定义或同一步其他分析类型冲突
 * 返回相应错误码。
 */
int handle_heat_transfer(CcxParserState *state, const CcxKeyword *keyword)
{
    int i;
    int steady = 0;

    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEAT TRANSFER 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->has_heat) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中 *HEAT TRANSFER 重复定义");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency || state->spec->has_buckle ||
        state->spec->has_modal_dynamic || state->spec->has_steady_state ||
        state->spec->has_visco || state->spec->has_coupled) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEAT TRANSFER 不能与同一分析步的其他分析类型同时使用");
        return state->error->code;
    }
    for (i = 0; i < keyword->option_count; ++i) {
        const char *name = keyword->option_name[i];
        const char *value = keyword->option_value[i];

        if (ccx_names_equal(name, "STEADY STATE") ||
            ccx_names_equal(name, "STEADYSTATE")) {
            if (*value != '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*HEAT TRANSFER 的 STEADY STATE 选项不接受取值");
                return state->error->code;
            }
            if (steady) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*HEAT TRANSFER 的 STEADY STATE 选项重复给出");
                return state->error->code;
            }
            steady = 1;
        } else if (ccx_names_equal(name, "TIME RESET") ||
                   ccx_names_equal(name, "TIMERESET")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "热传导不支持 *HEAT TRANSFER 的 TIME RESET 选项");
            return state->error->code;
        } else if (ccx_names_equal(name, "FREQUENCY")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*HEAT TRANSFER,FREQUENCY 热模态分析尚未支持");
            return state->error->code;
        } else if (ccx_names_equal(name, "MODAL DYNAMIC") ||
                   ccx_names_equal(name, "MODALDYNAMIC")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*HEAT TRANSFER,MODAL DYNAMIC 尚未支持");
            return state->error->code;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "关键字 *HEAT TRANSFER 不支持选项 %s", name);
            return state->error->code;
        }
    }
    state->spec->has_heat = 1;
    state->spec->heat_steady_state = steady ? 1 : 0;
    state->spec->heat_initial_increment = 1.0;
    state->spec->heat_time_period = 1.0;
    state->spec->heat_min_increment = 1.0e-6;
    state->spec->heat_max_increment = 1.0e30;
    state->spec->step_time = 1.0;
    begin_block(state, BLOCK_HEAT_TRANSFER);
    return CCX_OK;
}

/*
 * 解析 *HEAT TRANSFER 数据行：初始增量、步时间及可选最小/最大增量。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量或数值非法返回相应错误码。
 */
int parse_heat_transfer_data(CcxParserState *state, char *fields[], int count)
{
    double initial;
    double period;
    double minimum;
    double maximum;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEAT TRANSFER 最多允许一行数据");
        return state->error->code;
    }
    if (count < 2 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEAT TRANSFER 数据行需要 2 到 4 个字段");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &initial) || !isfinite(initial) ||
        !(initial > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEAT TRANSFER 初始增量必须为正的有限数");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[1], &period) || !isfinite(period) ||
        !(period > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEAT TRANSFER 分析步总时间必须为正的有限数");
        return state->error->code;
    }
    if (initial > period) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEAT TRANSFER 初始增量不能大于分析步总时间");
        return state->error->code;
    }
    minimum = initial < 1.0e-6 * period ? initial : 1.0e-6 * period;
    if (minimum <= 0.0) {
        minimum = initial;
    }
    maximum = 1.0e30;
    if (count >= 3 &&
        (!ccx_parse_double(fields[2], &minimum) || !isfinite(minimum) ||
         !(minimum > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEAT TRANSFER 最小增量必须为正的有限数");
        return state->error->code;
    }
    if (count >= 4 &&
        (!ccx_parse_double(fields[3], &maximum) || !isfinite(maximum) ||
         !(maximum > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEAT TRANSFER 最大增量必须为正的有限数");
        return state->error->code;
    }
    if (maximum < minimum) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEAT TRANSFER 最大增量不能小于最小增量");
        return state->error->code;
    }
    state->spec->heat_initial_increment = initial;
    state->spec->heat_time_period = period;
    state->spec->heat_min_increment = minimum;
    state->spec->heat_max_increment = maximum;
    state->spec->step_time = period;
    return CCX_OK;
}

/*
 * 处理 *COUPLED TEMPERATURE-DISPLACEMENT 关键字：支持单步瞬态线性热弹性
 * 耦合分析及 DIRECT、STEADY STATE、SOLVER、DELTMX、ALPHA 选项解析。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK；位置、重复定义、分析与选项冲突或选项取值
 * 非法返回相应错误码。
 */
int handle_coupled_temperature_displacement(CcxParserState *state,
                                            const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"DIRECT", "STEADY STATE",
                                          "STEADYSTATE", "SOLVER", "DELTMX",
                                          "ALPHA"};
    const char *value;
    char compact[64];
    size_t compact_length;
    const char *cursor;
    int direct = 0;
    int steady = 0;
    int deltmx_seen = 0;
    int alpha_seen = 0;
    int solver_seen = 0;
    double deltmx = 1.0e30;
    double alpha = -0.05;
    int status;
    int i;

    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLED TEMPERATURE-DISPLACEMENT 必须位于未结束的 "
                      "*STEP 内");
        return state->error->code;
    }
    if (state->spec->has_coupled) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中 *COUPLED TEMPERATURE-DISPLACEMENT "
                      "重复定义");
        return state->error->code;
    }
    if (state->spec->has_heat || state->spec->has_static ||
        state->spec->has_dynamic || state->spec->has_frequency ||
        state->spec->has_buckle || state->spec->has_modal_dynamic ||
        state->spec->has_steady_state || state->spec->has_visco) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "同一分析步中 *COUPLED TEMPERATURE-DISPLACEMENT 与"
                      "其他分析类型同时使用尚未支持");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < keyword->option_count; ++i) {
        const char *name = keyword->option_name[i];

        value = keyword->option_value[i];
        if (ccx_names_equal(name, "DIRECT")) {
            if (*value == '\0' || ccx_names_equal(value, "YES")) {
                direct = 1;
            } else if (ccx_names_equal(value, "NO")) {
                direct = 0;
            } else {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*COUPLED TEMPERATURE-DISPLACEMENT 的 DIRECT "
                              "只支持无值、YES 或 NO");
                return state->error->code;
            }
        } else if (ccx_names_equal(name, "STEADY STATE") ||
                   ccx_names_equal(name, "STEADYSTATE")) {
            if (*value != '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*COUPLED TEMPERATURE-DISPLACEMENT 的 "
                              "STEADY STATE 选项不接受取值");
                return state->error->code;
            }
            steady = 1;
        } else if (ccx_names_equal(name, "SOLVER")) {
            if (*value == '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*COUPLED TEMPERATURE-DISPLACEMENT 的 SOLVER "
                              "不能为空");
                return state->error->code;
            }
            if (solver_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*COUPLED TEMPERATURE-DISPLACEMENT 的 SOLVER "
                              "重复给出");
                return state->error->code;
            }
            solver_seen = 1;
            compact_length = 0;
            for (cursor = value; *cursor != '\0'; ++cursor) {
                unsigned char ch = (unsigned char)*cursor;

                if (isspace(ch)) {
                    continue;
                }
                if (compact_length + 1 >= sizeof(compact)) {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "*COUPLED TEMPERATURE-DISPLACEMENT 的 "
                                  "SOLVER 名称过长");
                    return state->error->code;
                }
                compact[compact_length++] =
                    (char)toupper((unsigned char)ch);
            }
            compact[compact_length] = '\0';
            if (ccx_names_equal(compact, "SPOOLES")) {
                snprintf(state->spec->coupled_solver,
                         sizeof(state->spec->coupled_solver), "%s",
                         "SPOOLES");
            } else if (ccx_names_equal(compact, "ITERATIVESCALING")) {
                snprintf(state->spec->coupled_solver,
                         sizeof(state->spec->coupled_solver), "%s",
                         "ITERATIVE SCALING");
            } else if (ccx_names_equal(compact, "ITERATIVECHOLESKY")) {
                snprintf(state->spec->coupled_solver,
                         sizeof(state->spec->coupled_solver), "%s",
                         "ITERATIVE CHOLESKY");
            } else {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*COUPLED TEMPERATURE-DISPLACEMENT 的 SOLVER "
                              "选项不支持：%s", value);
                return state->error->code;
            }
        } else if (ccx_names_equal(name, "DELTMX")) {
            if (deltmx_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*COUPLED TEMPERATURE-DISPLACEMENT 的 DELTMX "
                              "重复给出");
                return state->error->code;
            }
            deltmx_seen = 1;
            if (!ccx_parse_double(value, &deltmx) || !isfinite(deltmx) ||
                !(deltmx > 0.0)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*COUPLED TEMPERATURE-DISPLACEMENT 的 DELTMX "
                              "必须为正的有限数");
                return state->error->code;
            }
        } else if (ccx_names_equal(name, "ALPHA")) {
            if (alpha_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*COUPLED TEMPERATURE-DISPLACEMENT 的 ALPHA "
                              "重复给出");
                return state->error->code;
            }
            alpha_seen = 1;
            if (!ccx_parse_double(value, &alpha) || !isfinite(alpha)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*COUPLED TEMPERATURE-DISPLACEMENT 的 ALPHA "
                              "必须为有限数");
                return state->error->code;
            }
            if (alpha < -1.0 / 3.0) {
                alpha = -1.0 / 3.0;
            } else if (alpha > 0.0) {
                alpha = 0.0;
            }
        }
    }
    state->spec->has_coupled = 1;
    state->spec->coupled_steady_state = steady ? 1 : 0;
    state->spec->coupled_direct = direct ? 1 : 0;
    state->spec->coupled_initial_increment = 1.0;
    state->spec->coupled_time_period = 1.0;
    state->spec->coupled_min_increment = 1.0e-6;
    state->spec->coupled_max_increment = 1.0e30;
    state->spec->coupled_deltmx = deltmx;
    state->spec->coupled_alpha = alpha;
    if (state->spec->coupled_solver[0] == '\0') {
        snprintf(state->spec->coupled_solver,
                 sizeof(state->spec->coupled_solver), "%s", "SPOOLES");
    }
    state->spec->step_time = 1.0;
    if (state->spec->step_count == 1) {
        state->spec->static_coupled_steady_two_step = 0;
    } else if (state->spec->step_count == 2) {
        if (!state->spec->preload_from_static ||
            state->spec->static_two_step ||
            state->spec->static_two_step_nlgeom) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "耦合温度-位移仅支持单分析步或线性静力+耦合稳态"
                          "两步混合序列");
            return state->error->code;
        }
        if (state->spec->preload_nlgeom) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "静态+耦合稳态两步混合序列的第一分析步必须为"
                          "线性静力（不带 NLGEOM）");
            return state->error->code;
        }
        if (!steady) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "静态+耦合两步混合序列仅支持 STEADY STATE 稳态"
                          "耦合温度-位移分析步");
            return state->error->code;
        }
        state->spec->static_coupled_steady_two_step = 1;
    } else {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "耦合温度-位移最多支持两步混合（线性静力+耦合稳态）");
        return state->error->code;
    }
    begin_block(state, BLOCK_COUPLED_TEMPERATURE_DISPLACEMENT);
    return CCX_OK;
}

/*
 * 解析 *COUPLED TEMPERATURE-DISPLACEMENT 数据行：初始增量、总时间及可选
 * 最小/最大增量；缺省最小增量按旧程序取 min(tinc,1e-6*tper)，最大增量
 * 缺省 1e30；DIRECT 固定增量时保留给定增量，不作自适应默认替换。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；字段数量或时间参数非法返回相应错误码。
 */
int parse_coupled_temperature_displacement_data(CcxParserState *state,
                                                char *fields[], int count)
{
    double initial;
    double period;
    double minimum;
    double maximum;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLED TEMPERATURE-DISPLACEMENT 最多允许一行数据");
        return state->error->code;
    }
    if (count < 2 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLED TEMPERATURE-DISPLACEMENT 数据行需要 2 到 4 "
                      "个字段（初始增量,总时间[,最小增量,最大增量]）");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &initial) || !isfinite(initial) ||
        !(initial > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLED TEMPERATURE-DISPLACEMENT 初始增量必须为正的"
                      "有限数");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[1], &period) || !isfinite(period) ||
        !(period > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLED TEMPERATURE-DISPLACEMENT 分析步总时间必须为"
                      "正的有限数");
        return state->error->code;
    }
    if (initial > period) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLED TEMPERATURE-DISPLACEMENT 初始增量不能大于"
                      "分析步总时间");
        return state->error->code;
    }
    minimum = initial < 1.0e-6 * period ? initial : 1.0e-6 * period;
    maximum = 1.0e30;
    if (count >= 3 && fields[2][0] != '\0') {
        if (!ccx_parse_double(fields[2], &minimum) || !isfinite(minimum) ||
            minimum < 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*COUPLED TEMPERATURE-DISPLACEMENT 最小增量必须为"
                          "非负有限数");
            return state->error->code;
        }
        if (minimum == 0.0) {
            minimum = initial < 1.0e-6 * period ? initial : 1.0e-6 * period;
        }
    }
    if (count >= 4 && fields[3][0] != '\0') {
        if (!ccx_parse_double(fields[3], &maximum) || !isfinite(maximum) ||
            maximum < 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*COUPLED TEMPERATURE-DISPLACEMENT 最大增量必须为"
                          "非负有限数");
            return state->error->code;
        }
        if (maximum == 0.0) {
            maximum = 1.0e30;
        }
    }
    if (maximum < minimum) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLED TEMPERATURE-DISPLACEMENT 最大增量不能小于"
                      "最小增量");
        return state->error->code;
    }
    if (!state->spec->coupled_direct && initial > maximum) {
        initial = maximum;
    }
    state->spec->coupled_initial_increment = initial;
    state->spec->coupled_time_period = period;
    state->spec->coupled_min_increment = minimum;
    state->spec->coupled_max_increment = maximum;
    state->spec->step_time = period;
    return CCX_OK;
}

/*
 * 处理 *DFLUX 关键字：校验位于稳态热分析步并拒绝振幅等未支持选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项错误返回相应错误码。
 */
int handle_dflux(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    if (!in_open_heat_step(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DFLUX 只能在未结束的 *HEAT TRANSFER 分析步内使用");
        return state->error->code;
    }
    if (find_option(keyword, "AMPLITUDE") != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "稳态热传导暂不支持 *DFLUX,AMPLITUDE");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_DFLUX);
    return CCX_OK;
}

/*
 * 解析一行 *DFLUX 数据：目标,标签,幅值。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，目标、标签或数值非法返回相应错误码。
 */
int parse_dflux_data(CcxParserState *state, char *fields[], int count)
{
    double value;
    int face;
    char label[16];
    size_t i;
    const CcxSurface *surface;
    ccx_int surface_index;
    int status;

    if (count != 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DFLUX 数据行需要 目标,标签,幅值 三个字段");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[2], &value) || !isfinite(value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DFLUX 热流幅值必须为有限数");
        return state->error->code;
    }
    for (i = 0; i + 1 < sizeof(label) && fields[1][i] != '\0'; ++i) {
        label[i] = (char)toupper((unsigned char)fields[1][i]);
    }
    label[i] = '\0';
    if (strcmp(label, "S") == 0) {
        surface_index = ccx_model_find_surface(state->model, fields[0]);
        if (surface_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DFLUX 引用了不存在的表面：%s", fields[0]);
            return state->error->code;
        }
        surface = &state->model->surfaces[surface_index];
        if (surface->type != CCX_SURFACE_ELEMENT ||
            surface->face_count <= 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*DFLUX 表面 %s 不是非空 ELEMENT 表面", fields[0]);
            return state->error->code;
        }
        for (i = 0; i < (size_t)surface->face_count; ++i) {
            const CcxSurfaceFace *record = &surface->faces[i];

            status = heat_check_element_face(state, record->element_index,
                                             record->face, "*DFLUX");
            if (status != CCX_OK) {
                return status;
            }
            status = ccx_analysis_spec_add_thermal_dflux(
                state->spec, record->element_index, record->face, value,
                state->error);
            if (status != CCX_OK) {
                return status;
            }
        }
        return CCX_OK;
    }
    if (!heat_parse_face_label(label, 'S', &face)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DFLUX 不支持的面标签：%s（仅支持 S1..S9 或表面标签 S）",
                      fields[1]);
        return state->error->code;
    }
    return heat_add_element_face_target(state, fields[0], face, value, 0, 0,
                                        CCX_INDEX_NONE, 0.0, 0.0, "*DFLUX");
}

/*
 * 处理 *CFLUX 关键字：校验位于稳态热分析步并拒绝未支持选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置或选项错误返回相应错误码。
 */
int handle_cflux(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    if (!in_open_heat_step(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CFLUX 只能在未结束的 *HEAT TRANSFER 分析步内使用");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_CFLUX);
    return CCX_OK;
}

/*
 * 解析一行 *CFLUX 数据：节点或集合,自由度,幅值。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，节点、自由度或数值非法返回相应错误码。
 */
int parse_cflux_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int dof;
    ccx_int token_id;
    ccx_int node_index;
    ccx_int set_index;
    ccx_int i;
    double value;
    int status;

    if (count != 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CFLUX 数据行需要 节点或集合,自由度,幅值 三个字段");
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[1], &dof) || (dof != 0 && dof != 11)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CFLUX 自由度仅支持 0 或 11（温度自由度）");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[2], &value) || !isfinite(value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CFLUX 集中热流幅值必须为有限数");
        return state->error->code;
    }
    if (ccx_parse_int64(fields[0], &token_id)) {
        node_index = ccx_model_find_node(state->model, token_id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CFLUX 引用了不存在的节点：%" PRId64, token_id);
            return state->error->code;
        }
        status = ccx_analysis_spec_add_thermal_cflux(
            state->spec, node_index, value, state->error);
        stamp_error_line(state);
        return status;
    }
    set_index = ccx_model_find_node_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CFLUX 引用了不存在的节点集合：%s", fields[0]);
        return state->error->code;
    }
    if (state->model->node_sets[set_index].count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CFLUX 引用的节点集合为空：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < state->model->node_sets[set_index].count; ++i) {
        ccx_int node_id = state->model->node_sets[set_index].ids[i];

        node_index = ccx_model_find_node(state->model, node_id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CFLUX 引用的节点集合含未知节点：%" PRId64,
                          node_id);
            return state->error->code;
        }
        status = ccx_analysis_spec_add_thermal_cflux(
            state->spec, node_index, value, state->error);
        if (status != CCX_OK) {
            stamp_error_line(state);
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 处理 *FILM 关键字：校验位于稳态热分析步并拒绝未支持选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置或选项错误返回相应错误码。
 */
int handle_film(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    if (!in_open_heat_step(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FILM 只能在未结束的 *HEAT TRANSFER 分析步内使用");
        return state->error->code;
    }
    if (find_option(keyword, "AMPLITUDE") != NULL ||
        find_option(keyword, "FILM AMPLITUDE") != NULL ||
        find_option(keyword, "FILMAMPLITUDE") != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "稳态热传导暂不支持 *FILM 的振幅选项");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_FILM);
    return CCX_OK;
}

/*
 * 解析一行 *FILM 数据：普通形式 目标,标签,环境温度,膜系数，
 * 或强制对流形式 目标,F#FC,环境节点号,膜系数。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，目标、面标签、环境节点或数值非法返回相应错误码。
 */
int parse_film_data(CcxParserState *state, char *fields[], int count)
{
    double sink;
    double coefficient;
    int face;

    if (count != 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FILM 数据行需要 目标,标签,环境温度/环境节点,膜系数 "
                      "四个字段");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[3], &coefficient) ||
        !isfinite(coefficient) || coefficient < 0.0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FILM 膜系数必须为非负有限数");
        return state->error->code;
    }
    if (heat_parse_forced_face_label(fields[1], &face)) {
        ccx_int node_id;
        ccx_int node_index;

        if (!ccx_parse_int64(fields[2], &node_id)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*FILM 强制对流第三字段必须为整数环境节点号：%s",
                          fields[2]);
            return state->error->code;
        }
        node_index = ccx_model_find_node(state->model, node_id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*FILM 强制对流引用了不存在的环境节点：%" PRId64,
                          node_id);
            return state->error->code;
        }
        return heat_add_element_face_target(
            state, fields[0], face, 0.0, 1, 1, node_index, 0.0, coefficient,
            "*FILM");
    }
    if (!ccx_parse_double(fields[2], &sink) || !isfinite(sink)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FILM 环境温度必须为有限数");
        return state->error->code;
    }
    if (!heat_parse_face_label(fields[1], 'F', &face)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*FILM 仅支持单元面标签 F1..F9 或强制对流 F1FC..F9FC："
                      "%s（节点膜对流与表面名形式尚未支持）", fields[1]);
        return state->error->code;
    }
    return heat_add_element_face_target(state, fields[0], face, 0.0, 1, 0,
                                        CCX_INDEX_NONE, sink, coefficient,
                                        "*FILM");
}

/*
 * 处理 *SPECIFIC HEAT 关键字：要求位于所有分析步之前的材料数据块内。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、重复定义或上下文错误返回相应错误码。
 * 保存单行常值比热容；瞬态热传导在分析阶段用其与密度组装热容矩阵。
 */
int handle_specific_heat(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (state->spec->has_step || state->spec->step_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPECIFIC HEAT 必须位于所有 *STEP 之前");
        return state->error->code;
    }
    if (state->active_material == CCX_INDEX_NONE ||
        state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPECIFIC HEAT 必须位于 *MATERIAL 材料数据块内");
        return state->error->code;
    }
    if (state->model->materials[state->active_material].specific_heat_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料 *SPECIFIC HEAT 重复定义：%s",
                      state->model->materials[state->active_material].name);
        return state->error->code;
    }
    begin_block(state, BLOCK_SPECIFIC_HEAT);
    return CCX_OK;
}

/*
 * 解析一行 *SPECIFIC HEAT 数据：比热容或比热容,温度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数、非数值、非有限、非正比热容或多行数据
 * 返回相应错误码。
 */
int parse_specific_heat_data(CcxParserState *state, char *fields[], int count)
{
    double specific_heat;
    double temperature;
    int status;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*SPECIFIC HEAT 仅支持单行常值比热容，不接受温度相关"
                      "多行数据");
        return state->error->code;
    }
    if (count < 1 || count > 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPECIFIC HEAT 数据行需要一个或两个字段"
                      "（比热容[,温度]）");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &specific_heat) ||
        !isfinite(specific_heat) || !(specific_heat > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPECIFIC HEAT 比热容必须为正的有限数");
        return state->error->code;
    }
    if (count == 2 &&
        (!ccx_parse_double(fields[1], &temperature) ||
         !isfinite(temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPECIFIC HEAT 温度列必须为有限数");
        return state->error->code;
    }
    status = ccx_model_set_specific_heat(state->model, state->active_material,
                                         specific_heat, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 处理 *RADIATE 关键字：仅允许位于未结束稳态热分析步内且拒绝所有选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项或缺失物理常数返回相应错误码。
 */
int handle_radiate(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    if (!in_open_heat_step(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RADIATE 只能在未结束的 *HEAT TRANSFER 分析步内使用");
        return state->error->code;
    }
    if (!state->spec->heat_steady_state) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "瞬态热传导暂不支持 *RADIATE 辐射边界");
        return state->error->code;
    }
    if (keyword->option_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "稳态热传导暂不支持 *RADIATE 的选项 %s（AMPLITUDE 等"
                      "选项尚未实现）", keyword->option_name[0]);
        return state->error->code;
    }
    if (!state->model->stefan_boltzmann_defined ||
        !state->model->absolute_zero_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RADIATE 需要 *PHYSICAL CONSTANTS 同时给出 "
                      "STEFAN BOLTZMANN 与 ABSOLUTE ZERO");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_RADIATE);
    return CCX_OK;
}

/*
 * 向辐射记录数组展开一个目标单元面，校验其三维实体类型和面编号。
 * state：解析器状态；target：单元号或单元集合名；face：面编号；
 * sink：环境温度；emissivity：发射率；context：上下文名称。
 * 返回值：成功返回 CCX_OK，目标未知、单元不支持或数值非法返回相应错误码。
 */
static int heat_add_element_face_radiate(CcxParserState *state,
                                         const char *target, int face,
                                         double sink, double emissivity)
{
    ccx_int token_id;
    ccx_int element_index;
    ccx_int set_index;
    ccx_int i;
    int status;

    if (ccx_parse_int64(target, &token_id)) {
        element_index = ccx_model_find_element(state->model, token_id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*RADIATE 引用了不存在的单元：%" PRId64, token_id);
            return state->error->code;
        }
        status = heat_check_element_face(state, element_index, face,
                                         "*RADIATE");
        if (status != CCX_OK) {
            return status;
        }
        return ccx_analysis_spec_add_thermal_radiate(
            state->spec, element_index, face, sink, emissivity,
            state->error);
    }
    set_index = ccx_model_find_element_set(state->model, target);
    if (set_index == CCX_INDEX_NONE) {
        if (ccx_model_find_surface(state->model, target) != CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*RADIATE 暂不支持表面名目标：%s（仅支持单元号、"
                          "单元集合与 R1..R9 面标签）", target);
            return state->error->code;
        }
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RADIATE 引用了不存在的单元集合：%s", target);
        return state->error->code;
    }
    if (state->model->element_sets[set_index].count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RADIATE 引用的单元集合为空：%s", target);
        return state->error->code;
    }
    for (i = 0; i < state->model->element_sets[set_index].count; ++i) {
        ccx_int element_id = state->model->element_sets[set_index].ids[i];

        element_index = ccx_model_find_element(state->model, element_id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*RADIATE 引用的单元集合含未知单元：%" PRId64,
                          element_id);
            return state->error->code;
        }
        status = heat_check_element_face(state, element_index, face,
                                         "*RADIATE");
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_analysis_spec_add_thermal_radiate(
            state->spec, element_index, face, sink, emissivity,
            state->error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析一行 *RADIATE 数据：目标,标签,环境温度,发射率。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数、目标、面标签、非有限数值或负发射率
 * 返回相应错误码。
 */
int parse_radiate_data(CcxParserState *state, char *fields[], int count)
{
    double sink;
    double emissivity;
    int face;

    if (count != 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RADIATE 数据行需要 目标,标签,环境温度,发射率 四个字段");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[2], &sink) || !isfinite(sink)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RADIATE 环境温度必须为有限数");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[3], &emissivity) ||
        !isfinite(emissivity) || emissivity < 0.0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RADIATE 发射率必须为非负有限数");
        return state->error->code;
    }
    if (!heat_parse_face_label(fields[1], 'R', &face)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*RADIATE 仅支持单元面标签 R1..R9：%s（表面名标签 R 与"
                      "节点辐射尚未支持）", fields[1]);
        return state->error->code;
    }
    return heat_add_element_face_radiate(state, fields[0], face, sink,
                                         emissivity);
}

/*
 * 明确拒绝尚未实现的热学关键字（*COUPLED TEMPERATURE-DISPLACEMENT 等）。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：始终返回 CCX_ERR_UNSUPPORTED 并写入明确错误说明。
 */
int handle_unsupported_thermal_keyword(CcxParserState *state,
                                       const CcxKeyword *keyword)
{
    ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                  "关键字 %s 尚未支持", keyword->keyword);
    return state->error->code;
}
