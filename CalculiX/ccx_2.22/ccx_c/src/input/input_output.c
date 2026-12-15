/*
 * 输入解析：input_output 源文件。
 */

#include "input_internal.h"

/*
 * 解析 *EL PRINT 的一行输出分量并登记 S、E、PEEQ 或 CENT 输出请求。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量返回 CCX_ERR_UNSUPPORTED。
 */
int parse_el_print_data(CcxParserState *state, char *fields[], int count)
{
    int i;

    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL PRINT 数据行为空");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (ccx_names_equal(fields[i], "S")) {
            state->spec->el_print_s = 1;
        } else if (ccx_names_equal(fields[i], "E")) {
            state->spec->el_print_e = 1;
        } else if (ccx_names_equal(fields[i], "PEEQ")) {
            state->spec->el_print_peeq = 1;
        } else if (ccx_names_equal(fields[i], "CENT")) {
            state->spec->el_print_cent = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*EL PRINT 不支持输出项 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *NODE PRINT 的一行输出分量，支持 U、ROT、NT、V 和 RF。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量返回 CCX_ERR_UNSUPPORTED。
 */
int parse_node_print_data(CcxParserState *state, char *fields[],
                                 int count)
{
    int i;

    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE PRINT 数据行为空");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (ccx_names_equal(fields[i], "U")) {
            state->spec->node_print_u = 1;
        } else if (ccx_names_equal(fields[i], "ROT")) {
            state->spec->node_print_rot = 1;
        } else if (ccx_names_equal(fields[i], "NT")) {
            if (state->spec->has_dynamic) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "动力分析不支持 *NODE PRINT 的 NT 温度输出");
                return state->error->code;
            }
            state->spec->node_print_nt = 1;
        } else if (ccx_names_equal(fields[i], "V")) {
            if (!state->spec->has_dynamic) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*NODE PRINT 的 V 输出仅支持 *DYNAMIC 分析步");
                return state->error->code;
            }
            state->spec->node_print_v = 1;
        } else if (ccx_names_equal(fields[i], "RF")) {
            state->spec->node_print_rf = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE PRINT 不支持输出项 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *NODE FILE 的一行输出分量，支持 U、ROT、V 和 RF；NT 温度输出明确拒绝。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量返回 CCX_ERR_UNSUPPORTED。
 */
int parse_node_file_data(CcxParserState *state, char *fields[],
                                int count)
{
    int i;

    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE FILE 数据行为空");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (ccx_names_equal(fields[i], "U")) {
            state->spec->node_file_u = 1;
        } else if (ccx_names_equal(fields[i], "ROT")) {
            state->spec->node_file_rot = 1;
        } else if (ccx_names_equal(fields[i], "NT")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE FILE 不支持温度输出 NT");
            return state->error->code;
        } else if (ccx_names_equal(fields[i], "V")) {
            if (!state->spec->has_dynamic) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*NODE FILE 的 V 输出仅支持 *DYNAMIC 分析步");
                return state->error->code;
            }
            state->spec->node_file_v = 1;
        } else if (ccx_names_equal(fields[i], "RF")) {
            state->spec->node_file_rf = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE FILE 不支持输出项 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *EL FILE 的一行输出分量，支持 S、E、PEEQ、节点外推标记 NOE 和动态
 * 应变能 ENER，CENT 离心力输出明确拒绝。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量返回 CCX_ERR_UNSUPPORTED。
 */
int parse_el_file_data(CcxParserState *state, char *fields[], int count)
{
    int i;

    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL FILE 数据行为空");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (ccx_names_equal(fields[i], "S")) {
            state->spec->el_file_s = 1;
        } else if (ccx_names_equal(fields[i], "E")) {
            state->spec->el_file_e = 1;
        } else if (ccx_names_equal(fields[i], "PEEQ")) {
            state->spec->el_file_peeq = 1;
        } else if (ccx_names_equal(fields[i], "NOE")) {
            state->spec->el_file_noe = 1;
        } else if (ccx_names_equal(fields[i], "ENER")) {
            if (!state->spec->has_dynamic) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*EL FILE 的 ENER 输出仅支持 *DYNAMIC 分析步");
                return state->error->code;
            }
            state->spec->el_file_ener = 1;
        } else if (ccx_names_equal(fields[i], "CENT")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*EL FILE 不支持 CENT 离心力输出");
            return state->error->code;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*EL FILE 不支持输出项 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 处理 *EL PRINT 关键字：建立单元应力打印请求，支持 ELSET 和 FREQUENCY 选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_el_print(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET", "FREQUENCY", "GLOBAL"};
    const char *elset;
    const char *frequency;
    const char *global;
    int status;

    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_frequency ||
          state->spec->has_buckle || state->spec->has_dynamic) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL PRINT 必须位于未结束的分析步内");
        return state->error->code;
    }
    if (state->el_print_seen) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL PRINT 重复定义");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    global = find_option(keyword, "GLOBAL");
    if (global != NULL && !ccx_names_equal(global, "YES")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*EL PRINT 只支持 GLOBAL=YES");
        return state->error->code;
    }
    elset = find_option(keyword, "ELSET");
    if (elset != NULL) {
        if (ccx_model_find_element_set(state->model, elset) == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EL PRINT 引用了不存在的单元集合：%s", elset);
            return state->error->code;
        }
        if (strlen(elset) >= sizeof(state->spec->el_print_elset)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "ELSET 名称过长");
            return state->error->code;
        }
        snprintf(state->spec->el_print_elset,
                 sizeof(state->spec->el_print_elset), "%s", elset);
    } else {
        state->spec->el_print_elset[0] = '\0';
    }
    frequency = find_option(keyword, "FREQUENCY");
    if (frequency != NULL) {
        status = parse_frequency_option(frequency,
                                        &state->spec->el_print_frequency,
                                        state);
        if (status != CCX_OK) {
            return status;
        }
    }
    state->el_print_seen = 1;
    begin_block(state, BLOCK_EL_PRINT);
    return CCX_OK;
}

/*
 * 处理 *NODE PRINT 关键字：建立节点打印请求，支持 NSET 和 FREQUENCY 选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_node_print(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NSET", "FREQUENCY"};
    const char *nset;
    const char *frequency;
    int status;

    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_frequency ||
          state->spec->has_buckle || state->spec->has_dynamic) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE PRINT 必须位于未结束的分析步内");
        return state->error->code;
    }
    if (state->node_print_seen) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE PRINT 重复定义");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    nset = find_option(keyword, "NSET");
    if (nset != NULL) {
        if (ccx_model_find_node_set(state->model, nset) == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODE PRINT 引用了不存在的节点集合：%s", nset);
            return state->error->code;
        }
        if (strlen(nset) >= sizeof(state->spec->node_print_nset)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "NSET 名称过长");
            return state->error->code;
        }
        snprintf(state->spec->node_print_nset,
                 sizeof(state->spec->node_print_nset), "%s", nset);
    } else {
        state->spec->node_print_nset[0] = '\0';
    }
    frequency = find_option(keyword, "FREQUENCY");
    if (frequency != NULL) {
        status = parse_frequency_option(frequency,
                                        &state->spec->node_print_frequency,
                                        state);
        if (status != CCX_OK) {
            return status;
        }
    }
    state->node_print_seen = 1;
    begin_block(state, BLOCK_NODE_PRINT);
    return CCX_OK;
}

/*
 * 处理 *NODE FILE 关键字：建立节点文件输出请求，支持 OUTPUT=3D。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_node_file(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"OUTPUT", "FREQUENCY"};
    const char *output;
    const char *frequency;
    ccx_int frequency_value;
    int status;

    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_frequency ||
          state->spec->has_buckle || state->spec->has_dynamic) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE FILE 必须位于未结束的分析步内");
        return state->error->code;
    }
    if (state->node_file_seen) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE FILE 重复定义");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    output = find_option(keyword, "OUTPUT");
    if (output != NULL && !ccx_names_equal(output, "3D")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "当前实现只支持 *NODE FILE,OUTPUT=3D");
        return state->error->code;
    }
    frequency = find_option(keyword, "FREQUENCY");
    if (frequency != NULL) {
        if (!ccx_parse_int64(frequency, &frequency_value) ||
            frequency_value < 0 || frequency_value > INT_MAX) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODE FILE 的 FREQUENCY 必须为非负整数且不超过 INT_MAX");
            return state->error->code;
        }
        state->spec->node_file_frequency = (int)frequency_value;
    }
    state->node_file_seen = 1;
    begin_block(state, BLOCK_NODE_FILE);
    return CCX_OK;
}

/*
 * 处理 *EL FILE 关键字：建立单元应力文件输出请求。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_el_file(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"OUTPUT", "FREQUENCY"};
    const char *output;
    const char *frequency;
    ccx_int frequency_value;
    int status;

    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_frequency ||
          state->spec->has_buckle || state->spec->has_dynamic) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL FILE 必须位于未结束的分析步内");
        return state->error->code;
    }
    if (state->el_file_seen) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL FILE 重复定义");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    output = find_option(keyword, "OUTPUT");
    if (output != NULL && !ccx_names_equal(output, "3D")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "当前实现只支持 *EL FILE,OUTPUT=3D");
        return state->error->code;
    }
    frequency = find_option(keyword, "FREQUENCY");
    if (frequency != NULL) {
        if (!ccx_parse_int64(frequency, &frequency_value) ||
            frequency_value < 0 || frequency_value > INT_MAX) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EL FILE 的 FREQUENCY 必须为非负整数且不超过 INT_MAX");
            return state->error->code;
        }
        state->spec->el_file_frequency = (int)frequency_value;
    }
    state->el_file_seen = 1;
    begin_block(state, BLOCK_EL_FILE);
    return CCX_OK;
}
