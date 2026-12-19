/*
 * 输入解析：input_output 源文件。
 */

#include "input_internal.h"

/*
 * 统计单个关键字中指定选项名出现的次数，用于拒绝重复选项。
 * keyword：关键字结构；name：选项名称（大小写不敏感）。
 * 返回值：该选项在关键字中出现的次数。
 */
static int option_occurrence_count(const CcxKeyword *keyword,
                                   const char *name)
{
    int count = 0;
    int i;

    for (i = 0; i < keyword->option_count; ++i) {
        if (ccx_names_equal(keyword->option_name[i], name)) {
            ++count;
        }
    }
    return count;
}

/*
 * 解析 *EL PRINT 的一行输出分量并登记 S、E、PEEQ/CEEQ/CE/PE 或 CENT
 * 输出请求（蠕变等效量别名按旧程序映射到等效塑性应变块）。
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
        if (state->spec->has_heat) {
            if (ccx_names_equal(fields[i], "HFL")) {
                state->spec->el_print_hfl = 1;
                continue;
            }
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "热传导 *EL PRINT 仅支持 HFL 输出项，"
                          "不支持 %s", fields[i]);
            return state->error->code;
        }
        if (ccx_names_equal(fields[i], "HFL")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*EL PRINT 的 HFL 输出仅支持稳态热传导分析步");
            return state->error->code;
        }
        if (state->spec->el_print_totals != 0 &&
            (ccx_names_equal(fields[i], "S") ||
             ccx_names_equal(fields[i], "E") ||
             ccx_names_equal(fields[i], "ME") ||
             ccx_names_equal(fields[i], "PEEQ") ||
             ccx_names_equal(fields[i], "PE") ||
             ccx_names_equal(fields[i], "CEEQ") ||
             ccx_names_equal(fields[i], "CE") ||
             ccx_names_equal(fields[i], "CENT") ||
             ccx_names_equal(fields[i], "COORD"))) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*EL PRINT,TOTALS=YES 目前仅支持 ELSE/ELKE/EVOL "
                          "逐单元与总量输出，不支持 %s", fields[i]);
            return state->error->code;
        }
        if (ccx_names_equal(fields[i], "S")) {
            state->spec->el_print_s = 1;
        } else if (ccx_names_equal(fields[i], "E")) {
            state->spec->el_print_e = 1;
        } else if (ccx_names_equal(fields[i], "ME")) {
            if (state->spec->has_steady_state &&
                state->spec->steady_state_harmonic == 0) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*STEADY STATE DYNAMICS,HARMONIC=NO 暂不支持 "
                              "*EL PRINT 的 ME 输出");
                return state->error->code;
            }
            state->spec->el_print_me = 1;
        } else if (ccx_names_equal(fields[i], "PEEQ") ||
                   ccx_names_equal(fields[i], "PE") ||
                   ccx_names_equal(fields[i], "CEEQ") ||
                   ccx_names_equal(fields[i], "CE")) {
            if (state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*STEADY STATE DYNAMICS 暂不支持 *EL PRINT 的 "
                              "PEEQ 输出");
                return state->error->code;
            }
            state->spec->el_print_peeq = 1;
        } else if (ccx_names_equal(fields[i], "CENT")) {
            if (state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*STEADY STATE DYNAMICS 暂不支持 *EL PRINT 的 "
                              "CENT 输出");
                return state->error->code;
            }
            state->spec->el_print_cent = 1;
        } else if (ccx_names_equal(fields[i], "COORD")) {
            if (state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*STEADY STATE DYNAMICS 暂不支持 *EL PRINT 的 "
                              "COORD 输出");
                return state->error->code;
            }
            state->spec->el_print_coord = 1;
        } else if (ccx_names_equal(fields[i], "ENER")) {
            if (!(state->spec->has_static && !state->spec->has_dynamic &&
                  !state->spec->has_frequency &&
                  !state->spec->has_buckle &&
                  !state->spec->has_modal_dynamic &&
                  !state->spec->has_steady_state) &&
                !(state->spec->has_dynamic &&
                  state->spec->dynamic_explicit)) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*EL PRINT 的 ENER 输出仅支持静力分析步或"
                              "显式动力分析步");
                return state->error->code;
            }
            state->spec->el_print_ener = 1;
        } else if (ccx_names_equal(fields[i], "ELSE") ||
                   ccx_names_equal(fields[i], "ELKE") ||
                   ccx_names_equal(fields[i], "EVOL")) {
            int static_step =
                state->spec->has_static && !state->spec->has_dynamic &&
                !state->spec->has_frequency && !state->spec->has_buckle &&
                !state->spec->has_modal_dynamic &&
                !state->spec->has_steady_state;

            if (static_step) {
                if (ccx_names_equal(fields[i], "ELKE")) {
                    ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                                  state->line,
                                  "静力 *EL PRINT 不支持 ELKE 输出");
                    return state->error->code;
                }
                if (ccx_names_equal(fields[i], "ELSE")) {
                    state->spec->el_print_else = 1;
                } else {
                    state->spec->el_print_evol = 1;
                }
                continue;
            }
            if (state->spec->has_dynamic &&
                state->spec->dynamic_explicit) {
                if (ccx_names_equal(fields[i], "ELSE")) {
                    state->spec->el_print_else = 1;
                } else if (ccx_names_equal(fields[i], "ELKE")) {
                    state->spec->el_print_elke = 1;
                } else {
                    state->spec->el_print_evol = 1;
                }
                continue;
            }
            if (!state->spec->has_modal_dynamic) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*EL PRINT 的 %s 总量输出目前仅支持 "
                              "*STATIC、*MODAL DYNAMIC 或显式动力分析",
                              fields[i]);
                return state->error->code;
            }
            if (state->spec->el_print_totals == 0) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*EL PRINT 的 %s 仅支持配合 TOTALS=YES 或 "
                              "ONLY 输出", fields[i]);
                return state->error->code;
            }
            if (ccx_names_equal(fields[i], "ELSE")) {
                state->spec->el_print_else = 1;
            } else if (ccx_names_equal(fields[i], "ELKE")) {
                state->spec->el_print_elke = 1;
            } else {
                state->spec->el_print_evol = 1;
            }
        } else if (ccx_names_equal(fields[i], "THE")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*EL PRINT 的 THE 输出尚未实现");
            return state->error->code;
        } else if (ccx_names_equal(fields[i], "PHS")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*EL PRINT 的 PHS 输出尚未实现");
            return state->error->code;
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
        if (state->spec->has_heat) {
            if (ccx_names_equal(fields[i], "NT")) {
                state->spec->node_print_nt = 1;
                if (state->spec->node_print_request_count > 0) {
                    state->spec->node_print_requests[
                        state->spec->node_print_request_count - 1].nt = 1;
                }
                continue;
            }
            if (ccx_names_equal(fields[i], "RFL")) {
                state->spec->node_print_rfl = 1;
                if (state->spec->node_print_request_count > 0) {
                    state->spec->node_print_requests[
                        state->spec->node_print_request_count - 1].rfl = 1;
                }
                continue;
            }
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "热传导 *NODE PRINT 仅支持 NT 或 RFL 输出项，"
                          "不支持 %s", fields[i]);
            return state->error->code;
        }
        if (ccx_names_equal(fields[i], "RFL")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE PRINT 的 RFL 输出仅支持稳态热传导分析步");
            return state->error->code;
        }
        if (ccx_names_equal(fields[i], "U")) {
            state->spec->node_print_u = 1;
            if (state->spec->node_print_request_count > 0 &&
                !state->spec->has_steady_state) {
                state->spec->node_print_requests[
                    state->spec->node_print_request_count - 1].u = 1;
            }
            if (state->spec->has_steady_state &&
                state->spec->steady_node_print_count > 0) {
                state->spec->steady_node_prints[
                    state->spec->steady_node_print_count - 1].u = 1;
            }
        } else if (ccx_names_equal(fields[i], "ROT")) {
            state->spec->node_print_rot = 1;
            if (state->spec->node_print_request_count > 0 &&
                !state->spec->has_steady_state) {
                state->spec->node_print_requests[
                    state->spec->node_print_request_count - 1].rot = 1;
            }
            if (state->spec->has_steady_state &&
                state->spec->steady_node_print_count > 0) {
                state->spec->steady_node_prints[
                    state->spec->steady_node_print_count - 1].rot = 1;
            }
        } else if (ccx_names_equal(fields[i], "NT")) {
            if (state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*STEADY STATE DYNAMICS 暂不支持 *NODE PRINT 的 "
                              "NT 输出");
                return state->error->code;
            }
            state->spec->node_print_nt = 1;
            if (state->spec->node_print_request_count > 0) {
                state->spec->node_print_requests[
                    state->spec->node_print_request_count - 1].nt = 1;
            }
        } else if (ccx_names_equal(fields[i], "V")) {
            if (state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*STEADY STATE DYNAMICS 暂不支持 *NODE PRINT 的 "
                              "V 输出");
                return state->error->code;
            }
            if (!state->spec->has_dynamic &&
                !state->spec->has_modal_dynamic) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*NODE PRINT 的 V 输出仅支持 *DYNAMIC 或 "
                              "*MODAL DYNAMIC 分析步");
                return state->error->code;
            }
            state->spec->node_print_v = 1;
            if (state->spec->node_print_request_count > 0 &&
                !state->spec->has_steady_state) {
                state->spec->node_print_requests[
                    state->spec->node_print_request_count - 1].v = 1;
            }
        } else if (ccx_names_equal(fields[i], "RF")) {
            state->spec->node_print_rf = 1;
            if (state->spec->node_print_request_count > 0 &&
                !state->spec->has_steady_state) {
                state->spec->node_print_requests[
                    state->spec->node_print_request_count - 1].rf = 1;
            }
            if (state->spec->has_steady_state &&
                state->spec->steady_node_print_count > 0) {
                state->spec->steady_node_prints[
                    state->spec->steady_node_print_count - 1].rf = 1;
            }
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE PRINT 不支持输出项 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *NODE FILE 的一行输出分量，支持 U、ROT、NT、V、RF，以及仅用于
 * 稳态频响步的幅值/相位分量 PU。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量或分析类型不匹配返回
 * CCX_ERR_UNSUPPORTED。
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
            if (state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*STEADY STATE DYNAMICS 暂不支持 *NODE FILE 的 "
                              "NT 输出");
                return state->error->code;
            }
            state->spec->node_file_nt = 1;
        } else if (ccx_names_equal(fields[i], "V")) {
            if (!state->spec->has_dynamic &&
                !state->spec->has_modal_dynamic) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*NODE FILE 的 V 输出仅支持 *DYNAMIC 或 "
                              "*MODAL DYNAMIC 分析步");
                return state->error->code;
            }
            state->spec->node_file_v = 1;
        } else if (ccx_names_equal(fields[i], "RF")) {
            state->spec->node_file_rf = 1;
        } else if (ccx_names_equal(fields[i], "PU")) {
            if (!state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*NODE FILE 的 PU 输出仅支持 "
                              "*STEADY STATE DYNAMICS 分析步");
                return state->error->code;
            }
            state->spec->node_file_pu = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE FILE 不支持输出项 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *EL FILE 的一行输出分量，支持 S、E、PEEQ/CEEQ/CE/PE、节点外推标记 NOE、
 * 仅用于稳态频响步的应力幅值/相位 PHS 和动态应变能 ENER，CENT 离心力
 * 输出明确拒绝。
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
        } else if (ccx_names_equal(fields[i], "ME")) {
            if (!state->spec->has_static ||
                state->spec->has_frequency ||
                state->spec->has_buckle ||
                state->spec->has_dynamic ||
                state->spec->has_modal_dynamic ||
                state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*EL FILE 的 ME 输出仅支持静力分析步");
                return state->error->code;
            }
            state->spec->el_file_me = 1;
        } else if (ccx_names_equal(fields[i], "THE")) {
            if (!state->spec->has_static ||
                state->spec->has_frequency ||
                state->spec->has_buckle ||
                state->spec->has_dynamic ||
                state->spec->has_modal_dynamic ||
                state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*EL FILE 的 THE 输出仅支持静力分析步");
                return state->error->code;
            }
            state->spec->el_file_the = 1;
        } else if (ccx_names_equal(fields[i], "PEEQ") ||
                   ccx_names_equal(fields[i], "PE") ||
                   ccx_names_equal(fields[i], "CEEQ") ||
                   ccx_names_equal(fields[i], "CE")) {
            if (state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*STEADY STATE DYNAMICS 暂不支持 *EL FILE 的 "
                              "PEEQ 输出");
                return state->error->code;
            }
            state->spec->el_file_peeq = 1;
        } else if (ccx_names_equal(fields[i], "SDV")) {
            if (!state->spec->has_static ||
                state->spec->has_frequency ||
                state->spec->has_buckle ||
                state->spec->has_dynamic ||
                state->spec->has_modal_dynamic ||
                state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*EL FILE 的 SDV 输出不支持非静力分析步（仅支持静力分析步）");
                return state->error->code;
            }
            state->spec->el_file_sdv = 1;
        } else if (ccx_names_equal(fields[i], "NOE")) {
            state->spec->el_file_noe = 1;
        } else if (ccx_names_equal(fields[i], "PHS")) {
            if (!state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*EL FILE 的 PHS 输出仅支持 "
                              "*STEADY STATE DYNAMICS 分析步");
                return state->error->code;
            }
            state->spec->el_file_phs = 1;
        } else if (ccx_names_equal(fields[i], "ENER")) {
            int static_step =
                state->spec->has_static && !state->spec->has_dynamic &&
                !state->spec->has_frequency &&
                !state->spec->has_buckle &&
                !state->spec->has_modal_dynamic &&
                !state->spec->has_steady_state;

            if (state->spec->has_steady_state) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*STEADY STATE DYNAMICS 暂不支持 *EL FILE 的 "
                              "ENER 输出");
                return state->error->code;
            }
            if (!static_step && !state->spec->has_dynamic &&
                !state->spec->has_modal_dynamic) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*EL FILE 的 ENER 输出仅支持静力、*DYNAMIC 或 "
                              "*MODAL DYNAMIC 分析步");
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
    static const char *const allowed[] = {"ELSET", "FREQUENCY", "GLOBAL",
                                          "TOTALS"};
    const char *elset;
    const char *frequency;
    const char *global;
    const char *totals;
    int status;

    if (find_option(keyword, "TIMEPOINTS") != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*EL PRINT 的 TIMEPOINTS 输出本阶段尚未实现");
        return state->error->code;
    }
    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_frequency ||
          state->spec->has_buckle || state->spec->has_dynamic ||
          state->spec->has_modal_dynamic ||
          state->spec->has_steady_state || state->spec->has_heat ||
          state->spec->has_coupled) ||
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
    if (state->spec->has_steady_state &&
        state->spec->steady_state_harmonic == 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEADY STATE DYNAMICS,HARMONIC=NO 暂不支持 *EL PRINT");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    global = find_option(keyword, "GLOBAL");
    if (global != NULL) {
        if (*global == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EL PRINT 的 GLOBAL 不能为空");
            return state->error->code;
        }
        if (ccx_names_equal(global, "YES")) {
            state->spec->el_print_global = 1;
        } else if (ccx_names_equal(global, "NO")) {
            state->spec->el_print_global = 2;
        } else {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EL PRINT 的 GLOBAL 仅支持 YES 或 NO：%s", global);
            return state->error->code;
        }
    } else {
        state->spec->el_print_global = 0;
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
        if (state->spec->has_steady_state) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*STEADY STATE DYNAMICS 暂不支持 *EL PRINT 的 "
                          "FREQUENCY 选项");
            return state->error->code;
        }
        status = parse_frequency_option(frequency,
                                        &state->spec->el_print_frequency,
                                        state);
        if (status != CCX_OK) {
            return status;
        }
        if (state->spec->el_print_frequency > 0.0) {
            state->output_frequency_last = state->spec->el_print_frequency;
        }
    }
    totals = find_option(keyword, "TOTALS");
    if (totals != NULL) {
        if (*totals == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EL PRINT 的 TOTALS 不能为空");
            return state->error->code;
        }
        if (ccx_names_equal(totals, "ONLY")) {
            state->spec->el_print_totals = 2;
        } else if (ccx_names_equal(totals, "YES")) {
            state->spec->el_print_totals = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EL PRINT 的 TOTALS 仅支持 YES 或 ONLY");
            return state->error->code;
        }
    } else {
        state->spec->el_print_totals = 0;
    }
    if (state->spec->el_print_totals != 0 &&
        !state->spec->has_modal_dynamic &&
        !(state->spec->has_static && !state->spec->has_dynamic &&
          !state->spec->has_frequency && !state->spec->has_buckle &&
          !state->spec->has_steady_state)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*EL PRINT,TOTALS 目前仅支持 *STATIC 或 *MODAL DYNAMIC 分析");
        return state->error->code;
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
    static const char *const allowed[] = {"NSET", "FREQUENCY",
                                          "TIMEPOINTS", "TOTALS",
                                          "GLOBAL"};
    const char *nset;
    const char *frequency;
    const char *timepoints;
    const char *totals;
    const char *global;
    int multiple_static;
    int multiple_dynamic;
    int store_request;
    int status;

    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_frequency ||
          state->spec->has_buckle || state->spec->has_dynamic ||
          state->spec->has_modal_dynamic ||
          state->spec->has_steady_state || state->spec->has_heat ||
          state->spec->has_coupled) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE PRINT 必须位于未结束的分析步内");
        return state->error->code;
    }
    multiple_static = (state->spec->has_static &&
                       !state->spec->has_dynamic &&
                       !state->spec->has_modal_dynamic &&
                       (!state->spec->nlgeom ||
                        state->model->contact_pair_count > 0 ||
                        state->model->tie_count > 0)) ? 1 : 0;
    multiple_dynamic = (state->spec->has_dynamic ||
                        state->spec->has_modal_dynamic) ? 1 : 0;
    store_request = (multiple_static || multiple_dynamic) &&
                    !state->spec->has_steady_state;
    if (state->node_print_seen && !state->spec->has_steady_state &&
        !multiple_static && !multiple_dynamic) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE PRINT 重复定义");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    state->spec->node_print_frequency = 1.0;
    state->spec->node_print_timepoints[0] = '\0';
    state->spec->node_print_totals = 0;
    state->spec->node_print_global = 0;
    totals = find_option(keyword, "TOTALS");
    if (totals != NULL) {
        if (*totals == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODE PRINT 的 TOTALS 不能为空");
            return state->error->code;
        }
        if (ccx_names_equal(totals, "YES")) {
            state->spec->node_print_totals = 1;
        } else if (ccx_names_equal(totals, "ONLY")) {
            state->spec->node_print_totals = 2;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE PRINT 的 TOTALS 仅支持 YES 或 ONLY：%s",
                          totals);
            return state->error->code;
        }
        if (state->spec->has_steady_state) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*STEADY STATE DYNAMICS 暂不支持 *NODE PRINT 的 "
                          "TOTALS 选项");
            return state->error->code;
        }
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
    if (state->spec->has_steady_state &&
        ccx_analysis_spec_add_steady_node_print(
            state->spec, state->spec->node_print_nset, state->error) < 0) {
        return state->error->code;
    }
    global = find_option(keyword, "GLOBAL");
    if (global != NULL) {
        if (*global == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODE PRINT 的 GLOBAL 不能为空");
            return state->error->code;
        }
        if (ccx_names_equal(global, "YES")) {
            state->spec->node_print_global = 1;
        } else if (ccx_names_equal(global, "NO")) {
            state->spec->node_print_global = 0;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE PRINT 的 GLOBAL 仅支持 YES 或 NO：%s",
                          global);
            return state->error->code;
        }
    }
    if (state->spec->has_steady_state &&
        state->spec->steady_node_print_count > 0) {
        state->spec->steady_node_prints[
            state->spec->steady_node_print_count - 1].global =
            state->spec->node_print_global;
    }
    frequency = find_option(keyword, "FREQUENCY");
    timepoints = find_option(keyword, "TIMEPOINTS");
    if (timepoints != NULL) {
        ccx_int timepoint_index;

        if (*timepoints == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODE PRINT 的 TIMEPOINTS 不能为空");
            return state->error->code;
        }
        if (!state->spec->has_modal_dynamic ||
            state->spec->modal_dynamic_direct != 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE PRINT,TIMEPOINTS 仅允许用于 "
                          "*MODAL DYNAMIC,DIRECT=NO 分析步");
            return state->error->code;
        }
        if (frequency != NULL) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODE PRINT 的 TIMEPOINTS 与 FREQUENCY 不能同时"
                          "使用");
            return state->error->code;
        }
        if (strlen(timepoints) >=
            sizeof(state->spec->node_print_timepoints)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "TIMEPOINTS 名称过长");
            return state->error->code;
        }
        timepoint_index = ccx_analysis_spec_find_time_point_set(
            state->spec, timepoints);
        if (timepoint_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODE PRINT 引用了未知的时间点集：%s",
                          timepoints);
            return state->error->code;
        }
        snprintf(state->spec->node_print_timepoints,
                 sizeof(state->spec->node_print_timepoints), "%s",
                 timepoints);
    }
    if (frequency != NULL) {
        if (state->spec->has_steady_state) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*STEADY STATE DYNAMICS 暂不支持 *NODE PRINT 的 "
                          "FREQUENCY 选项");
            return state->error->code;
        }
        status = parse_frequency_option(frequency,
                                        &state->spec->node_print_frequency,
                                        state);
        if (status != CCX_OK) {
            return status;
        }
        if (state->spec->node_print_frequency > 0.0) {
            state->output_frequency_last = state->spec->node_print_frequency;
        }
    }
    if (store_request) {
        int request_index =
            ccx_analysis_spec_add_node_print_request(state->spec,
                                                     state->error);

        if (request_index < 0) {
            return state->error->code;
        }
        snprintf(state->spec->node_print_requests[request_index].nset,
                 sizeof(state->spec->node_print_requests[request_index].nset),
                 "%s", state->spec->node_print_nset);
        state->spec->node_print_requests[request_index].totals =
            state->spec->node_print_totals;
        state->spec->node_print_requests[request_index].global =
            state->spec->node_print_global;
        state->spec->node_print_requests[request_index].frequency =
            state->spec->node_print_frequency;
        snprintf(
            state->spec->node_print_requests[request_index].timepoints,
            sizeof(state->spec->node_print_requests[request_index]
                       .timepoints),
            "%s", state->spec->node_print_timepoints);
    }
    state->node_print_seen = 1;
    begin_block(state, BLOCK_NODE_PRINT);
    return CCX_OK;
}

/*
 * 处理 *NODE FILE 关键字：建立节点文件输出请求，支持 OUTPUT=3D 与
 * FREQUENCY；稳态频响步另支持 NSET=节点集过滤（非稳态拒绝 NSET），
 * 稳态 FREQUENCY 表示每 n 个频率点输出一次（0 关闭该节点输出）。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_node_file(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"OUTPUT", "FREQUENCY", "GLOBAL", "NSET"};
    static const char *const allowed_steady[] = {"OUTPUT", "FREQUENCY",
                                                 "NSET", "GLOBAL"};
    const char *output;
    const char *frequency;
    const char *nset;
    const char *global;
    ccx_int frequency_value;
    int steady;
    int status;

    if (state->spec->has_heat && state->spec->has_step &&
        !state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "热传导尚未支持 *NODE FILE 热结果输出");
        return state->error->code;
    }
    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_frequency ||
          state->spec->has_buckle || state->spec->has_dynamic ||
          state->spec->has_modal_dynamic || state->spec->has_steady_state) ||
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
    if (state->spec->has_steady_state &&
        state->spec->steady_state_harmonic == 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEADY STATE DYNAMICS,HARMONIC=NO 暂不支持 *NODE FILE");
        return state->error->code;
    }
    steady = state->spec->has_steady_state;
    if (steady) {
        status = validate_options(
            keyword, allowed_steady,
            sizeof(allowed_steady) / sizeof(allowed_steady[0]), state);
    } else {
        status = validate_options(keyword, allowed,
                                  sizeof(allowed) / sizeof(allowed[0]),
                                  state);
    }
    if (status != CCX_OK) {
        return status;
    }
    if (option_occurrence_count(keyword, "NSET") > 1 ||
        option_occurrence_count(keyword, "FREQUENCY") > 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE FILE 的 NSET 或 FREQUENCY 选项重复定义");
        return state->error->code;
    }
    global = find_option(keyword, "GLOBAL");
    if (global != NULL) {
        if (*global == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODE FILE 的 GLOBAL 不能为空");
            return state->error->code;
        }
        if (!ccx_names_equal(global, "YES") &&
            !ccx_names_equal(global, "NO")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE FILE 的 GLOBAL 仅支持 YES 或 NO：%s",
                          global);
            return state->error->code;
        }
        if (ccx_names_equal(global, "NO")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NODE FILE 的 GLOBAL=NO 局部坐标输出暂未实现");
            return state->error->code;
        }
    }
    output = find_option(keyword, "OUTPUT");
    if (output != NULL && !ccx_names_equal(output, "3D") &&
        !ccx_names_equal(output, "2D")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*NODE FILE 的 OUTPUT 仅支持 2D 或 3D");
        return state->error->code;
    }
    if (output != NULL && ccx_names_equal(output, "2D") && steady) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "当前实现稳态 *NODE FILE 仅支持 OUTPUT=3D，"
                      "OUTPUT=2D 仅支持非稳态分析步");
        return state->error->code;
    }
    {
        nset = find_option(keyword, "NSET");
        if (nset != NULL) {
            ccx_int set_index;

            if (!steady && !state->spec->has_dynamic &&
                !state->spec->has_static) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*NODE FILE 的 NSET 过滤仅支持静力、动力或稳态"
                              "频响分析");
                return state->error->code;
            }
            if (*nset == '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*NODE FILE 的 NSET 不能为空");
                return state->error->code;
            }
            if (strlen(nset) >= sizeof(state->spec->node_file_nset)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "NSET 名称过长");
                return state->error->code;
            }
            set_index = ccx_model_find_node_set(state->model, nset);
            if (set_index == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*NODE FILE 引用了不存在的节点集合：%s", nset);
                return state->error->code;
            }
            if (state->model->node_sets[set_index].count <= 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*NODE FILE 引用的节点集合为空：%s", nset);
                return state->error->code;
            }
            snprintf(state->spec->node_file_nset,
                     sizeof(state->spec->node_file_nset), "%s", nset);
        } else {
            state->spec->node_file_nset[0] = '\0';
        }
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
        if (frequency_value > 0) {
            state->output_frequency_last = (double)frequency_value;
        }
    }
    state->node_file_seen = 1;
    state->spec->node_file_explicit = 1;
    begin_block(state, BLOCK_NODE_FILE);
    return CCX_OK;
}

/*
 * 处理 *EL FILE 关键字：建立单元应力/应变文件输出请求，支持 OUTPUT=3D
 * 与 FREQUENCY；稳态频响步另支持 ELSET=单元集过滤（非稳态拒绝 ELSET），
 * 稳态 FREQUENCY 表示每 n 个频率点输出一次（0 关闭该单元结果输出）。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_el_file(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"OUTPUT", "FREQUENCY",
                                          "SECTION FORCES",
                                          "SECTIONFORCES"};
    static const char *const allowed_steady[] = {"OUTPUT", "FREQUENCY",
                                                 "ELSET", "SECTION FORCES",
                                                 "SECTIONFORCES"};
    static const char *const allowed_dynamic[] = {"OUTPUT", "FREQUENCY",
                                                  "NSET", "ELSET",
                                                  "SECTION FORCES",
                                                  "SECTIONFORCES"};
    const char *output;
    const char *frequency;
    const char *elset;
    const char *nset;
    const char *section_forces;
    const char *section_forces_compact;
    ccx_int frequency_value;
    int steady;
    int dynamic_modal;
    int section_forces_requested;
    int status;

    if (state->spec->has_heat && state->spec->has_step &&
        !state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "热传导尚未支持 *EL FILE 热结果输出");
        return state->error->code;
    }

    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_frequency ||
          state->spec->has_buckle || state->spec->has_dynamic ||
          state->spec->has_modal_dynamic || state->spec->has_steady_state) ||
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
    if (state->spec->has_steady_state &&
        state->spec->steady_state_harmonic == 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEADY STATE DYNAMICS,HARMONIC=NO 暂不支持 *EL FILE");
        return state->error->code;
    }
    steady = state->spec->has_steady_state;
    dynamic_modal = (!steady && (state->spec->has_dynamic ||
                                 state->spec->has_modal_dynamic)) ? 1 : 0;
    if (steady) {
        status = validate_options(
            keyword, allowed_steady,
            sizeof(allowed_steady) / sizeof(allowed_steady[0]), state);
    } else if (dynamic_modal) {
        status = validate_options(
            keyword, allowed_dynamic,
            sizeof(allowed_dynamic) / sizeof(allowed_dynamic[0]), state);
    } else {
        status = validate_options(keyword, allowed,
                                  sizeof(allowed) / sizeof(allowed[0]),
                                  state);
    }
    if (status != CCX_OK) {
        return status;
    }
    if (steady &&
        (option_occurrence_count(keyword, "ELSET") > 1 ||
         option_occurrence_count(keyword, "FREQUENCY") > 1)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL FILE 的 ELSET 或 FREQUENCY 选项重复定义");
        return state->error->code;
    }
    if (dynamic_modal &&
        (option_occurrence_count(keyword, "NSET") > 1 ||
         option_occurrence_count(keyword, "ELSET") > 1 ||
         option_occurrence_count(keyword, "FREQUENCY") > 1)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL FILE 的 NSET、ELSET 或 FREQUENCY 选项重复定义");
        return state->error->code;
    }
    output = find_option(keyword, "OUTPUT");
    section_forces = find_option(keyword, "SECTION FORCES");
    section_forces_compact = find_option(keyword, "SECTIONFORCES");
    if (section_forces != NULL && section_forces_compact != NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL FILE 的 SECTION FORCES 选项重复定义");
        return state->error->code;
    }
    section_forces_requested =
        (section_forces != NULL || section_forces_compact != NULL) ? 1 : 0;
    if (output != NULL && !ccx_names_equal(output, "3D") &&
        !ccx_names_equal(output, "2D")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*EL FILE 的 OUTPUT 仅支持 2D 或 3D");
        return state->error->code;
    }
    if (output != NULL && ccx_names_equal(output, "2D") &&
        !section_forces_requested) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "当前实现只支持 *EL FILE,OUTPUT=3D 或随 "
                      "SECTION FORCES 使用 OUTPUT=2D");
        return state->error->code;
    }
    if (section_forces_requested) {
        if (output != NULL && ccx_names_equal(output, "3D")) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EL FILE 的 SECTION FORCES 与 OUTPUT=3D 互斥");
            return state->error->code;
        }
        if (!state->spec->has_static ||
            state->spec->has_dynamic || state->spec->has_frequency ||
            state->spec->has_buckle || state->spec->has_modal_dynamic ||
            state->spec->has_steady_state || state->spec->has_visco) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*EL FILE 的 SECTION FORCES 仅支持线性静力分析步");
            return state->error->code;
        }
        state->spec->el_file_section_forces = 1;
    }
    if (steady) {
        elset = find_option(keyword, "ELSET");
        if (elset != NULL) {
            ccx_int set_index;

            if (*elset == '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*EL FILE 的 ELSET 不能为空");
                return state->error->code;
            }
            if (strlen(elset) >= sizeof(state->spec->el_file_elset)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "ELSET 名称过长");
                return state->error->code;
            }
            set_index = ccx_model_find_element_set(state->model, elset);
            if (set_index == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*EL FILE 引用了不存在的单元集合：%s", elset);
                return state->error->code;
            }
            if (state->model->element_sets[set_index].count <= 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*EL FILE 引用的单元集合为空：%s", elset);
                return state->error->code;
            }
            snprintf(state->spec->el_file_elset,
                     sizeof(state->spec->el_file_elset), "%s", elset);
        } else {
            state->spec->el_file_elset[0] = '\0';
        }
    } else if (dynamic_modal) {
        nset = find_option(keyword, "NSET");
        elset = find_option(keyword, "ELSET");
        if (nset != NULL && elset != NULL) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EL FILE 的 NSET 与 ELSET 不能同时使用");
            return state->error->code;
        }
        if (nset != NULL) {
            ccx_int set_index;

            if (*nset == '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*EL FILE 的 NSET 不能为空");
                return state->error->code;
            }
            if (strlen(nset) >= sizeof(state->spec->el_file_nset)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "NSET 名称过长");
                return state->error->code;
            }
            set_index = ccx_model_find_node_set(state->model, nset);
            if (set_index == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*EL FILE 引用了不存在的节点集合：%s", nset);
                return state->error->code;
            }
            if (state->model->node_sets[set_index].count <= 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*EL FILE 引用的节点集合为空：%s", nset);
                return state->error->code;
            }
            snprintf(state->spec->el_file_nset,
                     sizeof(state->spec->el_file_nset), "%s", nset);
        } else {
            state->spec->el_file_nset[0] = '\0';
        }
        if (elset != NULL) {
            ccx_int set_index;

            if (*elset == '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*EL FILE 的 ELSET 不能为空");
                return state->error->code;
            }
            if (strlen(elset) >= sizeof(state->spec->el_file_elset)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "ELSET 名称过长");
                return state->error->code;
            }
            set_index = ccx_model_find_element_set(state->model, elset);
            if (set_index == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*EL FILE 引用了不存在的单元集合：%s", elset);
                return state->error->code;
            }
            if (state->model->element_sets[set_index].count <= 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*EL FILE 引用的单元集合为空：%s", elset);
                return state->error->code;
            }
            snprintf(state->spec->el_file_elset,
                     sizeof(state->spec->el_file_elset), "%s", elset);
        } else {
            state->spec->el_file_elset[0] = '\0';
        }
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
        if (frequency_value > 0) {
            state->output_frequency_last = (double)frequency_value;
        }
    } else if (dynamic_modal &&
               (state->spec->el_file_nset[0] != '\0' ||
                state->spec->el_file_elset[0] != '\0')) {
        /* 旧程序各输出卡共享同一 jout；过滤的新动力输出路径沿用最近频率。 */
        state->spec->el_file_frequency =
            (int)state->output_frequency_last;
    }
    state->el_file_seen = 1;
    begin_block(state, BLOCK_EL_FILE);
    return CCX_OK;
}

/*
 * 解析 *CONTACT FILE 的一行输出分量，支持 CDISP/CDIS 接触位移、
 * CSTRESS/CSTR 接触应力和 CELS 接触弹簧能量；CNUM/CF/CFN/CFS 接触力或
 * 数量分量仍明确报未实现，其他未知分量明确报错。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量返回 CCX_ERR_UNSUPPORTED。
 */
int parse_contact_file_data(CcxParserState *state, char *fields[], int count)
{
    int i;

    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT FILE 数据行为空");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (ccx_names_equal(fields[i], "CDISP") ||
            ccx_names_equal(fields[i], "CDIS")) {
            state->spec->contact_file_cdisp = 1;
        } else if (ccx_names_equal(fields[i], "CSTRESS") ||
                   ccx_names_equal(fields[i], "CSTR")) {
            state->spec->contact_file_cstress = 1;
        } else if (ccx_names_equal(fields[i], "CELS")) {
            state->spec->contact_file_cels = 1;
        } else if (ccx_names_equal(fields[i], "CNUM") ||
                   ccx_names_equal(fields[i], "CF") ||
                   ccx_names_equal(fields[i], "CFN") ||
                   ccx_names_equal(fields[i], "CFS")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*CONTACT FILE 的接触力/数量分量 %s 尚未实现",
                          fields[i]);
            return state->error->code;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*CONTACT FILE 不支持输出项 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *CONTACT PRINT 的一行输出分量，支持 CDIS/CDISP 接触位移、
 * CSTR/CSTRESS 接触应力、CELS/CELST 接触弹簧能量、CNUM 接触单元数量
 * 以及 CF/CFN/CFS 接触力统计；其他分量明确报未支持。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量返回 CCX_ERR_UNSUPPORTED。
 */
int parse_contact_print_data(CcxParserState *state, char *fields[], int count)
{
    int i;

    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PRINT 数据行为空");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (ccx_names_equal(fields[i], "CDIS") ||
            ccx_names_equal(fields[i], "CDISP")) {
            state->spec->contact_print_cdis = 1;
        } else if (ccx_names_equal(fields[i], "CSTR") ||
                   ccx_names_equal(fields[i], "CSTRESS")) {
            state->spec->contact_print_cstr = 1;
        } else if (ccx_names_equal(fields[i], "CELS") ||
                   ccx_names_equal(fields[i], "CELST")) {
            state->spec->contact_print_cels = 1;
        } else if (ccx_names_equal(fields[i], "CNUM")) {
            state->spec->contact_print_cnum = 1;
        } else if (ccx_names_equal(fields[i], "CF")) {
            state->spec->contact_print_cf = 1;
        } else if (ccx_names_equal(fields[i], "CFN")) {
            state->spec->contact_print_cfn = 1;
        } else if (ccx_names_equal(fields[i], "CFS")) {
            state->spec->contact_print_cfs = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*CONTACT PRINT 不支持输出项 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 处理 *CONTACT PRINT 关键字：建立接触位移/接触应力/接触能量/接触力
 * DAT 打印请求，支持 FREQUENCY、SLAVE、MASTER、SET（兼容旧输入，按节点集
 * 过滤从节点/面片节点）、NSET（与 SET 等价的节点集过滤，不能与 SET
 * 同时给出）和 TOTALS 选项；TOTALS
 * 仅接受大小写不敏感的 YES（逐从节点块后追加总能量块）或 ONLY（抑制
 * 逐从节点块，仅输出总能量与统计块），其他取值明确报错。仅允许位于
 * 未结束的静力分析步内。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_contact_print(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"FREQUENCY", "SLAVE", "MASTER",
                                          "SET", "NSET", "TOTALS"};
    const char *slave;
    const char *master;
    const char *nset;
    const char *set_option;
    const char *nset_option;
    const char *frequency;
    const char *totals;
    int status;

    if (find_option(keyword, "TIMEPOINTS") != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CONTACT PRINT 的 TIMEPOINTS 输出本阶段尚未实现");
        return state->error->code;
    }
    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_coupled ||
          (state->spec->has_dynamic && state->spec->dynamic_explicit)) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CONTACT PRINT 必须位于未结束的静力分析步或显式动力"
                      "分析步内");
        return state->error->code;
    }
    if (state->contact_print_seen) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PRINT 重复定义");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    slave = find_option(keyword, "SLAVE");
    if (slave != NULL) {
        if (ccx_model_find_surface(state->model, slave) == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTACT PRINT 引用了不存在的从面：%s", slave);
            return state->error->code;
        }
        if (strlen(slave) >= sizeof(state->spec->contact_print_slave)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "SLAVE 面名称过长");
            return state->error->code;
        }
        snprintf(state->spec->contact_print_slave,
                 sizeof(state->spec->contact_print_slave), "%s", slave);
    } else {
        state->spec->contact_print_slave[0] = '\0';
    }
    master = find_option(keyword, "MASTER");
    if (master != NULL) {
        if (ccx_model_find_surface(state->model, master) == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTACT PRINT 引用了不存在的主面：%s", master);
            return state->error->code;
        }
        if (strlen(master) >= sizeof(state->spec->contact_print_master)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "MASTER 面名称过长");
            return state->error->code;
        }
        snprintf(state->spec->contact_print_master,
                 sizeof(state->spec->contact_print_master), "%s", master);
    } else {
        state->spec->contact_print_master[0] = '\0';
    }
    set_option = find_option(keyword, "SET");
    nset_option = find_option(keyword, "NSET");
    if (set_option != NULL && nset_option != NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PRINT 的 SET 与 NSET 选项不能同时给出");
        return state->error->code;
    }
    nset = (nset_option != NULL) ? nset_option : set_option;
    if (nset != NULL) {
        if (nset[0] == '\0' ||
            ccx_model_find_node_set(state->model, nset) == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTACT PRINT 的 SET/NSET 引用了不存在的节点集：%s",
                          nset != NULL ? nset : "");
            return state->error->code;
        }
        if (strlen(nset) >= sizeof(state->spec->contact_print_nset)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "SET/NSET 集合名称过长");
            return state->error->code;
        }
        snprintf(state->spec->contact_print_nset,
                 sizeof(state->spec->contact_print_nset), "%s", nset);
    } else {
        state->spec->contact_print_nset[0] = '\0';
    }
    frequency = find_option(keyword, "FREQUENCY");
    if (frequency != NULL) {
        status = parse_frequency_option(frequency,
                                        &state->spec->contact_print_frequency,
                                        state);
        if (status != CCX_OK) {
            return status;
        }
    }
    totals = find_option(keyword, "TOTALS");
    if (totals != NULL) {
        if (ccx_names_equal(totals, "YES")) {
            state->spec->contact_print_totals = 1;
        } else if (ccx_names_equal(totals, "ONLY")) {
            state->spec->contact_print_totals = 2;
        } else {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTACT PRINT 的 TOTALS 仅支持 YES 或 ONLY");
            return state->error->code;
        }
    } else {
        state->spec->contact_print_totals = 0;
    }
    state->contact_print_seen = 1;
    begin_block(state, BLOCK_CONTACT_PRINT);
    return CCX_OK;
}

/*
 * 处理 *CONTACT FILE 关键字：建立接触位移/接触应力/接触弹簧能量 FRD 输出请求，
 * 支持 FREQUENCY、OUTPUT=3D 和 NSET 节点过滤选项。仅允许位于未结束的
 * 静力分析步内。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_contact_file(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"FREQUENCY", "OUTPUT", "NSET"};
    const char *output;
    const char *nset;
    const char *frequency;
    ccx_int frequency_value;
    int status;

    if (!state->spec->has_step || !state->spec->has_static ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CONTACT FILE 必须位于未结束的静力分析步内");
        return state->error->code;
    }
    if (state->contact_file_seen) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT FILE 重复定义");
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
                      "当前实现只支持 *CONTACT FILE,OUTPUT=3D");
        return state->error->code;
    }
    nset = find_option(keyword, "NSET");
    if (nset != NULL) {
        if (ccx_model_find_node_set(state->model, nset) == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTACT FILE 引用了不存在的节点集合：%s", nset);
            return state->error->code;
        }
        if (strlen(nset) >= sizeof(state->spec->contact_file_nset)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "NSET 名称过长");
            return state->error->code;
        }
        snprintf(state->spec->contact_file_nset,
                 sizeof(state->spec->contact_file_nset), "%s", nset);
    } else {
        state->spec->contact_file_nset[0] = '\0';
    }
    frequency = find_option(keyword, "FREQUENCY");
    if (frequency != NULL) {
        if (!ccx_parse_int64(frequency, &frequency_value) ||
            frequency_value < 0 || frequency_value > INT_MAX) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTACT FILE 的 FREQUENCY 必须为非负整数且不超过 INT_MAX");
            return state->error->code;
        }
        state->spec->contact_file_frequency = (double)frequency_value;
    }
    state->contact_file_seen = 1;
    begin_block(state, BLOCK_CONTACT_FILE);
    return CCX_OK;
}
