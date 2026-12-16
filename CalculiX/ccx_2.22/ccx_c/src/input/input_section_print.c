/*
 * 输入解析：*SECTION PRINT 截面统计输出请求解析源文件。
 */

#include "input_internal.h"

/*
 * 解析 *SECTION PRINT 的一行数据标签，登记 SOF（或映射 SOAREA）与 SOM
 * 输出请求；DRAG、FLUX 等未实现分量和未知标签明确报错。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；空数据行、未实现或未知标签返回相应错误码。
 */
int parse_section_print_data(CcxParserState *state, char *fields[], int count)
{
    CcxSectionPrintRequest *request;
    int i;

    if (state->spec->section_print_count <= 0 ||
        state->spec->section_prints == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SECTION PRINT 缺少对应请求");
        return state->error->code;
    }
    request = &state->spec->section_prints[state->spec->section_print_count - 1];
    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SECTION PRINT 数据行为空");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (ccx_names_equal(fields[i], "SOF")) {
            request->sof = 1;
        } else if (ccx_names_equal(fields[i], "SOM")) {
            request->som = 1;
        } else if (ccx_names_equal(fields[i], "SOAREA")) {
            /* 旧程序把 SOAREA 与 SOF 映射为同一统计输出。 */
            request->sof = 1;
        } else if (ccx_names_equal(fields[i], "DRAG")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*SECTION PRINT 的 DRAG 输出尚未实现");
            return state->error->code;
        } else if (ccx_names_equal(fields[i], "FLUX")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*SECTION PRINT 的 FLUX 输出尚未实现");
            return state->error->code;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*SECTION PRINT 不支持输出标签 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 处理 *SECTION PRINT 关键字：校验 SURFACE、NAME 选项和所引用的单元面
 * 表面，登记截面统计输出请求。仅允许位于未结束的静力分析步内；NAME 与
 * SURFACE 均必填且各自在同一分析步内不可重复；未知选项明确报错。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_section_print(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"SURFACE", "NAME"};
    const char *surface;
    const char *name;
    ccx_int surface_index;
    int status;

    if (find_option(keyword, "TIMEPOINTS") != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*SECTION PRINT 的 TIMEPOINTS 输出本阶段尚未实现");
        return state->error->code;
    }
    if (!state->spec->has_step || !state->spec->has_static ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*SECTION PRINT 必须位于未结束的静力分析步内");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    surface = find_option(keyword, "SURFACE");
    if (surface == NULL || surface[0] == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SECTION PRINT 缺少 SURFACE 选项");
        return state->error->code;
    }
    name = find_option(keyword, "NAME");
    if (name == NULL || name[0] == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SECTION PRINT 缺少 NAME 选项");
        return state->error->code;
    }
    if (strlen(surface) >= CCX_NAME_MAX || strlen(name) >= CCX_NAME_MAX) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SECTION PRINT 的 SURFACE 或 NAME 名称过长");
        return state->error->code;
    }
    surface_index = ccx_model_find_surface(state->model, surface);
    if (surface_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SECTION PRINT 引用了不存在的表面：%s", surface);
        return state->error->code;
    }
    status = ccx_model_validate_section_print_surface(
        state->model, surface_index, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    status = ccx_analysis_spec_add_section_print(
        state->spec, name, surface, surface_index, 0, 0, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    begin_block(state, BLOCK_SECTION_PRINT);
    return CCX_OK;
}

/*
 * 结束 *SECTION PRINT 数据块时检查必需数据行和 SOF/SOM/SOAREA 标签。
 * state：解析器状态；line：块起始行号。
 * 返回值：有分量行且标签有效返回 CCX_OK，否则设置错误并返回相应错误码。
 */
int finish_section_print_block(CcxParserState *state, size_t line)
{
    if (state->block_data_count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*SECTION PRINT 缺少输出分量行");
        return state->error->code;
    }
    if (state->spec->section_print_count <= 0 ||
        state->spec->section_prints == NULL ||
        (!state->spec->section_prints[
              state->spec->section_print_count - 1].sof &&
         !state->spec->section_prints[
              state->spec->section_print_count - 1].som)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*SECTION PRINT 的输出项必须包含 SOF、SOM 或 SOAREA");
        return state->error->code;
    }
    return CCX_OK;
}

/*
 * 输入末校验 *SECTION PRINT 仅用于静力分析步。
 * state：解析器状态。
 * 返回值：当前分析步为静力步或无截面打印请求返回 CCX_OK，否则报错。
 */
int validate_section_print_final(CcxParserState *state)
{
    if (state->spec->section_print_count > 0 &&
        (!state->spec->has_static || state->spec->has_dynamic ||
         state->spec->has_frequency || state->spec->has_buckle ||
         state->spec->has_modal_dynamic || state->spec->has_steady_state)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*SECTION PRINT 仅支持静力分析步");
        return state->error->code;
    }
    return CCX_OK;
}
