/*
 * 输入解析：input_equation 源文件。
 * 处理 *EQUATION 普通方程与第二分析步 *EQUATION,REMOVE/REMOVE ALL。
 */

#include "input_internal.h"

/*
 * 判断 *EQUATION 的无值选项是否为 REMOVE 或 REMOVE ALL。
 * name：已解析的关键字选项名称。
 * 返回值：0 表示非 REMOVE 选项，2 表示 REMOVE，1 表示 REMOVE ALL；
 * 比较时忽略大小写和名称中的全部空白字符。
 */
static int equation_remove_option_kind(const char *name)
{
    char normalized[CCX_OPTION_NAME_MAX];
    size_t used = 0;
    size_t i;

    for (i = 0; name[i] != '\0'; ++i) {
        unsigned char ch = (unsigned char)name[i];

        if (isspace(ch)) {
            continue;
        }
        if (used + 1 >= sizeof(normalized)) {
            return 0;
        }
        normalized[used++] = (char)toupper(ch);
    }
    normalized[used] = '\0';
    if (strcmp(normalized, "REMOVE") == 0) {
        return 2;
    }
    if (strcmp(normalized, "REMOVEALL") == 0) {
        return 1;
    }
    return 0;
}

/*
 * 按节点和自由度范围移除匹配的多点约束方程。
 * state：解析器状态；node_index：节点数组索引；start_dof、end_dof：1 到 6
 * 的闭区间。逐自由度调用模型移除接口，找不到匹配方程时明确报错。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int remove_equation_range(CcxParserState *state, ccx_int node_index,
                                 int start_dof, int end_dof)
{
    int dof;

    for (dof = start_dof; dof <= end_dof; ++dof) {
        int status = ccx_model_remove_equation_dof(state->model, node_index,
                                                   dof, state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析一行 *EQUATION,REMOVE 数据：节点号或节点集名,起始自由度[,终止自由度]。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数、节点、集合、自由度或匹配方程错误时
 * 返回相应错误码。
 */
static int parse_equation_remove_data(CcxParserState *state, char *fields[],
                                      int count)
{
    ccx_int value;
    ccx_int start_dof;
    ccx_int end_dof;
    int status;

    if (count < 2 || count > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EQUATION,REMOVE 数据行需要 节点或节点集,起始自由度"
                      "[,终止自由度]");
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[1], &start_dof) ||
        (count == 3 && !ccx_parse_int64(fields[2], &end_dof))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EQUATION,REMOVE 自由度必须为整数");
        return state->error->code;
    }
    if (count == 2) {
        end_dof = start_dof;
    }
    if (start_dof < 1 || start_dof > 6 || end_dof < 1 || end_dof > 6 ||
        start_dof > end_dof) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EQUATION,REMOVE 自由度范围必须满足 1<=起始<=终止<=6");
        return state->error->code;
    }
    if (ccx_parse_int64(fields[0], &value)) {
        ccx_int node_index = ccx_model_find_node(state->model, value);

        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION,REMOVE 引用了不存在的节点：%" PRId64,
                          value);
            return state->error->code;
        }
        return remove_equation_range(state, node_index, (int)start_dof,
                                     (int)end_dof);
    } else {
        ccx_int set_index = ccx_model_find_node_set(state->model, fields[0]);
        const CcxIdSet *set;
        ccx_int i;

        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION,REMOVE 引用了不存在的节点集合：%s",
                          fields[0]);
            return state->error->code;
        }
        set = &state->model->node_sets[set_index];
        if (set->count <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION,REMOVE 引用的节点集合为空：%s",
                          fields[0]);
            return state->error->code;
        }
        for (i = 0; i < set->count; ++i) {
            ccx_int node_index =
                ccx_model_find_node(state->model, set->ids[i]);

            if (node_index == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*EQUATION,REMOVE 节点集合引用了不存在的节点："
                              "%" PRId64,
                              set->ids[i]);
                return state->error->code;
            }
            status = remove_equation_range(state, node_index,
                                           (int)start_dof, (int)end_dof);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    return CCX_OK;
}

/*
 * 解析 *EQUATION 的项数行和方程项数据行，或分派 REMOVE 数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_equation_data(CcxParserState *state, char *fields[], int count)
{
    int i;
    ccx_int value;
    ccx_int node_index;
    ccx_int dof_value;
    double coefficient;
    int status;

    if (state->equation_mode == 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EQUATION,REMOVE ALL 不接受数据行");
        return state->error->code;
    }
    if (state->equation_mode == 2) {
        return parse_equation_remove_data(state, fields, count);
    }
    if (state->equation_expected == 0) {
        if (count != 1 || !ccx_parse_int64(fields[0], &value) ||
            value < 2 || value > CCX_EQUATION_TERM_MAX) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION 项数必须为 2 到 %d 的整数",
                          CCX_EQUATION_TERM_MAX);
            return state->error->code;
        }
        state->equation_expected = value;
        state->equation_collected = 0;
        return CCX_OK;
    }
    if (count == 0 || count % 3 != 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EQUATION 方程项需要 节点,自由度,系数 三元组");
        return state->error->code;
    }
    for (i = 0; i < count; i += 3) {
        if (!ccx_parse_int64(fields[i], &node_index) ||
            !ccx_parse_int64(fields[i + 1], &dof_value) ||
            !ccx_parse_double(fields[i + 2], &coefficient)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION 方程项格式无效");
            return state->error->code;
        }
        if (dof_value < 1 || dof_value > 6) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION 自由度必须为 1 到 6");
            return state->error->code;
        }
        if (state->equation_collected >= state->equation_expected) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION 方程项多于声明数量");
            return state->error->code;
        }
        node_index = ccx_model_find_node(state->model, node_index);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION 引用了不存在的节点");
            return state->error->code;
        }
        state->equation_terms[state->equation_collected].node_index =
            node_index;
        state->equation_terms[state->equation_collected].dof =
            (int)dof_value;
        state->equation_terms[state->equation_collected].coefficient =
            coefficient;
        ++state->equation_collected;
    }
    if (state->equation_collected == state->equation_expected) {
        status = ccx_model_add_equation(state->model, state->equation_terms,
                                        (int)state->equation_expected,
                                        state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
        state->equation_expected = 0;
        state->equation_collected = 0;
        ++state->equation_in_block;
    }
    return CCX_OK;
}

/*
 * 处理 *EQUATION 关键字：解析无选项普通方程块，或第二分析步的
 * REMOVE/REMOVE ALL 移除块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，选项、位置或冲突错误时返回相应错误码。
 */
int handle_equation(CcxParserState *state, const CcxKeyword *keyword)
{
    int remove_mode = 0;
    int i;

    for (i = 0; i < keyword->option_count; ++i) {
        int kind = equation_remove_option_kind(keyword->option_name[i]);

        if (kind == 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "关键字 %s 不支持选项 %s", keyword->keyword,
                          keyword->option_name[i]);
            return state->error->code;
        }
        if (keyword->option_value[i][0] != '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION 的 %s 选项不接受取值",
                          keyword->option_name[i]);
            return state->error->code;
        }
        if (remove_mode != 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION 重复的 REMOVE 选项");
            return state->error->code;
        }
        remove_mode = kind;
    }
    if (remove_mode == 0) {
        if (state->spec->has_step) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EQUATION 必须位于 *STEP 之前");
            return state->error->code;
        }
    } else if (!state->spec->has_step || state->spec->step_closed ||
               state->spec->step_count != 2 || !state->spec->has_preload ||
               state->spec->previous_frequency_storage) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EQUATION,REMOVE 仅允许位于线性静力预载步之后的"
                      "未结束第二分析步内");
        return state->error->code;
    }
    state->equation_expected = 0;
    state->equation_collected = 0;
    state->equation_in_block = 0;
    state->equation_mode = remove_mode;
    begin_block(state, BLOCK_EQUATION);
    return CCX_OK;
}
