/*
 * 输入解析：input 源文件。
 */

#include "input_internal.h"
#include "material.h"

/*
 * 去除字符串首尾的 ASCII 空白字符。
 * text：待处理字符串，函数会就地修改。
 * 返回值：指向第一个非空白字符的指针。
 */
static char *trim_whitespace(char *text)
{
    char *end;

    while (*text != '\0' && isspace((unsigned char)*text)) {
        ++text;
    }
    end = text + strlen(text);
    while (end > text && isspace((unsigned char)end[-1])) {
        --end;
    }
    *end = '\0';
    return text;
}

/*
 * 如果错误对象尚未记录行号，则补记为当前输入行号。
 * state：解析器状态。
 */
void stamp_error_line(CcxParserState *state)
{
    if (state->error->line == 0) {
        state->error->line = state->line;
    }
}

/*
 * 把关键字文本规范为大写并压缩内部空白为单个空格。
 * source：原始关键字；destination：输出缓冲区；capacity：输出缓冲区容量；
 * state：解析器状态。
 * 返回值：成功返回 CCX_OK，长度超限或格式错误返回相应错误码。
 */
static int canonicalize_keyword(const char *source, char *destination,
                                size_t capacity, CcxParserState *state)
{
    size_t used = 0;
    int pending_space = 0;

    while (*source != '\0') {
        unsigned char ch = (unsigned char)*source;
        if (isspace(ch)) {
            pending_space = (used > 0);
            ++source;
            continue;
        }
        if (pending_space) {
            if (used + 1 >= capacity) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "关键字过长");
                return state->error->code;
            }
            destination[used++] = ' ';
            pending_space = 0;
        }
        if (used + 1 >= capacity) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "关键字过长");
            return state->error->code;
        }
        destination[used++] = (char)toupper(ch);
        ++source;
    }
    destination[used] = '\0';
    if (used == 0 || destination[0] != '*') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "关键字必须以 * 开头");
        return state->error->code;
    }
    return CCX_OK;
}

/*
 * 解析关键字行，分离关键字正文和逗号分隔的 key=value 选项。
 * line：已去首尾空白的可修改文本；keyword：输出关键字结构；
 * state：解析器状态。
 * 返回值：成功返回 CCX_OK，语法错误返回 CCX_ERR_INPUT。
 */
static int parse_keyword_line(char *line, CcxKeyword *keyword,
                              CcxParserState *state)
{
    char *cursor = line;
    char *comma;
    char *piece;
    char *equal;
    char *key;
    char *value;
    int index = 0;
    int i;

    memset(keyword, 0, sizeof(*keyword));
    for (;;) {
        comma = strchr(cursor, ',');
        if (comma != NULL) {
            *comma = '\0';
        }
        piece = trim_whitespace(cursor);
        if (index == 0) {
            if (canonicalize_keyword(piece, keyword->keyword,
                                     sizeof(keyword->keyword), state) != CCX_OK) {
                return state->error->code;
            }
        } else {
            if (*piece == '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "关键字选项为空");
                return state->error->code;
            }
            equal = strchr(piece, '=');
            if (equal == NULL) {
                key = trim_whitespace(piece);
                if (*key == '\0') {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "关键字选项名称不能为空");
                    return state->error->code;
                }
                value = key + strlen(key);
            } else {
                *equal = '\0';
                key = trim_whitespace(piece);
                value = trim_whitespace(equal + 1);
                if (*key == '\0' || *value == '\0') {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "关键字选项必须为 名称=值 形式");
                    return state->error->code;
                }
            }
            if (keyword->option_count >= CCX_OPTION_MAX) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "同一关键字选项过多");
                return state->error->code;
            }
            if (strlen(key) >= CCX_OPTION_NAME_MAX ||
                strlen(value) >= CCX_NAME_MAX) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "关键字选项名称或数值过长");
                return state->error->code;
            }
            for (i = 0; i < keyword->option_count; ++i) {
                if (ccx_names_equal(keyword->option_name[i], key)) {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "关键字选项重复：%s", key);
                    return state->error->code;
                }
            }
            for (i = 0; key[i] != '\0'; ++i) {
                keyword->option_name[keyword->option_count][i] =
                    (char)toupper((unsigned char)key[i]);
            }
            keyword->option_name[keyword->option_count][i] = '\0';
            snprintf(keyword->option_value[keyword->option_count],
                     sizeof(keyword->option_value[0]), "%s", value);
            ++keyword->option_count;
        }
        if (comma == NULL) {
            break;
        }
        cursor = comma + 1;
        ++index;
    }
    return CCX_OK;
}

/*
 * 在已解析关键字中按名称查找选项值。
 * keyword：关键字结构；name：选项名称，不区分大小写。
 * 返回值：找到返回选项值指针，找不到返回 NULL。
 */
const char *find_option(const CcxKeyword *keyword, const char *name)
{
    int i;

    for (i = 0; i < keyword->option_count; ++i) {
        if (ccx_names_equal(keyword->option_name[i], name)) {
            return keyword->option_value[i];
        }
    }
    return NULL;
}

/*
 * 判断当前关键字是否仍处于同一材料的属性定义序列中。
 * state：解析器状态。
 * 返回值：上一关键字为材料或材料属性且活动材料有效时返回 1。
 */
int in_material_context(const CcxParserState *state)
{
    if (state->active_material == CCX_INDEX_NONE) {
        return 0;
    }
    return ccx_names_equal(state->last_keyword, "*MATERIAL") ||
           ccx_names_equal(state->last_keyword, "*ELASTIC") ||
           ccx_names_equal(state->last_keyword, "*CONDUCTIVITY") ||
           ccx_names_equal(state->last_keyword, "*SPECIFIC HEAT") ||
           ccx_names_equal(state->last_keyword, "*SPECIFICHEAT") ||
           ccx_names_equal(state->last_keyword, "*EXPANSION") ||
           ccx_names_equal(state->last_keyword, "*DENSITY") ||
           ccx_names_equal(state->last_keyword, "*PLASTIC") ||
           ccx_names_equal(state->last_keyword, "*RATE DEPENDENT") ||
           ccx_names_equal(state->last_keyword, "*RATEDEPENDENT") ||
           ccx_names_equal(state->last_keyword, "*CYCLIC HARDENING") ||
           ccx_names_equal(state->last_keyword, "*HYPERELASTIC") ||
           ccx_names_equal(state->last_keyword, "*HYPERFOAM") ||
           ccx_names_equal(state->last_keyword, "*CREEP") ||
           ccx_names_equal(state->last_keyword, "*MOHR COULOMB") ||
           ccx_names_equal(state->last_keyword,
                           "*MOHR COULOMB HARDENING");
}

/*
 * 校验关键字只含有允许的选项，拒绝任何未支持的选项。
 * keyword：关键字结构；allowed：允许选项名称数组；allowed_count：名称数量；
 * state：解析器状态。
 * 返回值：全部允许返回 CCX_OK，否则返回 CCX_ERR_UNSUPPORTED。
 */
int validate_options(const CcxKeyword *keyword,
                            const char *const allowed[], size_t allowed_count,
                            CcxParserState *state)
{
    int i;
    size_t j;
    int known;

    for (i = 0; i < keyword->option_count; ++i) {
        known = 0;
        for (j = 0; j < allowed_count; ++j) {
            if (ccx_names_equal(keyword->option_name[i], allowed[j])) {
                known = 1;
                break;
            }
        }
        if (!known) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "关键字 %s 不支持选项 %s", keyword->keyword,
                          keyword->option_name[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 把数据行按逗号和空白切分为字段指针数组，直接修改输入缓冲区。
 * line：可修改数据行；fields：输出字段指针数组；max_fields：数组容量；
 * state：解析器状态。
 * 返回值：字段数量，语法错误时返回 -1。
 */
static int split_data_fields(char *line, char *fields[], int max_fields,
                             CcxParserState *state)
{
    char *cursor = line;
    int count = 0;

    while (*cursor != '\0') {
        while (*cursor != '\0' &&
               (isspace((unsigned char)*cursor) || *cursor == ',')) {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        if (count >= max_fields) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "数据行字段过多");
            return -1;
        }
        fields[count++] = cursor;
        while (*cursor != '\0' &&
               !isspace((unsigned char)*cursor) && *cursor != ',') {
            ++cursor;
        }
        if (*cursor != '\0') {
            *cursor++ = '\0';
        }
    }
    return count;
}

/*
 * 按逗号切分 *BOUNDARY 数据行并保留空字段，兼容旧程序的固定字段写法
 * （例如 "节点,自由度,,数值" 中第三字段为空表示终止自由度等于起始自由度）。
 * 数据行不含逗号时沿用通用空白/逗号切分规则；含逗号时按逗号分段并去除
 * 各字段首尾空白，连续逗号之间的空字段保留为空串，末尾多余空字段忽略。
 * line：可修改数据行；fields：输出字段指针数组；max_fields：数组容量；
 * state：解析器状态。
 * 返回值：字段数量，字段过多或语法错误返回 -1。
 */
static int split_boundary_fields(char *line, char *fields[], int max_fields,
                                 CcxParserState *state)
{
    char *starts[CCX_FIELD_MAX];
    char *ends[CCX_FIELD_MAX];
    char *cursor = line;
    int segment_count = 0;
    int count;
    int i;

    if (strchr(line, ',') == NULL) {
        return split_data_fields(line, fields, max_fields, state);
    }
    for (;;) {
        char *segment_start = cursor;

        while (*cursor != '\0' && *cursor != ',') {
            ++cursor;
        }
        if (segment_count >= CCX_FIELD_MAX ||
            segment_count >= max_fields) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "数据行字段过多");
            return -1;
        }
        starts[segment_count] = segment_start;
        ends[segment_count] = cursor;
        ++segment_count;
        if (*cursor == '\0') {
            break;
        }
        *cursor++ = '\0';
        if (*cursor == '\0') {
            if (segment_count >= CCX_FIELD_MAX ||
                segment_count >= max_fields) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "数据行字段过多");
                return -1;
            }
            starts[segment_count] = cursor;
            ends[segment_count] = cursor;
            ++segment_count;
            break;
        }
    }
    count = segment_count;
    while (count > 1) {
        char *end = ends[count - 1];
        char *start = starts[count - 1];

        while (start < end && isspace((unsigned char)*start)) {
            ++start;
        }
        while (end > start && isspace((unsigned char)*(end - 1))) {
            --end;
        }
        if (start != end) {
            break;
        }
        --count;
    }
    for (i = 0; i < count; ++i) {
        char *start = starts[i];
        char *end = ends[i];

        while (start < end && isspace((unsigned char)*start)) {
            ++start;
        }
        while (end > start && isspace((unsigned char)*(end - 1))) {
            --end;
        }
        *end = '\0';
        fields[i] = start;
    }
    return count;
}

/*
 * 开始一个新的关键字数据块，记录块类型和起始行。
 * state：解析器状态；block：块类型。
 */
void begin_block(CcxParserState *state, CcxBlock block)
{
    state->block = block;
    state->block_line = state->line;
    state->block_data_count = 0;
}

/*
 * 判断节点是否通过梁或壳单元获得整体转动自由度 4～6。
 * model：模型；node_index：节点数组索引。
 * 返回值：节点至少连接一个梁或壳单元时返回 1，否则返回 0。实体、
 * 二维/轴对称实体、桁架、连接单元以及无单元连接的节点均返回 0。
 */
static int kinematic_node_has_rotation(const CcxModel *model,
                                       ccx_int node_index)
{
    size_t i;
    int j;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL ||
            (info->category != CCX_CATEGORY_BEAM &&
             info->category != CCX_CATEGORY_SHELL)) {
            continue;
        }
        for (j = 0; j < element->node_count; ++j) {
            if (element->node_index[j] == node_index) {
                return 1;
            }
        }
    }
    return 0;
}

/*
 * 结束当前关键字数据块，检查该块是否缺少必需数据或多出数据行。
 * state：解析器状态。
 * 返回值：有效返回 CCX_OK，否则返回相应错误码。
 */
static int finish_block(CcxParserState *state)
{
    int status = CCX_OK;
    size_t line = (state->block_line != 0) ? state->block_line : state->line;
    CcxNodePrintRequest *node_print_request = NULL;

    if (!state->spec->has_steady_state &&
        state->spec->node_print_request_count > 0) {
        node_print_request =
            &state->spec->node_print_requests[
                state->spec->node_print_request_count - 1];
    }

    switch (state->block) {
    case BLOCK_NODE:
    case BLOCK_ELEMENT:
    case BLOCK_NSET:
    case BLOCK_ELSET:
    case BLOCK_BOUNDARY:
    case BLOCK_CLOAD:
    case BLOCK_DLOAD:
    case BLOCK_DSLOAD:
    case BLOCK_TEMPERATURE:
    case BLOCK_INITIAL_CONDITIONS:
    case BLOCK_INITIAL_STRAIN_INCREASE:
    case BLOCK_SURFACE:
    case BLOCK_KINEMATIC:
    case BLOCK_NODAL_THICKNESS:
    case BLOCK_DENSITY:
        if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_EL_FILE:
        /* 旧程序允许空 *EL FILE 块（不请求任何单元文件分量，也不报错），
         * 本实现按无分量请求处理；分量标志保持为 0。 */
        break;
    case BLOCK_NODE_FILE:
        if (state->block_data_count == 0 &&
            !(state->spec->has_static && state->spec->nlgeom &&
              state->spec->preload_from_static &&
              state->model->contact_pair_count > 0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_DISTRIBUTING:
        status = finish_distributing_block(state, line);
        break;
    case BLOCK_DISTRIBUTING_COUPLING:
        status = finish_distributing_coupling_block(state, line);
        break;
    case BLOCK_EL_PRINT:
        if (state->block_data_count == 0 &&
            (state->spec->has_frequency || state->spec->has_buckle)) {
            state->spec->el_print_frequency = 0.0;
        } else if (state->block_data_count == 0 &&
                   state->spec->el_print_frequency != 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*EL PRINT 缺少输出分量行");
            status = state->error->code;
        }
        break;
    case BLOCK_NODE_PRINT:
        if (state->block_data_count == 0 &&
            (state->spec->has_frequency || state->spec->has_buckle)) {
            state->spec->node_print_frequency = 0.0;
        } else if (state->block_data_count == 0 &&
                   state->spec->node_print_frequency != 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*NODE PRINT 缺少输出分量行");
            status = state->error->code;
        }
        break;
    case BLOCK_CONTACT_PRINT:
        if (state->block_data_count == 0 &&
            state->spec->contact_print_frequency != 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*CONTACT PRINT 缺少输出分量行");
            status = state->error->code;
        }
        break;
    case BLOCK_CONTACT_FILE:
        if (state->block_data_count == 0 &&
            state->spec->contact_file_frequency != 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*CONTACT FILE 缺少输出分量行");
            status = state->error->code;
        }
        break;
    case BLOCK_SECTION_PRINT:
        status = finish_section_print_block(state, line);
        break;
    case BLOCK_TIME_POINTS:
        status = finish_time_points_block(state, line);
        break;
    case BLOCK_FREQUENCY:
    case BLOCK_BUCKLE:
    case BLOCK_DYNAMIC:
    case BLOCK_MODAL_DYNAMIC:
    case BLOCK_STEADY_STATE:
    case BLOCK_CONTACT_DAMPING:
    case BLOCK_CONTACT_PAIR:
    case BLOCK_TIE:
    case BLOCK_TRANSFORM:
    case BLOCK_GAP:
        if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 需要且只能有一行数据",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_GAP_CONDUCTANCE:
        if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_FRICTION:
        if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 需要且只能有一行数据",
                          state->last_keyword);
            status = state->error->code;
        } else if (state->contact_change_kind ==
                       CCX_CONTACT_CHANGE_FRICTION &&
                   state->contact_change_stage == 1) {
            status = finish_contact_behavior_change(state, line);
        }
        break;
    case BLOCK_MODEL_CHANGE:
        if (state->model_change_element) {
            if (state->block_data_count == 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "关键字 %s 缺少元素号或单元集合数据行",
                              state->last_keyword);
                status = state->error->code;
            }
        } else if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 需要且只能有一行数据",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_MODAL_DAMPING:
        if (state->spec->modal_damping_rayleigh) {
            if (state->block_data_count != 1) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "*MODAL DAMPING,RAYLEIGH 需要且只能有一行数据");
                status = state->error->code;
            }
        } else if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*MODAL DAMPING 缺少模态阻尼数据行");
            status = state->error->code;
        }
        break;
    case BLOCK_ELASTIC:
        if (state->elastic_type != CCX_ELASTIC_ISOTROPIC) {
            const char *type_name =
                input_elastic_type_name(state->elastic_type);
            if (state->block_data_count == 0 &&
                state->elastic_points_completed == 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "关键字 %s 缺少数据行", state->last_keyword);
                status = state->error->code;
            } else if (state->elastic_pending_count != 0) {
                if (state->elastic_points_completed > 0) {
                    ccx_error_set(
                        state->error, CCX_ERR_INPUT, line,
                        "关键字 %s 的数据不完整：TYPE=%s 只接受 %d 个"
                        "弹性常数，完成一组后不能再有额外数据行",
                        state->last_keyword, type_name,
                        state->elastic_required);
                } else {
                    ccx_error_set(state->error, CCX_ERR_INPUT, line,
                                  "关键字 %s 的数据不完整：TYPE=%s 需要 %d 个"
                                  "弹性常数，当前仅有 %d 个",
                                  state->last_keyword, type_name,
                                  state->elastic_required,
                                  state->elastic_pending_count);
                }
                status = state->error->code;
            }
        } else if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_ORIENTATION:
        if (!state->orientation_has_data) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 *ORIENTATION 缺少六个方向数据");
            status = state->error->code;
        } else if (state->orientation_is_distribution) {
            status = ccx_model_add_orientation_distribution(
                state->model, state->orientation_name,
                state->orientation_distribution, state->orientation_system,
                state->orientation_has_rotation
                    ? state->orientation_rotation_axis
                    : 0,
                state->orientation_has_rotation
                    ? state->orientation_rotation_angle
                    : 0.0,
                state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
            }
        } else {
            status = ccx_model_add_orientation(
                state->model, state->orientation_name,
                state->orientation_system, state->orientation_raw,
                state->orientation_has_rotation
                    ? state->orientation_rotation_axis
                    : 0,
                state->orientation_has_rotation
                    ? state->orientation_rotation_angle
                    : 0.0,
                state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
            }
        }
        break;
    case BLOCK_DISTRIBUTION:
        if (state->block_data_count == 0 ||
            !state->distribution_has_default) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 *DISTRIBUTION 缺少默认方向行");
            status = state->error->code;
        }
        break;
    case BLOCK_EXPANSION:
        if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_HEADING:
        if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*HEADING 缺少标题文本行");
            status = state->error->code;
        }
        break;
    case BLOCK_HYPERELASTIC:
        if (state->block_data_count == 0 ||
            state->hyperelastic_pending_count !=
                state->hyperelastic_required) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 的数据不完整或参数数量不符",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_HYPERFOAM:
        if (state->block_data_count == 0 ||
            state->hyperfoam_pending_count != state->hyperfoam_required) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 的数据不完整或参数数量不符",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_SURFACE_BEHAVIOR:
        if (state->surface_behavior_mode == 2) {
            if (state->block_data_count != 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "PRESSURE-OVERCLOSURE=HARD 不接受数据行");
                status = state->error->code;
            }
        } else if (state->surface_behavior_mode == 4) {
            if (state->block_data_count > 1) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "PRESSURE-OVERCLOSURE=TIED 最多接受一行数据");
                status = state->error->code;
            }
        } else if (state->surface_behavior_mode == 5) {
            if (state->block_data_count < 2) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "PRESSURE-OVERCLOSURE=TABULAR "
                              "至少需要两个数据点");
                status = state->error->code;
            }
        } else if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "PRESSURE-OVERCLOSURE=LINEAR/EXPONENTIAL "
                          "需要且只能有一行数据");
            status = state->error->code;
        }
        if (status == CCX_OK &&
            state->contact_change_kind ==
                CCX_CONTACT_CHANGE_BEHAVIOR &&
            state->contact_change_stage == 1) {
            status = finish_contact_behavior_change(state, line);
        }
        break;
    case BLOCK_PLASTIC:
    case BLOCK_RATE_DEPENDENT:
    case BLOCK_CYCLIC_HARDENING:
    case BLOCK_CREEP:
    case BLOCK_AMPLITUDE:
        if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_MOHR_COULOMB:
        if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 需要且只能有一行数据",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_MOHR_COULOMB_HARDENING:
        if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_SOLID_SECTION:
        if (state->section_pending) {
            if (state->block_data_count != 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "延迟解析的 *SOLID SECTION 不接受数据行");
                status = state->error->code;
            }
            state->section_pending = 0;
        } else if (state->section_nodal_thickness) {
            if (state->block_data_count != 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "*SOLID SECTION,NODAL THICKNESS 不接受厚度数据行");
                status = state->error->code;
            } else {
                status = ccx_model_add_section_nodal_oriented(
                    state->model, state->section_elset,
                    state->section_material, state->section_offset,
                    state->section_orientation_index, state->error);
                if (status != CCX_OK) {
                    stamp_error_line(state);
                }
            }
        } else if (state->section_data_optional) {
            if (state->block_data_count > 1) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "*SOLID SECTION 二维实体截面最多一行厚度数据");
                status = state->error->code;
            } else if (state->block_data_count == 0) {
                status = ccx_model_add_section_oriented(
                    state->model, state->section_elset,
                    state->section_material, 1.0, state->section_offset,
                    state->section_orientation_index, state->error);
                if (status != CCX_OK) {
                    stamp_error_line(state);
                }
            }
        } else if ((state->section_needs_data && state->block_data_count != 1) ||
            (!state->section_needs_data && state->block_data_count != 0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 的数据行数量与单元维数不符",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_BEAM_SECTION:
        if (state->block_data_count < 1 || state->block_data_count > 2) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*BEAM SECTION 需要 1 或 2 行数据");
            status = state->error->code;
        } else if (!state->beam_dims_read) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*BEAM SECTION 缺少截面尺寸行");
            status = state->error->code;
        } else if (ccx_model_find_material(state->model,
                                          state->section_material) ==
                   CCX_INDEX_NONE) {
            status = append_pending_beam_section(state, state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
            }
        } else {
            status = ccx_model_add_beam_section_offset(
                state->model, state->section_elset, state->section_material,
                state->beam_shape, state->beam_params, state->beam_axis,
                state->beam_offset1, state->beam_offset2, state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
            }
        }
        break;
    case BLOCK_MEMBRANE_SECTION:
        if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*MEMBRANE SECTION 需要且只能有一行厚度数据");
            status = state->error->code;
        }
        break;
    case BLOCK_PRE_TENSION_SECTION:
        status = finish_pretension_section_block(state, line);
        break;
    case BLOCK_CONTROLS:
        if (state->block_data_count < 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*CONTROLS 缺少控制数据行");
            status = state->error->code;
        }
        break;
    case BLOCK_MPC:
        status = finish_mpc_block(state, line);
        break;
    case BLOCK_SHELL_SECTION:
        if (state->shell_composite) {
            if (state->shell_layer_count < 1) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "复合壳截面至少需要一层数据");
                status = state->error->code;
            } else {
                status = ccx_model_add_shell_section_composite(
                    state->model, state->section_elset,
                    state->section_orientation_index, state->shell_layers,
                    state->shell_layer_count, state->error);
                if (status != CCX_OK) {
                    stamp_error_line(state);
                }
            }
        } else if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*SHELL SECTION 需要且只能有一行厚度数据");
            status = state->error->code;
        }
        break;
    case BLOCK_EQUATION:
        if (state->equation_mode == 1) {
            ccx_model_remove_all_equations(state->model);
            break;
        }
        if (state->equation_mode == 2) {
            if (state->block_data_count == 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "*EQUATION,REMOVE 缺少数据行");
                status = state->error->code;
            }
            break;
        }
        if (state->equation_expected != 0 || state->equation_in_block == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*EQUATION 数据不完整或没有方程");
            status = state->error->code;
        }
        break;
    case BLOCK_SPRING:
        status = finish_spring_block(state, line);
        break;
    case BLOCK_COUPLING:
    case BLOCK_BASE_MOTION:
        break;
    case BLOCK_DASHPOT:
        status = finish_dashpot_block(state, line);
        break;
    case BLOCK_MASS:
        if (!state->mass_completed) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少完整的质量数据",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_MATERIAL:
    case BLOCK_STEP:
    case BLOCK_STATIC:
    case BLOCK_VISCO:
    case BLOCK_SURFACE_INTERACTION:
    case BLOCK_NONE:
        break;
    case BLOCK_CONDUCTIVITY:
    case BLOCK_SPECIFIC_HEAT:
        if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 需要且只能有一行数据",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_HEAT_TRANSFER:
        if (state->block_data_count > 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*HEAT TRANSFER 最多允许一行数据");
            status = state->error->code;
        } else if (state->block_data_count == 0 &&
                   !state->spec->heat_steady_state) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*HEAT TRANSFER 瞬态热传导缺少数据行"
                          "（初始增量,总时间[,最小增量,最大增量]）");
            status = state->error->code;
        }
        break;
    case BLOCK_COUPLED_TEMPERATURE_DISPLACEMENT:
        if (state->block_data_count > 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*COUPLED TEMPERATURE-DISPLACEMENT 最多允许一行数据");
            status = state->error->code;
        } else if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*COUPLED TEMPERATURE-DISPLACEMENT 缺少数据行"
                          "（初始增量,总时间[,最小增量,最大增量]）");
            status = state->error->code;
        }
        break;
    case BLOCK_DFLUX:
    case BLOCK_CFLUX:
    case BLOCK_FILM:
    case BLOCK_RADIATE:
        if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    }
    if (status == CCX_OK && state->block == BLOCK_ELEMENT &&
        state->element_pending_count != 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "单元数据行不完整，缺少节点连接");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_EL_FILE &&
        state->block_data_count > 0 &&
        !state->spec->el_file_s && !state->spec->el_file_e &&
        !state->spec->el_file_the && !state->spec->el_file_me &&
        !state->spec->el_file_phs && !state->spec->el_file_peeq &&
        !state->spec->el_file_ener && !state->spec->el_file_sdv) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*EL FILE 的输出项必须包含 S、E、ME、THE、PHS、PEEQ、"
                      "SDV 或 ENER");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_EL_FILE &&
        state->spec->el_file_section_forces && !state->spec->el_file_s) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*EL FILE 的 SECTION FORCES 需要同时请求 S 输出");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_NODE_FILE &&
        !(state->block_data_count == 0 &&
          state->spec->has_static && state->spec->nlgeom &&
          state->spec->preload_from_static &&
          state->model->contact_pair_count > 0) &&
        !state->spec->node_file_u && !state->spec->node_file_rot &&
        !state->spec->node_file_nt && !state->spec->node_file_rf &&
        !state->spec->node_file_pu && !state->spec->node_file_v) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*NODE FILE 的输出项必须包含 U、ROT、NT、RF、PU 或 V");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_NODE_PRINT &&
        (node_print_request != NULL ? node_print_request->frequency
                                    : state->spec->node_print_frequency) !=
            0.0 &&
        !(state->block_data_count == 0 &&
          (state->spec->has_frequency || state->spec->has_buckle)) &&
        (node_print_request != NULL
             ? (!node_print_request->u && !node_print_request->rot &&
                !node_print_request->nt && !node_print_request->rf &&
                !node_print_request->v && !node_print_request->rfl)
             : (!state->spec->node_print_u &&
                !state->spec->node_print_rot &&
                !state->spec->node_print_nt &&
                !state->spec->node_print_rf &&
                !state->spec->node_print_v &&
                !state->spec->node_print_rfl))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*NODE PRINT 的输出项必须包含 U、ROT、NT、V 或 RF");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_NODE_PRINT &&
        (node_print_request != NULL ? node_print_request->totals
                                    : state->spec->node_print_totals) != 0) {
        if (!state->spec->has_static) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, line,
                          "*NODE PRINT,TOTALS 仅支持静力分析步");
            status = state->error->code;
        } else if (!(node_print_request != NULL
                         ? node_print_request->rf
                         : state->spec->node_print_rf)) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, line,
                          "*NODE PRINT,TOTALS 仅支持 RF 分量总计");
            status = state->error->code;
        }
    }
    if (status == CCX_OK && state->block == BLOCK_NODE_PRINT &&
        state->spec->has_steady_state) {
        if (state->spec->steady_node_print_count <= 0 ||
            (!state->spec->steady_node_prints[
                   state->spec->steady_node_print_count - 1].u &&
             !state->spec->steady_node_prints[
                   state->spec->steady_node_print_count - 1].rot &&
             !state->spec->steady_node_prints[
                   state->spec->steady_node_print_count - 1].rf)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*NODE PRINT 的输出项必须包含 U、ROT 或 RF");
            status = state->error->code;
        }
    }
    if (status == CCX_OK && state->block == BLOCK_CONTACT_PRINT &&
        state->spec->contact_print_frequency != 0.0 &&
        !state->spec->contact_print_cdis &&
        !state->spec->contact_print_cstr &&
        !state->spec->contact_print_cels &&
        !state->spec->contact_print_cnum &&
        !state->spec->contact_print_cf &&
        !state->spec->contact_print_cfn &&
        !state->spec->contact_print_cfs) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*CONTACT PRINT 的输出项必须包含 CDIS、CSTR、CELS、"
                      "CNUM、CF、CFN 或 CFS");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_CONTACT_FILE &&
        state->spec->contact_file_frequency != 0.0 &&
        !state->spec->contact_file_cdisp &&
        !state->spec->contact_file_cstress &&
        !state->spec->contact_file_cels) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*CONTACT FILE 的输出项必须包含 CDISP、CSTRESS 或 CELS");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_EL_PRINT &&
        state->spec->has_static && !state->spec->has_dynamic &&
        !state->spec->has_frequency && !state->spec->has_buckle &&
        !state->spec->has_modal_dynamic &&
        !state->spec->has_steady_state &&
        state->spec->el_print_totals != 0) {
        if (!state->spec->el_print_else && !state->spec->el_print_evol) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "静力 *EL PRINT,TOTALS 需要 ELSE 或 EVOL 分量");
            status = state->error->code;
        } else if (state->spec->el_print_s || state->spec->el_print_e ||
                   state->spec->el_print_me ||
                   state->spec->el_print_peeq ||
                   state->spec->el_print_cent ||
                   state->spec->el_print_coord ||
                   state->spec->el_print_ener) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, line,
                          "静力 *EL PRINT,TOTALS 仅支持 ELSE/EVOL 分量");
            status = state->error->code;
        }
    }
    if (status == CCX_OK && state->block == BLOCK_KINEMATIC) {
        const CcxSurface *surface;
        const CcxNode *ref_node;
        int has_rotation;
        int d;
        int node_pos;
        status = ccx_model_add_coupling_definition(
            state->model, state->coupling_name, state->coupling_ref_node,
            0, state->error);
        if (status != CCX_OK) {
            stamp_error_line(state);
            state->block = BLOCK_NONE;
            state->block_line = 0;
            state->block_data_count = 0;
            return status;
        }
        has_rotation = state->kinematic_dofs[3] ||
                       state->kinematic_dofs[4] ||
                       state->kinematic_dofs[5];
        if (state->coupling_orientation_index != CCX_INDEX_NONE) {
            int local_dof_mask = 0;

            if (has_rotation) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, line,
                              "方向运动耦合仅支持平动自由度 1 到 3");
                status = state->error->code;
            }
            for (d = 0; d < 3; ++d) {
                if (state->kinematic_dofs[d]) {
                    local_dof_mask |= 1 << d;
                }
            }
            if (status == CCX_OK) {
                status = ccx_model_add_kinematic_orientation_equations(
                    state->model, state->coupling_ref_node,
                    state->coupling_surface,
                    state->coupling_orientation_index, local_dof_mask,
                    state->error);
                if (status != CCX_OK) {
                    stamp_error_line(state);
                }
            }
        } else {
            surface = &state->model->surfaces[state->coupling_surface];
            ref_node = &state->model->nodes[state->coupling_ref_node];
            if (has_rotation) {
                for (node_pos = 0;
                     node_pos < (int)surface->node_count && status == CCX_OK;
                     ++node_pos) {
                    ccx_int node_index = surface->node_indices[node_pos];

                    if (node_index == state->coupling_ref_node) {
                        continue;
                    }
                    if (!kinematic_node_has_rotation(state->model,
                                                     node_index)) {
                        ccx_error_set(
                            state->error, CCX_ERR_UNSUPPORTED, line,
                            "耦合表面节点 %" PRId64
                            " 不支持转动自由度（仅支持梁或壳等 6 自由度节点）",
                            state->model->nodes[node_index].id);
                        status = state->error->code;
                    }
                }
            }
            for (node_pos = 0;
                 node_pos < (int)surface->node_count && status == CCX_OK;
                 ++node_pos) {
                ccx_int node_index = surface->node_indices[node_pos];
                const CcxNode *node;
                double r[3];
                if (node_index == state->coupling_ref_node) {
                    continue;
                }
                node = &state->model->nodes[node_index];
                for (d = 0; d < 3; ++d) {
                    r[d] = node->xyz[d] - ref_node->xyz[d];
                }
                for (d = 0; d < 3 && status == CCX_OK; ++d) {
                    CcxMpcTerm terms[5];
                    int term_count = 0;
                    if (!state->kinematic_dofs[d]) {
                        continue;
                    }
                    terms[term_count].node_index = node_index;
                    terms[term_count].dof = d + 1;
                    terms[term_count].coefficient = 1.0;
                    ++term_count;
                    terms[term_count].node_index = state->coupling_ref_node;
                    terms[term_count].dof = d + 1;
                    terms[term_count].coefficient = -1.0;
                    ++term_count;
                    if (d == 0) {
                        if (r[2] != 0.0) {
                            terms[term_count].node_index =
                                state->coupling_ref_node;
                            terms[term_count].dof = 5;
                            terms[term_count].coefficient = -r[2];
                            ++term_count;
                        }
                        if (r[1] != 0.0) {
                            terms[term_count].node_index =
                                state->coupling_ref_node;
                            terms[term_count].dof = 6;
                            terms[term_count].coefficient = r[1];
                            ++term_count;
                        }
                    } else if (d == 1) {
                        if (r[0] != 0.0) {
                            terms[term_count].node_index =
                                state->coupling_ref_node;
                            terms[term_count].dof = 6;
                            terms[term_count].coefficient = -r[0];
                            ++term_count;
                        }
                        if (r[2] != 0.0) {
                            terms[term_count].node_index =
                                state->coupling_ref_node;
                            terms[term_count].dof = 4;
                            terms[term_count].coefficient = r[2];
                            ++term_count;
                        }
                    } else {
                        if (r[1] != 0.0) {
                            terms[term_count].node_index =
                                state->coupling_ref_node;
                            terms[term_count].dof = 4;
                            terms[term_count].coefficient = -r[1];
                            ++term_count;
                        }
                        if (r[0] != 0.0) {
                            terms[term_count].node_index =
                                state->coupling_ref_node;
                            terms[term_count].dof = 5;
                            terms[term_count].coefficient = r[0];
                            ++term_count;
                        }
                    }
                    if (term_count >= 2) {
                        status = ccx_model_add_equation(
                            state->model, terms, term_count, state->error);
                        if (status != CCX_OK) {
                            stamp_error_line(state);
                        }
                    }
                }
                for (d = 3; d < 6 && status == CCX_OK; ++d) {
                    CcxMpcTerm terms[2];
                    int term_count = 0;

                    if (!state->kinematic_dofs[d]) {
                        continue;
                    }
                    terms[term_count].node_index = node_index;
                    terms[term_count].dof = d + 1;
                    terms[term_count].coefficient = 1.0;
                    ++term_count;
                    terms[term_count].node_index = state->coupling_ref_node;
                    terms[term_count].dof = d + 1;
                    terms[term_count].coefficient = -1.0;
                    ++term_count;
                    status = ccx_model_add_equation(
                        state->model, terms, term_count, state->error);
                    if (status != CCX_OK) {
                        stamp_error_line(state);
                    }
                }
            }
        }
    }
    state->block = BLOCK_NONE;
    state->block_line = 0;
    state->block_data_count = 0;
    return status;
}

/*
 * 根据当前数据块类型分派一行普通数据。
 * state：解析器状态；line：数据行文本。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int process_data_line(CcxParserState *state, char *line)
{
    char *fields[CCX_FIELD_MAX];
    int count;
    int status;
    int trailing_comma;
    size_t line_length;

    if (state->block == BLOCK_NONE || state->block == BLOCK_MATERIAL ||
        state->block == BLOCK_STEP ||
        state->block == BLOCK_SURFACE_INTERACTION ||
        state->block == BLOCK_COUPLING ||
        state->block == BLOCK_BASE_MOTION) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "关键字 %s 不接受数据行", state->last_keyword);
        return state->error->code;
    }
    line_length = strlen(line);
    trailing_comma = (line_length > 0 && line[line_length - 1] == ',');
    if (state->block == BLOCK_FREQUENCY) {
        const char *cursor = line;
        int field_index = 1;
        while (*cursor != '\0') {
            if (*cursor == ',') {
                ++field_index;
            } else if (field_index > 3 &&
                       !isspace((unsigned char)*cursor)) {
                ccx_error_set(
                    state->error, CCX_ERR_UNSUPPORTED, state->line,
                    "*FREQUENCY 数据行第四字段（显式动力选择质量缩放最小"
                    "增量）尚未实现");
                return state->error->code;
            }
            ++cursor;
        }
    }
    if (state->block == BLOCK_SHELL_SECTION && state->shell_composite) {
        status = parse_shell_composite_data(state, line);
        if (status == CCX_OK) {
            ++state->block_data_count;
        }
        return status;
    }
    if (state->block == BLOCK_MODAL_DAMPING &&
        state->spec->modal_damping_rayleigh) {
        status = parse_modal_damping_rayleigh_line(state, line);
        if (status == CCX_OK) {
            ++state->block_data_count;
        }
        return status;
    }
    if (state->block == BLOCK_BOUNDARY || state->block == BLOCK_GAP ||
        state->block == BLOCK_DYNAMIC ||
        (state->block == BLOCK_CONTROLS &&
         (state->spec->controls_line_search_defined ||
          state->spec->controls_field_defined) &&
         strchr(line, ',') != NULL)) {
        count = split_boundary_fields(line, fields, CCX_FIELD_MAX, state);
    } else {
        count = split_data_fields(line, fields, CCX_FIELD_MAX, state);
    }
    if (count < 0) {
        return state->error->code;
    }
    switch (state->block) {
    case BLOCK_NODE:
        status = parse_node_data(state, fields, count);
        break;
    case BLOCK_ELEMENT:
        status = parse_element_data(state, fields, count, trailing_comma);
        break;
    case BLOCK_NSET:
        status = parse_nset_data(state, fields, count);
        break;
    case BLOCK_ELSET:
        status = parse_elset_data(state, fields, count);
        break;
    case BLOCK_BOUNDARY:
        status = parse_boundary_data(state, fields, count);
        break;
    case BLOCK_ELASTIC:
        status = parse_elastic_data(state, fields, count);
        break;
    case BLOCK_CONDUCTIVITY:
        status = parse_conductivity_data(state, fields, count);
        break;
    case BLOCK_SPECIFIC_HEAT:
        status = parse_specific_heat_data(state, fields, count);
        break;
    case BLOCK_ORIENTATION:
        status = parse_orientation_data(state, fields, count);
        break;
    case BLOCK_DISTRIBUTION:
        status = parse_distribution_data(state, fields, count);
        break;
    case BLOCK_HEADING:
        status = parse_heading_data(state, fields, count);
        break;
    case BLOCK_PLASTIC:
        status = parse_plastic_data(state, fields, count);
        break;
    case BLOCK_RATE_DEPENDENT:
        status = parse_rate_dependent_data(state, fields, count);
        break;
    case BLOCK_CYCLIC_HARDENING:
        status = parse_cyclic_data(state, fields, count);
        break;
    case BLOCK_HYPERELASTIC:
        status = parse_hyperelastic_data(state, fields, count);
        break;
    case BLOCK_HYPERFOAM:
        status = parse_hyperfoam_data(state, fields, count);
        break;
    case BLOCK_CREEP:
        status = parse_creep_data(state, fields, count);
        break;
    case BLOCK_MOHR_COULOMB:
        status = parse_mohr_coulomb_data(state, fields, count);
        break;
    case BLOCK_MOHR_COULOMB_HARDENING:
        status = parse_mohr_hardening_data(state, fields, count);
        break;
    case BLOCK_AMPLITUDE:
        status = parse_amplitude_data(state, fields, count);
        break;
    case BLOCK_SOLID_SECTION:
        if (state->section_nodal_thickness) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SOLID SECTION,NODAL THICKNESS 不接受厚度数据行");
            status = state->error->code;
        } else if (!state->section_needs_data) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "三维实体截面不接受数据行");
            status = state->error->code;
        } else {
            status = parse_section_data(state, fields, count);
        }
        break;
    case BLOCK_FREQUENCY:
        status = parse_frequency_data(state, fields, count);
        break;
    case BLOCK_BUCKLE:
        status = parse_buckle_data(state, fields, count);
        break;
    case BLOCK_STATIC:
        status = parse_static_data(state, fields, count);
        break;
    case BLOCK_HEAT_TRANSFER:
        status = parse_heat_transfer_data(state, fields, count);
        break;
    case BLOCK_COUPLED_TEMPERATURE_DISPLACEMENT:
        status = parse_coupled_temperature_displacement_data(state, fields,
                                                            count);
        break;
    case BLOCK_VISCO:
        status = parse_visco_data(state, fields, count);
        break;
    case BLOCK_DYNAMIC:
        status = parse_dynamic_data(state, fields, count);
        break;
    case BLOCK_MODAL_DYNAMIC:
        status = parse_modal_dynamic_data(state, fields, count);
        break;
    case BLOCK_TIME_POINTS:
        status = parse_time_points_data(state, fields, count);
        break;
    case BLOCK_STEADY_STATE:
        status = parse_steady_state_data(state, fields, count);
        break;
    case BLOCK_MODAL_DAMPING:
        status = parse_modal_damping_data(state, fields, count);
        break;
    case BLOCK_CLOAD:
        status = parse_cload_data(state, fields, count);
        break;
    case BLOCK_EL_PRINT:
        status = parse_el_print_data(state, fields, count);
        break;
    case BLOCK_NODE_PRINT:
        status = parse_node_print_data(state, fields, count);
        break;
    case BLOCK_NODE_FILE:
        status = parse_node_file_data(state, fields, count);
        break;
    case BLOCK_EL_FILE:
        status = parse_el_file_data(state, fields, count);
        break;
    case BLOCK_CONTACT_PRINT:
        status = parse_contact_print_data(state, fields, count);
        break;
    case BLOCK_CONTACT_FILE:
        status = parse_contact_file_data(state, fields, count);
        break;
    case BLOCK_SECTION_PRINT:
        status = parse_section_print_data(state, fields, count);
        break;
    case BLOCK_DLOAD:
        status = parse_dload_data(state, fields, count);
        break;
    case BLOCK_DSLOAD:
        status = parse_dsload_data(state, fields, count);
        break;
    case BLOCK_DFLUX:
        status = parse_dflux_data(state, fields, count);
        break;
    case BLOCK_CFLUX:
        status = parse_cflux_data(state, fields, count);
        break;
    case BLOCK_FILM:
        status = parse_film_data(state, fields, count);
        break;
    case BLOCK_RADIATE:
        status = parse_radiate_data(state, fields, count);
        break;
    case BLOCK_TEMPERATURE:
        status = parse_temperature_data(state, fields, count);
        break;
    case BLOCK_INITIAL_CONDITIONS:
        status = parse_initial_condition_data(state, fields, count);
        break;
    case BLOCK_INITIAL_STRAIN_INCREASE:
        status = parse_initial_strain_increase_data(state, fields, count);
        break;
    case BLOCK_EXPANSION:
        status = parse_expansion_data(state, fields, count);
        break;
    case BLOCK_DENSITY:
        status = parse_density_data(state, fields, count);
        break;
    case BLOCK_BEAM_SECTION:
        status = parse_beam_section_data(state, fields, count);
        break;
    case BLOCK_SHELL_SECTION:
        status = parse_shell_section_data(state, fields, count);
        break;
    case BLOCK_MEMBRANE_SECTION:
        status = parse_membrane_section_data(state, fields, count);
        break;
    case BLOCK_PRE_TENSION_SECTION:
        status = parse_pretension_section_data(state, fields, count);
        break;
    case BLOCK_TRANSFORM:
        status = parse_transform_data(state, fields, count);
        break;
    case BLOCK_CONTROLS:
        status = parse_controls_data(state, fields, count);
        break;
    case BLOCK_NODAL_THICKNESS:
        status = parse_nodal_thickness_data(state, fields, count);
        break;
    case BLOCK_EQUATION:
        status = parse_equation_data(state, fields, count);
        break;
    case BLOCK_MPC:
        status = parse_mpc_data(state, fields, count);
        break;
    case BLOCK_SURFACE:
        status = parse_surface_data(state, fields, count);
        break;
    case BLOCK_SURFACE_BEHAVIOR:
        status = parse_surface_behavior_data(state, fields, count);
        break;
    case BLOCK_FRICTION:
        status = parse_friction_data(state, fields, count);
        break;
    case BLOCK_CONTACT_DAMPING:
        status = parse_contact_damping_data(state, fields, count);
        break;
    case BLOCK_MODEL_CHANGE:
        status = parse_model_change_data(state, fields, count);
        break;
    case BLOCK_CONTACT_PAIR:
        status = parse_contact_pair_data(state, fields, count);
        break;
    case BLOCK_TIE:
        status = parse_tie_data(state, fields, count);
        break;
    case BLOCK_KINEMATIC:
        status = parse_kinematic_data(state, fields, count);
        break;
    case BLOCK_DISTRIBUTING:
        status = parse_distributing_data(state, fields, count);
        break;
    case BLOCK_DISTRIBUTING_COUPLING:
        status = parse_distributing_coupling_data(state, fields, count);
        break;
    case BLOCK_SPRING:
        status = parse_spring_data(state, fields, count);
        break;
    case BLOCK_DASHPOT:
        status = parse_dashpot_data(state, fields, count);
        break;
    case BLOCK_MASS:
        status = parse_mass_data(state, fields, count);
        break;
    case BLOCK_GAP:
        status = parse_gap_data(state, fields, count);
        break;
    case BLOCK_GAP_CONDUCTANCE:
        status = parse_gap_conductance_data(state, fields, count);
        break;
    default:
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "内部数据块状态无效");
        status = state->error->code;
        break;
    }
    if (status == CCX_OK && state->block != BLOCK_ELEMENT) {
        ++state->block_data_count;
    }
    return status;
}

/*
 * 解析并分派一个关键字行，先结束前一个数据块再校验新关键字。
 * state：解析器状态；line：已去首尾空白的可修改关键字行。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int process_keyword_line(CcxParserState *state, char *line)
{
    CcxKeyword keyword;
    int status;

    status = parse_keyword_line(line, &keyword, state);
    if (status != CCX_OK) {
        return status;
    }
    if (state->spec->step_closed &&
        !ccx_names_equal(keyword.keyword, "*STEP")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "分析步结束后出现未支持的关键字：%s", keyword.keyword);
        return state->error->code;
    }
    status = finish_block(state);
    if (status != CCX_OK) {
        return status;
    }
    if (state->contact_change_kind != 0 &&
        state->contact_change_stage == 0) {
        const char *expected =
            (state->contact_change_kind == CCX_CONTACT_CHANGE_BEHAVIOR)
                ? "*SURFACE BEHAVIOR"
                : "*FRICTION";

        if (!ccx_names_equal(keyword.keyword, expected)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CHANGE 接触变更之后必须紧跟 %s", expected);
            return state->error->code;
        }
    }
    if (state->coupling_pending &&
        !ccx_names_equal(keyword.keyword, "*KINEMATIC") &&
        !ccx_names_equal(keyword.keyword, "*DISTRIBUTING")) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 之后必须紧跟 *KINEMATIC 或 *DISTRIBUTING");
        return state->error->code;
    }
    if (!ccx_names_equal(keyword.keyword, "*MATERIAL") &&
        !ccx_names_equal(keyword.keyword, "*ELASTIC") &&
        !ccx_names_equal(keyword.keyword, "*CONDUCTIVITY") &&
        !ccx_names_equal(keyword.keyword, "*SPECIFIC HEAT") &&
        !ccx_names_equal(keyword.keyword, "*SPECIFICHEAT") &&
        !ccx_names_equal(keyword.keyword, "*DENSITY") &&
        !ccx_names_equal(keyword.keyword, "*EXPANSION") &&
        !ccx_names_equal(keyword.keyword, "*PLASTIC") &&
        !ccx_names_equal(keyword.keyword, "*RATE DEPENDENT") &&
        !ccx_names_equal(keyword.keyword, "*RATEDEPENDENT") &&
        !ccx_names_equal(keyword.keyword, "*CYCLIC HARDENING") &&
        !ccx_names_equal(keyword.keyword, "*HYPERELASTIC") &&
        !ccx_names_equal(keyword.keyword, "*HYPERFOAM") &&
        !ccx_names_equal(keyword.keyword, "*CREEP") &&
        !ccx_names_equal(keyword.keyword, "*MOHR COULOMB") &&
        !ccx_names_equal(keyword.keyword, "*MOHR COULOMB HARDENING")) {
        state->active_material = CCX_INDEX_NONE;
    }
    if (!ccx_names_equal(keyword.keyword, "*AMPLITUDE")) {
        state->active_amplitude = CCX_INDEX_NONE;
    }
    if (!ccx_names_equal(keyword.keyword, "*TIME POINTS")) {
        state->active_time_point_set = CCX_INDEX_NONE;
        state->time_point_generate = 0;
    }
    if (!ccx_names_equal(keyword.keyword, "*SURFACE INTERACTION") &&
        !ccx_names_equal(keyword.keyword, "*SURFACE BEHAVIOR") &&
        !ccx_names_equal(keyword.keyword, "*FRICTION") &&
        !ccx_names_equal(keyword.keyword, "*CONTACT DAMPING") &&
        !ccx_names_equal(keyword.keyword, "*CONTACTDAMPING") &&
        !ccx_names_equal(keyword.keyword, "*GAP CONDUCTANCE") &&
        !ccx_names_equal(keyword.keyword, "*GAPCONDUCTANCE")) {
        state->active_interaction = CCX_INDEX_NONE;
    }
    if (ccx_names_equal(keyword.keyword, "*NODE")) {
        status = handle_node(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*HEADING")) {
        status = handle_heading(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*ELEMENT")) {
        status = handle_element(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*NSET")) {
        status = handle_nset(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*ELSET")) {
        status = handle_elset(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*BOUNDARY")) {
        status = handle_boundary(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*MATERIAL")) {
        status = handle_material(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*ELASTIC")) {
        status = handle_elastic(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CONDUCTIVITY")) {
        status = handle_conductivity(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*ORIENTATION")) {
        status = handle_orientation(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DISTRIBUTION")) {
        status = handle_distribution(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*PLASTIC")) {
        status = handle_plastic(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*RATE DEPENDENT") ||
               ccx_names_equal(keyword.keyword, "*RATEDEPENDENT")) {
        status = handle_rate_dependent(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CYCLIC HARDENING")) {
        status = handle_cyclic_hardening(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*HYPERELASTIC")) {
        status = handle_hyperelastic(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*HYPERFOAM")) {
        status = handle_hyperfoam(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CREEP")) {
        status = handle_creep(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*MOHR COULOMB")) {
        status = handle_mohr_coulomb(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword,
                               "*MOHR COULOMB HARDENING")) {
        status = handle_mohr_coulomb_hardening(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*AMPLITUDE")) {
        status = handle_amplitude(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DENSITY")) {
        status = handle_density(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*EXPANSION")) {
        status = handle_expansion(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*PHYSICAL CONSTANTS") ||
               ccx_names_equal(keyword.keyword, "*PHYSICALCONSTANTS")) {
        status = handle_physical_constants(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*INITIAL CONDITIONS")) {
        status = handle_initial_conditions(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*INITIAL STRAIN INCREASE") ||
               ccx_names_equal(keyword.keyword,
                               "*INITIALSTRAININCREASE")) {
        status = handle_initial_strain_increase(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword,
                               "*CHANGE SOLID SECTION")) {
        status = handle_change_solid_section(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword,
                               "*CHANGE SURFACE BEHAVIOR") ||
               ccx_names_equal(keyword.keyword,
                               "*CHANGESURFACEBEHAVIOR")) {
        status = handle_change_surface_behavior(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CHANGE FRICTION") ||
               ccx_names_equal(keyword.keyword, "*CHANGEFRICTION")) {
        status = handle_change_friction(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CHANGE CONTACT TYPE") ||
               ccx_names_equal(keyword.keyword,
                               "*CHANGECONTACTTYPE")) {
        status = handle_change_contact_type(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SOLID SECTION")) {
        status = handle_solid_section(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*STEP")) {
        status = handle_step(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*STATIC")) {
        status = handle_static(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*HEAT TRANSFER") ||
               ccx_names_equal(keyword.keyword, "*HEATTRANSFER")) {
        status = handle_heat_transfer(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*VISCO")) {
        status = handle_visco(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DYNAMIC")) {
        status = handle_dynamic(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*MODAL DYNAMIC")) {
        status = handle_modal_dynamic(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*STEADY STATE DYNAMICS")) {
        status = handle_steady_state(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*MODAL DAMPING")) {
        status = handle_modal_damping(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*TIME POINTS")) {
        status = handle_time_points(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*BASE MOTION") ||
               ccx_names_equal(keyword.keyword, "*BASEMOTION")) {
        status = handle_base_motion(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DAMPING")) {
        status = handle_damping(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*FREQUENCY")) {
        status = handle_frequency(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*BUCKLE")) {
        status = handle_buckle(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CLOAD")) {
        status = handle_cload(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DLOAD")) {
        status = handle_dload(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DSLOAD")) {
        status = handle_dsload(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DFLUX")) {
        status = handle_dflux(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CFLUX")) {
        status = handle_cflux(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*FILM")) {
        status = handle_film(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*RADIATE")) {
        status = handle_radiate(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SPECIFIC HEAT") ||
               ccx_names_equal(keyword.keyword, "*SPECIFICHEAT")) {
        status = handle_specific_heat(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword,
                               "*COUPLED TEMPERATURE-DISPLACEMENT")) {
        status = handle_coupled_temperature_displacement(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*THERMAL NETWORK") ||
               ccx_names_equal(keyword.keyword, "*GAP HEAT GENERATION") ||
               ccx_names_equal(keyword.keyword, "*GAPHEATGENERATION")) {
        status = handle_unsupported_thermal_keyword(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*TEMPERATURE")) {
        status = handle_temperature(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*EL PRINT")) {
        status = handle_el_print(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*NODE PRINT")) {
        status = handle_node_print(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*NODE FILE")) {
        status = handle_node_file(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*EL FILE")) {
        status = handle_el_file(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CONTACT FILE")) {
        status = handle_contact_file(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CONTACT PRINT")) {
        status = handle_contact_print(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SECTION PRINT") ||
               ccx_names_equal(keyword.keyword, "*SECTIONPRINT")) {
        status = handle_section_print(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*BEAM SECTION")) {
        status = handle_beam_section(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SHELL SECTION")) {
        status = handle_shell_section(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*MEMBRANE SECTION")) {
        status = handle_membrane_section(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CONTROLS")) {
        status = handle_controls(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*NODAL THICKNESS")) {
        status = handle_nodal_thickness(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*EQUATION")) {
        status = handle_equation(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*MPC")) {
        status = handle_mpc(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*RIGID BODY")) {
        status = handle_rigid_body(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SURFACE")) {
        status = handle_surface(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*PRE-TENSION SECTION")) {
        status = handle_pretension_section(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*TRANSFORM")) {
        status = handle_transform(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*PRE-TENSION")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "未支持的关键字：*PRE-TENSION（预紧截面请使用 "
                      "*PRE-TENSION SECTION）");
        status = state->error->code;
    } else if (ccx_names_equal(keyword.keyword, "*SURFACE INTERACTION")) {
        status = handle_surface_interaction(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SURFACE BEHAVIOR")) {
        status = handle_surface_behavior(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*GAP CONDUCTANCE") ||
               ccx_names_equal(keyword.keyword, "*GAPCONDUCTANCE")) {
        status = handle_gap_conductance(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*FRICTION")) {
        status = handle_friction(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CONTACT DAMPING") ||
               ccx_names_equal(keyword.keyword, "*CONTACTDAMPING")) {
        status = handle_contact_damping(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*MODEL CHANGE")) {
        status = handle_model_change(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CONTACT PAIR")) {
        status = handle_contact_pair(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*TIE")) {
        status = handle_tie(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CLEARANCE")) {
        status = handle_clearance(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*COUPLING")) {
        status = handle_coupling(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*KINEMATIC")) {
        status = handle_kinematic(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DISTRIBUTING COUPLING")) {
        status = handle_distributing_coupling(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DISTRIBUTING")) {
        status = handle_distributing(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SPRING")) {
        status = handle_spring(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DASHPOT")) {
        status = handle_dashpot(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*MASS")) {
        status = handle_mass(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*GAP")) {
        status = handle_gap(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*END STEP")) {
        status = handle_end_step(state, &keyword);
    } else {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "未支持的关键字：%s", keyword.keyword);
        status = state->error->code;
    }
    if (status == CCX_OK) {
        snprintf(state->last_keyword, sizeof(state->last_keyword), "%s",
                 keyword.keyword);
    }
    return status;
}

/*
 * 校验稳态频响 *NODE FILE 与 *EL FILE 的集合过滤引用在解析结束时仍然有效：
 * 非空名称必须指向已定义且非空的节点集合或单元集合。
 * state：解析器状态。
 * 返回值：有效返回 CCX_OK，否则返回相应错误码。
 */
static int validate_steady_file_filters(CcxParserState *state)
{
    ccx_int set_index;

    if (state->spec->node_file_nset[0] != '\0') {
        set_index = ccx_model_find_node_set(state->model,
                                            state->spec->node_file_nset);
        if (set_index == CCX_INDEX_NONE ||
            state->model->node_sets[set_index].count <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODE FILE 的节点集合不存在或为空：%s",
                          state->spec->node_file_nset);
            return state->error->code;
        }
    }
    if (state->spec->el_file_elset[0] != '\0') {
        set_index = ccx_model_find_element_set(state->model,
                                               state->spec->el_file_elset);
        if (set_index == CCX_INDEX_NONE ||
            state->model->element_sets[set_index].count <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EL FILE 的单元集合不存在或为空：%s",
                          state->spec->el_file_elset);
            return state->error->code;
        }
    }
    if (state->spec->el_file_nset[0] != '\0') {
        set_index = ccx_model_find_node_set(state->model,
                                            state->spec->el_file_nset);
        if (set_index == CCX_INDEX_NONE ||
            state->model->node_sets[set_index].count <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*EL FILE 的节点集合不存在或为空：%s",
                          state->spec->el_file_nset);
            return state->error->code;
        }
    }
    if (state->spec->node_file_frequency < 0 ||
        state->spec->el_file_frequency < 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "文件输出 FREQUENCY 不能为负数");
        return state->error->code;
    }
    return CCX_OK;
}

/*
 * 校验多步 NLGEOM 静力序列各步的分布载荷快照：仅允许三维实体面压力
 * P1..P6（可有已定义振幅、无节点驱动压力），其他分布载荷类型或无效
 * 振幅索引明确报错。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：支持返回 CCX_OK，否则返回 CCX_ERR_UNSUPPORTED。
 */
static int validate_nlgeom_sequence_dloads(const CcxModel *model,
                                           const CcxAnalysisSpec *spec,
                                           CcxError *error)
{
    const CcxDistributedLoad *arrays[5];
    ccx_int counts[5];
    int array_count = 0;
    int a;
    ccx_int i;

    arrays[array_count] = model->dloads;
    counts[array_count] = model->dload_count;
    ++array_count;
    arrays[array_count] = spec->preload_dloads;
    counts[array_count] = spec->preload_dload_count;
    ++array_count;
    arrays[array_count] = spec->second_dloads;
    counts[array_count] = spec->second_dload_count;
    ++array_count;
    arrays[array_count] = spec->nlgeom_extra_steps[0].dloads;
    counts[array_count] =
        spec->nlgeom_extra_steps[0].dload_count;
    ++array_count;
    arrays[array_count] = spec->nlgeom_extra_steps[1].dloads;
    counts[array_count] =
        spec->nlgeom_extra_steps[1].dload_count;
    ++array_count;
    for (a = 0; a < array_count; ++a) {
        for (i = 0; i < counts[a]; ++i) {
            const CcxDistributedLoad *load = &arrays[a][i];
            const CcxElementTypeInfo *info;

            if (load->kind != CCX_DLOAD_PRESSURE ||
                load->pressure_node_index >= 0 ||
                load->element_index < 0 ||
                load->element_index >= model->element_count ||
                (load->load_case != 0 && load->load_case != 1) ||
                load->amplitude_index < -1 ||
                load->amplitude_index >= model->amplitude_count) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "多步几何非线性静力 *DLOAD 仅支持三维实体"
                              "面压力 P1 到 P6（无载荷工况），振幅索引需有效");
                return error->code;
            }
            info = ccx_element_type_info(
                model->elements[load->element_index].type);
            if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
                info->dimension != 3 ||
                info->type == CCX_ELEMENT_C3D8I) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "多步几何非线性静力 *DLOAD 目标必须为三维"
                              "线弹性实体单元");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 校验接触行为/摩擦跨步变更的最终结构：变更必须全部完成并属于两步至五步
 * 几何非线性静力序列，目标相互作用存在且被接触对引用，且不得与元素模型
 * 变更、实体截面变更或初始应变增量组合。
 * state：解析器状态。
 * 返回值：合法返回 CCX_OK，否则返回相应错误码。
 */
static int validate_contact_behavior_changes(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;
    ccx_int i;
    int multi_step_nlgeom =
        (spec->static_two_step_nlgeom || spec->static_three_step_nlgeom ||
         spec->static_four_step_nlgeom || spec->static_five_step_nlgeom)
            ? 1
            : 0;

    if (state->contact_change_kind != 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE 接触变更之后缺少 %s",
                      (state->contact_change_kind ==
                       CCX_CONTACT_CHANGE_BEHAVIOR)
                          ? "*SURFACE BEHAVIOR"
                          : "*FRICTION");
        return state->error->code;
    }
    if (spec->contact_behavior_change_count <= 0) {
        return CCX_OK;
    }
    if (!multi_step_nlgeom || !spec->has_static || !spec->nlgeom ||
        !spec->preload_nlgeom || !spec->preload_from_static ||
        spec->step_count < 2 || spec->step_count > 5) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CHANGE SURFACE BEHAVIOR/*CHANGE FRICTION 仅支持"
                      "两步至五步几何非线性静力分析序列");
        return state->error->code;
    }
    if (model->contact_pair_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "接触行为/摩擦变更需要定义 *CONTACT PAIR");
        return state->error->code;
    }
    if (spec->preload_element_change_count > 0 ||
        spec->second_element_change_count > 0 ||
        spec->element_change_count > 0 ||
        spec->nlgeom_extra_steps[0].element_change_count > 0 ||
        spec->nlgeom_extra_steps[1].element_change_count > 0 ||
        spec->solid_section_change_count > 0 ||
        spec->initial_strain_increase_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "接触行为/摩擦变更暂不支持与元素或截面模型变更组合");
        return state->error->code;
    }
    for (i = 0; i < spec->contact_behavior_change_count; ++i) {
        const CcxContactBehaviorChange *change =
            &spec->contact_behavior_changes[i];

        if (change->step_number < 1 ||
            change->step_number > spec->step_count) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "接触变更记录的分析步号无效");
            return state->error->code;
        }
        if (change->interaction_index < 0 ||
            change->interaction_index >= model->interaction_count) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "接触变更引用了不存在的相互作用");
            return state->error->code;
        }
        {
            const char *name =
                model->interactions[change->interaction_index].name;
            ccx_int pair_index;
            int used = 0;

            for (pair_index = 0; pair_index < model->contact_pair_count;
                 ++pair_index) {
                if (ccx_names_equal(
                        model->contact_pairs[pair_index].interaction,
                        name)) {
                    used = 1;
                    break;
                }
            }
            if (!used) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "接触变更引用的相互作用未被接触对引用：%s",
                              name);
                return state->error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 校验接触对模型变更在两步至五步几何非线性静力序列中的最终结构：
 * 各步快照中的接触对变更必须属于同一序列、接触对索引有效且同一步同一
 * 接触对不重复；不得与元素模型变更、接触行为/摩擦变更或截面/初始应变
 * 变更混用。频率/扰动频率分析步的既有接触对变更语义保持不变。
 * state：解析器状态。
 * 返回值：合法返回 CCX_OK，否则返回相应错误码。
 */
static int validate_contact_pair_changes(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;
    const CcxContactPairChange *arrays[5];
    ccx_int counts[5];
    ccx_int snapshot_changes = 0;
    int array_count = 0;
    int multi_step_nlgeom;
    int a;

    arrays[array_count] = spec->preload_contact_pair_changes;
    counts[array_count] = spec->preload_contact_pair_change_count;
    snapshot_changes += counts[array_count];
    ++array_count;
    arrays[array_count] = spec->second_contact_pair_changes;
    counts[array_count] = spec->second_contact_pair_change_count;
    snapshot_changes += counts[array_count];
    ++array_count;
    arrays[array_count] = spec->nlgeom_extra_steps[0].contact_pair_changes;
    counts[array_count] =
        spec->nlgeom_extra_steps[0].contact_pair_change_count;
    snapshot_changes += counts[array_count];
    ++array_count;
    arrays[array_count] = spec->nlgeom_extra_steps[1].contact_pair_changes;
    counts[array_count] =
        spec->nlgeom_extra_steps[1].contact_pair_change_count;
    snapshot_changes += counts[array_count];
    ++array_count;
    arrays[array_count] = spec->contact_pair_changes;
    counts[array_count] = spec->contact_pair_change_count;
    ++array_count;
    if (snapshot_changes + spec->contact_pair_change_count <= 0) {
        return CCX_OK;
    }
    if (spec->has_frequency && snapshot_changes == 0) {
        return CCX_OK;
    }
    multi_step_nlgeom =
        (spec->static_two_step_nlgeom || spec->static_three_step_nlgeom ||
         spec->static_four_step_nlgeom || spec->static_five_step_nlgeom)
            ? 1
            : 0;
    if (!multi_step_nlgeom || !spec->has_static || !spec->nlgeom ||
        !spec->preload_nlgeom || !spec->preload_from_static ||
        spec->step_count < 2 || spec->step_count > 5) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "MODEL CHANGE,TYPE=CONTACT PAIR 仅支持两步至五步"
                      "几何非线性静力分析序列");
        return state->error->code;
    }
    if (model->contact_pair_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "接触对模型变更需要定义 *CONTACT PAIR");
        return state->error->code;
    }
    if (spec->preload_element_change_count > 0 ||
        spec->second_element_change_count > 0 ||
        spec->element_change_count > 0 ||
        spec->nlgeom_extra_steps[0].element_change_count > 0 ||
        spec->nlgeom_extra_steps[1].element_change_count > 0 ||
        spec->solid_section_change_count > 0 ||
        spec->initial_strain_increase_count > 0 ||
        spec->contact_behavior_change_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "接触对模型变更不能与元素、截面、初始应变或接触行为/"
                      "摩擦模型变更混用");
        return state->error->code;
    }
    for (a = 0; a < array_count; ++a) {
        ccx_int i;
        ccx_int j;

        if (counts[a] <= 0) {
            continue;
        }
        if (arrays[a] == NULL) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "接触对模型变更记录数组为空");
            return state->error->code;
        }
        for (i = 0; i < counts[a]; ++i) {
            if (arrays[a][i].pair_index < 0 ||
                arrays[a][i].pair_index >= model->contact_pair_count) {
                ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                              "接触对模型变更引用了不存在的接触对索引");
                return state->error->code;
            }
            for (j = i + 1; j < counts[a]; ++j) {
                if (arrays[a][j].pair_index ==
                    arrays[a][i].pair_index) {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "同一分析步对同一接触对重复或冲突指定 "
                                  "*MODEL CHANGE");
                    return state->error->code;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 判断文件输出请求是否至少包含一个分量或显式空块标记。
 * spec：分析请求。返回值：存在文件请求返回 1，否则返回 0。
 */
static int hybrid_has_file_request(const CcxAnalysisSpec *spec)
{
    return (spec->node_file_u || spec->node_file_rot ||
            spec->node_file_nt || spec->node_file_rf ||
            spec->node_file_pu || spec->node_file_v ||
            spec->el_file_s || spec->el_file_section_forces ||
            spec->el_file_e || spec->el_file_the ||
            spec->el_file_me || spec->el_file_phs ||
            spec->el_file_peeq || spec->el_file_sdv ||
            spec->el_file_noe || spec->el_file_ener ||
            spec->contact_file_cdisp || spec->contact_file_cstress ||
            spec->contact_file_cels) ? 1 : 0;
}

/*
 * 判断 DAT 打印请求是否至少包含一个分量。
 * spec：分析请求。返回值：存在打印请求返回 1，否则返回 0。
 */
static int hybrid_has_print_request(const CcxAnalysisSpec *spec)
{
    return (spec->node_print_u || spec->node_print_rot ||
            spec->node_print_nt || spec->node_print_rf ||
            spec->node_print_v || spec->node_print_request_count > 0 ||
            spec->el_print_s || spec->el_print_e ||
            spec->el_print_me || spec->el_print_peeq ||
            spec->el_print_cent || spec->el_print_coord ||
            spec->el_print_ener || spec->el_print_else ||
            spec->el_print_elke || spec->el_print_evol ||
            spec->contact_print_cdis || spec->contact_print_cstr ||
            spec->contact_print_cels || spec->contact_print_cnum ||
            spec->contact_print_cf || spec->contact_print_cfn ||
            spec->contact_print_cfs) ? 1 : 0;
}

/*
 * 从静力预载快照复制第一分析步文件输出请求到第二分析步副本。
 * target：当前分析请求；source：预载打印快照。
 */
static void hybrid_inherit_file_requests(CcxAnalysisSpec *target,
                                         const CcxPreloadPrintSpec *source)
{
    target->node_file_u = source->node_file_u;
    target->node_file_rot = source->node_file_rot;
    target->node_file_nt = source->node_file_nt;
    target->node_file_rf = source->node_file_rf;
    target->node_file_pu = source->node_file_pu;
    target->node_file_v = source->node_file_v;
    target->node_file_frequency = source->node_file_frequency;
    target->node_file_explicit = source->node_file_explicit;
    memcpy(target->node_file_nset, source->node_file_nset,
           sizeof(target->node_file_nset));
    target->el_file_s = source->el_file_s;
    target->el_file_section_forces = source->el_file_section_forces;
    target->el_file_e = source->el_file_e;
    target->el_file_the = source->el_file_the;
    target->el_file_me = source->el_file_me;
    target->el_file_phs = source->el_file_phs;
    target->el_file_peeq = source->el_file_peeq;
    target->el_file_sdv = source->el_file_sdv;
    target->el_file_noe = source->el_file_noe;
    target->el_file_ener = source->el_file_ener;
    target->el_file_frequency = source->el_file_frequency;
    memcpy(target->el_file_elset, source->el_file_elset,
           sizeof(target->el_file_elset));
    memcpy(target->el_file_nset, source->el_file_nset,
           sizeof(target->el_file_nset));
    target->contact_file_cdisp = source->contact_file_cdisp;
    target->contact_file_cstress = source->contact_file_cstress;
    target->contact_file_cels = source->contact_file_cels;
    target->contact_file_frequency = source->contact_file_frequency;
    memcpy(target->contact_file_nset, source->contact_file_nset,
           sizeof(target->contact_file_nset));
}

/*
 * 校验并准备 *STEP,NLGEOM 静力预载后接 *DYNAMIC,EXPLICIT 的两步显式
 * 混合序列：要求两步、第一静态步 NLGEOM 并含接触对，恢复第二显式步继承
 * 第一静力步文件输出请求，按旧程序单一输出频率语义合并显式步显式给出的
 * 打印频率；同时校验 *CHANGE CONTACT TYPE 记录只能位于当前显式动力步。
 * state：解析器状态。
 * 返回值：合法返回 CCX_OK，否则返回明确错误码。
 */
static int validate_static_explicit_sequence(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    ccx_int i;
    int has_print;
    int global_frequency = 0;

    if (spec->contact_type_change_count > 0) {
        if (!spec->has_step || !spec->has_dynamic || !spec->step_closed ||
            !spec->dynamic_explicit) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*CHANGE CONTACT TYPE 仅支持显式动力分析步");
            return state->error->code;
        }
        for (i = 0; i < spec->contact_type_change_count; ++i) {
            const CcxContactTypeChange *change =
                &spec->contact_type_changes[i];

            if (change->step_number != spec->step_count ||
                (change->target_type != 1 && change->target_type != 3)) {
                ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                              "*CHANGE CONTACT TYPE 记录的分析步或目标类型"
                              "无效");
                return state->error->code;
            }
        }
    }
    if (!(spec->has_preload && spec->preload_from_static &&
          spec->has_dynamic && spec->dynamic_explicit)) {
        return CCX_OK;
    }
    if (spec->step_count != 2 || !spec->preload_nlgeom ||
        spec->static_two_step || spec->static_two_step_nlgeom ||
        spec->static_three_step_nlgeom || spec->static_four_step_nlgeom ||
        spec->static_five_step_nlgeom) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "静力到显式动力两步混合序列要求第一分析步为 NLGEOM "
                      "静力步且总步数为两步");
        return state->error->code;
    }
    if (state->model->contact_pair_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "静力到显式动力两步混合序列需要定义 *CONTACT PAIR");
        return state->error->code;
    }
    if (!spec->nlgeom || !spec->step_nlgeom_requested) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "静力到显式动力两步混合序列的第二显式步必须启用 "
                      "NLGEOM");
        return state->error->code;
    }
    spec->static_explicit_two_step = 1;
    if (!hybrid_has_file_request(spec)) {
        hybrid_inherit_file_requests(spec, &spec->preload_print);
    }
    has_print = hybrid_has_print_request(spec);
    if (has_print) {
        if (spec->node_print_request_count > 0) {
            ccx_int k;

            for (k = 0; k < spec->node_print_request_count; ++k) {
                int f = (int)spec->node_print_requests[k].frequency;

                if (f > global_frequency) {
                    global_frequency = f;
                }
            }
        }
        if (spec->node_print_u || spec->node_print_rot ||
            spec->node_print_nt || spec->node_print_rf ||
            spec->node_print_v) {
            int f = (int)spec->node_print_frequency;

            if (f > global_frequency) {
                global_frequency = f;
            }
        }
        if (spec->el_print_s || spec->el_print_e || spec->el_print_me ||
            spec->el_print_peeq || spec->el_print_cent ||
            spec->el_print_coord || spec->el_print_ener ||
            spec->el_print_else || spec->el_print_elke ||
            spec->el_print_evol) {
            int f = (int)spec->el_print_frequency;

            if (f > global_frequency) {
                global_frequency = f;
            }
        }
        if (spec->contact_print_cdis || spec->contact_print_cstr ||
            spec->contact_print_cels || spec->contact_print_cnum ||
            spec->contact_print_cf || spec->contact_print_cfn ||
            spec->contact_print_cfs) {
            int f = (int)spec->contact_print_frequency;

            if (f > global_frequency) {
                global_frequency = f;
            }
        }
        if (global_frequency > 0) {
            spec->node_file_frequency = global_frequency;
            spec->el_file_frequency = global_frequency;
            spec->contact_file_frequency = global_frequency;
            spec->node_print_frequency = global_frequency;
            spec->el_print_frequency = global_frequency;
            spec->contact_print_frequency = global_frequency;
        }
    }
    return CCX_OK;
}

/*
 * 在输入结束时检查模型语义和当前实现必需的分析步结构。
 * state：解析器状态。
 * 返回值：完整有效返回 CCX_OK，否则返回相应错误码。
 */
static int validate_final_state(CcxParserState *state)
{
    size_t i;
    int has_mohr = 0;

    if (validate_static_explicit_sequence(state) != CCX_OK) {
        return state->error->code;
    }
    if (validate_contact_behavior_changes(state) != CCX_OK) {
        return state->error->code;
    }
    if (validate_contact_pair_changes(state) != CCX_OK) {
        return state->error->code;
    }
    if (ccx_model_expand_incompatible_nodes(state->model,
                                            state->error) != CCX_OK) {
        return state->error->code;
    }
    if (ccx_model_has_transforms(state->model)) {
        if (state->spec->nlgeom || state->spec->preload_nlgeom ||
            state->spec->has_visco) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TRANSFORM 暂不支持几何非线性、*VISCO 或非线性静力");
            return state->error->code;
        }
        if (state->spec->has_dynamic || state->spec->has_modal_dynamic ||
            state->spec->has_steady_state) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TRANSFORM 暂不支持动力、模态动力或稳态频响分析");
            return state->error->code;
        }
        if (ccx_model_has_material_nonlinearity(state->model)) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TRANSFORM 暂不支持材料非线性模型");
            return state->error->code;
        }
        if (state->model->contact_pair_count > 0 ||
            state->model->tie_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TRANSFORM 暂不支持与接触或绑定组合");
            return state->error->code;
        }
        if (state->model->pretension.defined) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TRANSFORM 暂不支持与 *PRE-TENSION SECTION 组合");
            return state->error->code;
        }
        if (state->model->rigid_body_count > 0 ||
            state->model->distributing_coupling_count > 0 ||
            state->model->coupling_definition_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TRANSFORM 暂不支持与 *RIGID BODY、*COUPLING、"
                          "*DISTRIBUTING 或 *DISTRIBUTING COUPLING 组合");
            return state->error->code;
        }
        if (ccx_model_has_c3d8i(state->model)) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TRANSFORM 暂不支持 C3D8I 不协调模式单元");
            return state->error->code;
        }
        if (ccx_model_has_nonlinear_spring(state->model)) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TRANSFORM 暂不支持非线性弹簧 (*SPRING,NONLINEAR)");
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->model->dload_count; ++i) {
        const CcxDistributedLoad *load = &state->model->dloads[i];
        double prescribed = 0.0;
        ccx_int amplitude = -1;

        if (load->pressure_node_index < 0) {
            continue;
        }
        if (load->pressure_node_index >= state->model->node_count ||
            !ccx_model_constraint_value(state->model,
                                        load->pressure_node_index, 2,
                                        &prescribed, &amplitude)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD P?NP 引用的节点 %" PRId64
                          " 缺少第 2 自由度 *BOUNDARY 约束",
                          (load->pressure_node_index >= 0 &&
                           load->pressure_node_index <
                               state->model->node_count)
                              ? state->model->nodes[
                                    load->pressure_node_index].id
                              : (ccx_int)-1);
            return state->error->code;
        }
        (void)prescribed;
        (void)amplitude;
    }
    if (!state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "输入缺少 *STEP");
        return state->error->code;
    }
    if (state->spec->preload_element_change_count > 0 ||
        state->spec->second_element_change_count > 0 ||
        state->spec->element_change_count > 0 ||
        state->spec->nlgeom_extra_steps[0].element_change_count > 0 ||
        state->spec->nlgeom_extra_steps[1].element_change_count > 0) {
        unsigned char *element_states = NULL;
        int state_status;
        const CcxElementChange *change_arrays[5];
        ccx_int change_counts[5];
        int sequence_ok = 0;
        int step_total = state->spec->step_count;

        if (step_total == 2 && state->spec->static_two_step_nlgeom) {
            sequence_ok = 1;
        } else if (step_total == 3 && state->spec->static_three_step_nlgeom) {
            sequence_ok = 1;
        } else if (step_total == 4 && state->spec->static_four_step_nlgeom) {
            sequence_ok = 1;
        } else if (step_total == 5 && state->spec->static_five_step_nlgeom) {
            sequence_ok = 1;
        }
        if (sequence_ok && state->spec->preload_nlgeom &&
            state->spec->nlgeom) {
            change_arrays[0] = state->spec->preload_element_changes;
            change_counts[0] = state->spec->preload_element_change_count;
            change_arrays[1] =
                (step_total >= 3) ? state->spec->second_element_changes
                                  : state->spec->element_changes;
            change_counts[1] =
                (step_total >= 3) ? state->spec->second_element_change_count
                                  : state->spec->element_change_count;
            if (step_total == 3) {
                change_arrays[2] = state->spec->element_changes;
                change_counts[2] = state->spec->element_change_count;
            } else if (step_total == 4) {
                change_arrays[2] =
                    state->spec->nlgeom_extra_steps[0].element_changes;
                change_counts[2] =
                    state->spec->nlgeom_extra_steps[0].element_change_count;
                change_arrays[3] = state->spec->element_changes;
                change_counts[3] = state->spec->element_change_count;
            } else if (step_total == 5) {
                change_arrays[2] =
                    state->spec->nlgeom_extra_steps[0].element_changes;
                change_counts[2] =
                    state->spec->nlgeom_extra_steps[0].element_change_count;
                change_arrays[3] =
                    state->spec->nlgeom_extra_steps[1].element_changes;
                change_counts[3] =
                    state->spec->nlgeom_extra_steps[1].element_change_count;
                change_arrays[4] = state->spec->element_changes;
                change_counts[4] = state->spec->element_change_count;
            }
            state_status = ccx_analysis_element_change_states_multi(
                state->model, change_arrays, change_counts, step_total,
                &element_states, state->error);
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "MODEL CHANGE,TYPE=ELEMENT 仅支持两步至五步几何"
                          "非线性静力分析序列");
            return state->error->code;
        }
        if (state->spec->contact_pair_change_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "MODEL CHANGE 的 TYPE=ELEMENT 与 TYPE=CONTACT PAIR "
                          "不能混用");
            return state->error->code;
        }
        free(element_states);
        if (state_status != CCX_OK) {
            stamp_error_line(state);
            return state->error->code;
        }
    }
    if (!state->spec->has_static && !state->spec->has_dynamic &&
        !state->spec->has_frequency && !state->spec->has_buckle &&
        !state->spec->has_modal_dynamic && !state->spec->has_steady_state &&
        !state->spec->has_heat && !state->spec->has_coupled) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "分析步缺少 *STATIC、*DYNAMIC、*FREQUENCY、*BUCKLE、"
                      "*MODAL DYNAMIC、*STEADY STATE DYNAMICS、*HEAT TRANSFER "
                      "或 *COUPLED TEMPERATURE-DISPLACEMENT");
        return state->error->code;
    }
    if (state->spec->step_amplitude != 0 && !state->spec->has_heat &&
        !state->spec->has_coupled) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,AMPLITUDE 仅支持 *HEAT TRANSFER 或 "
                      "*COUPLED TEMPERATURE-DISPLACEMENT 分析");
        return state->error->code;
    }
    if (state->spec->thermal_network && !state->spec->has_heat) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,THERMAL NETWORK 仅支持 *HEAT TRANSFER 热传导"
                      "分析，不能与静力、动力、模态、屈曲、稳态频响或接触"
                      "等非热分析组合");
        return state->error->code;
    }
    if (state->spec->has_modal_dynamic &&
        !state->spec->previous_frequency_storage) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*MODAL DYNAMIC 需要前一个 *FREQUENCY,STORAGE=YES "
                      "分析步");
        return state->error->code;
    }
    if (state->spec->has_previous_modal_dynamic &&
        !state->spec->has_modal_dynamic) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第三个分析步必须是 *MODAL DYNAMIC");
        return state->error->code;
    }
    if (state->spec->has_steady_state &&
        !state->spec->previous_frequency_storage) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEADY STATE DYNAMICS 需要前一个 "
                      "*FREQUENCY,STORAGE=YES 分析步");
        return state->error->code;
    }
    if (state->spec->has_preload && state->spec->preload_nlgeom &&
        !(state->spec->has_frequency || state->spec->has_modal_dynamic ||
          state->spec->static_two_step_nlgeom ||
          state->spec->static_three_step_nlgeom ||
          state->spec->static_four_step_nlgeom ||
          state->spec->static_five_step_nlgeom ||
          state->spec->static_explicit_two_step)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "NLGEOM 静力预载步后仅支持 *FREQUENCY、扰动 "
                      "*MODAL DYNAMIC、多步静力或显式动力分析步");
        return state->error->code;
    }
    if (state->spec->static_two_step_nlgeom ||
        state->spec->static_three_step_nlgeom ||
        state->spec->static_four_step_nlgeom ||
        state->spec->static_five_step_nlgeom) {
        if (validate_nlgeom_sequence_dloads(state->model, state->spec,
                                            state->error) != CCX_OK) {
            stamp_error_line(state);
            return state->error->code;
        }
    }
    if (state->spec->step_count == 3 &&
        state->spec->static_two_step_nlgeom &&
        !state->spec->static_three_step_nlgeom) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第三分析步必须为 *STEP,NLGEOM 或继承几何非线性的 "
                      "*STATIC 分析步");
        return state->error->code;
    }
    if (state->spec->has_initial_frequency) {
        if (state->spec->step_count != 3 ||
            !state->spec->has_preload || !state->spec->has_frequency ||
            !state->spec->preload_nlgeom || !state->spec->perturbation ||
            !state->spec->frequency_perturbation) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "频率-静力预载-频率三步序列必须为 *STEP *FREQUENCY、"
                          "*STEP,NLGEOM *STATIC 和 *STEP,PERTURBATION "
                          "*FREQUENCY");
            return state->error->code;
        }
    }
    if (state->spec->has_preload && state->spec->has_modal_dynamic &&
        !state->spec->perturbation) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "静力预载步后的 *MODAL DYNAMIC 仅支持 "
                      "*STEP,PERTURBATION 扰动分析");
        return state->error->code;
    }
    if (state->spec->perturbation && !state->spec->has_frequency &&
        !state->spec->has_modal_dynamic) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,PERTURBATION 分析步只支持 *FREQUENCY 或 "
                      "*MODAL DYNAMIC");
        return state->error->code;
    }
    if (state->spec->node_print_timepoints[0] != '\0' &&
        (!state->spec->has_modal_dynamic ||
         state->spec->modal_dynamic_direct != 0 ||
         ccx_analysis_spec_find_time_point_set(
             state->spec, state->spec->node_print_timepoints) ==
             CCX_INDEX_NONE)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE PRINT,TIMEPOINTS 仅支持引用了已定义时间点集的 "
                      "*MODAL DYNAMIC,DIRECT=NO 分析步");
        return state->error->code;
    }
    if (!state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "输入缺少 *END STEP");
        return state->error->code;
    }
    if (state->spec->has_heat &&
        ccx_analysis_validate_heat(state->model, state->spec,
                                   state->error) != CCX_OK) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (state->spec->has_coupled &&
        ccx_analysis_validate_coupled(state->model, state->spec,
                                      state->error) != CCX_OK) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (validate_section_print_final(state) != CCX_OK) {
        return state->error->code;
    }
    if (validate_steady_file_filters(state) != CCX_OK) {
        return state->error->code;
    }
    {
        ccx_int request_count =
            (state->spec->has_static &&
             (!state->spec->nlgeom ||
              state->model->contact_pair_count > 0 ||
              state->model->tie_count > 0))
                ? state->spec->node_print_request_count
                : 0;
        ccx_int request_scan = (request_count > 0) ? request_count : 1;
        ccx_int request_index;

        for (request_index = 0; request_index < request_scan;
             ++request_index) {
            int totals;
            int rf;

            if (request_count > 0) {
                totals = state->spec->node_print_requests[request_index]
                             .totals;
                rf = state->spec->node_print_requests[request_index].rf;
            } else {
                totals = state->spec->node_print_totals;
                rf = state->spec->node_print_rf;
            }
            if (totals == 0) {
                continue;
            }
            if (!state->spec->has_static) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "*NODE PRINT,TOTALS 仅支持静力分析步");
                return state->error->code;
            }
            if (!rf) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "*NODE PRINT,TOTALS 仅支持 RF 分量总计");
                return state->error->code;
            }
            if (ccx_model_has_material_nonlinearity(state->model)) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "*NODE PRINT,TOTALS 仅支持线弹性静力分析步");
                return state->error->code;
            }
        }
    }
    if (state->model->node_count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "模型中没有节点");
        return state->error->code;
    }
    if (state->model->element_count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "模型中没有单元");
        return state->error->code;
    }
    if (ccx_model_validate_distributions(state->model,
                                         state->error) != CCX_OK) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (ccx_model_validate_solid_orientations(state->model,
                                              state->error) != CCX_OK) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (ccx_model_validate_spring_curves(state->model,
                                         state->error) != CCX_OK) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (ccx_model_validate_dashpot_tables(state->model,
                                          state->error) != CCX_OK) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (ccx_model_has_frequency_dependent_dashpot(state->model) &&
        (!state->spec->has_steady_state ||
         !state->spec->previous_frequency_storage ||
         state->spec->has_dynamic || state->spec->has_modal_dynamic ||
         state->spec->has_frequency || state->spec->has_static ||
         state->spec->has_buckle)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "频率相关阻尼器表仅支持位于 *FREQUENCY,STORAGE=YES 之后"
                      "的 *STEADY STATE DYNAMICS 分析步，不支持 *DYNAMIC、"
                      "*MODAL DYNAMIC、静力、仅频率或屈曲分析");
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->material_count; ++i) {
        if (!state->model->materials[i].elastic_defined &&
            !state->model->materials[i].hyperelastic_defined &&
            !state->spec->has_heat) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料缺少 *ELASTIC、*HYPERELASTIC 或 "
                          "*HYPERFOAM：%s",
                          state->model->materials[i].name);
            return state->error->code;
        }
        if (state->model->materials[i].plastic_defined &&
            state->model->materials[i].plastic_hardening ==
                CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
            if (!state->model->materials[i].johnson_cook_defined ||
                !state->model->materials[i].johnson_cook_rate_defined) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "Johnson-Cook *PLASTIC 缺少 *RATE DEPENDENT "
                              "或参数不完整：%s",
                              state->model->materials[i].name);
                return state->error->code;
            }
        } else if (state->model->materials[i].plastic_defined &&
                   state->model->materials[i].plastic_point_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料 *PLASTIC 缺少硬化曲线数据：%s",
                          state->model->materials[i].name);
            return state->error->code;
        } else if (state->model->materials[i].plastic_defined &&
                   state->model->materials[i].plastic_point_count > 0 &&
                   !(state->model->materials[i].plastic_points[0]
                         .yield_stress > 0.0) &&
                   !(state->model->materials[i].creep_defined &&
                     state->model->materials[i].plastic_points[0]
                             .yield_stress == 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "塑性数据必须为有限正值：%s",
                          state->model->materials[i].name);
            return state->error->code;
        }
        if (state->model->materials[i].johnson_cook_rate_defined &&
            (!state->model->materials[i].plastic_defined ||
             state->model->materials[i].plastic_hardening !=
                 CCX_PLASTIC_HARDENING_JOHNSON_COOK)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*RATE DEPENDENT 仅能与 HARDENING=JOHNSON COOK 的 "
                          "*PLASTIC 配对：%s",
                          state->model->materials[i].name);
            return state->error->code;
        }
        if (state->model->materials[i].plastic_defined &&
            state->model->materials[i].plastic_hardening ==
                CCX_PLASTIC_HARDENING_COMBINED &&
            state->model->materials[i].cyclic_point_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "HARDENING=COMBINED 需要 *CYCLIC HARDENING 曲线：%s",
                          state->model->materials[i].name);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->model->material_count; ++i) {
        const CcxMaterial *material = &state->model->materials[i];

        if (material->mohr_hardening_defined &&
            !material->mohr_coulomb_defined) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MOHR COULOMB HARDENING 缺少前置 *MOHR COULOMB：%s",
                          material->name);
            return state->error->code;
        }
        if (!material->mohr_coulomb_defined) {
            continue;
        }
        has_mohr = 1;
        if (!material->mohr_hardening_defined ||
            material->mohr_point_count <= 0 ||
            material->mohr_points == NULL) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "Mohr-Coulomb 材料缺少 *MOHR COULOMB HARDENING "
                          "曲线：%s", material->name);
            return state->error->code;
        }
        if (material->elastic_temperature_dependent ||
            material->expansion_temperature_dependent) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "Mohr-Coulomb 不支持温度相关 *ELASTIC 或 *EXPANSION：%s",
                          material->name);
            return state->error->code;
        }
    }
    if (has_mohr) {
        int has_tied_interaction = 0;

        for (i = 0; i < (size_t)state->model->interaction_count; ++i) {
            if (state->model->interactions[i].behavior_tied) {
                has_tied_interaction = 1;
                break;
            }
        }
        if (!state->spec->has_static || state->spec->nlgeom ||
            state->spec->has_dynamic || state->spec->has_frequency ||
            state->spec->has_buckle || state->spec->has_modal_dynamic ||
            state->spec->has_steady_state || state->spec->has_visco ||
            state->spec->has_preload || state->spec->perturbation ||
            state->spec->step_count > 1) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "Mohr-Coulomb 仅支持单分析步小应变静力分析，不支持 "
                          "NLGEOM、*VISCO、动力、模态、屈曲、稳态、预载、扰动"
                          "或多分析步");
            return state->error->code;
        }
        if (state->spec->temperature_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "Mohr-Coulomb 不支持温度载荷或温度相关材料");
            return state->error->code;
        }
        if (state->spec->el_file_sdv) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "Mohr-Coulomb 不支持 *EL FILE 的 SDV 输出");
            return state->error->code;
        }
        if (state->model->contact_pair_count > 0 ||
            state->model->tie_count > 0 || has_tied_interaction) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "Mohr-Coulomb 不支持接触或绑定组合");
            return state->error->code;
        }
        if (state->model->pretension.defined) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "Mohr-Coulomb 不支持与 *PRE-TENSION SECTION 组合");
            return state->error->code;
        }
        if (state->model->rigid_body_count > 0 ||
            state->model->coupling_definition_count > 0 ||
            state->model->distributing_coupling_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "Mohr-Coulomb 不支持与 *RIGID BODY、*COUPLING 或 "
                          "*DISTRIBUTING 组合");
            return state->error->code;
        }
        for (i = 0; i < (size_t)state->model->element_count; ++i) {
            const CcxElement *element = &state->model->elements[i];
            const CcxElementTypeInfo *element_info;
            const CcxSection *element_section;
            const CcxMaterial *material;

            if (element->removed ||
                element->section_index < 0 ||
                (size_t)element->section_index >=
                    (size_t)state->model->section_count) {
                continue;
            }
            element_section = &state->model->sections[element->section_index];
            if (element_section->material_index < 0 ||
                (size_t)element_section->material_index >=
                    (size_t)state->model->material_count) {
                continue;
            }
            material =
                &state->model->materials[element_section->material_index];
            if (!material->mohr_coulomb_defined) {
                continue;
            }
            element_info = ccx_element_type_info(element->type);
            if (element_info == NULL ||
                element_info->category != CCX_CATEGORY_SOLID ||
                element_info->dimension != 3 ||
                element->type == CCX_ELEMENT_C3D8I) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "Mohr-Coulomb 仅支持三维实体单元 "
                              "C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/"
                              "C3D20R：%" PRId64, element->id);
                return state->error->code;
            }
        }
    }
    if (input_validate_anisotropic_rules(state->model, state->spec,
                                         state->line, state->error) != CCX_OK) {
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(state->model->elements[i].type);
        if (state->model->elements[i].removed) {
            continue;
        }
        if (info == NULL) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "单元类型无效");
            return state->error->code;
        }
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            continue;
        }
        if (info->category == CCX_CATEGORY_DCOUP) {
            continue;
        }
        if (info->category == CCX_CATEGORY_MASS) {
            if (!state->model->elements[i].mass_defined) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "点质量单元缺少 *MASS 定义：%" PRId64,
                              state->model->elements[i].id);
                return state->error->code;
            }
            if (!(state->model->elements[i].mass_value > 0.0) ||
                !isfinite(state->model->elements[i].mass_value)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "点质量单元质量无效：%" PRId64,
                              state->model->elements[i].id);
                return state->error->code;
            }
            continue;
        }
        if (info->category == CCX_CATEGORY_GAP) {
            if (!state->model->elements[i].gap_defined) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "GAPUNI 单元缺少 *GAP 定义：%" PRId64,
                              state->model->elements[i].id);
                return state->error->code;
            }
            continue;
        }
        if (state->model->elements[i].section_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "单元缺少截面：%" PRId64,
                          state->model->elements[i].id);
            return state->error->code;
        }
    }
    if (state->coupling_pending) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 之后缺少 *KINEMATIC 或 *DISTRIBUTING");
        return state->error->code;
    }
    if (ccx_model_validate_distributing_couplings(state->model,
                                                  state->error) != CCX_OK) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (validate_distributing_spec_uses(state) != CCX_OK) {
        return state->error->code;
    }
    if (state->spec->rayleigh_damping_defined &&
        !state->spec->has_dynamic && !state->spec->has_modal_dynamic &&
        !state->spec->has_steady_state) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DAMPING 仅支持 *DYNAMIC、*MODAL DYNAMIC 或 "
                      "*STEADY STATE DYNAMICS 分析");
        return state->error->code;
    }
    if (state->spec->structural_damping_defined &&
        (!state->spec->has_steady_state || state->spec->has_dynamic ||
         state->spec->has_modal_dynamic || state->spec->has_frequency ||
         state->spec->has_static || state->spec->has_buckle)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DAMPING,STRUCTURAL 仅支持位于 "
                      "*FREQUENCY,STORAGE=YES 之后的 "
                      "*STEADY STATE DYNAMICS 分析步，不支持 *DYNAMIC、"
                      "*MODAL DYNAMIC、静力或仅频率分析");
        return state->error->code;
    }
    if (!state->spec->has_dynamic && !state->spec->has_modal_dynamic &&
        (state->spec->initial_displacement_count > 0 ||
         state->spec->initial_velocity_count > 0)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "位移/速度 *INITIAL CONDITIONS 仅支持 *DYNAMIC 或 "
                      "*MODAL DYNAMIC 分析");
        return state->error->code;
    }
    if (!state->spec->has_dynamic && !state->spec->has_modal_dynamic &&
        (state->spec->node_file_v || state->spec->node_print_v ||
         (!state->spec->has_static && state->spec->el_file_ener))) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "速度或 ENER 输出仅支持静力、*DYNAMIC 或 "
                      "*MODAL DYNAMIC 分析");
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->contact_pair_count; ++i) {
        const CcxContactPair *pair = &state->model->contact_pairs[i];
        if (ccx_model_find_interaction(state->model, pair->interaction) ==
            CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "接触对引用了未定义的相互作用：%s",
                          pair->interaction);
            return state->error->code;
        }
    }
    if (((state->spec->contact_file_cdisp ||
          state->spec->contact_file_cstress ||
          state->spec->contact_file_cels) &&
         state->spec->contact_file_frequency != 0.0) ||
        ((state->spec->contact_print_cdis ||
          state->spec->contact_print_cstr ||
          state->spec->contact_print_cels ||
          state->spec->contact_print_cnum ||
          state->spec->contact_print_cf ||
          state->spec->contact_print_cfn ||
          state->spec->contact_print_cfs) &&
         state->spec->contact_print_frequency != 0.0)) {
        if (state->model->contact_pair_count <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "接触结果输出请求需要定义 *CONTACT PAIR");
            return state->error->code;
        }
    }
    if (state->model->contact_pair_count > 0 ||
        state->model->tie_count > 0) {
        for (i = 0; i < (size_t)state->model->section_count; ++i) {
            if (state->model->sections[i].kind == CCX_SECTION_SHELL &&
                state->model->sections[i].nodal_thickness) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "接触或绑定暂不支持壳节点厚度");
                return state->error->code;
            }
            if (state->model->sections[i].kind == CCX_SECTION_SHELL &&
                state->model->sections[i].offset != 0.0) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "接触或绑定暂不支持壳截面偏移");
                return state->error->code;
            }
            if (state->model->sections[i].kind == CCX_SECTION_BEAM &&
                (state->model->sections[i].beam_offset1 != 0.0 ||
                 state->model->sections[i].beam_offset2 != 0.0)) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "接触或绑定暂不支持梁截面偏移");
                return state->error->code;
            }
        }
    }
    if (ccx_model_has_composite_shell_section(state->model) &&
        (state->model->contact_pair_count > 0 ||
         state->model->tie_count > 0)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "复合壳截面暂不支持接触或绑定组合");
        return state->error->code;
    }
    if (ccx_model_validate_composite_shell_sections(state->model,
                                                    state->error) != CCX_OK) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (ccx_model_validate_nodal_thickness_sections(state->model,
                                                    state->error) != CCX_OK) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (ccx_model_has_membrane(state->model)) {
        if (state->model->contact_pair_count > 0 ||
            state->model->tie_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "薄膜单元不支持接触或绑定组合");
            return state->error->code;
        }
        if (state->model->rigid_body_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "薄膜单元不支持 *RIGID BODY 组合");
            return state->error->code;
        }
        if (!state->spec->has_static || state->spec->has_dynamic ||
            state->spec->has_frequency || state->spec->has_buckle ||
            state->spec->has_modal_dynamic || state->spec->has_steady_state) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "薄膜单元仅支持静力分析（线性静力或 *STEP,NLGEOM），"
                          "暂不支持模态、屈曲、动力或频响分析");
            return state->error->code;
        }
    }
    if (state->model->mpc_definition_count > 0) {
        if (ccx_model_mpc_requires_nlgeom(state->model) &&
            state->spec->has_static && state->spec->step_count == 1 &&
            !state->spec->has_heat && !state->spec->has_dynamic &&
            !state->spec->has_frequency && !state->spec->has_buckle &&
            !state->spec->has_modal_dynamic &&
            !state->spec->has_steady_state && !state->spec->perturbation) {
            state->spec->nlgeom = 1;
        }
        if (ccx_analysis_validate_mpc(state->model, state->spec,
                                      state->error) != CCX_OK) {
            stamp_error_line(state);
            return state->error->code;
        }
    }
    if (state->model->rigid_body_count > 0) {
        if (state->spec->nlgeom) {
            if (ccx_analysis_validate_rigid_nlgeom(
                    state->model, state->spec, state->error) != CCX_OK) {
                stamp_error_line(state);
                return state->error->code;
            }
        } else {
            if (ccx_model_has_material_nonlinearity(state->model) ||
                state->model->contact_pair_count > 0 ||
                state->model->tie_count > 0) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "*RIGID BODY 暂不支持与材料非线性或接触/绑定组合");
                return state->error->code;
            }
            if (ccx_model_validate_rigid_bodies(state->model,
                                                state->error) != CCX_OK) {
                stamp_error_line(state);
                return state->error->code;
            }
        }
    }
    if (validate_pretension_final(state) != CCX_OK) {
        return state->error->code;
    }
    if (ccx_analysis_validate_newton(state->model, state->spec,
                                     state->error) != CCX_OK) {
        stamp_error_line(state);
        return state->error->code;
    }
    return CCX_OK;
}

/*
 * 从输入文件解析节点、单元、材料、截面、约束、载荷、静力步和输出请求。
 * path：输入文件路径；model：调用前已初始化的目标模型；spec：调用前已初始化的
 * 分析请求；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_input_parse_file(const char *path, CcxModel *model, CcxAnalysisSpec *spec,
                         CcxError *error)
{
    FILE *file;
    char buffer[CCX_LINE_MAX];
    char *line;
    size_t line_number = 0;
    int status = CCX_OK;
    CcxParserState state;

    if (path == NULL || model == NULL || spec == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "输入解析参数为空");
        return error->code;
    }
    file = fopen(path, "r");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "打开输入文件失败：%s", path);
        return error->code;
    }
    memset(&state, 0, sizeof(state));
    state.model = model;
    state.spec = spec;
    state.error = error;
    state.block = BLOCK_NONE;
    state.active_material = CCX_INDEX_NONE;
    state.active_node_set = CCX_INDEX_NONE;
    state.active_element_set = CCX_INDEX_NONE;
    state.active_surface = CCX_INDEX_NONE;
    state.active_interaction = CCX_INDEX_NONE;
    state.active_distribution = CCX_INDEX_NONE;
    state.coupling_ref_node = CCX_INDEX_NONE;
    state.coupling_surface = CCX_INDEX_NONE;
    state.coupling_orientation_index = CCX_INDEX_NONE;
    state.distributing_rotational_mask = 0;
    state.active_amplitude = CCX_INDEX_NONE;
    state.active_time_point_set = CCX_INDEX_NONE;
    state.load_amplitude = CCX_INDEX_NONE;
    state.boundary_amplitude = CCX_INDEX_NONE;
    state.section_orientation_index = CCX_INDEX_NONE;
    state.output_frequency_last = 1.0;

    while (fgets(buffer, sizeof(buffer), file) != NULL) {
        int next_char;

        ++line_number;
        state.line = line_number;
        if (strchr(buffer, '\n') == NULL) {
            next_char = fgetc(file);
            if (next_char != EOF && next_char != '\n') {
                ccx_error_set(error, CCX_ERR_INPUT, line_number,
                              "输入行超过 %d 字节", CCX_LINE_MAX);
                status = error->code;
                goto cleanup;
            }
        }
        line = trim_whitespace(buffer);
        if (*line == '\0') {
            continue;
        }
        if (line[0] == '*' && line[1] == '*') {
            continue;
        }
        if (line[0] == '*' && line[1] == '\0') {
            continue;
        }
        if (line[0] == '>' && line[1] == '*' && line[2] == '*') {
            continue;
        }
        if (line[0] == '*') {
            status = process_keyword_line(&state, line);
        } else {
            status = process_data_line(&state, line);
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    if (ferror(file)) {
        ccx_error_set(error, CCX_ERR_IO, line_number, "读取输入文件失败");
        status = error->code;
        goto cleanup;
    }
    status = finish_block(&state);
    if (status == CCX_OK) {
        status = resolve_pending_elements(&state);
    }
    if (status == CCX_OK) {
        status = resolve_pending_distributing_couplings(&state);
    }
    if (status == CCX_OK) {
        status = resolve_pending_sections(&state);
    }
    if (status == CCX_OK) {
        status = validate_final_state(&state);
    }

cleanup:
    fclose(file);
    free(state.pending_sections);
    free(state.pending_elements);
    free(state.distributing_coupling_terms);
    {
        size_t pending_i;

        for (pending_i = 0;
             pending_i < state.pending_distributing_coupling_count;
             ++pending_i) {
            free(state.pending_distributing_couplings[pending_i].terms);
        }
        free(state.pending_distributing_couplings);
    }
    spring_parser_reset(&state);
    free(state.dashpot_points);
    mpc_parser_reset(&state);
    input_contact_change_reset(&state);
    return status;
}
