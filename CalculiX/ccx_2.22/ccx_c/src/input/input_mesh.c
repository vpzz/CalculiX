/*
 * 输入解析：input_mesh 源文件。
 */

#include "input_internal.h"

/*
 * 解析并加入一行 *NODE 数据：节点号、x、y、z。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int parse_node_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int id;
    double xyz[3] = {0.0, 0.0, 0.0};
    int status;

    if (count < 1 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE 数据行需要 节点号[,x[,y[,z]]]");
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[0], &id)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "无效的节点号：%s", fields[0]);
        return state->error->code;
    }
    if ((count >= 2 && !ccx_parse_double(fields[1], &xyz[0])) ||
        (count >= 3 && !ccx_parse_double(fields[2], &xyz[1])) ||
        (count >= 4 && !ccx_parse_double(fields[3], &xyz[2]))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "节点坐标必须是有限数");
        return state->error->code;
    }
    status = ccx_model_add_node(state->model, id, xyz, state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    if (state->active_node_set != CCX_INDEX_NONE) {
        status = ccx_model_add_node_to_set(state->model,
                                           state->active_node_set, id,
                                           state->error);
        stamp_error_line(state);
    }
    return status;
}

/*
 * 记录一个因节点尚未定义而延迟创建的 DCOUP3D 单元。
 * state：解析器状态；id：单元号；node_id：节点用户号；error：错误对象。
 * 返回值：成功返回 CCX_OK；单元号重复或内存分配失败返回相应错误码。
 * 延迟记录保存当前活动单元集合索引，解析结束时再检查节点并加入模型。
 */
static int append_pending_element(CcxParserState *state, ccx_int id,
                                  ccx_int node_id, CcxError *error)
{
    size_t i;
    size_t new_capacity;
    CcxPendingElement *new_entries;

    for (i = 0; i < state->pending_element_count; ++i) {
        if (state->pending_elements[i].id == id) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "单元重复定义：%" PRId64, id);
            return error->code;
        }
    }
    if (state->pending_element_count == state->pending_element_capacity) {
        new_capacity = (state->pending_element_capacity == 0)
                           ? 4
                           : state->pending_element_capacity * 2;
        if (new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "延迟单元数组过大");
            return error->code;
        }
        new_entries = (CcxPendingElement *)realloc(
            state->pending_elements, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配延迟单元数组失败");
            return error->code;
        }
        state->pending_elements = new_entries;
        state->pending_element_capacity = new_capacity;
    }
    memset(&state->pending_elements[state->pending_element_count], 0,
           sizeof(CcxPendingElement));
    state->pending_elements[state->pending_element_count].id = id;
    state->pending_elements[state->pending_element_count].type =
        state->active_element_type;
    state->pending_elements[state->pending_element_count].node_id = node_id;
    state->pending_elements[state->pending_element_count].elset_index =
        state->active_element_set;
    state->pending_elements[state->pending_element_count].line = state->line;
    ++state->pending_element_count;
    return CCX_OK;
}

/*
 * 解析结束后建立延迟的 DCOUP3D 单元并加入其单元集合。
 * state：解析器状态。
 * 返回值：成功返回 CCX_OK；节点仍不存在、单元重复或模型加入失败返回相应
 * 错误码，并恢复存储的关键字行号。
 */
int resolve_pending_elements(CcxParserState *state)
{
    size_t i;

    for (i = 0; i < state->pending_element_count; ++i) {
        CcxPendingElement *pending = &state->pending_elements[i];
        ccx_int node_index;
        int status;

        state->line = pending->line;
        if (pending->id <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                          "单元号必须为正整数：%" PRId64, pending->id);
            return state->error->code;
        }
        if (ccx_model_find_element(state->model, pending->id) !=
            CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                          "单元重复定义：%" PRId64, pending->id);
            return state->error->code;
        }
        node_index = ccx_model_find_node(state->model, pending->node_id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                          "单元 %" PRId64 " 引用了不存在的节点：%" PRId64,
                          pending->id, pending->node_id);
            return state->error->code;
        }
        status = ccx_model_add_element_typed(
            state->model, pending->id, pending->type, &node_index, 1,
            state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
        if (pending->elset_index != CCX_INDEX_NONE) {
            status = ccx_model_add_element_to_set(
                state->model, pending->elset_index, pending->id,
                state->error);
            stamp_error_line(state);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    return CCX_OK;
}

/*
 * 解析单元数据，支持多行续接以及 T3D2、平面和三维实体连接。
 * state：解析器状态；fields：当前行字段；count：字段数量；
 * trailing_comma：当前行是否以逗号结尾。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_element_data(CcxParserState *state, char *fields[], int count,
                              int trailing_comma)
{
    const CcxElementTypeInfo *info;
    ccx_int values[CCX_MAX_ELEMENT_NODES + 1];
    ccx_int node_indices[CCX_MAX_ELEMENT_NODES];
    ccx_int id;
    int expected;
    int allow_extra_nodes;
    int i;
    int status;

    info = ccx_element_type_info(state->active_element_type);
    if (info == NULL) {
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "单元类型状态无效");
        return state->error->code;
    }
    expected = info->node_count + 1;
    /*
     * 旧程序读取 C3D8I 连接时只取前 8 个角节点，官方 dloadlinI/dloadlinIf
     * 数据行在 8 个角节点后还附有被忽略的节点号；为兼容这些输入，C3D8I
     * 允许额外整数连接字段但不使用它们。
     */
    allow_extra_nodes = ccx_element_is_c3d8i(state->active_element_type);
    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "单元数据行为空");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (state->element_pending_count >= expected) {
            if (allow_extra_nodes) {
                if (!ccx_parse_int64(fields[i], &values[0])) {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "单元数据包含无效整数：%s", fields[i]);
                    return state->error->code;
                }
                continue;
            }
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "%s 单元数据字段过多", info->name);
            return state->error->code;
        }
        if (!ccx_parse_int64(fields[i], &values[0])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "单元数据包含无效整数：%s", fields[i]);
            return state->error->code;
        }
        state->element_pending[state->element_pending_count++] = values[0];
    }
    if (state->element_pending_count < expected) {
        if (trailing_comma) {
            return CCX_OK;
        }
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 单元连接不完整，需要 %d 个字段",
                      info->name, expected);
        return state->error->code;
    }
    id = state->element_pending[0];
    for (i = 0; i < info->node_count; ++i) {
        node_indices[i] = ccx_model_find_node(
            state->model, state->element_pending[i + 1]);
        if (node_indices[i] == CCX_INDEX_NONE) {
            if (state->active_element_type == CCX_ELEMENT_DCOUP3D &&
                i == 0) {
                status = append_pending_element(
                    state, id, state->element_pending[1], state->error);
                stamp_error_line(state);
                state->element_pending_count = 0;
                if (status == CCX_OK) {
                    ++state->block_data_count;
                }
                return status;
            }
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "单元 %" PRId64 " 引用了不存在的节点：%" PRId64,
                          id, state->element_pending[i + 1]);
            return state->error->code;
        }
    }
    status = ccx_model_add_element_typed(state->model, id,
                                         state->active_element_type,
                                         node_indices, info->node_count,
                                         state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        state->element_pending_count = 0;
        return status;
    }
    if (state->active_element_set != CCX_INDEX_NONE) {
        status = ccx_model_add_element_to_set(state->model,
                                              state->active_element_set, id,
                                              state->error);
        stamp_error_line(state);
    }
    state->element_pending_count = 0;
    if (status == CCX_OK) {
        ++state->block_data_count;
    }
    return status;
}

/*
 * 解析一行节点集合成员，允许一行列出多个节点号。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int parse_nset_data(CcxParserState *state, char *fields[], int count)
{
    int i;
    ccx_int id;
    ccx_int start;
    ccx_int end;
    ccx_int increment = 1;
    int status;

    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NSET 数据行为空");
        return state->error->code;
    }
    if (state->set_generate) {
        if (count < 2 || count > 3 ||
            !ccx_parse_int64(fields[0], &start) ||
            !ccx_parse_int64(fields[1], &end) ||
            (count == 3 && !ccx_parse_int64(fields[2], &increment))) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NSET,GENERATE 数据行需要 起始节点,终止节点[,增量]");
            return state->error->code;
        }
        if (start < 1 || end < start || increment < 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NSET,GENERATE 要求 1<=起始<=终止 且增量>=1");
            return state->error->code;
        }
        id = start;
        while (1) {
            status = ccx_model_add_node_to_set(state->model,
                                               state->active_node_set, id,
                                               state->error);
            stamp_error_line(state);
            if (status != CCX_OK) {
                return status;
            }
            if (end - id < increment) {
                break;
            }
            id += increment;
        }
        return CCX_OK;
    }
    for (i = 0; i < count; ++i) {
        if (!ccx_parse_int64(fields[i], &id)) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*NSET 仅支持直接列出节点号：%s", fields[i]);
            return state->error->code;
        }
        status = ccx_model_add_node_to_set(state->model,
                                           state->active_node_set, id,
                                           state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析一行单元集合成员，允许一行列出多个单元号或已定义的单元集合名。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；非数字字段引用不存在的集合、自身引用、
 * 重复成员或编号非法时返回相应错误码。
 * 集合名引用按出现顺序把被引用集合的成员复制到当前集合，不改变被引用集合。
 */
int parse_elset_data(CcxParserState *state, char *fields[], int count)
{
    int i;
    ccx_int id;
    ccx_int start;
    ccx_int end;
    ccx_int increment = 1;
    int status;

    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELSET 数据行为空");
        return state->error->code;
    }
    if (state->set_generate) {
        if (count < 2 || count > 3 ||
            !ccx_parse_int64(fields[0], &start) ||
            !ccx_parse_int64(fields[1], &end) ||
            (count == 3 && !ccx_parse_int64(fields[2], &increment))) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*ELSET,GENERATE 数据行需要 起始单元,终止单元[,增量]");
            return state->error->code;
        }
        if (start < 1 || end < start || increment < 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*ELSET,GENERATE 要求 1<=起始<=终止 且增量>=1");
            return state->error->code;
        }
        id = start;
        while (1) {
            status = ccx_model_add_element_to_set(
                state->model, state->active_element_set, id,
                state->error);
            stamp_error_line(state);
            if (status != CCX_OK) {
                return status;
            }
            if (end - id < increment) {
                break;
            }
            id += increment;
        }
        return CCX_OK;
    }
    for (i = 0; i < count; ++i) {
        if (ccx_parse_int64(fields[i], &id)) {
            status = ccx_model_add_element_to_set(
                state->model, state->active_element_set, id, state->error);
            stamp_error_line(state);
            if (status != CCX_OK) {
                return status;
            }
            continue;
        }
        {
            ccx_int reference =
                ccx_model_find_element_set(state->model, fields[i]);
            ccx_int member;
            ccx_int k;
            ccx_int member_count;

            if (reference == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*ELSET 引用了不存在的单元集合：%s", fields[i]);
                return state->error->code;
            }
            if (reference == state->active_element_set) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*ELSET 不能引用自身：%s", fields[i]);
                return state->error->code;
            }
            member_count = state->model->element_sets[reference].count;
            for (k = 0; k < member_count; ++k) {
                member = state->model->element_sets[reference].ids[k];
                status = ccx_model_add_element_to_set(
                    state->model, state->active_element_set, member,
                    state->error);
                stamp_error_line(state);
                if (status != CCX_OK) {
                    return status;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 解析一行 *HEADING 标题文本。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：总是返回 CCX_OK；标题内容不参与力学模型，仅作为输入元数据被读取。
 */
int parse_heading_data(CcxParserState *state, char *fields[], int count)
{
    (void)state;
    (void)fields;
    (void)count;
    return CCX_OK;
}

/*
 * 处理 *NODE 关键字：校验选项、建立节点集合并开始节点数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_node(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NSET"};
    const char *nset;
    ccx_int set_index = CCX_INDEX_NONE;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    nset = find_option(keyword, "NSET");
    if (nset != NULL) {
        status = ccx_model_add_node_set(state->model, nset, &set_index,
                                        state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    state->active_node_set = set_index;
    begin_block(state, BLOCK_NODE);
    return CCX_OK;
}

/*
 * 处理 *ELEMENT 关键字：识别支持的单元类型并开始可续接的数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_element(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"TYPE", "ELSET"};
    const char *type;
    const char *elset;
    ccx_int set_index = CCX_INDEX_NONE;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELEMENT 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    type = find_option(keyword, "TYPE");
    if (type == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELEMENT 缺少 TYPE 选项");
        return state->error->code;
    }
    if (!ccx_element_type_from_name(type, &state->active_element_type)) {
        if (ccx_names_equal(type, "M3D6") ||
            ccx_names_equal(type, "M3D4R") ||
            ccx_names_equal(type, "M3D8R")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "薄膜单元类型 %s 尚未支持（仅支持 M3D3/M3D4/M3D8）",
                          type);
            return state->error->code;
        }
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "不支持单元类型：%s", type);
        return state->error->code;
    }
    elset = find_option(keyword, "ELSET");
    if (elset != NULL) {
        status = ccx_model_add_element_set(state->model, elset, &set_index,
                                           state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    state->active_element_set = set_index;
    state->element_pending_count = 0;
    begin_block(state, BLOCK_ELEMENT);
    return CCX_OK;
}

/*
 * 处理 *NSET 关键字：建立或获取节点集合，并开始成员数据块。
 * 兼容旧程序对 *NSET,FREQUENCY 的忽略语义：FREQUENCY 只接受非负整数
 * 并校验格式，不改变节点集成员；其他未知选项仍明确报错。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_nset(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NSET", "GENERATE", "FREQUENCY"};
    const char *nset;
    const char *frequency;
    double frequency_value;
    ccx_int set_index;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NSET 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    nset = find_option(keyword, "NSET");
    if (nset == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NSET 缺少 NSET 选项");
        return state->error->code;
    }
    frequency = find_option(keyword, "FREQUENCY");
    if (frequency != NULL) {
        status = parse_frequency_option(frequency, &frequency_value, state);
        if (status != CCX_OK) {
            return status;
        }
        (void)frequency_value;
    }
    status = ccx_model_add_node_set(state->model, nset, &set_index,
                                    state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    state->active_node_set = set_index;
    state->set_generate = (find_option(keyword, "GENERATE") != NULL);
    begin_block(state, BLOCK_NSET);
    return CCX_OK;
}

/*
 * 处理 *ELSET 关键字：建立或获取单元集合，并开始成员数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_elset(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET", "GENERATE"};
    const char *elset;
    ccx_int set_index;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELSET 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    if (elset == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELSET 缺少 ELSET 选项");
        return state->error->code;
    }
    status = ccx_model_add_element_set(state->model, elset, &set_index,
                                       state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    state->active_element_set = set_index;
    state->set_generate = (find_option(keyword, "GENERATE") != NULL);
    begin_block(state, BLOCK_ELSET);
    return CCX_OK;
}

/*
 * 处理 *HEADING 关键字：读取标题文本数据行，要求位于 *STEP 之前。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，选项或位置无效返回相应错误码。
 */
int handle_heading(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HEADING 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_HEADING);
    return CCX_OK;
}
