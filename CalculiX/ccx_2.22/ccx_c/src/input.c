#include "input.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CCX_LINE_MAX 4096
#define CCX_FIELD_MAX 256
#define CCX_OPTION_MAX 16
#define CCX_OPTION_NAME_MAX 64

/*
 * 一行关键字的解析结果。
 * keyword 为规范化的大写关键字正文，选项按名称和值分别保存。
 */
typedef struct CcxKeyword {
    char keyword[CCX_NAME_MAX];                              /* 关键字正文。 */
    char option_name[CCX_OPTION_MAX][CCX_OPTION_NAME_MAX];   /* 选项名称。 */
    char option_value[CCX_OPTION_MAX][CCX_NAME_MAX];         /* 选项值。 */
    int option_count;                                        /* 实际选项数量。 */
} CcxKeyword;

/*
 * 解析器当前正在读取的数据块类型。
 * 每个需要数据行的关键字对应一个块，用于检查缺行和多行。
 */
typedef enum CcxBlock {
    BLOCK_NONE = 0,
    BLOCK_NODE,
    BLOCK_ELEMENT,
    BLOCK_NSET,
    BLOCK_ELSET,
    BLOCK_BOUNDARY,
    BLOCK_MATERIAL,
    BLOCK_ELASTIC,
    BLOCK_SOLID_SECTION,
    BLOCK_STEP,
    BLOCK_STATIC,
    BLOCK_CLOAD,
    BLOCK_EL_PRINT,
    BLOCK_NODE_PRINT,
    BLOCK_NODE_FILE,
    BLOCK_EL_FILE,
    BLOCK_DLOAD,
    BLOCK_TEMPERATURE,
    BLOCK_INITIAL_CONDITIONS,
    BLOCK_EXPANSION,
    BLOCK_DENSITY
} CcxBlock;

/*
 * 输入文件解析过程中的临时状态。
 * 该结构只保存当前关键字块、活动材料和续行缓存，不拥有模型内存。
 */
typedef struct CcxParserState {
    CcxModel *model;                                      /* 目标模型，不拥有其内存。 */
    CcxAnalysisSpec *spec;                                /* 目标分析请求，不拥有其内存。 */
    CcxError *error;                                      /* 当前错误对象。 */
    size_t line;                                          /* 当前输入行号。 */
    size_t block_line;                                    /* 当前块起始行号。 */
    size_t block_data_count;                              /* 当前块已完成的数据行数。 */
    CcxBlock block;                                       /* 当前块类型。 */
    char last_keyword[CCX_NAME_MAX];                      /* 上一个成功处理的关键字。 */
    ccx_int active_material;                              /* 当前材料索引，无则为 -1。 */
    ccx_int active_node_set;                              /* 当前节点集合索引，无则为 -1。 */
    ccx_int active_element_set;                           /* 当前单元集合索引，无则为 -1。 */
    CcxElementType active_element_type;                   /* 当前 *ELEMENT 的单元类型。 */
    int element_pending_count;                            /* 续接单元已缓存字段数。 */
    ccx_int element_pending[CCX_MAX_ELEMENT_NODES + 1];   /* 续接单元字段缓存。 */
    int section_needs_data;                               /* 截面是否需要面积/厚度行。 */
    double section_offset;                                /* 当前 *SOLID SECTION 的 OFFSET。 */
    double expansion_zero;                                /* 当前 *EXPANSION 的 ZERO 参考温度。 */
    char section_elset[CCX_NAME_MAX];                     /* 当前截面单元集合名。 */
    char section_material[CCX_NAME_MAX];                  /* 当前截面材料名。 */
    int node_file_seen;                                   /* 是否已出现 *NODE FILE。 */
    int el_file_seen;                                     /* 是否已出现 *EL FILE。 */
    int node_print_seen;                                  /* 是否已出现 *NODE PRINT。 */
    int el_print_seen;                                    /* 是否已出现 *EL PRINT。 */
} CcxParserState;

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
static void stamp_error_line(CcxParserState *state)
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
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "未支持的关键字选项：%s", piece);
                return state->error->code;
            }
            *equal = '\0';
            key = trim_whitespace(piece);
            value = trim_whitespace(equal + 1);
            if (*key == '\0' || *value == '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "关键字选项必须为 名称=值 形式");
                return state->error->code;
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
static const char *find_option(const CcxKeyword *keyword, const char *name)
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
static int in_material_context(const CcxParserState *state)
{
    if (state->active_material == CCX_INDEX_NONE) {
        return 0;
    }
    return ccx_names_equal(state->last_keyword, "*MATERIAL") ||
           ccx_names_equal(state->last_keyword, "*ELASTIC") ||
           ccx_names_equal(state->last_keyword, "*EXPANSION") ||
           ccx_names_equal(state->last_keyword, "*DENSITY");
}

/*
 * 校验关键字只含有允许的选项，拒绝任何未支持的选项。
 * keyword：关键字结构；allowed：允许选项名称数组；allowed_count：名称数量；
 * state：解析器状态。
 * 返回值：全部允许返回 CCX_OK，否则返回 CCX_ERR_UNSUPPORTED。
 */
static int validate_options(const CcxKeyword *keyword,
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
 * 开始一个新的关键字数据块，记录块类型和起始行。
 * state：解析器状态；block：块类型。
 */
static void begin_block(CcxParserState *state, CcxBlock block)
{
    state->block = block;
    state->block_line = state->line;
    state->block_data_count = 0;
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

    switch (state->block) {
    case BLOCK_NODE:
    case BLOCK_ELEMENT:
    case BLOCK_NSET:
    case BLOCK_ELSET:
    case BLOCK_BOUNDARY:
    case BLOCK_CLOAD:
    case BLOCK_EL_PRINT:
    case BLOCK_NODE_PRINT:
    case BLOCK_NODE_FILE:
    case BLOCK_EL_FILE:
    case BLOCK_DLOAD:
    case BLOCK_TEMPERATURE:
    case BLOCK_INITIAL_CONDITIONS:
        if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_ELASTIC:
    case BLOCK_EXPANSION:
    case BLOCK_DENSITY:
        if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 需要且只能有一行数据",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_SOLID_SECTION:
        if ((state->section_needs_data && state->block_data_count != 1) ||
            (!state->section_needs_data && state->block_data_count != 0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 的数据行数量与单元维数不符",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_MATERIAL:
    case BLOCK_STEP:
    case BLOCK_STATIC:
    case BLOCK_NONE:
        break;
    }
    if (status == CCX_OK && state->block == BLOCK_ELEMENT &&
        state->element_pending_count != 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "单元数据行不完整，缺少节点连接");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_EL_FILE &&
        !state->spec->el_file_s && !state->spec->el_file_e) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*EL FILE 的输出项必须包含 S 或 E");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_NODE_FILE &&
        !state->spec->node_file_u && !state->spec->node_file_rf) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*NODE FILE 的输出项必须包含 U 或 RF");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_NODE_PRINT &&
        !state->spec->node_print_u && !state->spec->node_print_rf) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*NODE PRINT 的输出项必须包含 U 或 RF");
        status = state->error->code;
    }
    state->block = BLOCK_NONE;
    state->block_line = 0;
    state->block_data_count = 0;
    return status;
}

/*
 * 解析并加入一行 *NODE 数据：节点号、x、y、z。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int parse_node_data(CcxParserState *state, char *fields[], int count)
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
 * 解析单元数据，支持多行续接以及 T3D2、平面和三维实体连接。
 * state：解析器状态；fields：当前行字段；count：字段数量；
 * trailing_comma：当前行是否以逗号结尾。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_element_data(CcxParserState *state, char *fields[], int count,
                              int trailing_comma)
{
    const CcxElementTypeInfo *info;
    ccx_int values[CCX_MAX_ELEMENT_NODES + 1];
    ccx_int node_indices[CCX_MAX_ELEMENT_NODES];
    ccx_int id;
    int expected;
    int i;
    int status;

    info = ccx_element_type_info(state->active_element_type);
    if (info == NULL) {
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "单元类型状态无效");
        return state->error->code;
    }
    expected = info->node_count + 1;
    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "单元数据行为空");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (state->element_pending_count >= expected) {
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
static int parse_nset_data(CcxParserState *state, char *fields[], int count)
{
    int i;
    ccx_int id;
    int status;

    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NSET 数据行为空");
        return state->error->code;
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
 * 解析一行单元集合成员，允许一行列出多个单元号。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int parse_elset_data(CcxParserState *state, char *fields[], int count)
{
    int i;
    ccx_int id;
    int status;

    if (count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELSET 数据行为空");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (!ccx_parse_int64(fields[i], &id)) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*ELSET 仅支持直接列出单元号：%s", fields[i]);
            return state->error->code;
        }
        status = ccx_model_add_element_to_set(state->model,
                                              state->active_element_set, id,
                                              state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 为指定节点添加固定自由度约束。
 * state：解析器状态；node_index：节点索引；first_dof：起始自由度；
 * last_dof：终止自由度。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int apply_boundary(CcxParserState *state, ccx_int node_index,
                          int first_dof, int last_dof)
{
    int status;

    status = ccx_model_add_constraint(state->model, node_index, first_dof,
                                      last_dof, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *BOUNDARY 数据，输入可以是节点号或节点集合名称。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int parse_boundary_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int token_id;
    ccx_int node_index;
    ccx_int set_index;
    ccx_int first_value;
    ccx_int last_value;
    size_t i;
    int first_dof;
    int last_dof;
    int status;

    if (count < 2 || count > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 数据行需要 节点或集合,起始自由度[,终止自由度]");
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[1], &first_value) ||
        (count == 3 && !ccx_parse_int64(fields[2], &last_value))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 自由度编号无效");
        return state->error->code;
    }
    if (count == 2) {
        last_value = first_value;
    }
    if (first_value < 1 || first_value > 3 ||
        last_value < first_value || last_value > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 自由度范围必须位于 1 到 3");
        return state->error->code;
    }
    first_dof = (int)first_value;
    last_dof = (int)last_value;
    if (ccx_parse_int64(fields[0], &token_id)) {
        node_index = ccx_model_find_node(state->model, token_id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 引用了不存在的节点：%" PRId64, token_id);
            return state->error->code;
        }
        return apply_boundary(state, node_index, first_dof, last_dof);
    }
    set_index = ccx_model_find_node_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 引用了不存在的节点集合：%s", fields[0]);
        return state->error->code;
    }
    if (state->model->node_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 引用的节点集合为空：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->node_sets[set_index].count; ++i) {
        token_id = state->model->node_sets[set_index].ids[i];
        node_index = ccx_model_find_node(state->model, token_id);
        status = apply_boundary(state, node_index, first_dof, last_dof);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析一行 *ELASTIC 数据：弹性模量和泊松比。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int parse_elastic_data(CcxParserState *state, char *fields[], int count)
{
    double young;
    double poisson;
    int status;

    if (count > 2) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "阶段2只支持无温度依赖的 *ELASTIC 数据");
        return state->error->code;
    }
    if (count != 2 || !ccx_parse_double(fields[0], &young) ||
        !ccx_parse_double(fields[1], &poisson)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 需要弹性模量和泊松比两个有限数");
        return state->error->code;
    }
    status = ccx_model_set_elastic(state->model, state->active_material,
                                   young, poisson, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *SOLID SECTION 数据：桁架截面面积。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int parse_section_data(CcxParserState *state, char *fields[], int count)
{
    double area;
    int status;

    if (count != 1 || !ccx_parse_double(fields[0], &area) ||
        !(area > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 需要且只能给出正的截面面积");
        return state->error->code;
    }
    status = ccx_model_add_section_full(state->model, state->section_elset,
                                        state->section_material, area,
                                        state->section_offset, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *CLOAD 数据：节点号、自由度和集中力值。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int parse_cload_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int token_id;
    ccx_int dof_value;
    ccx_int node_index;
    ccx_int set_index;
    double value;
    int status;
    size_t i;

    if (count != 3 || !ccx_parse_int64(fields[1], &dof_value) ||
        !ccx_parse_double(fields[2], &value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 数据行需要 节点号或集合,自由度,集中力值");
        return state->error->code;
    }
    if (dof_value < 1 || dof_value > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 自由度必须为 1、2 或 3");
        return state->error->code;
    }
    if (ccx_parse_int64(fields[0], &token_id)) {
        node_index = ccx_model_find_node(state->model, token_id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CLOAD 引用了不存在的节点：%" PRId64, token_id);
            return state->error->code;
        }
        status = ccx_model_add_load(state->model, node_index, (int)dof_value,
                                    value, state->error);
        stamp_error_line(state);
        return status;
    }
    set_index = ccx_model_find_node_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 引用了不存在的节点集合：%s", fields[0]);
        return state->error->code;
    }
    if (state->model->node_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 引用的节点集合为空：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->node_sets[set_index].count; ++i) {
        node_index = ccx_model_find_node(
            state->model, state->model->node_sets[set_index].ids[i]);
        status = ccx_model_add_load(state->model, node_index, (int)dof_value,
                                    value, state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *DENSITY 的一行数据并设置当前材料密度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_density_data(CcxParserState *state, char *fields[], int count)
{
    double density;
    int status;

    if (count != 1 || !ccx_parse_double(fields[0], &density)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DENSITY 需要且只能给出一个有限密度值");
        return state->error->code;
    }
    status = ccx_model_set_density(state->model, state->active_material,
                                   density, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *EXPANSION 的一行常热膨胀系数数据并写入当前材料。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_expansion_data(CcxParserState *state, char *fields[], int count)
{
    double expansion;
    int status;

    if (count != 1 || !ccx_parse_double(fields[0], &expansion)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION 需要且只能给出一个常热膨胀系数");
        return state->error->code;
    }
    status = ccx_model_set_expansion(state->model, state->active_material,
                                     expansion, state->expansion_zero,
                                     state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 向节点或节点集合写入初始温度或当前步温度。
 * state：解析器状态；target：节点号或节点集合名称；value：温度值；
 * initial：1 表示初始温度，0 表示当前步温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int apply_temperature_target(CcxParserState *state, const char *target,
                                    double value, int initial, CcxError *error)
{
    ccx_int id;
    ccx_int node_index;
    ccx_int set_index;
    size_t i;
    int status;

    if (ccx_parse_int64(target, &id)) {
        node_index = ccx_model_find_node(state->model, id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, state->line,
                          "温度载荷引用了不存在的节点：%" PRId64, id);
            return error->code;
        }
        if (initial) {
            status = ccx_model_set_initial_temperature(
                state->model, node_index, value, error);
        } else {
            status = ccx_analysis_spec_add_temperature(
                state->spec, node_index, value, error);
        }
        stamp_error_line(state);
        return status;
    }
    set_index = ccx_model_find_node_set(state->model, target);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, state->line,
                      "温度载荷引用了不存在的节点集合：%s", target);
        return error->code;
    }
    if (state->model->node_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, state->line,
                      "温度载荷引用的节点集合为空：%s", target);
        return error->code;
    }
    for (i = 0; i < (size_t)state->model->node_sets[set_index].count; ++i) {
        node_index = ccx_model_find_node(
            state->model, state->model->node_sets[set_index].ids[i]);
        if (initial) {
            status = ccx_model_set_initial_temperature(
                state->model, node_index, value, error);
        } else {
            status = ccx_analysis_spec_add_temperature(
                state->spec, node_index, value, error);
        }
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *TEMPERATURE 一行数据：节点号或集合名称以及温度值。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_temperature_data(CcxParserState *state, char *fields[], int count)
{
    double value;

    if (count != 2 || !ccx_parse_double(fields[1], &value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TEMPERATURE 数据行需要 节点或集合,温度值");
        return state->error->code;
    }
    return apply_temperature_target(state, fields[0], value, 0, state->error);
}

/*
 * 解析 *INITIAL CONDITIONS,TYPE=TEMPERATURE 一行数据。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_initial_temperature_data(CcxParserState *state,
                                          char *fields[], int count)
{
    double value;

    if (count != 2 || !ccx_parse_double(fields[1], &value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*INITIAL CONDITIONS 温度数据需要 节点或集合,温度值");
        return state->error->code;
    }
    return apply_temperature_target(state, fields[0], value, 1, state->error);
}

/*
 * 解析 *DLOAD 一行数据，支持 P1..P6 压力和 GRAV 体力并展开到单元。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_dload_data(CcxParserState *state, char *fields[], int count)
{
    const char *label;
    ccx_int target_id;
    ccx_int element_index;
    ccx_int set_index;
    double magnitude;
    double direction[3] = {0.0, 0.0, 0.0};
    int gravity;
    int face = 0;
    int status;
    size_t i;
    const CcxElement *element;

    if (count < 3 || !ccx_parse_double(fields[2], &magnitude)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 数据行需要 单元或集合,类型,幅值");
        return state->error->code;
    }
    label = fields[1];
    gravity = ccx_names_equal(label, "GRAV");
    if (gravity) {
        if (count != 6 ||
            !ccx_parse_double(fields[3], &direction[0]) ||
            !ccx_parse_double(fields[4], &direction[1]) ||
            !ccx_parse_double(fields[5], &direction[2])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD GRAV 需要 集合或单元,GRAV,幅值,dx,dy,dz");
            return state->error->code;
        }
    } else if (count == 3 && (label[0] == 'P' || label[0] == 'p') &&
               label[1] >= '1' && label[1] <= '6' && label[2] == '\0') {
        face = label[1] - '0';
    } else {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DLOAD 不支持载荷类型：%s", label);
        return state->error->code;
    }
    if (ccx_parse_int64(fields[0], &target_id)) {
        element_index = ccx_model_find_element(state->model, target_id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD 引用了不存在的单元：%" PRId64, target_id);
            return state->error->code;
        }
        element = &state->model->elements[element_index];
        if (gravity) {
            status = ccx_model_add_gravity(state->model, element, magnitude,
                                           direction, state->error);
        } else {
            status = ccx_model_add_pressure(state->model, element, face,
                                            magnitude, state->error);
        }
        stamp_error_line(state);
        return status;
    }
    set_index = ccx_model_find_element_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 引用了不存在的单元集合：%s", fields[0]);
        return state->error->code;
    }
    if (state->model->element_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 引用的单元集合为空：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            state->model, state->model->element_sets[set_index].ids[i]);
        element = &state->model->elements[element_index];
        if (gravity) {
            status = ccx_model_add_gravity(state->model, element, magnitude,
                                           direction, state->error);
        } else {
            status = ccx_model_add_pressure(state->model, element, face,
                                            magnitude, state->error);
        }
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *EL PRINT 的一行输出分量并把 S 登记为应力输出请求。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量返回 CCX_ERR_UNSUPPORTED。
 */
static int parse_el_print_data(CcxParserState *state, char *fields[], int count)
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
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*EL PRINT 不支持输出项 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *NODE PRINT 的一行输出分量，支持 U 和 RF。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量返回 CCX_ERR_UNSUPPORTED。
 */
static int parse_node_print_data(CcxParserState *state, char *fields[],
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
 * 解析 *NODE FILE 的一行输出分量，支持 U 和 RF。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量返回 CCX_ERR_UNSUPPORTED。
 */
static int parse_node_file_data(CcxParserState *state, char *fields[],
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
 * 解析 *EL FILE 的一行输出分量，支持 S 和节点外推标记 NOE。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，出现未支持分量返回 CCX_ERR_UNSUPPORTED。
 */
static int parse_el_file_data(CcxParserState *state, char *fields[], int count)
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
        } else if (ccx_names_equal(fields[i], "NOE")) {
            state->spec->el_file_noe = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*EL FILE 不支持输出项 %s", fields[i]);
            return state->error->code;
        }
    }
    return CCX_OK;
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
        state->block == BLOCK_STEP || state->block == BLOCK_STATIC) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "关键字 %s 不接受数据行", state->last_keyword);
        return state->error->code;
    }
    line_length = strlen(line);
    trailing_comma = (line_length > 0 && line[line_length - 1] == ',');
    count = split_data_fields(line, fields, CCX_FIELD_MAX, state);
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
    case BLOCK_SOLID_SECTION:
        if (!state->section_needs_data) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "三维实体截面不接受数据行");
            status = state->error->code;
        } else {
            status = parse_section_data(state, fields, count);
        }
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
    case BLOCK_DLOAD:
        status = parse_dload_data(state, fields, count);
        break;
    case BLOCK_TEMPERATURE:
        status = parse_temperature_data(state, fields, count);
        break;
    case BLOCK_INITIAL_CONDITIONS:
        status = parse_initial_temperature_data(state, fields, count);
        break;
    case BLOCK_EXPANSION:
        status = parse_expansion_data(state, fields, count);
        break;
    case BLOCK_DENSITY:
        status = parse_density_data(state, fields, count);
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
 * 处理 *NODE 关键字：校验选项、建立节点集合并开始节点数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_node(CcxParserState *state, const CcxKeyword *keyword)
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
static int handle_element(CcxParserState *state, const CcxKeyword *keyword)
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
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "阶段2不支持单元类型：%s", type);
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
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_nset(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NSET"};
    const char *nset;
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
    status = ccx_model_add_node_set(state->model, nset, &set_index,
                                    state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    state->active_node_set = set_index;
    begin_block(state, BLOCK_NSET);
    return CCX_OK;
}

/*
 * 处理 *ELSET 关键字：建立或获取单元集合，并开始成员数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_elset(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET"};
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
    begin_block(state, BLOCK_ELSET);
    return CCX_OK;
}

/*
 * 处理 *BOUNDARY 关键字：阶段2只接受固定约束，并开始约束数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_boundary(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_BOUNDARY);
    return CCX_OK;
}

/*
 * 处理 *MATERIAL 关键字：创建材料并等待紧邻的 *ELASTIC。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_material(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME"};
    const char *name;
    ccx_int material_index;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MATERIAL 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    name = find_option(keyword, "NAME");
    if (name == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MATERIAL 缺少 NAME 选项");
        return state->error->code;
    }
    status = ccx_model_add_material(state->model, name, state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    material_index = ccx_model_find_material(state->model, name);
    state->active_material = material_index;
    begin_block(state, BLOCK_MATERIAL);
    return CCX_OK;
}

/*
 * 处理 *ELASTIC 关键字：校验它紧跟 *MATERIAL 并开始弹性常数数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_elastic(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"TYPE"};
    const char *type;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    type = find_option(keyword, "TYPE");
    if (type != NULL && !ccx_names_equal(type, "ISO") &&
        !ccx_names_equal(type, "ISOTROPIC")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "阶段2只支持各向同性线弹性：%s", type);
        return state->error->code;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 必须紧跟在 *MATERIAL 之后");
        return state->error->code;
    }
    begin_block(state, BLOCK_ELASTIC);
    return CCX_OK;
}

/*
 * 处理 *DENSITY 关键字：要求仍处于材料定义序列内。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_density(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DENSITY 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DENSITY 必须紧跟 *MATERIAL 属性块");
        return state->error->code;
    }
    begin_block(state, BLOCK_DENSITY);
    return CCX_OK;
}

/*
 * 处理 *EXPANSION 关键字：支持 TYPE=ISO 和 ZERO 参考温度。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_expansion(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"TYPE", "ZERO"};
    const char *type;
    const char *zero;
    double zero_value = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    type = find_option(keyword, "TYPE");
    if (type != NULL && !ccx_names_equal(type, "ISO") &&
        !ccx_names_equal(type, "ISOTROPIC")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "阶段2只支持各向同性热膨胀：%s", type);
        return state->error->code;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION 必须紧跟 *MATERIAL 属性块");
        return state->error->code;
    }
    zero = find_option(keyword, "ZERO");
    if (zero != NULL && !ccx_parse_double(zero, &zero_value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "ZERO 参考温度必须为有限数");
        return state->error->code;
    }
    state->expansion_zero = zero_value;
    begin_block(state, BLOCK_EXPANSION);
    return CCX_OK;
}

/*
 * 处理 *INITIAL CONDITIONS 关键字：阶段2只支持 TYPE=TEMPERATURE。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_initial_conditions(CcxParserState *state,
                                     const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"TYPE"};
    const char *type;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*INITIAL CONDITIONS 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    type = find_option(keyword, "TYPE");
    if (type == NULL || !ccx_names_equal(type, "TEMPERATURE")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "阶段2只支持 *INITIAL CONDITIONS,TYPE=TEMPERATURE");
        return state->error->code;
    }
    begin_block(state, BLOCK_INITIAL_CONDITIONS);
    return CCX_OK;
}

/*
 * 处理 *TEMPERATURE 关键字：要求位于未结束的静力步内。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_temperature(CcxParserState *state,
                              const CcxKeyword *keyword)
{
    int status;

    if (!state->spec->has_step || !state->spec->has_static ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TEMPERATURE 必须位于未结束的 *STATIC 分析步内");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_TEMPERATURE);
    return CCX_OK;
}

/*
 * 处理 *DLOAD 关键字：要求位于未结束的静力步内。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_dload(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    if (!state->spec->has_step || !state->spec->has_static ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 必须位于未结束的 *STATIC 分析步内");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_DLOAD);
    return CCX_OK;
}

/*
 * 处理 *SOLID SECTION 关键字，按单元维数决定是否需要厚度或面积数据行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_solid_section(CcxParserState *state,
                                const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET", "MATERIAL", "OFFSET"};
    const char *elset;
    const char *material;
    const char *offset;
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    double offset_value = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    material = find_option(keyword, "MATERIAL");
    if (elset == NULL || material == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 需要 ELSET 和 MATERIAL 选项");
        return state->error->code;
    }
    offset = find_option(keyword, "OFFSET");
    if (offset != NULL && !ccx_parse_double(offset, &offset_value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "OFFSET 必须为有限数");
        return state->error->code;
    }
    if (strlen(elset) >= sizeof(state->section_elset) ||
        strlen(material) >= sizeof(state->section_material)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 选项名称过长");
        return state->error->code;
    }
    set_index = ccx_model_find_element_set(state->model, elset);
    if (set_index == CCX_INDEX_NONE || state->model->element_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 引用了不存在或为空的单元集合：%s", elset);
        return state->error->code;
    }
    element_index = ccx_model_find_element(
        state->model, state->model->element_sets[set_index].ids[0]);
    info = ccx_element_type_info(state->model->elements[element_index].type);
    if (info == NULL) {
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line, "单元类型无效");
        return state->error->code;
    }
    snprintf(state->section_elset, sizeof(state->section_elset), "%s", elset);
    snprintf(state->section_material, sizeof(state->section_material), "%s",
             material);
    state->section_offset = offset_value;
    state->section_needs_data = (info->dimension != 3);
    if (!state->section_needs_data) {
        status = ccx_model_add_section_full(state->model, elset, material,
                                            1.0, offset_value, state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    begin_block(state, BLOCK_SOLID_SECTION);
    return CCX_OK;
}

/*
 * 处理 *STEP 关键字：阶段2只允许一个分析步。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_step(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "阶段2只支持一个 *STEP");
        return state->error->code;
    }
    state->spec->has_step = 1;
    state->spec->step_time = 1.0;
    begin_block(state, BLOCK_STEP);
    return CCX_OK;
}

/*
 * 处理 *STATIC 关键字：标记当前分析步为线性静力，不接受选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_static(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->has_static) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中 *STATIC 重复定义");
        return state->error->code;
    }
    state->spec->has_static = 1;
    begin_block(state, BLOCK_STATIC);
    return CCX_OK;
}

/*
 * 处理 *CLOAD 关键字：要求位于已开始静力步内，并开始载荷数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_cload(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || !state->spec->has_static ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 必须位于未结束的 *STATIC 分析步内");
        return state->error->code;
    }
    begin_block(state, BLOCK_CLOAD);
    return CCX_OK;
}

/*
 * 解析频率选项文本为正整数；缺省时保留默认值 1。
 * text：选项文本；value：输出频率；state：解析器状态。
 * 返回值：成功返回 CCX_OK，否则返回 CCX_ERR_INPUT。
 */
static int parse_frequency_option(const char *text, double *value,
                                  CcxParserState *state)
{
    ccx_int frequency;

    if (!ccx_parse_int64(text, &frequency) || frequency <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "FREQUENCY 必须为正整数");
        return state->error->code;
    }
    *value = (double)frequency;
    return CCX_OK;
}

/*
 * 处理 *EL PRINT 关键字：建立单元应力打印请求，支持 ELSET 和 FREQUENCY 选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_el_print(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET", "FREQUENCY"};
    const char *elset;
    const char *frequency;
    int status;

    if (!state->spec->has_step || !state->spec->has_static ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL PRINT 必须位于未结束的 *STATIC 分析步内");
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
static int handle_node_print(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NSET", "FREQUENCY"};
    const char *nset;
    const char *frequency;
    int status;

    if (!state->spec->has_step || !state->spec->has_static ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE PRINT 必须位于未结束的 *STATIC 分析步内");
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
static int handle_node_file(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"OUTPUT"};
    const char *output;
    int status;

    if (!state->spec->has_step || !state->spec->has_static ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODE FILE 必须位于未结束的 *STATIC 分析步内");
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
                      "阶段2只支持 *NODE FILE,OUTPUT=3D");
        return state->error->code;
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
static int handle_el_file(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"OUTPUT"};
    const char *output;
    int status;

    if (!state->spec->has_step || !state->spec->has_static ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EL FILE 必须位于未结束的 *STATIC 分析步内");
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
                      "阶段2只支持 *EL FILE,OUTPUT=3D");
        return state->error->code;
    }
    state->el_file_seen = 1;
    begin_block(state, BLOCK_EL_FILE);
    return CCX_OK;
}

/*
 * 处理 *END STEP 关键字：检查先前块完整性并结束当前分析步。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_end_step(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || !state->spec->has_static) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*END STEP 前缺少 *STEP 或 *STATIC");
        return state->error->code;
    }
    if (state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*END STEP 重复定义");
        return state->error->code;
    }
    state->spec->step_closed = 1;
    state->block = BLOCK_NONE;
    state->block_line = 0;
    state->block_data_count = 0;
    return CCX_OK;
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
    if (state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "分析步结束后出现未支持的关键字：%s", keyword.keyword);
        return state->error->code;
    }
    status = finish_block(state);
    if (status != CCX_OK) {
        return status;
    }
    if (!ccx_names_equal(keyword.keyword, "*MATERIAL") &&
        !ccx_names_equal(keyword.keyword, "*ELASTIC") &&
        !ccx_names_equal(keyword.keyword, "*DENSITY") &&
        !ccx_names_equal(keyword.keyword, "*EXPANSION")) {
        state->active_material = CCX_INDEX_NONE;
    }
    if (ccx_names_equal(keyword.keyword, "*NODE")) {
        status = handle_node(state, &keyword);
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
    } else if (ccx_names_equal(keyword.keyword, "*DENSITY")) {
        status = handle_density(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*EXPANSION")) {
        status = handle_expansion(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*INITIAL CONDITIONS")) {
        status = handle_initial_conditions(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SOLID SECTION")) {
        status = handle_solid_section(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*STEP")) {
        status = handle_step(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*STATIC")) {
        status = handle_static(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CLOAD")) {
        status = handle_cload(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DLOAD")) {
        status = handle_dload(state, &keyword);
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
 * 在输入结束时检查模型语义和阶段2必需的分析步结构。
 * state：解析器状态。
 * 返回值：完整有效返回 CCX_OK，否则返回相应错误码。
 */
static int validate_final_state(CcxParserState *state)
{
    size_t i;

    if (!state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "输入缺少 *STEP");
        return state->error->code;
    }
    if (!state->spec->has_static) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "阶段2只支持 *STATIC 静力分析");
        return state->error->code;
    }
    if (!state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "输入缺少 *END STEP");
        return state->error->code;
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
    for (i = 0; i < (size_t)state->model->material_count; ++i) {
        if (!state->model->materials[i].elastic_defined) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料缺少 *ELASTIC：%s",
                          state->model->materials[i].name);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->model->element_count; ++i) {
        if (state->model->elements[i].section_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "单元缺少截面：%" PRId64,
                          state->model->elements[i].id);
            return state->error->code;
        }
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
        status = validate_final_state(&state);
    }

cleanup:
    fclose(file);
    return status;
}
