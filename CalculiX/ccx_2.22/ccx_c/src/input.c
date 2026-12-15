#include "input.h"

#include "material_nl.h"

#include <ctype.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CCX_LINE_MAX 4096
#define CCX_FIELD_MAX 256
#define CCX_OPTION_MAX 16
#define CCX_OPTION_NAME_MAX 64
#define CCX_EQUATION_TERM_MAX 512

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
    BLOCK_HEADING,
    BLOCK_NODE,
    BLOCK_ELEMENT,
    BLOCK_NSET,
    BLOCK_ELSET,
    BLOCK_BOUNDARY,
    BLOCK_MATERIAL,
    BLOCK_ELASTIC,
    BLOCK_PLASTIC,
    BLOCK_CYCLIC_HARDENING,
    BLOCK_HYPERELASTIC,
    BLOCK_CREEP,
    BLOCK_AMPLITUDE,
    BLOCK_SOLID_SECTION,
    BLOCK_STEP,
    BLOCK_STATIC,
    BLOCK_DYNAMIC,
    BLOCK_FREQUENCY,
    BLOCK_BUCKLE,
    BLOCK_CLOAD,
    BLOCK_EL_PRINT,
    BLOCK_NODE_PRINT,
    BLOCK_NODE_FILE,
    BLOCK_EL_FILE,
    BLOCK_DLOAD,
    BLOCK_DSLOAD,
    BLOCK_TEMPERATURE,
    BLOCK_INITIAL_CONDITIONS,
    BLOCK_EXPANSION,
    BLOCK_DENSITY,
    BLOCK_BEAM_SECTION,
    BLOCK_SHELL_SECTION,
    BLOCK_NODAL_THICKNESS,
    BLOCK_EQUATION,
    BLOCK_SURFACE,
    BLOCK_SURFACE_INTERACTION,
    BLOCK_SURFACE_BEHAVIOR,
    BLOCK_FRICTION,
    BLOCK_CONTACT_PAIR,
    BLOCK_TIE,
    BLOCK_COUPLING,
    BLOCK_KINEMATIC,
    BLOCK_SPRING,
    BLOCK_DASHPOT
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
    int set_generate;                                     /* 当前 NSET 或 ELSET 是否使用 GENERATE。 */
    CcxElementType active_element_type;                   /* 当前 *ELEMENT 的单元类型。 */
    int element_pending_count;                            /* 续接单元已缓存字段数。 */
    ccx_int element_pending[CCX_MAX_ELEMENT_NODES + 1];   /* 续接单元字段缓存。 */
    int section_needs_data;                               /* 截面是否需要面积/厚度行。 */
    int section_data_optional;                            /* 轴对称截面厚度行是否可省略。 */
    double section_offset;                                /* 当前 *SOLID SECTION 或 *SHELL SECTION 的 OFFSET。 */
    double expansion_zero;                                /* 当前 *EXPANSION 的 ZERO 参考温度。 */
    char section_elset[CCX_NAME_MAX];                     /* 当前截面单元集合名。 */
    char section_material[CCX_NAME_MAX];                  /* 当前截面材料名。 */
    int node_file_seen;                                   /* 是否已出现 *NODE FILE。 */
    int el_file_seen;                                     /* 是否已出现 *EL FILE。 */
    int node_print_seen;                                  /* 是否已出现 *NODE PRINT。 */
    int el_print_seen;                                    /* 是否已出现 *EL PRINT。 */
    ccx_int equation_expected;                            /* 当前方程期待的总项数，0 表示等待下一方程。 */
    ccx_int equation_collected;                           /* 当前方程已读取的项数。 */
    CcxMpcTerm equation_terms[CCX_EQUATION_TERM_MAX];     /* 当前方程项缓存。 */
    ccx_int equation_in_block;                            /* 当前 *EQUATION 块完成的方程数。 */
    ccx_int active_surface;                               /* 当前 *SURFACE 索引，无则为 -1。 */
    ccx_int active_interaction;                           /* 当前接触相互作用索引，无则为 -1。 */
    int surface_behavior_mode;                            /* 当前 *SURFACE BEHAVIOR：1 线性，2 HARD，3 指数。 */
    char contact_interaction[CCX_NAME_MAX];                /* 当前接触对引用的相互作用名。 */
    char tie_name[CCX_NAME_MAX];                          /* 当前绑定名称。 */
    double tie_tolerance;                                 /* 当前绑定位置容差，0 表示自动。 */
    int tie_adjust;                                       /* 当前绑定是否调整从节点到主面。 */
    ccx_int coupling_ref_node;                            /* *COUPLING 参考节点索引。 */
    ccx_int coupling_surface;                             /* *COUPLING 引用的面索引。 */
    int coupling_pending;                                 /* 是否等待紧随的 *KINEMATIC。 */
    int kinematic_dofs[3];                                /* *KINEMATIC 选择的行进方向自由度。 */
    char coupling_name[CCX_NAME_MAX];                     /* *COUPLING 约束名。 */
    char property_elset[CCX_NAME_MAX];                    /* 当前 SPRING 或 DASHPOT 属性的单元集合名。 */
    int connection_has_dofs;                              /* SPRING1/2、DASHPOT1/2 是否已读自由度行。 */
    int connection_dof1;                                  /* 当前连接单元第一方向自由度。 */
    int connection_dof2;                                  /* 当前连接单元第二方向自由度。 */
    int connection_completed;                             /* 当前连接属性是否已写入模型。 */
    int beam_dims_read;                                   /* 梁截面尺寸行是否已读。 */
    int beam_shape;                                       /* 当前梁截面形状：1 矩形，2 圆，3 管，4 箱。 */
    double beam_dim1;                                     /* 梁截面局部 1 方向尺寸。 */
    double beam_dim2;                                     /* 梁截面局部 2 方向尺寸。 */
    double beam_offset1;                                  /* 当前梁截面局部 1 方向 OFFSET1。 */
    double beam_offset2;                                  /* 当前梁截面局部 2 方向 OFFSET2。 */
    double beam_params[6];                                /* 当前梁截面参数数组。 */
    double beam_axis[3];                                  /* 梁截面局部 1 方向参考向量。 */
    int shell_nodal_thickness;                            /* 当前 *SHELL SECTION 是否带 NODAL THICKNESS。 */
    ccx_int active_amplitude;                             /* 当前振幅索引，无则为 -1。 */
    ccx_int load_amplitude;                               /* 当前载荷块的振幅索引，无则为 -1。 */
    ccx_int boundary_amplitude;                           /* 当前 *BOUNDARY 的振幅索引，无则为 -1。 */
    int initial_condition_type;                           /* 0 温度，1 位移，2 速度。 */
    int hyperelastic_model;                               /* 当前 *HYPERELASTIC 模型编号。 */
    int hyperelastic_order;                               /* 当前 Ogden 或多项式阶数。 */
    int hyperelastic_required;                            /* 当前 *HYPERELASTIC 需要的总字段数。 */
    int hyperelastic_pending_count;                       /* 已累计的 *HYPERELASTIC 字段数。 */
    double hyperelastic_pending[12];                      /* 跨行累计的 *HYPERELASTIC 字段。 */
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
           ccx_names_equal(state->last_keyword, "*DENSITY") ||
           ccx_names_equal(state->last_keyword, "*PLASTIC") ||
           ccx_names_equal(state->last_keyword, "*CYCLIC HARDENING") ||
           ccx_names_equal(state->last_keyword, "*HYPERELASTIC") ||
           ccx_names_equal(state->last_keyword, "*CREEP");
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
    case BLOCK_NODE_FILE:
    case BLOCK_EL_FILE:
    case BLOCK_DLOAD:
    case BLOCK_DSLOAD:
    case BLOCK_TEMPERATURE:
    case BLOCK_INITIAL_CONDITIONS:
    case BLOCK_SURFACE:
    case BLOCK_KINEMATIC:
    case BLOCK_NODAL_THICKNESS:
        if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_EL_PRINT:
        if (state->block_data_count == 0 &&
            state->spec->el_print_frequency != 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*EL PRINT 缺少输出分量行");
            status = state->error->code;
        }
        break;
    case BLOCK_NODE_PRINT:
        if (state->block_data_count == 0 &&
            state->spec->node_print_frequency != 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*NODE PRINT 缺少输出分量行");
            status = state->error->code;
        }
        break;
    case BLOCK_DENSITY:
    case BLOCK_FREQUENCY:
    case BLOCK_BUCKLE:
    case BLOCK_DYNAMIC:
    case BLOCK_FRICTION:
    case BLOCK_CONTACT_PAIR:
    case BLOCK_TIE:
        if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 需要且只能有一行数据",
                          state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_ELASTIC:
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
    case BLOCK_SURFACE_BEHAVIOR:
        if (state->surface_behavior_mode == 2 ||
            state->surface_behavior_mode == 4) {
            if (state->block_data_count != 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "PRESSURE-OVERCLOSURE=HARD/TIED 不接受数据行");
                status = state->error->code;
            }
        } else if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "PRESSURE-OVERCLOSURE=LINEAR/EXPONENTIAL "
                          "需要且只能有一行数据");
            status = state->error->code;
        }
        break;
    case BLOCK_PLASTIC:
    case BLOCK_CYCLIC_HARDENING:
    case BLOCK_CREEP:
    case BLOCK_AMPLITUDE:
        if (state->block_data_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少数据行", state->last_keyword);
            status = state->error->code;
        }
        break;
    case BLOCK_SOLID_SECTION:
        if (state->section_data_optional) {
            if (state->block_data_count > 1) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "*SOLID SECTION 轴对称截面最多一行厚度数据");
                status = state->error->code;
            } else if (state->block_data_count == 0) {
                status = ccx_model_add_section_full(
                    state->model, state->section_elset,
                    state->section_material, 1.0, state->section_offset,
                    state->error);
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
    case BLOCK_SHELL_SECTION:
        if (state->block_data_count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*SHELL SECTION 需要且只能有一行厚度数据");
            status = state->error->code;
        }
        break;
    case BLOCK_EQUATION:
        if (state->equation_expected != 0 || state->equation_in_block == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "*EQUATION 数据不完整或没有方程");
            status = state->error->code;
        }
        break;
    case BLOCK_COUPLING:
    case BLOCK_SPRING:
    case BLOCK_DASHPOT:
        if (state->block == BLOCK_SPRING || state->block == BLOCK_DASHPOT) {
            if (!state->connection_completed) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "关键字 %s 缺少完整的属性数据",
                              state->last_keyword);
                status = state->error->code;
            }
        }
        break;
    case BLOCK_MATERIAL:
    case BLOCK_STEP:
    case BLOCK_STATIC:
    case BLOCK_SURFACE_INTERACTION:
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
        !state->spec->el_file_s && !state->spec->el_file_e &&
        !state->spec->el_file_peeq && !state->spec->el_file_ener) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*EL FILE 的输出项必须包含 S、E、PEEQ 或 ENER");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_NODE_FILE &&
        !state->spec->node_file_u && !state->spec->node_file_rot &&
        !state->spec->node_file_rf &&
        !state->spec->node_file_v) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*NODE FILE 的输出项必须包含 U、ROT、V 或 RF");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_NODE_PRINT &&
        state->spec->node_print_frequency != 0.0 &&
        !state->spec->node_print_u && !state->spec->node_print_rot &&
        !state->spec->node_print_nt && !state->spec->node_print_rf &&
        !state->spec->node_print_v) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*NODE PRINT 的输出项必须包含 U、ROT、NT、V 或 RF");
        status = state->error->code;
    }
    if (status == CCX_OK && state->block == BLOCK_KINEMATIC) {
        const CcxSurface *surface;
        const CcxNode *ref_node;
        int d;
        int node_pos;
        surface = &state->model->surfaces[state->coupling_surface];
        ref_node = &state->model->nodes[state->coupling_ref_node];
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
                        terms[term_count].node_index = state->coupling_ref_node;
                        terms[term_count].dof = 5;
                        terms[term_count].coefficient = -r[2];
                        ++term_count;
                    }
                    if (r[1] != 0.0) {
                        terms[term_count].node_index = state->coupling_ref_node;
                        terms[term_count].dof = 6;
                        terms[term_count].coefficient = r[1];
                        ++term_count;
                    }
                } else if (d == 1) {
                    if (r[0] != 0.0) {
                        terms[term_count].node_index = state->coupling_ref_node;
                        terms[term_count].dof = 6;
                        terms[term_count].coefficient = -r[0];
                        ++term_count;
                    }
                    if (r[2] != 0.0) {
                        terms[term_count].node_index = state->coupling_ref_node;
                        terms[term_count].dof = 4;
                        terms[term_count].coefficient = r[2];
                        ++term_count;
                    }
                } else {
                    if (r[1] != 0.0) {
                        terms[term_count].node_index = state->coupling_ref_node;
                        terms[term_count].dof = 4;
                        terms[term_count].coefficient = -r[1];
                        ++term_count;
                    }
                    if (r[0] != 0.0) {
                        terms[term_count].node_index = state->coupling_ref_node;
                        terms[term_count].dof = 5;
                        terms[term_count].coefficient = r[0];
                        ++term_count;
                    }
                }
                if (term_count >= 2) {
                    status = ccx_model_add_equation(state->model, terms,
                                                    term_count, state->error);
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
 * 解析一行单元集合成员，允许一行列出多个单元号。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int parse_elset_data(CcxParserState *state, char *fields[], int count)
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
 * 为指定节点添加自由度约束并保存指定位移值与振幅索引。
 * state：解析器状态；node_index：节点索引；first_dof：起始自由度；
 * last_dof：终止自由度；value：指定位移值。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int apply_boundary(CcxParserState *state, ccx_int node_index,
                          int first_dof, int last_dof, double value)
{
    int status;

    status = ccx_model_add_constraint(state->model, node_index, first_dof,
                                      last_dof, value,
                                      state->boundary_amplitude, state->error);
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
    double prescribed = 0.0;
    int status;

    if (count < 2 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 数据行需要 节点或集合,起始自由度[,终止自由度[,数值]]");
        return state->error->code;
    }
    if (count == 4) {
        if (!ccx_parse_double(fields[3], &prescribed)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 指定位移数值无效");
            return state->error->code;
        }
        if (!isfinite(prescribed)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 指定位移数值必须为有限数");
            return state->error->code;
        }
    }
    if (!ccx_parse_int64(fields[1], &first_value) ||
        (count >= 3 && !ccx_parse_int64(fields[2], &last_value))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 自由度编号无效");
        return state->error->code;
    }
    if (count == 2) {
        last_value = first_value;
    }
    if (first_value < 1 || first_value > 6 ||
        last_value < first_value || last_value > 6) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 自由度范围必须位于 1 到 6");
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
        return apply_boundary(state, node_index, first_dof, last_dof,
                              prescribed);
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
        status = apply_boundary(state, node_index, first_dof, last_dof,
                                prescribed);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析一行 *ELASTIC 数据：弹性模量和泊松比，可选温度列。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 * 两字段行定义常值弹性常数；三字段行定义温度相关数据点，要求数据点温度
 * 严格递增且同一 *ELASTIC 块内不能混用常值行和温度相关行。
 */
static int parse_elastic_data(CcxParserState *state, char *fields[], int count)
{
    const CcxMaterial *material;
    double young;
    double poisson;
    double temperature;
    int status;

    if (count < 2 || count > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 需要 E,nu 或 E,nu,温度");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &young) ||
        !ccx_parse_double(fields[1], &poisson) ||
        (count == 3 && !ccx_parse_double(fields[2], &temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 参数必须为有限数");
        return state->error->code;
    }
    if (state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 前缺少 *MATERIAL");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (state->block_data_count == 0 && material->elastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料弹性常数重复定义：%s", material->name);
        return state->error->code;
    }
    if (count == 2) {
        if (material->elastic_temperature_dependent) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料不能混合常值和温度相关弹性数据：%s",
                          material->name);
            return state->error->code;
        }
        status = ccx_model_set_elastic(state->model, state->active_material,
                                       young, poisson, state->error);
    } else {
        status = ccx_model_add_elastic_point(
            state->model, state->active_material, young, poisson,
            temperature, state->error);
    }
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *HEADING 标题文本。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：总是返回 CCX_OK；标题内容不参与力学模型，仅作为输入元数据被读取。
 */
static int parse_heading_data(CcxParserState *state, char *fields[], int count)
{
    (void)state;
    (void)fields;
    (void)count;
    return CCX_OK;
}

/*
 * 解析一行 *PLASTIC 数据：屈服应力、等效塑性应变和可选温度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或数值无效返回相应错误码。
 * count 为 2 表示无温度列常值曲线，为 3 表示第三个字段为温度。
 */
static int parse_plastic_data(CcxParserState *state, char *fields[], int count)
{
    double yield_stress;
    double plastic_strain;
    double temperature = 0.0;
    int status;

    if (count > 3) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*PLASTIC 每行最多三个字段：屈服应力,等效塑性应变[,温度]");
        return state->error->code;
    }
    if (count < 2 || !ccx_parse_double(fields[0], &yield_stress) ||
        !ccx_parse_double(fields[1], &plastic_strain) ||
        (count == 3 && !ccx_parse_double(fields[2], &temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PLASTIC 需要屈服应力、等效塑性应变和可选温度三个有限数");
        return state->error->code;
    }
    status = ccx_model_add_plastic_point_temperature(
        state->model, state->active_material, yield_stress, plastic_strain,
        temperature, count == 3, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *CYCLIC HARDENING 数据：屈服应力、等效塑性应变和可选温度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或数值无效返回相应错误码。
 * count 为 2 表示无温度列常值曲线，为 3 表示第三个字段为温度。
 */
static int parse_cyclic_data(CcxParserState *state, char *fields[], int count)
{
    double yield_stress;
    double plastic_strain;
    double temperature = 0.0;
    int status;

    if (count > 3) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CYCLIC HARDENING 每行最多三个字段：屈服应力,等效塑性应变[,温度]");
        return state->error->code;
    }
    if (count < 2 || !ccx_parse_double(fields[0], &yield_stress) ||
        !ccx_parse_double(fields[1], &plastic_strain) ||
        (count == 3 && !ccx_parse_double(fields[2], &temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 需要屈服应力、等效塑性应变和可选温度三个有限数");
        return state->error->code;
    }
    status = ccx_model_add_cyclic_point_temperature(
        state->model, state->active_material, yield_stress, plastic_strain,
        temperature, count == 3, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *CREEP 的 Norton 蠕变数据：A、n、可选 m 和可选温度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量或数值无效返回相应错误码。
 * count 为 2 时 m 按 0 处理；count 为 3 时第三个字段为 m；
 * count 为 4 时第三、四个字段为 m 和温度。支持多行温度相关数据。
 */
static int parse_creep_data(CcxParserState *state, char *fields[], int count)
{
    double a;
    double n;
    double m = 0.0;
    double temperature = 0.0;
    int status;

    if (count > 4) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CREEP 每行最多四个字段：A,n[,m[,温度]]");
        return state->error->code;
    }
    if (count < 2 || !ccx_parse_double(fields[0], &a) ||
        !ccx_parse_double(fields[1], &n) ||
        (count >= 3 && !ccx_parse_double(fields[2], &m)) ||
        (count == 4 && !ccx_parse_double(fields[3], &temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CREEP 需要 A、n 和可选 m、温度有限数");
        return state->error->code;
    }
    status = ccx_model_add_creep_point(
        state->model, state->active_material, a, n, m, temperature,
        count == 4, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行或多行 *HYPERELASTIC 模型数据并累计到模型参数。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式、温度依赖、字段数量或数值无效返回错误码。
 * 当累计字段达到当前模型所需数量时调用相应模型设置函数；
 * N=3 的多项式或 Ogden 模型可分两行给出数据。
 */
static int parse_hyperelastic_data(CcxParserState *state, char *fields[],
                                   int count)
{
    double parameters[6];
    double coefficients[9];
    double mu[3];
    double alpha[3];
    double d[3];
    double value;
    int coefficient_count;
    int i;
    int status;

    if (state->hyperelastic_pending_count + count >
        state->hyperelastic_required) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "当前实现只支持无温度依赖的 *HYPERELASTIC 数据");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        if (!ccx_parse_double(fields[i], &value)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERELASTIC 参数必须为有限数");
            return state->error->code;
        }
        state->hyperelastic_pending[state->hyperelastic_pending_count + i] =
            value;
    }
    state->hyperelastic_pending_count += count;
    if (state->hyperelastic_pending_count != state->hyperelastic_required) {
        return CCX_OK;
    }
    memset(parameters, 0, sizeof(parameters));
    memset(coefficients, 0, sizeof(coefficients));
    memset(mu, 0, sizeof(mu));
    memset(alpha, 0, sizeof(alpha));
    memset(d, 0, sizeof(d));
    switch (state->hyperelastic_model) {
    case 1:
    case 2:
    case 3:
    case 4:
        for (i = 0; i < state->hyperelastic_required; ++i) {
            parameters[i] = state->hyperelastic_pending[i];
        }
        status = ccx_model_set_hyperelastic(
            state->model, state->active_material,
            state->hyperelastic_model, parameters,
            state->hyperelastic_required, state->error);
        break;
    case 5:
        for (i = 0; i < state->hyperelastic_order; ++i) {
            mu[i] = state->hyperelastic_pending[2 * i];
            alpha[i] = state->hyperelastic_pending[2 * i + 1];
            d[i] = state->hyperelastic_pending[2 * state->hyperelastic_order + i];
        }
        status = ccx_model_set_hyperelastic_ogden(
            state->model, state->active_material,
            state->hyperelastic_order, mu, alpha, d, state->error);
        break;
    case 6:
        coefficient_count = (state->hyperelastic_order == 2) ? 5 : 9;
        for (i = 0; i < coefficient_count; ++i) {
            coefficients[i] = state->hyperelastic_pending[i];
        }
        for (i = 0; i < state->hyperelastic_order; ++i) {
            d[i] = state->hyperelastic_pending[coefficient_count + i];
        }
        status = ccx_model_set_hyperelastic_polynomial(
            state->model, state->active_material,
            state->hyperelastic_order, 0, coefficients, d, state->error);
        break;
    case 7:
        coefficients[0] = state->hyperelastic_pending[0];
        if (state->hyperelastic_order >= 2) {
            coefficients[2] = state->hyperelastic_pending[1];
        }
        if (state->hyperelastic_order >= 3) {
            coefficients[5] = state->hyperelastic_pending[2];
        }
        for (i = 0; i < state->hyperelastic_order; ++i) {
            d[i] = state->hyperelastic_pending[state->hyperelastic_order + i];
        }
        status = ccx_model_set_hyperelastic_polynomial(
            state->model, state->active_material,
            state->hyperelastic_order, 1, coefficients, d, state->error);
        break;
    default:
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "内部超弹性模型编号无效");
        status = state->error->code;
        break;
    }
    stamp_error_line(state);
    return status;
}

/*
 * 解析一行 *AMPLITUDE 数据：由一个或多个时间-比例数据对组成。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数、时间顺序或数值无效返回相应错误码。
 */
static int parse_amplitude_data(CcxParserState *state, char *fields[],
                                int count)
{
    double time;
    double value;
    int i;
    int status;

    if (count < 2 || count % 2 != 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*AMPLITUDE 数据行需要成对的时间、比例值");
        return state->error->code;
    }
    for (i = 0; i < count; i += 2) {
        if (!ccx_parse_double(fields[i], &time) ||
            !ccx_parse_double(fields[i + 1], &value)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*AMPLITUDE 数据必须为有限数");
            return state->error->code;
        }
        status = ccx_model_add_amplitude_point(
            state->model, state->active_amplitude, time, value,
            state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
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
    if (dof_value < 1 || dof_value > 6) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 自由度必须为 1 到 6");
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
        if (status == CCX_OK) {
            state->model->loads[state->model->load_count - 1].amplitude_index =
                state->load_amplitude;
        }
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
        if (status == CCX_OK) {
            state->model->loads[state->model->load_count - 1].amplitude_index =
                state->load_amplitude;
        }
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
 * 解析 *EXPANSION 的一行数据：热膨胀系数，可选温度列。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 一字段行定义常热膨胀系数；两字段行定义温度相关数据点，要求温度严格递增
 * 且同一 *EXPANSION 块内不能混用常值行和温度相关行。
 */
static int parse_expansion_data(CcxParserState *state, char *fields[], int count)
{
    const CcxMaterial *material;
    double expansion;
    double temperature;
    int status;

    if (count < 1 || count > 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION 需要 alpha 或 alpha,温度");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &expansion) ||
        (count == 2 && !ccx_parse_double(fields[1], &temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION 参数必须为有限数");
        return state->error->code;
    }
    if (state->active_material < 0 ||
        state->active_material >= state->model->material_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EXPANSION 前缺少 *MATERIAL");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (state->block_data_count == 0 && material->expansion_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料热膨胀重复定义：%s", material->name);
        return state->error->code;
    }
    if (count == 1) {
        if (material->expansion_temperature_dependent) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料不能混合常值和温度相关热膨胀数据：%s",
                          material->name);
            return state->error->code;
        }
        status = ccx_model_set_expansion(state->model,
                                         state->active_material, expansion,
                                         state->expansion_zero,
                                         state->error);
    } else {
        status = ccx_model_add_expansion_point(
            state->model, state->active_material, expansion, temperature,
            state->expansion_zero, state->error);
    }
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
 * 为一个具体单元添加 *DLOAD 记录，按单元类别解释载荷标签。
 * state：解析器状态；element：目标单元；label：载荷标签；face：P1..P6 中的面号，
 * P 为 0；magnitude：载荷幅值；direction：GRAV 方向；gravity：是否为重力；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int add_dload_for_element(CcxParserState *state, const CcxElement *element,
                                 const char *label, int face, double magnitude,
                                 const double direction[3], int gravity,
                                 CcxError *error)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    int status;

    if (info == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷目标单元类型无效");
        return error->code;
    }
    if (gravity) {
        status = ccx_model_add_gravity(state->model, element, magnitude,
                                       direction, error);
        if (status != CCX_OK) {
            stamp_error_line(state);
        }
        return status;
    }
    if (ccx_names_equal(label, "P")) {
        if (info->category != CCX_CATEGORY_SHELL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, state->line,
                          "标签 P 只用于壳单元");
            return error->code;
        }
        status = ccx_model_add_shell_pressure(state->model, element, magnitude,
                                              error);
        if (status != CCX_OK) {
            stamp_error_line(state);
        }
        return status;
    }
    if (info->category == CCX_CATEGORY_BEAM) {
        if (face != 1 && face != 2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, state->line,
                          "梁单元只支持 P1 和 P2 分布载荷");
            return error->code;
        }
        status = ccx_model_add_beam_pressure(state->model, element, face,
                                             magnitude, error);
        if (status != CCX_OK) {
            stamp_error_line(state);
        }
        return status;
    }
    if (info->category != CCX_CATEGORY_SOLID) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, state->line,
                      "该单元类别不支持 *DLOAD 标签 %s", label);
        return error->code;
    }
    status = ccx_model_add_pressure(state->model, element, face, magnitude,
                                    error);
    if (status != CCX_OK) {
        stamp_error_line(state);
    }
    return status;
}

/*
 * 把一个已解析的 *DLOAD 载荷记录施加到单个单元并关联当前振幅。
 * state：解析器状态；element：目标单元；centrifugal：1 表示 CENTRIF 离心载荷；
 * label：载荷标签；face：面号；magnitude：幅值；direction：GRAV 方向；
 * gravity：1 表示 GRAV；omega_squared：离心角速度平方；center：旋转轴参考点；
 * axis：旋转轴方向向量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码并补记输入行号。
 */
static int apply_dload_to_element(CcxParserState *state,
                                  const CcxElement *element, int centrifugal,
                                  const char *label, int face, double magnitude,
                                  const double direction[3], int gravity,
                                  double omega_squared, const double center[3],
                                  const double axis[3])
{
    int status;

    if (centrifugal) {
        status = ccx_model_add_centrifugal(state->model, element,
                                           omega_squared, center, axis,
                                           state->error);
        if (status != CCX_OK) {
            stamp_error_line(state);
            return status;
        }
    } else {
        status = add_dload_for_element(state, element, label, face, magnitude,
                                       direction, gravity, state->error);
        if (status != CCX_OK) {
            return status;
        }
    }
    state->model->dloads[state->model->dload_count - 1].amplitude_index =
        state->load_amplitude;
    return CCX_OK;
}

/*
 * 解析 *DLOAD 一行数据，支持实体 P1..P6、壳 P、梁 P1/P2、GRAV 重力和
 * CENTRIF 离心体力。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_dload_data(CcxParserState *state, char *fields[], int count)
{
    const char *label;
    ccx_int target_id;
    ccx_int element_index;
    ccx_int set_index;
    double magnitude = 0.0;
    double direction[3] = {0.0, 0.0, 0.0};
    double omega_squared = 0.0;
    double center[3] = {0.0, 0.0, 0.0};
    double axis[3] = {0.0, 0.0, 0.0};
    int gravity = 0;
    int centrifugal;
    int face = 0;
    int status;
    size_t i;
    int is_shell_pressure;
    const CcxElement *element;

    if (count < 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 数据行需要 单元或集合,类型,...");
        return state->error->code;
    }
    label = fields[1];
    centrifugal = ccx_names_equal(label, "CENTRIF");
    if (centrifugal) {
        if (count != 9 ||
            !ccx_parse_double(fields[2], &omega_squared) ||
            !ccx_parse_double(fields[3], &center[0]) ||
            !ccx_parse_double(fields[4], &center[1]) ||
            !ccx_parse_double(fields[5], &center[2]) ||
            !ccx_parse_double(fields[6], &axis[0]) ||
            !ccx_parse_double(fields[7], &axis[1]) ||
            !ccx_parse_double(fields[8], &axis[2])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD CENTRIF 需要 9 个有限数字字段："
                          "单元或集合,CENTRIF,ω²,x0,y0,z0,ax,ay,az");
            return state->error->code;
        }
        if (!(omega_squared > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD CENTRIF 的 ω² 必须为正的有限数");
            return state->error->code;
        }
        if (state->spec->has_dynamic) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*DLOAD CENTRIF 不支持动力分析");
            return state->error->code;
        }
    } else if (count < 3 || !ccx_parse_double(fields[2], &magnitude)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 数据行需要 单元或集合,类型,幅值");
        return state->error->code;
    }
    gravity = ccx_names_equal(label, "GRAV");
    is_shell_pressure = ccx_names_equal(label, "P");
    if (gravity) {
        if (count != 6 ||
            !ccx_parse_double(fields[3], &direction[0]) ||
            !ccx_parse_double(fields[4], &direction[1]) ||
            !ccx_parse_double(fields[5], &direction[2])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD GRAV 需要 集合或单元,GRAV,幅值,dx,dy,dz");
            return state->error->code;
        }
    } else if (!centrifugal && count == 3 &&
               (label[0] == 'P' || label[0] == 'p') &&
               label[1] >= '1' && label[1] <= '6' && label[2] == '\0') {
        face = label[1] - '0';
    } else if (!centrifugal && !(is_shell_pressure && count == 3)) {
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
        status = apply_dload_to_element(state, element, centrifugal, label,
                                        face, magnitude, direction, gravity,
                                        omega_squared, center, axis);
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
        status = apply_dload_to_element(state, element, centrifugal, label,
                                        face, magnitude, direction, gravity,
                                        omega_squared, center, axis);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *DSLOAD 一行数据：表面名,P,压力值。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 只支持载荷标签 P（大小写不敏感）；其他标签按未支持报错。压力和表面校验
 * 由 ccx_model_add_surface_pressure 完成，并把逐单元压力记录关联当前振幅。
 */
static int parse_dsload_data(CcxParserState *state, char *fields[], int count)
{
    const char *label;
    ccx_int surface_index;
    double pressure;
    int status;

    if (count < 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DSLOAD 数据行需要 表面名,P,压力值");
        return state->error->code;
    }
    label = fields[1];
    if (!ccx_names_equal(label, "P")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DSLOAD 不支持载荷标签 %s（只支持 P）", label);
        return state->error->code;
    }
    if (count != 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DSLOAD 数据行需要且只能有 3 个字段：表面名,P,压力值");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[2], &pressure) || !isfinite(pressure)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DSLOAD 压力值必须为有限数");
        return state->error->code;
    }
    surface_index = ccx_model_find_surface(state->model, fields[0]);
    if (surface_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DSLOAD 引用了不存在的表面：%s", fields[0]);
        return state->error->code;
    }
    status = ccx_model_add_surface_pressure(state->model, surface_index,
                                            pressure, state->load_amplitude,
                                            state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
    }
    return status;
}

/*
 * 解析 *EL PRINT 的一行输出分量并登记 S、E、PEEQ 或 CENT 输出请求。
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
 * 解析 *BEAM SECTION 的截面尺寸行或方向向量行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_beam_section_data(CcxParserState *state, char *fields[],
                                   int count)
{
    if (!state->beam_dims_read) {
        int required;
        int i;

        if (state->beam_shape == 1 || state->beam_shape == 2) {
            required = (count == 1) ? 1 : 2;
        } else if (state->beam_shape == 3) {
            required = 2;
        } else {
            required = 6;
        }
        if (count < required ||
            (state->beam_shape >= 3 && count != required) ||
            count > required) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BEAM SECTION SECTION=%s 需要 %d 个截面参数",
                          state->beam_shape == 3 ? "PIPE" :
                          state->beam_shape == 4 ? "BOX" : "RECT/CIRC",
                          required);
            return state->error->code;
        }
        for (i = 0; i < count; ++i) {
            if (!ccx_parse_double(fields[i], &state->beam_params[i]) ||
                !(state->beam_params[i] > 0.0) ||
                !isfinite(state->beam_params[i])) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*BEAM SECTION 截面参数必须为正的有限数");
                return state->error->code;
            }
        }
        if (count == 1) {
            state->beam_params[1] = state->beam_params[0];
        }
        state->beam_dim1 = state->beam_params[0];
        state->beam_dim2 = state->beam_params[1];
        state->beam_dims_read = 1;
        return CCX_OK;
    }
    if (count != 3 ||
        !ccx_parse_double(fields[0], &state->beam_axis[0]) ||
        !ccx_parse_double(fields[1], &state->beam_axis[1]) ||
        !ccx_parse_double(fields[2], &state->beam_axis[2])) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BEAM SECTION 方向行需要三个有限数");
        return state->error->code;
    }
    return CCX_OK;
}

/*
 * 解析 *SHELL SECTION 的厚度行并立即建立壳截面。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_shell_section_data(CcxParserState *state, char *fields[],
                                    int count)
{
    double thickness;
    int status;

    if (count != 1 || !ccx_parse_double(fields[0], &thickness) ||
        !(thickness > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SHELL SECTION 需要且只能给出正的厚度");
        return state->error->code;
    }
    status = ccx_model_add_shell_section_nodal_offset(
        state->model, state->section_elset, state->section_material,
        thickness, state->shell_nodal_thickness, state->section_offset,
        state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *NODAL THICKNESS 数据行：节点号或节点集、壳厚度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 仅支持壳使用的单厚度形式；多于一个厚度值按未支持的梁节点厚度格式报错。
 */
static int parse_nodal_thickness_data(CcxParserState *state, char *fields[],
                                      int count)
{
    ccx_int token_id;
    ccx_int node_index;
    ccx_int set_index;
    double thickness;
    int status;
    size_t i;

    if (count < 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODAL THICKNESS 数据行需要 节点或集合,厚度");
        return state->error->code;
    }
    if (count > 2) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*NODAL THICKNESS 只支持壳的单厚度形式；"
                      "梁节点厚度多值格式未支持");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[1], &thickness) ||
        !(thickness > 0.0) || !isfinite(thickness)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODAL THICKNESS 厚度必须为正的有限数");
        return state->error->code;
    }
    if (ccx_parse_int64(fields[0], &token_id)) {
        node_index = ccx_model_find_node(state->model, token_id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODAL THICKNESS 引用了不存在的节点：%" PRId64,
                          token_id);
            return state->error->code;
        }
        return ccx_model_set_nodal_thickness(state->model, node_index,
                                             thickness, state->error);
    }
    set_index = ccx_model_find_node_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODAL THICKNESS 引用了不存在的节点集合：%s",
                      fields[0]);
        return state->error->code;
    }
    if (state->model->node_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODAL THICKNESS 引用的节点集合为空：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->node_sets[set_index].count; ++i) {
        node_index = ccx_model_find_node(
            state->model, state->model->node_sets[set_index].ids[i]);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "*NODAL THICKNESS 节点集合引用了不存在的节点");
            return state->error->code;
        }
        status = ccx_model_set_nodal_thickness(state->model, node_index,
                                               thickness, state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *EQUATION 的项数行和方程项数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_equation_data(CcxParserState *state, char *fields[],
                               int count)
{
    int i;
    ccx_int value;
    ccx_int node_index;
    ccx_int dof_value;
    double coefficient;
    int status;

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
        state->equation_terms[state->equation_collected].node_index = node_index;
        state->equation_terms[state->equation_collected].dof = (int)dof_value;
        state->equation_terms[state->equation_collected].coefficient = coefficient;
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
 * 解析 *SURFACE 的单元面或节点面数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 单元面数据行为“单元或集合,面标签”；节点面数据行为节点号或节点集合名。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_surface_data(CcxParserState *state, char *fields[], int count)
{
    CcxSurface *surface = &state->model->surfaces[state->active_surface];
    ccx_int token_id;
    ccx_int element_index;
    ccx_int set_index;
    ccx_int face_value;
    ccx_int node_indices[CCX_MAX_ELEMENT_NODES];
    int face;
    int face_node_count;
    int status;
    size_t i;
    const char *label;
    const CcxElement *element;

    if (surface->type == CCX_SURFACE_NODE) {
        if (count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "节点面每行需要一个节点号或节点集合名");
            return state->error->code;
        }
        if (ccx_parse_int64(fields[0], &token_id)) {
            ccx_int node_index = ccx_model_find_node(state->model, token_id);
            if (node_index == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "节点面引用了不存在的节点：%" PRId64,
                              token_id);
                return state->error->code;
            }
            status = ccx_model_add_surface_node(
                state->model, state->active_surface, node_index,
                state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
            }
            return status;
        }
        set_index = ccx_model_find_node_set(state->model, fields[0]);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "节点面引用了不存在的节点集合：%s", fields[0]);
            return state->error->code;
        }
        for (i = 0;
             i < (size_t)state->model->node_sets[set_index].count; ++i) {
            ccx_int node_index = ccx_model_find_node(
                state->model, state->model->node_sets[set_index].ids[i]);
            if (node_index == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "节点集合引用了不存在的节点：%" PRId64,
                              state->model->node_sets[set_index].ids[i]);
                return state->error->code;
            }
            status = ccx_model_add_surface_node(
                state->model, state->active_surface, node_index,
                state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
                return status;
            }
        }
        return CCX_OK;
    }
    if (count != 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE 需要 单元或集合,面标签");
        return state->error->code;
    }
    label = fields[1];
    if ((label[0] != 'S' && label[0] != 's') ||
        !ccx_parse_int64(label + 1, &face_value) ||
        face_value < 1 || face_value > 100) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE 面标签必须为 S1、S2 等格式");
        return state->error->code;
    }
    face = (int)face_value;
    if (ccx_parse_int64(fields[0], &token_id)) {
        element_index = ccx_model_find_element(state->model, token_id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE 引用了不存在的单元：%" PRId64, token_id);
            return state->error->code;
        }
        element = &state->model->elements[element_index];
        status = ccx_model_element_face_nodes(state->model, element, face,
                                              node_indices, &face_node_count,
                                              state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_model_add_surface_face(
            state->model, state->active_surface, element_index, face,
            node_indices, face_node_count, state->error);
        if (status != CCX_OK) {
            stamp_error_line(state);
        }
        return status;
    }
    set_index = ccx_model_find_element_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE 引用了不存在的单元集合：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            state->model, state->model->element_sets[set_index].ids[i]);
        element = &state->model->elements[element_index];
        status = ccx_model_element_face_nodes(state->model, element, face,
                                              node_indices, &face_node_count,
                                              state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_model_add_surface_face(
            state->model, state->active_surface, element_index, face,
            node_indices, face_node_count, state->error);
        if (status != CCX_OK) {
            stamp_error_line(state);
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *SURFACE BEHAVIOR 的数据行：LINEAR 读取正法向刚度，
 * EXPONENTIAL 读取正的 c0 和 p0，HARD 不接受数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int parse_surface_behavior_data(CcxParserState *state, char *fields[],
                                       int count)
{
    double c0;
    double p0;
    double stiffness;
    int status;

    if (state->surface_behavior_mode == 2 ||
        state->surface_behavior_mode == 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD/TIED "
                      "不接受数据行");
        return state->error->code;
    }
    if (state->surface_behavior_mode == 3) {
        if (count != 2 || !ccx_parse_double(fields[0], &c0) ||
            !ccx_parse_double(fields[1], &p0) ||
            !(c0 > 0.0) || !(p0 > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL "
                          "需要正的 c0 和 p0");
            return state->error->code;
        }
        status = ccx_model_set_surface_behavior_exponential(
            state->model, state->active_interaction, c0, p0, state->error);
        stamp_error_line(state);
        return status;
    }
    if (count != 1 || !ccx_parse_double(fields[0], &stiffness) ||
        !(stiffness > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR "
                      "需要且只能给出一个正法向刚度");
        return state->error->code;
    }
    status = ccx_model_set_surface_behavior_linear(
        state->model, state->active_interaction, stiffness, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *FRICTION 的摩擦系数与可选切向罚刚度数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 数据行为“摩擦系数[,切向罚刚度]”。返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int parse_friction_data(CcxParserState *state, char *fields[], int count)
{
    double coefficient;
    double stiffness = 0.0;
    int status;

    if (count < 1 || count > 2 ||
        !ccx_parse_double(fields[0], &coefficient) ||
        !(coefficient > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FRICTION 需要摩擦系数和可选切向罚刚度");
        return state->error->code;
    }
    if (count == 2 &&
        (!ccx_parse_double(fields[1], &stiffness) || stiffness < 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FRICTION 切向罚刚度必须为非负数");
        return state->error->code;
    }
    status = ccx_model_set_friction(state->model, state->active_interaction,
                                    coefficient, stiffness, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *CONTACT PAIR 的从面和主面名称数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 数据行为“从面,主面”。返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int parse_contact_pair_data(CcxParserState *state, char *fields[],
                                   int count)
{
    ccx_int slave_surface;
    ccx_int master_surface;
    int status;

    if (count != 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PAIR 需要 从面,主面");
        return state->error->code;
    }
    slave_surface = ccx_model_find_surface(state->model, fields[0]);
    master_surface = ccx_model_find_surface(state->model, fields[1]);
    if (slave_surface == CCX_INDEX_NONE ||
        master_surface == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PAIR 引用了不存在的面");
        return state->error->code;
    }
    if (state->model->surfaces[master_surface].type !=
        CCX_SURFACE_ELEMENT) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CONTACT PAIR 主面必须为 TYPE=ELEMENT 单元面");
        return state->error->code;
    }
    status = ccx_model_add_contact_pair(
        state->model, slave_surface, master_surface,
        state->contact_interaction, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *TIE 的从面和主面名称数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 数据行为“从面,主面”。返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int parse_tie_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int slave_surface;
    ccx_int master_surface;
    int status;

    if (count != 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIE 需要 从面,主面");
        return state->error->code;
    }
    slave_surface = ccx_model_find_surface(state->model, fields[0]);
    master_surface = ccx_model_find_surface(state->model, fields[1]);
    if (slave_surface == CCX_INDEX_NONE ||
        master_surface == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIE 引用了不存在的面");
        return state->error->code;
    }
    if (state->model->surfaces[master_surface].type !=
        CCX_SURFACE_ELEMENT) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*TIE 主面必须为 TYPE=ELEMENT 单元面");
        return state->error->code;
    }
    if (state->tie_name[0] != '\0' &&
        ccx_model_find_tie(state->model, state->tie_name) !=
            CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "绑定名称重复：%s", state->tie_name);
        return state->error->code;
    }
    status = ccx_model_add_tie(state->model, state->tie_name, slave_surface,
                               master_surface, state->tie_tolerance,
                               state->tie_adjust, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *KINEMATIC 的自由度范围数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_kinematic_data(CcxParserState *state, char *fields[],
                                int count)
{
    ccx_int first;
    ccx_int last;
    int d;

    if (count < 1 || count > 2 ||
        !ccx_parse_int64(fields[0], &first) ||
        (count == 2 && !ccx_parse_int64(fields[1], &last))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*KINEMATIC 数据行需要 起始自由度[,终止自由度]");
        return state->error->code;
    }
    if (count == 1) {
        last = first;
    }
    if (first < 1 || first > 3 || last < first || last > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*KINEMATIC 自由度范围必须位于 1 到 3");
        return state->error->code;
    }
    for (d = (int)first; d <= (int)last; ++d) {
        state->kinematic_dofs[d - 1] = 1;
    }
    return CCX_OK;
}

/*
 * 返回一个单元集合首元素的单元类型信息，用于区分线性弹簧/阻尼器的数据格式。
 * state：解析器状态；elset：单元集合名。
 * 返回值：找到返回类型信息指针，失败返回 NULL 并记录错误。
 */
static const CcxElementTypeInfo *property_element_info(CcxParserState *state,
                                                       const char *elset)
{
    ccx_int set_index;
    ccx_int element_index;
    const CcxElement *element;

    set_index = ccx_model_find_element_set(state->model, elset);
    if (set_index == CCX_INDEX_NONE ||
        state->model->element_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "属性定义引用了不存在或为空的单元集合：%s", elset);
        return NULL;
    }
    element_index = ccx_model_find_element(
        state->model, state->model->element_sets[set_index].ids[0]);
    element = &state->model->elements[element_index];
    return ccx_element_type_info(element->type);
}

/*
 * 解析 *SPRING 的自由度行和刚度行，完成后写入对应弹簧单元。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_spring_data(CcxParserState *state, char *fields[], int count)
{
    const CcxElementTypeInfo *info;
    ccx_int dof_value;
    double stiffness;
    int status;
    int needs_dofs;

    info = property_element_info(state, state->property_elset);
    if (info == NULL) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (info->category != CCX_CATEGORY_SPRING) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPRING 只能赋予弹簧单元");
        return state->error->code;
    }
    needs_dofs = (info->type == CCX_ELEMENT_SPRING1 ||
                  info->type == CCX_ELEMENT_SPRING2);
    if (needs_dofs && !state->connection_has_dofs) {
        if (count < 1 || count > 2 ||
            !ccx_parse_int64(fields[0], &dof_value)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SPRING 的 SPRING1/2 需要整数自由度行");
            return state->error->code;
        }
        if (dof_value < 1 || dof_value > 6) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SPRING 自由度必须为 1 到 6");
            return state->error->code;
        }
        state->connection_dof1 = (int)dof_value;
        if (info->type == CCX_ELEMENT_SPRING2) {
            if (count != 2 || !ccx_parse_int64(fields[1], &dof_value) ||
                dof_value < 1 || dof_value > 6) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "SPRING2 需要两个 1 到 6 的自由度");
                return state->error->code;
            }
            state->connection_dof2 = (int)dof_value;
        } else {
            state->connection_dof2 = 0;
        }
        state->connection_has_dofs = 1;
        return CCX_OK;
    }
    if (count != 1 || !ccx_parse_double(fields[0], &stiffness)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPRING 需要且只能给出一个线性刚度");
        return state->error->code;
    }
    status = ccx_model_set_spring(state->model, state->property_elset,
                                  state->connection_dof1,
                                  state->connection_dof2, stiffness,
                                  state->error);
    stamp_error_line(state);
    if (status == CCX_OK) {
        state->connection_completed = 1;
    }
    return status;
}

/*
 * 解析 *DASHPOT 的自由度行和阻尼系数行，完成后写入对应阻尼器单元。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_dashpot_data(CcxParserState *state, char *fields[], int count)
{
    const CcxElementTypeInfo *info;
    ccx_int dof_value;
    double coefficient;
    int status;
    int needs_dofs;

    info = property_element_info(state, state->property_elset);
    if (info == NULL) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (info->category != CCX_CATEGORY_DASHPOT) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 只能赋予阻尼器单元");
        return state->error->code;
    }
    needs_dofs = (info->type == CCX_ELEMENT_DASHPOT1 ||
                  info->type == CCX_ELEMENT_DASHPOT2);
    if (needs_dofs && !state->connection_has_dofs) {
        if (count < 1 || count > 2 ||
            !ccx_parse_int64(fields[0], &dof_value) ||
            dof_value < 1 || dof_value > 6) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DASHPOT 自由度行无效");
            return state->error->code;
        }
        state->connection_dof1 = (int)dof_value;
        if (info->type == CCX_ELEMENT_DASHPOT2) {
            if (count != 2 || !ccx_parse_int64(fields[1], &dof_value) ||
                dof_value < 1 || dof_value > 6) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "DASHPOT2 需要两个 1 到 6 的自由度");
                return state->error->code;
            }
            state->connection_dof2 = (int)dof_value;
        } else {
            state->connection_dof2 = 0;
        }
        state->connection_has_dofs = 1;
        return CCX_OK;
    }
    if (count != 1 || !ccx_parse_double(fields[0], &coefficient)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 需要且只能给出一个常阻尼系数");
        return state->error->code;
    }
    status = ccx_model_set_dashpot(state->model, state->property_elset,
                                   state->connection_dof1,
                                   state->connection_dof2, coefficient,
                                   state->error);
    stamp_error_line(state);
    if (status == CCX_OK) {
        state->connection_completed = 1;
    }
    return status;
}

/*
 * 解析 *FREQUENCY 的数据行：特征值数量、可选频率下界和上界。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 */
static int parse_frequency_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int eigen_count;
    double lower = 0.0;
    double upper = 0.0;

    if (count < 1 || count > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FREQUENCY 数据行需要 1 到 3 个字段");
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[0], &eigen_count) || eigen_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FREQUENCY 特征值数量必须为正整数");
        return state->error->code;
    }
    if (count >= 2) {
        if (!ccx_parse_double(fields[1], &lower) || !isfinite(lower) ||
            lower < 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*FREQUENCY 频率下界必须为非负有限数");
            return state->error->code;
        }
    }
    if (count >= 3) {
        if (!ccx_parse_double(fields[2], &upper) || !isfinite(upper) ||
            upper < 0.0 || (upper > 0.0 && upper < lower)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*FREQUENCY 频率上界必须为非负且不小于下界");
            return state->error->code;
        }
    }
    state->spec->eigen_count = eigen_count;
    state->spec->frequency_lower = lower;
    state->spec->frequency_upper = upper;
    return CCX_OK;
}

/*
 * 解析 *BUCKLE 的数据行：屈曲因子数量和可选求解容差。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 */
static int parse_buckle_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int eigen_count;
    double tolerance = 1.0e-8;

    if (count < 1 || count > 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BUCKLE 数据行需要 1 到 2 个字段");
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[0], &eigen_count) || eigen_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BUCKLE 屈曲因子数量必须为正整数");
        return state->error->code;
    }
    if (count >= 2) {
        if (!ccx_parse_double(fields[1], &tolerance) ||
            !(tolerance > 0.0) || !(tolerance < 1.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BUCKLE 容差必须位于 0 和 1 之间");
            return state->error->code;
        }
    }
    state->spec->eigen_count = eigen_count;
    state->spec->buckle_tolerance = tolerance;
    return CCX_OK;
}

/*
 * 解析 *STATIC 数据行：初始增量、总时间、最小增量和最大增量。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 */
static int parse_static_data(CcxParserState *state, char *fields[], int count)
{
    double initial = 1.0;
    double period = 1.0;
    double minimum = 1.0e-6;
    double maximum = 1.0;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 最多允许一行数据");
        return state->error->code;
    }
    if (count < 1 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 数据行需要 1 到 4 个字段");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &initial) || !(initial > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 初始增量必须为正数");
        return state->error->code;
    }
    if (count >= 2 &&
        (!ccx_parse_double(fields[1], &period) || !(period > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 分析步总时间必须为正数");
        return state->error->code;
    }
    if (count >= 3 &&
        (!ccx_parse_double(fields[2], &minimum) || !(minimum > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 最小增量必须为正数");
        return state->error->code;
    }
    if (count >= 4 &&
        (!ccx_parse_double(fields[3], &maximum) || !(maximum > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 最大增量必须为正数");
        return state->error->code;
    }
    if (maximum < minimum || initial < minimum || initial > maximum) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 初始增量必须位于最小和最大增量之间");
        return state->error->code;
    }
    state->spec->static_initial_increment = initial;
    state->spec->static_time_period = period;
    state->spec->static_min_increment = minimum;
    state->spec->static_max_increment = maximum;
    return CCX_OK;
}

/*
 * 解析 *DYNAMIC 数据行：初始增量、总时间、最小增量和最大增量。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 */
static int parse_dynamic_data(CcxParserState *state, char *fields[], int count)
{
    double initial;
    double period;
    double minimum = 0.0;
    double maximum = 0.0;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 最多允许一行数据");
        return state->error->code;
    }
    if (count < 2 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 数据行需要 2 到 4 个字段");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &initial) || !(initial > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 初始增量必须为正数");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[1], &period) || !(period > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 分析步总时间必须为正数");
        return state->error->code;
    }
    if (count >= 3 &&
        (!ccx_parse_double(fields[2], &minimum) || !(minimum > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 最小增量必须为正数");
        return state->error->code;
    }
    if (count >= 4 &&
        (!ccx_parse_double(fields[3], &maximum) || !(maximum > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 最大增量必须为正数");
        return state->error->code;
    }
    if (minimum > 0.0 && maximum > 0.0 && minimum > maximum) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 最小增量不能大于最大增量");
        return state->error->code;
    }
    if (state->spec->dynamic_explicit) {
        if (minimum == 0.0) {
            minimum = 1.0e-10;
        }
    } else if (state->spec->dynamic_direct) {
        minimum = initial;
        maximum = initial;
    } else {
        if (minimum == 0.0) {
            minimum = 1.0e-10 * period;
        }
        if (maximum == 0.0) {
            maximum = period;
        }
        if (initial > maximum) {
            initial = maximum;
        }
        if (initial < minimum) {
            initial = minimum;
        }
    }
    if (minimum > 0.0 && initial < minimum) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 初始增量小于最小增量");
        return state->error->code;
    }
    if (maximum > 0.0 && initial > maximum) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 初始增量大于最大增量");
        return state->error->code;
    }
    state->spec->dynamic_initial_increment = initial;
    state->spec->dynamic_time_period = period;
    state->spec->dynamic_min_increment = minimum;
    state->spec->dynamic_max_increment = maximum;
    state->spec->step_time = period;
    return CCX_OK;
}

/*
 * 向节点或节点集合写入一条初始位移或初始速度记录。
 * state：解析器状态；target：节点号或节点集合名称；dof：整体自由度；
 * value：初始值；velocity：1 速度，0 位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，节点不存在或内存不足返回相应错误码。
 */
static int apply_initial_motion_target(CcxParserState *state,
                                        const char *target, int dof,
                                        double value, int velocity,
                                        CcxError *error)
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
                          "初始条件引用了不存在的节点：%" PRId64, id);
            return error->code;
        }
        if (velocity) {
            status = ccx_analysis_spec_add_initial_velocity(
                state->spec, node_index, dof, value, error);
        } else {
            status = ccx_analysis_spec_add_initial_displacement(
                state->spec, node_index, dof, value, error);
        }
        stamp_error_line(state);
        return status;
    }
    set_index = ccx_model_find_node_set(state->model, target);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, state->line,
                      "初始条件引用了不存在的节点集合：%s", target);
        return error->code;
    }
    if (state->model->node_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, state->line,
                      "初始条件引用的节点集合为空：%s", target);
        return error->code;
    }
    for (i = 0; i < (size_t)state->model->node_sets[set_index].count; ++i) {
        node_index = ccx_model_find_node(
            state->model, state->model->node_sets[set_index].ids[i]);
        if (velocity) {
            status = ccx_analysis_spec_add_initial_velocity(
                state->spec, node_index, dof, value, error);
        } else {
            status = ccx_analysis_spec_add_initial_displacement(
                state->spec, node_index, dof, value, error);
        }
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *INITIAL CONDITIONS,TYPE=DISPLACEMENT/VELOCITY 的一行数据。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 */
static int parse_initial_motion_data(CcxParserState *state, char *fields[],
                                     int count)
{
    ccx_int dof_value;
    double value;
    int velocity = (state->initial_condition_type == 2) ? 1 : 0;

    if (count != 3 || !ccx_parse_int64(fields[1], &dof_value) ||
        dof_value < 1 || dof_value > 6 ||
        !ccx_parse_double(fields[2], &value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*INITIAL CONDITIONS 运动数据需要 节点或集合,自由度,初值，"
                      "自由度范围为 1 到 6");
        return state->error->code;
    }
    return apply_initial_motion_target(state, fields[0], (int)dof_value, value,
                                      velocity, state->error);
}

/*
 * 按当前 *INITIAL CONDITIONS 类型解析温度、位移或速度数据行。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_initial_condition_data(CcxParserState *state, char *fields[],
                                        int count)
{
    if (state->initial_condition_type == 1 ||
        state->initial_condition_type == 2) {
        return parse_initial_motion_data(state, fields, count);
    }
    return parse_initial_temperature_data(state, fields, count);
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
        state->block == BLOCK_COUPLING) {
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
    case BLOCK_HEADING:
        status = parse_heading_data(state, fields, count);
        break;
    case BLOCK_PLASTIC:
        status = parse_plastic_data(state, fields, count);
        break;
    case BLOCK_CYCLIC_HARDENING:
        status = parse_cyclic_data(state, fields, count);
        break;
    case BLOCK_HYPERELASTIC:
        status = parse_hyperelastic_data(state, fields, count);
        break;
    case BLOCK_CREEP:
        status = parse_creep_data(state, fields, count);
        break;
    case BLOCK_AMPLITUDE:
        status = parse_amplitude_data(state, fields, count);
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
    case BLOCK_FREQUENCY:
        status = parse_frequency_data(state, fields, count);
        break;
    case BLOCK_BUCKLE:
        status = parse_buckle_data(state, fields, count);
        break;
    case BLOCK_STATIC:
        status = parse_static_data(state, fields, count);
        break;
    case BLOCK_DYNAMIC:
        status = parse_dynamic_data(state, fields, count);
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
    case BLOCK_DSLOAD:
        status = parse_dsload_data(state, fields, count);
        break;
    case BLOCK_TEMPERATURE:
        status = parse_temperature_data(state, fields, count);
        break;
    case BLOCK_INITIAL_CONDITIONS:
        status = parse_initial_condition_data(state, fields, count);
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
    case BLOCK_NODAL_THICKNESS:
        status = parse_nodal_thickness_data(state, fields, count);
        break;
    case BLOCK_EQUATION:
        status = parse_equation_data(state, fields, count);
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
    case BLOCK_CONTACT_PAIR:
        status = parse_contact_pair_data(state, fields, count);
        break;
    case BLOCK_TIE:
        status = parse_tie_data(state, fields, count);
        break;
    case BLOCK_KINEMATIC:
        status = parse_kinematic_data(state, fields, count);
        break;
    case BLOCK_SPRING:
        status = parse_spring_data(state, fields, count);
        break;
    case BLOCK_DASHPOT:
        status = parse_dashpot_data(state, fields, count);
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
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_nset(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NSET", "GENERATE"};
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
    state->set_generate = (find_option(keyword, "GENERATE") != NULL);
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
 * 处理 *BOUNDARY 关键字：只接受固定约束，并开始约束数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_boundary(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"AMPLITUDE"};
    const char *amplitude_name;
    ccx_int amplitude_index = CCX_INDEX_NONE;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    amplitude_name = find_option(keyword, "AMPLITUDE");
    if (amplitude_name != NULL) {
        amplitude_index = ccx_model_find_amplitude(state->model,
                                                   amplitude_name);
        if (amplitude_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 引用了不存在的振幅：%s", amplitude_name);
            return state->error->code;
        }
    }
    state->boundary_amplitude = amplitude_index;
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
    const CcxMaterial *material;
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
                      "当前实现只支持各向同性线弹性：%s", type);
        return state->error->code;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 必须紧跟在 *MATERIAL 之后");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->hyperelastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料不能同时定义 *ELASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return state->error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ELASTIC 必须定义在 *PLASTIC 之前：%s",
                      material->name);
        return state->error->code;
    }
    begin_block(state, BLOCK_ELASTIC);
    return CCX_OK;
}

/*
 * 处理 *HEADING 关键字：读取标题文本数据行，要求位于 *STEP 之前。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，选项或位置无效返回相应错误码。
 */
static int handle_heading(CcxParserState *state, const CcxKeyword *keyword)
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

/*
 * 处理 *PLASTIC 关键字：接受 ISOTROPIC、KINEMATIC 和 COMBINED 硬化。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项或材料状态无效返回相应错误码。
 */
static int handle_plastic(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"HARDENING"};
    const char *hardening;
    const CcxMaterial *material;
    int hardening_kind = CCX_PLASTIC_HARDENING_ISOTROPIC;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PLASTIC 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    hardening = find_option(keyword, "HARDENING");
    if (hardening != NULL) {
        if (ccx_names_equal(hardening, "ISOTROPIC")) {
            hardening_kind = CCX_PLASTIC_HARDENING_ISOTROPIC;
        } else if (ccx_names_equal(hardening, "KINEMATIC")) {
            hardening_kind = CCX_PLASTIC_HARDENING_KINEMATIC;
        } else if (ccx_names_equal(hardening, "COMBINED")) {
            hardening_kind = CCX_PLASTIC_HARDENING_COMBINED;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "不支持的 *PLASTIC,HARDENING 选项：%s", hardening);
            return state->error->code;
        }
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PLASTIC 必须位于同一材料的属性定义序列内");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->hyperelastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料不能同时定义 *PLASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return state->error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PLASTIC 前必须定义 *ELASTIC：%s", material->name);
        return state->error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料塑性定义重复：%s", material->name);
        return state->error->code;
    }
    status = ccx_model_set_plastic_hardening(state->model,
                                             state->active_material,
                                             hardening_kind, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    begin_block(state, BLOCK_PLASTIC);
    return CCX_OK;
}

/*
 * 处理 *CREEP 关键字：支持 LAW=NORTON 的 Norton 时间硬化蠕变。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项或材料状态无效返回相应错误码。
 * 只接受各向同性线弹性材料，数据行在后续解析中读取。
 */
static int handle_creep(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"LAW"};
    const char *law;
    const CcxMaterial *material;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CREEP 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    law = find_option(keyword, "LAW");
    if (law != NULL && !ccx_names_equal(law, "NORTON")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "不支持的 *CREEP,LAW 选项：%s（仅支持 NORTON）", law);
        return state->error->code;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CREEP 必须位于同一材料的属性定义序列内");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->hyperelastic_defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "材料不能同时定义 *CREEP 和 *HYPERELASTIC：%s",
                      material->name);
        return state->error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CREEP 前必须定义 *ELASTIC：%s", material->name);
        return state->error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "当前实现不支持 *CREEP 与 *PLASTIC 同时定义：%s",
                      material->name);
        return state->error->code;
    }
    if (material->creep_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料蠕变定义重复：%s", material->name);
        return state->error->code;
    }
    begin_block(state, BLOCK_CREEP);
    return CCX_OK;
}

/*
 * 处理 *CYCLIC HARDENING 关键字：为混合硬化材料定义各向同性曲线。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项或材料状态无效返回相应错误码。
 */
static int handle_cyclic_hardening(CcxParserState *state,
                                   const CcxKeyword *keyword)
{
    const CcxMaterial *material;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 必须位于同一材料的属性定义序列内");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (!material->plastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 前必须定义 *PLASTIC：%s",
                      material->name);
        return state->error->code;
    }
    if (material->plastic_hardening != CCX_PLASTIC_HARDENING_COMBINED) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 只能用于 HARDENING=COMBINED：%s",
                      material->name);
        return state->error->code;
    }
    if (material->cyclic_point_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CYCLIC HARDENING 定义重复：%s", material->name);
        return state->error->code;
    }
    begin_block(state, BLOCK_CYCLIC_HARDENING);
    return CCX_OK;
}

/*
 * 处理 *HYPERELASTIC 关键字：支持 NEO HOOKE、MOONEY-RIVLIN、YEOH、
 * ARRUDA-BOYCE、OGDEN（N=1 到 3）、POLYNOMIAL（N=1 到 3）和
 * REDUCED POLYNOMIAL（N=1 到 3）；一阶多项式保持既有等价映射。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、模型选项或材料状态无效返回相应错误码。
 */
static int handle_hyperelastic(CcxParserState *state,
                               const CcxKeyword *keyword)
{
    const CcxMaterial *material;
    int model = 0;
    int order = 1;
    int order_given = 0;
    int required = 0;
    int coefficient_count;
    int i;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HYPERELASTIC 必须位于 *STEP 之前");
        return state->error->code;
    }
    if (!in_material_context(state)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*HYPERELASTIC 必须位于同一材料的属性定义序列内");
        return state->error->code;
    }
    material = &state->model->materials[state->active_material];
    if (material->elastic_defined || material->plastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料不能同时定义 *HYPERELASTIC 与 *ELASTIC/*PLASTIC：%s",
                      material->name);
        return state->error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料超弹性定义重复：%s", material->name);
        return state->error->code;
    }
    for (i = 0; i < keyword->option_count; ++i) {
        const char *name = keyword->option_name[i];
        const char *value = keyword->option_value[i];
        const char *model_text = NULL;
        int selected = 0;

        if (value[0] != '\0') {
            if (ccx_names_equal(name, "MODEL")) {
                model_text = value;
            } else if (ccx_names_equal(name, "N")) {
                ccx_int parsed_order;
                if (!ccx_parse_int64(value, &parsed_order) ||
                    parsed_order < 1 || parsed_order > 3) {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "*HYPERELASTIC 的 N 必须为 1 到 3 的整数");
                    return state->error->code;
                }
                order = (int)parsed_order;
                order_given = 1;
                continue;
            } else {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "不支持 *HYPERELASTIC 选项 %s=%s", name, value);
                return state->error->code;
            }
        } else {
            model_text = name;
        }
        if (ccx_names_equal(model_text, "NEO HOOKE")) {
            selected = 1;
        } else if (ccx_names_equal(model_text, "MOONEY-RIVLIN")) {
            selected = 2;
        } else if (ccx_names_equal(model_text, "YEOH")) {
            selected = 3;
        } else if (ccx_names_equal(model_text, "ARRUDA-BOYCE")) {
            selected = 4;
        } else if (ccx_names_equal(model_text, "OGDEN")) {
            selected = 5;
        } else if (ccx_names_equal(model_text, "POLYNOMIAL")) {
            selected = 6;
        } else if (ccx_names_equal(model_text, "REDUCED POLYNOMIAL")) {
            selected = 7;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "不支持 *HYPERELASTIC 模型：%s", model_text);
            return state->error->code;
        }
        if (model != 0 && model != selected) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERELASTIC 模型选项重复或冲突");
            return state->error->code;
        }
        model = selected;
    }
    if (model == 0) {
        model = 6;
    }
    if (model == 6 || model == 7) {
        if (order == 1) {
            if (model == 6) {
                model = 2;
            } else {
                model = 1;
            }
        }
    } else if (model == 5) {
        if (order < 1 || order > 3) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*HYPERELASTIC,OGDEN 的 N 必须为 1 到 3 的整数");
            return state->error->code;
        }
    } else if (order_given) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "只有 OGDEN、POLYNOMIAL 或 REDUCED POLYNOMIAL 接受 N 选项");
        return state->error->code;
    }
    switch (model) {
    case 1:
        required = 2;
        break;
    case 2:
    case 4:
        required = 3;
        break;
    case 3:
        required = 6;
        break;
    case 5:
        required = 3 * order;
        break;
    case 6:
        coefficient_count = (order == 2) ? 5 : 9;
        required = coefficient_count + order;
        break;
    case 7:
        required = 2 * order;
        break;
    default:
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "超弹性模型编号无效");
        return state->error->code;
    }
    if (required > 12) {
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "超弹性参数数量超出内部上限");
        return state->error->code;
    }
    state->hyperelastic_model = model;
    state->hyperelastic_order = order;
    state->hyperelastic_required = required;
    state->hyperelastic_pending_count = 0;
    memset(state->hyperelastic_pending, 0, sizeof(state->hyperelastic_pending));
    begin_block(state, BLOCK_HYPERELASTIC);
    return CCX_OK;
}

/*
 * 处理 *AMPLITUDE 关键字：建立按分析步时间插值的载荷振幅曲线。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、名称、振幅重复或 TIME 选项无效返回
 * 相应错误码。
 */
static int handle_amplitude(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME", "TIME"};
    const char *name;
    const char *time_option;
    ccx_int amplitude_index;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*AMPLITUDE 必须位于 *STEP 之前");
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
                      "*AMPLITUDE 缺少 NAME 选项");
        return state->error->code;
    }
    time_option = find_option(keyword, "TIME");
    if (time_option != NULL &&
        !ccx_names_equal(time_option, "STEP TIME") &&
        !ccx_names_equal(time_option, "TOTAL TIME")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*AMPLITUDE,TIME 只支持 STEP TIME 或 TOTAL TIME");
        return state->error->code;
    }
    status = ccx_model_add_amplitude(state->model, name, &amplitude_index,
                                     state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    state->active_amplitude = amplitude_index;
    begin_block(state, BLOCK_AMPLITUDE);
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
                      "当前实现只支持各向同性热膨胀：%s", type);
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
 * 处理 *INITIAL CONDITIONS 关键字：支持温度和动力学位移/速度初值。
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
    if (type == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*INITIAL CONDITIONS 缺少 TYPE 选项");
        return state->error->code;
    }
    if (ccx_names_equal(type, "TEMPERATURE")) {
        state->initial_condition_type = 0;
    } else if (ccx_names_equal(type, "DISPLACEMENT")) {
        state->initial_condition_type = 1;
    } else if (ccx_names_equal(type, "VELOCITY")) {
        state->initial_condition_type = 2;
    } else {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*INITIAL CONDITIONS 只支持 TYPE=TEMPERATURE、"
                      "TYPE=DISPLACEMENT 和 TYPE=VELOCITY");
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
 * 处理 *DLOAD 关键字：要求位于未结束的静力或屈曲步内。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_dload(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"AMPLITUDE"};
    const char *amplitude_name;
    ccx_int amplitude_index;
    int status;

    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_buckle ||
          state->spec->has_dynamic) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 必须位于未结束的 *STATIC、*DYNAMIC 或 "
                      "*BUCKLE 分析步内");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    state->load_amplitude = CCX_INDEX_NONE;
    amplitude_name = find_option(keyword, "AMPLITUDE");
    if (amplitude_name != NULL) {
        amplitude_index = ccx_model_find_amplitude(state->model,
                                                   amplitude_name);
        if (amplitude_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD 引用了不存在的振幅：%s", amplitude_name);
            return state->error->code;
        }
        state->load_amplitude = amplitude_index;
    }
    begin_block(state, BLOCK_DLOAD);
    return CCX_OK;
}

/*
 * 处理 *DSLOAD 关键字：要求位于未结束的静力、屈曲或动力步内，
 * 支持与 *DLOAD 相同的 AMPLITUDE 选项和位置规则。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_dsload(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"AMPLITUDE"};
    const char *amplitude_name;
    ccx_int amplitude_index;
    int status;

    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_buckle ||
          state->spec->has_dynamic) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DSLOAD 必须位于未结束的 *STATIC、*DYNAMIC 或 "
                      "*BUCKLE 分析步内");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    state->load_amplitude = CCX_INDEX_NONE;
    amplitude_name = find_option(keyword, "AMPLITUDE");
    if (amplitude_name != NULL) {
        amplitude_index = ccx_model_find_amplitude(state->model,
                                                   amplitude_name);
        if (amplitude_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DSLOAD 引用了不存在的振幅：%s", amplitude_name);
            return state->error->code;
        }
        state->load_amplitude = amplitude_index;
    }
    begin_block(state, BLOCK_DSLOAD);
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
    if (info->category != CCX_CATEGORY_SOLID &&
        info->category != CCX_CATEGORY_TRUSS) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "梁、壳和连接单元需要使用对应的截面或属性关键字");
        return state->error->code;
    }
    snprintf(state->section_elset, sizeof(state->section_elset), "%s", elset);
    snprintf(state->section_material, sizeof(state->section_material), "%s",
             material);
    state->section_offset = offset_value;
    state->section_needs_data = (info->dimension != 3);
    state->section_data_optional =
        (info->category == CCX_CATEGORY_SOLID &&
         ccx_element_type_is_axisymmetric(info->type))
            ? 1
            : 0;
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
 * 处理 *BEAM SECTION 关键字：支持 RECT/CIRC/PIPE/BOX 截面和 OFFSET1/OFFSET2
 * 截面偏移选项，并开始尺寸/方向数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_beam_section(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {
        "ELSET", "MATERIAL", "SECTION", "OFFSET1", "OFFSET2"
    };
    const char *elset;
    const char *material;
    const char *section;
    const char *offset1_option;
    const char *offset2_option;
    double offset1 = 0.0;
    double offset2 = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BEAM SECTION 必须位于 *STEP 之前");
        return state->error->code;
    }
    if (find_option(keyword, "NODAL THICKNESS") != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*BEAM SECTION 的 NODAL THICKNESS 节点厚度未支持");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    material = find_option(keyword, "MATERIAL");
    section = find_option(keyword, "SECTION");
    if (elset == NULL || material == NULL || section == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BEAM SECTION 需要 ELSET、MATERIAL 和 SECTION 选项");
        return state->error->code;
    }
    offset1_option = find_option(keyword, "OFFSET1");
    if (offset1_option != NULL &&
        !ccx_parse_double(offset1_option, &offset1)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "梁截面 OFFSET1 必须为有限数值");
        return state->error->code;
    }
    offset2_option = find_option(keyword, "OFFSET2");
    if (offset2_option != NULL &&
        !ccx_parse_double(offset2_option, &offset2)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "梁截面 OFFSET2 必须为有限数值");
        return state->error->code;
    }
    if (ccx_names_equal(section, "RECT")) {
        state->beam_shape = 1;
    } else if (ccx_names_equal(section, "CIRC")) {
        state->beam_shape = 2;
    } else if (ccx_names_equal(section, "PIPE")) {
        state->beam_shape = 3;
    } else if (ccx_names_equal(section, "BOX")) {
        state->beam_shape = 4;
    } else {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "不支持梁截面 SECTION=%s；支持 RECT、CIRC、PIPE 或 BOX",
                      section);
        return state->error->code;
    }
    if ((state->beam_shape == 3 || state->beam_shape == 4) &&
        (offset1 != 0.0 || offset2 != 0.0)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "PIPE/BOX 梁截面暂不支持非零 OFFSET1/OFFSET2");
        return state->error->code;
    }
    if (strlen(elset) >= sizeof(state->section_elset) ||
        strlen(material) >= sizeof(state->section_material)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BEAM SECTION 名称过长");
        return state->error->code;
    }
    snprintf(state->section_elset, sizeof(state->section_elset), "%s", elset);
    snprintf(state->section_material, sizeof(state->section_material), "%s",
             material);
    state->beam_dims_read = 0;
    state->beam_dim1 = 0.0;
    state->beam_dim2 = 0.0;
    state->beam_offset1 = offset1;
    state->beam_offset2 = offset2;
    memset(state->beam_params, 0, sizeof(state->beam_params));
    state->beam_axis[0] = 0.0;
    state->beam_axis[1] = 0.0;
    state->beam_axis[2] = -1.0;
    begin_block(state, BLOCK_BEAM_SECTION);
    return CCX_OK;
}

/*
 * 处理 *SHELL SECTION 关键字：支持等厚度各向同性壳截面和厚度分数 OFFSET。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 * OFFSET 必须为有限数，默认 0；非零 OFFSET 与 NODAL THICKNESS 组合拒绝。
 */
static int handle_shell_section(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {
        "ELSET", "MATERIAL", "OFFSET", "NODAL THICKNESS"
    };
    const char *elset;
    const char *material;
    const char *offset;
    const char *nodal_thickness;
    double offset_value = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SHELL SECTION 必须位于 *STEP 之前");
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
                      "*SHELL SECTION 需要 ELSET 和 MATERIAL 选项");
        return state->error->code;
    }
    offset = find_option(keyword, "OFFSET");
    if (offset != NULL && !ccx_parse_double(offset, &offset_value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "壳截面 OFFSET 必须为有限数值");
        return state->error->code;
    }
    nodal_thickness = find_option(keyword, "NODAL THICKNESS");
    if (nodal_thickness != NULL && *nodal_thickness != '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SHELL SECTION 的 NODAL THICKNESS 是无值选项");
        return state->error->code;
    }
    if (nodal_thickness != NULL && offset_value != 0.0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "壳截面非零 OFFSET 暂不支持与 NODAL THICKNESS 组合");
        return state->error->code;
    }
    if (strlen(elset) >= sizeof(state->section_elset) ||
        strlen(material) >= sizeof(state->section_material)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SHELL SECTION 名称过长");
        return state->error->code;
    }
    snprintf(state->section_elset, sizeof(state->section_elset), "%s", elset);
    snprintf(state->section_material, sizeof(state->section_material), "%s",
             material);
    state->shell_nodal_thickness = (nodal_thickness != NULL) ? 1 : 0;
    state->section_offset = offset_value;
    begin_block(state, BLOCK_SHELL_SECTION);
    return CCX_OK;
}

/*
 * 处理 *NODAL THICKNESS 关键字：定义壳节点厚度表。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_nodal_thickness(CcxParserState *state,
                                  const CcxKeyword *keyword)
{
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODAL THICKNESS 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_NODAL_THICKNESS);
    return CCX_OK;
}

/*
 * 处理 *EQUATION 关键字：开始读取一组齐次线性多点约束方程。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_equation(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*EQUATION 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    state->equation_expected = 0;
    state->equation_collected = 0;
    state->equation_in_block = 0;
    begin_block(state, BLOCK_EQUATION);
    return CCX_OK;
}

/*
 * 处理 *SURFACE 关键字：支持 TYPE=ELEMENT 的单元面和 TYPE=NODE 的节点面。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_surface(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME", "TYPE"};
    const char *name;
    const char *type;
    ccx_int surface_index;
    CcxSurfaceType surface_type = CCX_SURFACE_ELEMENT;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE 必须位于 *STEP 之前");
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
                      "*SURFACE 缺少 NAME 选项");
        return state->error->code;
    }
    type = find_option(keyword, "TYPE");
    if (type != NULL) {
        if (ccx_names_equal(type, "NODE")) {
            surface_type = CCX_SURFACE_NODE;
        } else if (!ccx_names_equal(type, "ELEMENT")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*SURFACE 只支持 TYPE=ELEMENT 或 TYPE=NODE");
            return state->error->code;
        }
    }
    status = ccx_model_add_surface(state->model, name, &surface_index,
                                   state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_model_set_surface_type(state->model, surface_index,
                                        surface_type, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    state->active_surface = surface_index;
    begin_block(state, BLOCK_SURFACE);
    return CCX_OK;
}

/*
 * 处理 *SURFACE INTERACTION 关键字：创建接触相互作用并设为当前对象。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_surface_interaction(CcxParserState *state,
                                      const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME"};
    const char *name;
    ccx_int interaction_index;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE INTERACTION 必须位于 *STEP 之前");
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
                      "*SURFACE INTERACTION 缺少 NAME 选项");
        return state->error->code;
    }
    status = ccx_model_add_interaction(state->model, name,
                                       &interaction_index, state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    state->active_interaction = interaction_index;
    begin_block(state, BLOCK_SURFACE_INTERACTION);
    return CCX_OK;
}

/*
 * 处理 *SURFACE BEHAVIOR 关键字：只接受线性压力-过盈关系。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_surface_behavior(CcxParserState *state,
                                   const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"PRESSURE-OVERCLOSURE"};
    const char *behavior;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR 必须位于 *STEP 之前");
        return state->error->code;
    }
    if (state->active_interaction == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR 前缺少 *SURFACE INTERACTION");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    behavior = find_option(keyword, "PRESSURE-OVERCLOSURE");
    if (behavior == NULL ||
        (!ccx_names_equal(behavior, "LINEAR") &&
         !ccx_names_equal(behavior, "HARD") &&
         !ccx_names_equal(behavior, "EXPONENTIAL") &&
         !ccx_names_equal(behavior, "TIED"))) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*SURFACE BEHAVIOR 只支持 "
                      "PRESSURE-OVERCLOSURE=LINEAR、HARD、EXPONENTIAL "
                      "或 TIED");
        return state->error->code;
    }
    if (ccx_names_equal(behavior, "LINEAR")) {
        state->surface_behavior_mode = 1;
    } else if (ccx_names_equal(behavior, "HARD")) {
        state->surface_behavior_mode = 2;
    } else if (ccx_names_equal(behavior, "EXPONENTIAL")) {
        state->surface_behavior_mode = 3;
    } else {
        state->surface_behavior_mode = 4;
        status = ccx_model_set_surface_behavior_tied(
            state->model, state->active_interaction, state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (state->surface_behavior_mode == 2) {
        int status;

        status = ccx_model_set_surface_behavior_hard(
            state->model, state->active_interaction, state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    begin_block(state, BLOCK_SURFACE_BEHAVIOR);
    return CCX_OK;
}

/*
 * 处理 *FRICTION 关键字：为当前接触相互作用读取摩擦参数。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_friction(CcxParserState *state,
                           const CcxKeyword *keyword)
{
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FRICTION 必须位于 *STEP 之前");
        return state->error->code;
    }
    if (state->active_interaction == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FRICTION 前缺少 *SURFACE INTERACTION");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_FRICTION);
    return CCX_OK;
}

/*
 * 处理 *CONTACT PAIR 关键字：保存相互作用名和接触类型并读取从主面行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_contact_pair(CcxParserState *state,
                               const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"INTERACTION", "TYPE"};
    const char *interaction;
    const char *type;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PAIR 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    interaction = find_option(keyword, "INTERACTION");
    if (interaction == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PAIR 缺少 INTERACTION 选项");
        return state->error->code;
    }
    if (strlen(interaction) >= CCX_NAME_MAX) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "接触相互作用名称过长");
        return state->error->code;
    }
    type = find_option(keyword, "TYPE");
    if (type != NULL && !ccx_names_equal(type, "NODE TO SURFACE")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CONTACT PAIR 只支持 TYPE=NODE TO SURFACE");
        return state->error->code;
    }
    snprintf(state->contact_interaction,
             sizeof(state->contact_interaction), "%s", interaction);
    begin_block(state, BLOCK_CONTACT_PAIR);
    return CCX_OK;
}

/*
 * 处理 *CLEARANCE 关键字：为已有接触对指定初始间隙调整目标。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、面名称、接触对或数值无效返回错误码。
 * 需要 MASTER、SLAVE 和 VALUE 三个选项，且接触对必须已由 *CONTACT PAIR 定义。
 * 该关键字不读取数据行。
 */
static int handle_clearance(CcxParserState *state,
                            const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"MASTER", "SLAVE", "VALUE"};
    const char *master;
    const char *slave;
    const char *value_text;
    ccx_int slave_index;
    ccx_int master_index;
    double value;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLEARANCE 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    master = find_option(keyword, "MASTER");
    slave = find_option(keyword, "SLAVE");
    value_text = find_option(keyword, "VALUE");
    if (master == NULL || *master == '\0' || slave == NULL || *slave == '\0' ||
        value_text == NULL || *value_text == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLEARANCE 需要 MASTER、SLAVE 和 VALUE 选项");
        return state->error->code;
    }
    if (!ccx_parse_double(value_text, &value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLEARANCE 的 VALUE 必须为有限数");
        return state->error->code;
    }
    slave_index = ccx_model_find_surface(state->model, slave);
    master_index = ccx_model_find_surface(state->model, master);
    if (slave_index == CCX_INDEX_NONE || master_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLEARANCE 引用了不存在的面");
        return state->error->code;
    }
    status = ccx_model_set_contact_clearance(
        state->model, slave_index, master_index, value, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 处理 *TIE 关键字：校验绑定选项并读取从主面行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_tie(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME", "POSITION TOLERANCE",
                                          "ADJUST"};
    const char *name;
    const char *tolerance;
    const char *adjust;
    double tolerance_value = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIE 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    name = find_option(keyword, "NAME");
    if (name == NULL) {
        name = "";
    }
    if (strlen(name) >= CCX_NAME_MAX) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "绑定名称过长");
        return state->error->code;
    }
    tolerance = find_option(keyword, "POSITION TOLERANCE");
    if (tolerance != NULL &&
        (!ccx_parse_double(tolerance, &tolerance_value) ||
         !(tolerance_value > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIE 的 POSITION TOLERANCE 必须为正数");
        return state->error->code;
    }
    adjust = find_option(keyword, "ADJUST");
    if (adjust != NULL && !ccx_names_equal(adjust, "NO") &&
        !ccx_names_equal(adjust, "YES")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*TIE 的 ADJUST 只支持 YES 或 NO");
        return state->error->code;
    }
    snprintf(state->tie_name, sizeof(state->tie_name), "%s", name);
    state->tie_tolerance = tolerance_value;
    state->tie_adjust = (adjust != NULL && ccx_names_equal(adjust, "YES")) ? 1 : 0;
    begin_block(state, BLOCK_TIE);
    return CCX_OK;
}

/*
 * 处理 *COUPLING 关键字：保存参考节点和表面，等待紧随的 *KINEMATIC。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_coupling(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"REF NODE", "SURFACE",
                                          "CONSTRAINT NAME"};
    const char *ref;
    const char *surface;
    const char *name;
    ccx_int ref_id;
    ccx_int ref_index;
    ccx_int surface_index;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    ref = find_option(keyword, "REF NODE");
    surface = find_option(keyword, "SURFACE");
    if (ref == NULL || surface == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 需要 REF NODE 和 SURFACE 选项");
        return state->error->code;
    }
    if (!ccx_parse_int64(ref, &ref_id)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 参考节点号无效");
        return state->error->code;
    }
    ref_index = ccx_model_find_node(state->model, ref_id);
    if (ref_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 引用了不存在的参考节点：%" PRId64, ref_id);
        return state->error->code;
    }
    surface_index = ccx_model_find_surface(state->model, surface);
    if (surface_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 引用了不存在的面：%s", surface);
        return state->error->code;
    }
    state->coupling_ref_node = ref_index;
    state->coupling_surface = surface_index;
    name = find_option(keyword, "CONSTRAINT NAME");
    if (name != NULL) {
        snprintf(state->coupling_name, sizeof(state->coupling_name), "%s", name);
    } else {
        state->coupling_name[0] = '\0';
    }
    state->coupling_pending = 1;
    begin_block(state, BLOCK_COUPLING);
    return CCX_OK;
}

/*
 * 处理 *KINEMATIC 关键字：校验其紧跟 *COUPLING 并开始读取自由度范围。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_kinematic(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->coupling_pending) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*KINEMATIC 必须紧跟在 *COUPLING 之后");
        return state->error->code;
    }
    state->coupling_pending = 0;
    state->kinematic_dofs[0] = 0;
    state->kinematic_dofs[1] = 0;
    state->kinematic_dofs[2] = 0;
    begin_block(state, BLOCK_KINEMATIC);
    return CCX_OK;
}

/*
 * 处理 *SPRING 关键字：保存弹簧单元集合并开始读取刚度和方向数据。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_spring(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET"};
    const char *elset;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPRING 必须位于 *STEP 之前");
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
                      "*SPRING 缺少 ELSET 选项");
        return state->error->code;
    }
    snprintf(state->property_elset, sizeof(state->property_elset), "%s", elset);
    state->connection_has_dofs = 0;
    state->connection_dof1 = 0;
    state->connection_dof2 = 0;
    state->connection_completed = 0;
    begin_block(state, BLOCK_SPRING);
    return CCX_OK;
}

/*
 * 处理 *DASHPOT 关键字：保存阻尼器单元集合并开始读取阻尼系数行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_dashpot(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET"};
    const char *elset;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 必须位于 *STEP 之前");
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
                      "*DASHPOT 缺少 ELSET 选项");
        return state->error->code;
    }
    snprintf(state->property_elset, sizeof(state->property_elset), "%s", elset);
    state->connection_has_dofs = 0;
    state->connection_dof1 = 0;
    state->connection_dof2 = 0;
    state->connection_completed = 0;
    begin_block(state, BLOCK_DASHPOT);
    return CCX_OK;
}

/*
 * 把第一静力步的载荷和温度复制为预载快照，并清空当前步容器。
 * state：解析器状态。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int snapshot_preload(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;

    if (model->load_count > 0) {
        spec->preload_loads = (CcxLoad *)malloc(
            (size_t)model->load_count * sizeof(*spec->preload_loads));
        if (spec->preload_loads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配预载集中力快照失败");
            return state->error->code;
        }
        memcpy(spec->preload_loads, model->loads,
               (size_t)model->load_count * sizeof(*spec->preload_loads));
        spec->preload_load_count = model->load_count;
        spec->preload_load_capacity = (size_t)model->load_count;
        model->load_count = 0;
    }
    if (model->dload_count > 0) {
        spec->preload_dloads = (CcxDistributedLoad *)malloc(
            (size_t)model->dload_count * sizeof(*spec->preload_dloads));
        if (spec->preload_dloads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配预载分布载荷快照失败");
            return state->error->code;
        }
        memcpy(spec->preload_dloads, model->dloads,
               (size_t)model->dload_count * sizeof(*spec->preload_dloads));
        spec->preload_dload_count = model->dload_count;
        spec->preload_dload_capacity = (size_t)model->dload_count;
        model->dload_count = 0;
    }
    if (spec->temperature_count > 0) {
        spec->preload_temperatures = (CcxTemperatureEntry *)malloc(
            (size_t)spec->temperature_count *
            sizeof(*spec->preload_temperatures));
        if (spec->preload_temperatures == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配预载温度快照失败");
            return state->error->code;
        }
        memcpy(spec->preload_temperatures, spec->temperatures,
               (size_t)spec->temperature_count *
                   sizeof(*spec->preload_temperatures));
        spec->preload_temperature_count = spec->temperature_count;
        spec->preload_temperature_capacity = (size_t)spec->temperature_count;
        spec->temperature_count = 0;
    }
    spec->has_preload = 1;
    return CCX_OK;
}

/*
 * 处理 *STEP 关键字：允许一个静力预载步后接模态、屈曲或动力步。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_step(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NLGEOM", "INC"};
    const char *increment_limit;
    ccx_int max_increments = 0;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    increment_limit = find_option(keyword, "INC");
    if (increment_limit != NULL &&
        (*increment_limit == '\0' ||
         !ccx_parse_int64(increment_limit, &max_increments) ||
         max_increments <= 0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEP,INC 必须为正整数");
        return state->error->code;
    }
    if (state->spec->has_step && !state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "嵌套的 *STEP 无效");
        return state->error->code;
    }
    if (state->spec->step_count >= 2) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "当前实现只支持一个静力预载步和一个后续分析步");
        return state->error->code;
    }
    if (state->spec->step_count == 1) {
        if (!state->spec->has_static) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "只有静力分析步后可以继续第二个分析步");
            return state->error->code;
        }
        if (find_option(keyword, "NLGEOM") != NULL) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "第二分析步暂不支持几何非线性");
            return state->error->code;
        }
        if (state->spec->nlgeom) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "几何非线性静力步后暂不支持继续第二个分析步");
            return state->error->code;
        }
        if (ccx_model_has_material_nonlinearity(state->model)) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "材料非线性静力步后暂不支持继续第二个分析步");
            return state->error->code;
        }
        if (state->model->amplitude_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "使用 *AMPLITUDE 的静力步后暂不支持继续第二个分析步");
            return state->error->code;
        }
        if (state->model->contact_pair_count > 0 ||
            state->model->tie_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "接触或绑定静力步后暂不支持继续第二个分析步");
            return state->error->code;
        }
        status = snapshot_preload(state);
        if (status != CCX_OK) {
            return status;
        }
        state->spec->node_file_u = 0;
        state->spec->node_file_rot = 0;
        state->spec->node_file_rf = 0;
        state->spec->node_file_v = 0;
        state->spec->node_file_frequency = 1;
        state->spec->el_file_s = 0;
        state->spec->el_file_e = 0;
        state->spec->el_file_peeq = 0;
        state->spec->el_file_noe = 0;
        state->spec->el_file_ener = 0;
        state->spec->el_file_frequency = 1;
        state->spec->node_print_u = 0;
        state->spec->node_print_rot = 0;
        state->spec->node_print_nt = 0;
        state->spec->node_print_rf = 0;
        state->spec->node_print_v = 0;
        state->spec->el_print_s = 0;
        state->spec->el_print_e = 0;
        state->spec->el_print_peeq = 0;
        state->spec->el_print_cent = 0;
        state->spec->el_print_frequency = 1.0;
        state->spec->node_print_frequency = 1.0;
        state->spec->el_print_elset[0] = '\0';
        state->spec->node_print_nset[0] = '\0';
        state->node_print_seen = 0;
        state->el_print_seen = 0;
        state->node_file_seen = 0;
        state->el_file_seen = 0;
    }
    ++state->spec->step_count;
    state->spec->has_step = 1;
    state->spec->step_closed = 0;
    state->spec->has_static = 0;
    state->spec->has_dynamic = 0;
    state->spec->has_frequency = 0;
    state->spec->has_buckle = 0;
    state->spec->nlgeom = (find_option(keyword, "NLGEOM") != NULL) ? 1 : 0;
    state->spec->dynamic_explicit = 0;
    state->spec->dynamic_direct = 0;
    state->spec->dynamic_alpha = -0.05;
    state->spec->dynamic_initial_increment = 1.0;
    state->spec->dynamic_time_period = 1.0;
    state->spec->dynamic_min_increment = 1.0e-10;
    state->spec->dynamic_max_increment = 1.0;
    state->spec->step_max_increments = max_increments;
    state->spec->static_initial_increment = 1.0;
    state->spec->static_time_period = 1.0;
    state->spec->static_min_increment = 1.0e-6;
    state->spec->static_max_increment = 1.0;
    state->spec->static_direct = 0;
    state->spec->step_time = 1.0;
    begin_block(state, BLOCK_STEP);
    return CCX_OK;
}

/*
 * 处理 *STATIC 关键字：标记当前分析步为静力，并初始化增量控制默认值。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_static(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"DIRECT"};
    const char *direct_text;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中 *STATIC 重复定义");
        return state->error->code;
    }
    if (state->spec->has_preload) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第二分析步不支持再次定义 *STATIC");
        return state->error->code;
    }
    state->spec->has_static = 1;
    direct_text = find_option(keyword, "DIRECT");
    if (direct_text != NULL && *direct_text != '\0') {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STATIC 的 DIRECT 选项不接受取值");
        return state->error->code;
    }
    state->spec->static_direct = (direct_text != NULL) ? 1 : 0;
    state->spec->static_initial_increment = 1.0;
    state->spec->static_time_period = 1.0;
    state->spec->static_min_increment = 1.0e-6;
    state->spec->static_max_increment = 1.0;
    begin_block(state, BLOCK_STATIC);
    return CCX_OK;
}

/*
 * 处理 *DYNAMIC 关键字：解析隐式 HHT 或显式中心差分动力步选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_dynamic(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ALPHA", "EXPLICIT", "DIRECT"};
    const char *alpha_text;
    const char *explicit_text;
    const char *direct_text;
    double alpha = -0.05;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency || state->spec->has_buckle) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中分析类型重复定义");
        return state->error->code;
    }
    explicit_text = find_option(keyword, "EXPLICIT");
    direct_text = find_option(keyword, "DIRECT");
    if (explicit_text != NULL && *explicit_text != '\0') {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DYNAMIC 的 EXPLICIT 选项不接受取值");
        return state->error->code;
    }
    if (direct_text != NULL && *direct_text != '\0') {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DYNAMIC 的 DIRECT 选项不接受取值");
        return state->error->code;
    }
    alpha_text = find_option(keyword, "ALPHA");
    if (alpha_text != NULL) {
        if (explicit_text != NULL) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*DYNAMIC,EXPLICIT 不接受 ALPHA 选项");
            return state->error->code;
        }
        if (*alpha_text == '\0' ||
            !ccx_parse_double(alpha_text, &alpha) ||
            alpha < -1.0 / 3.0 - 1.0e-12 || alpha > 1.0e-12) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DYNAMIC ALPHA 必须位于 [-1/3,0]");
            return state->error->code;
        }
        if (alpha < -1.0 / 3.0) {
            alpha = -1.0 / 3.0;
        } else if (alpha > 0.0) {
            alpha = 0.0;
        }
    }
    state->spec->has_dynamic = 1;
    state->spec->dynamic_explicit = (explicit_text != NULL) ? 1 : 0;
    state->spec->dynamic_direct = (direct_text != NULL) ? 1 : 0;
    state->spec->dynamic_alpha = alpha;
    state->spec->dynamic_initial_increment = 1.0;
    state->spec->dynamic_time_period = 1.0;
    state->spec->dynamic_min_increment = 1.0e-10;
    state->spec->dynamic_max_increment = 1.0;
    begin_block(state, BLOCK_DYNAMIC);
    return CCX_OK;
}

/*
 * 处理 *DAMPING 关键字：解析全局 Rayleigh 阻尼系数。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_damping(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ALPHA", "BETA", "STRUCTURAL"};
    const char *alpha_text;
    const char *beta_text;
    const char *structural_text;
    double alpha = state->spec->rayleigh_alpha;
    double beta = state->spec->rayleigh_beta;
    int status;
    int has_value = 0;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DAMPING 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    structural_text = find_option(keyword, "STRUCTURAL");
    if (structural_text != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DAMPING,STRUCTURAL 尚未纳入，当前只支持 ALPHA/BETA "
                      "Rayleigh 阻尼");
        return state->error->code;
    }
    alpha_text = find_option(keyword, "ALPHA");
    beta_text = find_option(keyword, "BETA");
    if (alpha_text == NULL && beta_text == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DAMPING 需要 ALPHA 或 BETA 选项");
        return state->error->code;
    }
    if (alpha_text != NULL) {
        if (*alpha_text == '\0' || !ccx_parse_double(alpha_text, &alpha) ||
            alpha < 0.0 || !isfinite(alpha)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DAMPING ALPHA 必须为非负有限数");
            return state->error->code;
        }
        has_value = 1;
    }
    if (beta_text != NULL) {
        if (*beta_text == '\0' || !ccx_parse_double(beta_text, &beta) ||
            beta < 0.0 || !isfinite(beta)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DAMPING BETA 必须为非负有限数");
            return state->error->code;
        }
        has_value = 1;
    }
    if (has_value) {
        state->spec->rayleigh_alpha = alpha;
        state->spec->rayleigh_beta = beta;
        state->spec->rayleigh_damping_defined = 1;
    }
    return CCX_OK;
}

/*
 * 处理 *FREQUENCY 关键字：标记当前分析步为模态分析。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_frequency(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FREQUENCY 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency ||
        state->spec->has_buckle) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中分析类型重复定义");
        return state->error->code;
    }
    if (state->spec->step_max_increments != 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,INC 仅支持 *DYNAMIC 分析步");
        return state->error->code;
    }
    state->spec->has_frequency = 1;
    state->spec->eigen_count = 1;
    state->spec->frequency_lower = 0.0;
    state->spec->frequency_upper = 0.0;
    begin_block(state, BLOCK_FREQUENCY);
    return CCX_OK;
}

/*
 * 处理 *BUCKLE 关键字：标记当前分析步为线性屈曲分析。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_buckle(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BUCKLE 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency ||
        state->spec->has_buckle) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中分析类型重复定义");
        return state->error->code;
    }
    if (state->spec->step_max_increments != 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,INC 仅支持 *DYNAMIC 分析步");
        return state->error->code;
    }
    state->spec->has_buckle = 1;
    state->spec->eigen_count = 1;
    state->spec->buckle_tolerance = 1.0e-8;
    begin_block(state, BLOCK_BUCKLE);
    return CCX_OK;
}

/*
 * 处理 *CLOAD 关键字：要求位于已开始静力步内，并开始载荷数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int handle_cload(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"AMPLITUDE"};
    const char *amplitude_name;
    ccx_int amplitude_index;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_buckle ||
          state->spec->has_dynamic) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 必须位于未结束的 *STATIC、*DYNAMIC 或 "
                      "*BUCKLE 分析步内");
        return state->error->code;
    }
    state->load_amplitude = CCX_INDEX_NONE;
    amplitude_name = find_option(keyword, "AMPLITUDE");
    if (amplitude_name != NULL) {
        amplitude_index = ccx_model_find_amplitude(state->model,
                                                   amplitude_name);
        if (amplitude_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CLOAD 引用了不存在的振幅：%s", amplitude_name);
            return state->error->code;
        }
        state->load_amplitude = amplitude_index;
    }
    begin_block(state, BLOCK_CLOAD);
    return CCX_OK;
}

/*
 * 解析频率选项文本为非负整数；缺省时保留默认值 1，0 表示关闭该打印。
 * text：选项文本；value：输出频率；state：解析器状态。
 * 返回值：成功返回 CCX_OK，否则返回 CCX_ERR_INPUT。
 */
static int parse_frequency_option(const char *text, double *value,
                                  CcxParserState *state)
{
    ccx_int frequency;

    if (!ccx_parse_int64(text, &frequency) || frequency < 0 ||
        frequency > INT_MAX) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "FREQUENCY 必须为非负整数且不超过 INT_MAX");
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
static int handle_node_print(CcxParserState *state, const CcxKeyword *keyword)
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
static int handle_node_file(CcxParserState *state, const CcxKeyword *keyword)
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
static int handle_el_file(CcxParserState *state, const CcxKeyword *keyword)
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
    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_frequency ||
          state->spec->has_buckle || state->spec->has_dynamic)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*END STEP 前缺少 *STEP 或分析类型");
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
    if (state->coupling_pending &&
        !ccx_names_equal(keyword.keyword, "*KINEMATIC")) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 之后必须紧跟 *KINEMATIC");
        return state->error->code;
    }
    if (!ccx_names_equal(keyword.keyword, "*MATERIAL") &&
        !ccx_names_equal(keyword.keyword, "*ELASTIC") &&
        !ccx_names_equal(keyword.keyword, "*DENSITY") &&
        !ccx_names_equal(keyword.keyword, "*EXPANSION") &&
        !ccx_names_equal(keyword.keyword, "*PLASTIC") &&
        !ccx_names_equal(keyword.keyword, "*CYCLIC HARDENING") &&
        !ccx_names_equal(keyword.keyword, "*HYPERELASTIC") &&
        !ccx_names_equal(keyword.keyword, "*CREEP")) {
        state->active_material = CCX_INDEX_NONE;
    }
    if (!ccx_names_equal(keyword.keyword, "*AMPLITUDE")) {
        state->active_amplitude = CCX_INDEX_NONE;
    }
    if (!ccx_names_equal(keyword.keyword, "*SURFACE INTERACTION") &&
        !ccx_names_equal(keyword.keyword, "*SURFACE BEHAVIOR") &&
        !ccx_names_equal(keyword.keyword, "*FRICTION")) {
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
    } else if (ccx_names_equal(keyword.keyword, "*PLASTIC")) {
        status = handle_plastic(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CYCLIC HARDENING")) {
        status = handle_cyclic_hardening(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*HYPERELASTIC")) {
        status = handle_hyperelastic(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*CREEP")) {
        status = handle_creep(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*AMPLITUDE")) {
        status = handle_amplitude(state, &keyword);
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
    } else if (ccx_names_equal(keyword.keyword, "*DYNAMIC")) {
        status = handle_dynamic(state, &keyword);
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
    } else if (ccx_names_equal(keyword.keyword, "*BEAM SECTION")) {
        status = handle_beam_section(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SHELL SECTION")) {
        status = handle_shell_section(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*NODAL THICKNESS")) {
        status = handle_nodal_thickness(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*EQUATION")) {
        status = handle_equation(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SURFACE")) {
        status = handle_surface(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SURFACE INTERACTION")) {
        status = handle_surface_interaction(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*SURFACE BEHAVIOR")) {
        status = handle_surface_behavior(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*FRICTION")) {
        status = handle_friction(state, &keyword);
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
    } else if (ccx_names_equal(keyword.keyword, "*SPRING")) {
        status = handle_spring(state, &keyword);
    } else if (ccx_names_equal(keyword.keyword, "*DASHPOT")) {
        status = handle_dashpot(state, &keyword);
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
 * 在输入结束时检查模型语义和当前实现必需的分析步结构。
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
    if (!state->spec->has_static && !state->spec->has_dynamic &&
        !state->spec->has_frequency && !state->spec->has_buckle) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "分析步缺少 *STATIC、*DYNAMIC、*FREQUENCY 或 *BUCKLE");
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
        if (!state->model->materials[i].elastic_defined &&
            !state->model->materials[i].hyperelastic_defined) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料缺少 *ELASTIC 或 *HYPERELASTIC：%s",
                          state->model->materials[i].name);
            return state->error->code;
        }
        if (state->model->materials[i].plastic_defined &&
            state->model->materials[i].plastic_point_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "材料 *PLASTIC 缺少硬化曲线数据：%s",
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
    for (i = 0; i < (size_t)state->model->element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(state->model->elements[i].type);
        if (info == NULL) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "单元类型无效");
            return state->error->code;
        }
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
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
                      "*COUPLING 之后缺少 *KINEMATIC");
        return state->error->code;
    }
    if (state->spec->rayleigh_damping_defined && !state->spec->has_dynamic) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DAMPING 仅支持 *DYNAMIC 结构动力学分析");
        return state->error->code;
    }
    if (!state->spec->has_dynamic &&
        (state->spec->initial_displacement_count > 0 ||
         state->spec->initial_velocity_count > 0)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "位移/速度 *INITIAL CONDITIONS 仅支持 *DYNAMIC 分析");
        return state->error->code;
    }
    if (!state->spec->has_dynamic &&
        (state->spec->node_file_v || state->spec->node_print_v ||
         state->spec->el_file_ener)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "速度或 ENER 输出仅支持 *DYNAMIC 分析");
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
    if (ccx_model_validate_nodal_thickness_sections(state->model,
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
    state.coupling_ref_node = CCX_INDEX_NONE;
    state.coupling_surface = CCX_INDEX_NONE;
    state.active_amplitude = CCX_INDEX_NONE;
    state.load_amplitude = CCX_INDEX_NONE;
    state.boundary_amplitude = CCX_INDEX_NONE;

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
