#include "analysis.h"
#include "contact.h"
#include "input.h"
#include "model.h"
#include "output.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 当前测试累计检查数和失败数。 */
static int g_ct_checks = 0;
static int g_ct_failures = 0;
static const char *g_ct_workdir = ".";

#define CT_REQUIRE(condition, message)                                       \
    do {                                                                      \
        ++g_ct_checks;                                                        \
        if (!(condition)) {                                                   \
            ++g_ct_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)

#define CT_CHECK(condition, message)                                         \
    do {                                                                      \
        ++g_ct_checks;                                                        \
        if (!(condition)) {                                                   \
            ++g_ct_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/* 两个共面立方体算例的节点和公共集合。 */
static const char *const CT_STACK_PREFIX =
    "*NODE\n"
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
    "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
    "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
    "*NSET,NSET=NBASE\n1,2,3,4\n"
    "*NSET,NSET=NSLAV\n9,10,11,12\n"
    "*NSET,NSET=NSIDE\n5,6,7,8,9,10,11,12,13,14,15,16\n"
    "*NSET,NSET=NTOP\n13,14,15,16\n"
    "*NSET,NSET=NBOTALL\n1,2,3,4,5,6,7,8\n"
    "*NSET,NSET=NTOPCUBE\n9,10,11,12,13,14,15,16\n";

/* 单材料两单元公共连接块。 */
static const char *const CT_ELEMENTS =
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
    "1,1,2,3,4,5,6,7,8\n"
    "2,9,10,11,12,13,14,15,16\n";
static const char *const CT_PROPERTIES =
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";
static const char *const CT_BOUNDARY_STACK =
    "*BOUNDARY\nNBASE,1,3\nNSIDE,1,2\n";
static const char *const CT_CONTACT_NORMAL =
    "*SURFACE,NAME=SMAST\n1,S2\n"
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
    "*SURFACE INTERACTION,NAME=SI1\n"
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";

/*
 * 构造两个叠放立方体的完整输入文本。
 * buffer、size：输出缓冲区和容量；elements：单元块；boundary：边界块；
 * properties：材料和截面块；contact：接触或绑定块；step_options：*STEP 选项；
 * increment：*STATIC 数据行；loads：*CLOAD 数据行。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_stack_case(char *buffer, size_t size, const char *elements,
                            const char *boundary, const char *properties,
                            const char *contact, const char *step_options,
                            const char *increment, const char *loads)
{
    int length = snprintf(
        buffer, size,
        "%s%s%s%s%s*STEP%s\n*STATIC\n%s*CLOAD\n%s"
        "*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n",
        CT_STACK_PREFIX, elements, boundary, properties, contact, step_options,
        increment, loads);
    return length >= 0 && (size_t)length < size;
}

/*
 * 判断文本文件是否包含指定子串。
 * path：文件路径；needle：目标子串。返回值：包含返回 1，否则返回 0。
 */
static int file_contains(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            found = 1;
            break;
        }
    }
    fclose(file);
    return found;
}

/*
 * 解析 FRD 接触块中的一行数据，要求行首为 " -1"、随后节点号和 6 个实数。
 * line：文本行；node_id：输出节点号；values：输出 6 个分量。
 * 返回值：格式有效返回 1，否则返回 0。
 */
static int parse_frd_contact_line(const char *line, long long *node_id,
                                  double values[6])
{
    const char *cursor;
    char *end;
    int k;

    if (strncmp(line, " -1", 3) != 0) {
        return 0;
    }
    cursor = line + 3;
    *node_id = strtoll(cursor, &end, 10);
    if (end == cursor) {
        return 0;
    }
    cursor = end;
    for (k = 0; k < 6; ++k) {
        values[k] = strtod(cursor, &end);
        if (end == cursor) {
            return 0;
        }
        cursor = end;
    }
    while (*cursor == ' ' || *cursor == '\t' || *cursor == '\n' ||
           *cursor == '\r') {
        ++cursor;
    }
    return *cursor == '\0';
}

/*
 * 在 FRD 文件的 CONTACT 块中查找指定从节点的一行并取出 6 个分量。
 * path：文件路径；node_id：从节点号；values：输出 6 个分量。
 * 返回值：找到返回 1，否则返回 0。
 */
static int frd_contact_row(const char *path, ccx_int node_id,
                           double values[6])
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, " -4  CONTACT") != NULL) {
            in_block = 1;
            continue;
        }
        if (!in_block) {
            continue;
        }
        if (strncmp(line, " -3", 3) == 0) {
            break;
        }
        {
            long long id = 0;
            double row[6];
            if (parse_frd_contact_line(line, &id, row) && id == node_id) {
                memcpy(values, row, sizeof(row));
                found = 1;
                break;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 统计 FRD 文件 CONTACT 块中的数据行数量。
 * path：文件路径。返回值：接触块数据行数，文件无法打开返回 -1。
 */
static int count_frd_contact_rows(const char *path)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int count = 0;

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, " -4  CONTACT") != NULL) {
            in_block = 1;
            continue;
        }
        if (!in_block) {
            continue;
        }
        if (strncmp(line, " -3", 3) == 0) {
            break;
        }
        {
            long long id = 0;
            double row[6];
            if (parse_frd_contact_line(line, &id, row)) {
                ++count;
            }
        }
    }
    fclose(file);
    return count;
}

/*
 * 解析 DAT 接触块的一行数据，要求节点号后跟 3 个实数。
 * line：文本行；node_id：输出节点号；values：输出 3 个分量。
 * 返回值：格式有效返回 1，否则返回 0。
 */
static int parse_dat_contact_line(const char *line, long long *node_id,
                                  double values[3])
{
    const char *cursor = line;
    char *end;
    int k;

    *node_id = strtoll(cursor, &end, 10);
    if (end == cursor) {
        return 0;
    }
    cursor = end;
    for (k = 0; k < 3; ++k) {
        values[k] = strtod(cursor, &end);
        if (end == cursor) {
            return 0;
        }
        cursor = end;
    }
    while (*cursor == ' ' || *cursor == '\t' || *cursor == '\n' ||
           *cursor == '\r') {
        ++cursor;
    }
    return *cursor == '\0';
}

/*
 * 在 DAT 文件指定标题的接触块中查找节点行或统计数据行数。
 * path：文件路径；header：块标题子串；node_id：目标节点号；values：输出
 * 3 个分量；find_row：1 表示查找节点行，0 表示只统计行数。
 * 返回值：查找模式找到返回 1，统计模式返回行数，否则返回 0。
 */
static int dat_contact_lookup(const char *path, const char *header,
                              ccx_int node_id, double values[3],
                              int find_row)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int count = 0;

    if (file == NULL) {
        return find_row ? 0 : -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (!in_block) {
            if (strstr(line, header) != NULL) {
                in_block = 1;
            }
            continue;
        }
        {
            long long id = 0;
            double row[3];
            int blank = 1;
            const char *scan;

            for (scan = line; *scan != '\0'; ++scan) {
                if (*scan != ' ' && *scan != '\t' && *scan != '\n' &&
                    *scan != '\r') {
                    blank = 0;
                    break;
                }
            }
            if (blank) {
                if (count > 0) {
                    break;
                }
                continue;
            }
            if (!parse_dat_contact_line(line, &id, row)) {
                break;
            }
            ++count;
            if (find_row && id == node_id) {
                memcpy(values, row, sizeof(row));
                fclose(file);
                return 1;
            }
        }
    }
    fclose(file);
    return find_row ? 0 : count;
}

/* 前置声明：把测试输入文本写入工作目录并解析（定义见下）。 */
static int parse_contact_case(const char *name, const char *text,
                              CcxModel *model, CcxAnalysisSpec *spec,
                              CcxError *error);

/*
 * 接触装配测试回调收集器。
 * dof_count 为整体自由度数；force 累加节点力；tangent 累加行优先切线条目。
 */
typedef struct CtLawSink {
    ccx_int dof_count;                  /* 整体自由度数。 */
    double *force;                      /* 节点力累加数组。 */
    double *tangent;                    /* 行优先切线累加数组。 */
} CtLawSink;

/*
 * 收集一个整体自由度的接触力贡献。
 * context：CtLawSink 指针；dof：整体自由度索引；value：力增量。
 */
static void ct_law_force_sink(void *context, ccx_int dof, double value)
{
    CtLawSink *sink = (CtLawSink *)context;
    if (sink != NULL && sink->force != NULL && dof >= 0 &&
        dof < sink->dof_count) {
        sink->force[dof] += value;
    }
}

/*
 * 收集一个整体切线条目。
 * context：CtLawSink 指针；row、col：整体自由度索引；value：切线增量。
 */
static void ct_law_entry_sink(void *context, ccx_int row, ccx_int col,
                              double value)
{
    CtLawSink *sink = (CtLawSink *)context;
    if (sink != NULL && sink->tangent != NULL && row >= 0 &&
        col >= 0 && row < sink->dof_count && col < sink->dof_count) {
        sink->tangent[row * sink->dof_count + col] += value;
    }
}

/*
 * 解析接触输入并建立接触工作区（参考构型、绑定刚度 1）。
 * name、text：输入文件名和文本；model、spec、workspace：输出对象；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int ct_build_contact_workspace(const char *name, const char *text,
                                      CcxModel *model, CcxAnalysisSpec *spec,
                                      CcxContactWorkspace *workspace,
                                      CcxError *error)
{
    int status = parse_contact_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(workspace, 0, sizeof(*workspace));
    return ccx_contact_workspace_build(workspace, model, 0, 1.0, error);
}

/*
 * 在指定从节点法向位移下装配接触力与切线。
 * workspace：接触工作区；slave_index：接触对内的从节点序号；gap：法向位移
 * （等于该节点初始间隙为零时的间隙）；force、tangent：调用前分配的累加
 * 缓冲区；error：错误对象。返回值：成功返回 CCX_OK，否则返回错误码。
 * 函数同时更新工作区试验状态并覆盖 force、tangent 缓冲区。
 */
static int ct_assemble_at_gap(CcxContactWorkspace *workspace,
                              ccx_int slave_index, double gap, double *force,
                              double *tangent, CcxError *error)
{
    CtLawSink sink;
    double *u_global;
    ccx_int dof_count =
        (ccx_int)workspace->model->node_count * 6;
    ccx_int node = workspace->pairs[0].slave_nodes[slave_index];
    int status;

    memset(force, 0, (size_t)dof_count * sizeof(*force));
    memset(tangent, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*tangent));
    u_global = (double *)calloc((size_t)dof_count, sizeof(*u_global));
    if (u_global == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配接触规律测试位移失败");
        return error->code;
    }
    u_global[node * 6 + 2] = gap;
    sink.dof_count = dof_count;
    sink.force = force;
    sink.tangent = tangent;
    status = ccx_contact_assemble(workspace, u_global, 1, ct_law_force_sink,
                                  ct_law_entry_sink, &sink, error);
    free(u_global);
    return status;
}

/*
 * 把测试输入文本写入工作目录并解析。
 * name：文件名；text：输入文本；model、spec：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int parse_contact_case(const char *name, const char *text,
                              CcxModel *model, CcxAnalysisSpec *spec,
                              CcxError *error)
{
    char path[1200];
    FILE *file;
    int length = snprintf(path, sizeof(path), "%s/%s", g_ct_workdir, name);

    if (length < 0 || (size_t)length >= sizeof(path)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入路径过长");
        return error->code;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    if (fputs(text, file) == EOF || fclose(file) != 0) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 解析并运行一个静力接触测试输入。
 * name：文件名；text：输入文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，解析或求解失败返回相应错误码。
 */
static int run_contact_case(const char *name, const char *text,
                            CcxModel *model, CcxAnalysisSpec *spec,
                            CcxStaticResult *result, CcxError *error)
{
    int status = parse_contact_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_analyze_static(model, spec, result, error);
}

/*
 * 期望输入解析失败并检查错误信息包含指定关键字。
 * name：文件名；text：输入文本；token：期望错误子串；message：断言说明。
 */
static void expect_parse_error(const char *name, const char *text,
                               const char *token, const char *message)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case(name, text, &model, &spec, &error);
    CT_CHECK(status != CCX_OK && strstr(error.message, token) != NULL,
             message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 期望输入解析成功但分析失败并检查错误信息包含指定关键字。
 * name：文件名；text：输入文本；token：期望错误子串；message：断言说明。
 */
static void expect_analysis_error(const char *name, const char *text,
                                  const char *token, const char *message)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case(name, text, &model, &spec, &result, &error);
    CT_CHECK(status != CCX_OK && strstr(error.message, token) != NULL,
             message);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 期望标准叠放立方体输入中的接触行为解析失败并包含指定错误子串。
 * name：文件名；contact：接触定义文本；token：期望错误子串；message：断言说明。
 */
static void expect_behavior_error(const char *name, const char *contact,
                                  const char *token, const char *message)
{
    char text[16384];
    if (!build_stack_case(text, sizeof(text), CT_ELEMENTS, CT_BOUNDARY_STACK,
                          CT_PROPERTIES, contact, "", "0.1,1.,1e-6,0.1\n",
                          "NTOP,3,-2.5\n")) {
        CT_CHECK(0, "构造接触行为错误输入失败");
        return;
    }
    expect_parse_error(name, text, token, message);
}

/*
 * 测试接触、绑定关键字解析以及未支持选项错误。
 */
static void test_contact_parser(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int interaction;
    ccx_int smast;
    ccx_int sslav;
    ccx_int sslavelem;
    int status;
    const char *valid_contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE,NAME=SSLAVELEM\n2,S6\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
        "100000.\n"
        "*FRICTION\n0.5,10000.\n"
        "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO\nSSLAV,SMAST\n";

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES,
                                valid_contact, "", "0.1,1.,1e-6,0.1\n",
                                "NTOP,3,-2.5\n"),
               "构造接触解析输入失败");
    status = parse_contact_case("ct_parser_valid.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, "有效接触和绑定输入应解析成功");
    CT_CHECK(model.surface_count == 3 && model.contact_pair_count == 1 &&
                 model.tie_count == 1 && model.interaction_count == 1,
             "接触和绑定模型对象数量应正确");
    smast = ccx_model_find_surface(&model, "SMAST");
    sslav = ccx_model_find_surface(&model, "SSLAV");
    sslavelem = ccx_model_find_surface(&model, "SSLAVELEM");
    CT_CHECK(smast != CCX_INDEX_NONE && sslav != CCX_INDEX_NONE &&
                 sslavelem != CCX_INDEX_NONE,
             "应按名称找到三个面");
    if (smast != CCX_INDEX_NONE && sslav != CCX_INDEX_NONE &&
        sslavelem != CCX_INDEX_NONE) {
        CT_CHECK(model.surfaces[smast].type == CCX_SURFACE_ELEMENT &&
                     model.surfaces[smast].face_count == 1 &&
                     model.surfaces[smast].faces[0].node_count == 4,
                 "主单元面应保存一个四节点面记录");
        CT_CHECK(model.surfaces[sslav].type == CCX_SURFACE_NODE &&
                     model.surfaces[sslav].node_count == 4 &&
                     model.surfaces[sslav].face_count == 0,
                 "节点从面应保存四个节点且无单元面");
        CT_CHECK(model.surfaces[sslavelem].type == CCX_SURFACE_ELEMENT &&
                     model.surfaces[sslavelem].face_count == 1 &&
                     model.surfaces[sslavelem].faces[0].node_count == 4,
                 "单元从面应保存面记录");
    }
    interaction = ccx_model_find_interaction(&model, "SI1");
    CT_CHECK(interaction != CCX_INDEX_NONE &&
                 model.interactions[interaction].behavior_defined == 1 &&
                 model.interactions[interaction].behavior_linear == 1 &&
                 fabs(model.interactions[interaction].normal_stiffness -
                      100000.0) < 1.0e-9,
             "线性接触相互作用法向刚度应正确");
    CT_CHECK(interaction != CCX_INDEX_NONE &&
                 model.interactions[interaction].friction_defined == 1 &&
                 fabs(model.interactions[interaction].friction_coefficient -
                      0.5) < 1.0e-12 &&
                 fabs(model.interactions[interaction].friction_stiffness -
                      10000.0) < 1.0e-9,
             "摩擦系数和切向罚刚度应正确");
    CT_CHECK(fabs(model.ties[0].position_tolerance - 0.01) < 1.0e-12 &&
                 model.ties[0].adjust == 0,
             "绑定位置容差和 ADJUST=NO 应正确解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        const char *bad =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV,S2\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造节点面错误输入失败");
        expect_parse_error("ct_err_node_fields.inp", text, "节点面",
                           "节点面每行应只接受一个节点号或节点集合名");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST,TYPE=FOO\n1,S2\n";
        CT_REQUIRE(build_stack_case(
                       text, sizeof(text),
                       CT_ELEMENTS, CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                       "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造未知面类型输入失败");
        expect_parse_error(
            "ct_err_surface_type.inp", text, "TYPE=ELEMENT",
            "未知 *SURFACE TYPE 应明确报错");
    }
    {
        const char *bad = "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造缺少相互作用行为输入失败");
        expect_parse_error("ct_err_behavior_no_interaction.inp", text,
                           "SURFACE INTERACTION",
                           "未定义相互作用时 *SURFACE BEHAVIOR 应报错");
    }
    {
        const char *hard =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, hard, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造 HARD 接触行为输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_contact_case("ct_hard.inp", text, &model, &spec,
                                    &error);
        CT_REQUIRE(status == CCX_OK, "HARD 接触行为应解析成功");
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].behavior_defined == 1 &&
                     model.interactions[interaction].behavior_hard == 1 &&
                     model.interactions[interaction].behavior_linear == 0,
                 "HARD 行为标志应正确保存");
        ccx_model_free(&model);
        ccx_analysis_spec_free(&spec);
    }
    {
        const char *bad =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n1000.\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造带数据行的 HARD 接触行为输入失败");
        expect_parse_error("ct_err_hard_data.inp", text, "不接受数据行",
                           "HARD 压力-过盈关系不应接受数据行");
    }
    {
        const char *exponential =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n"
            "1.e-4,0.01\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES,
                                    exponential, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造指数接触行为输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_contact_case("ct_exponential.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, "指数接触行为应解析成功");
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].behavior_exponential == 1 &&
                     fabs(model.interactions[interaction].exponential_c0 -
                          1.0e-4) < 1.0e-12 &&
                     fabs(model.interactions[interaction].exponential_p0 -
                          0.01) < 1.0e-12,
                 "指数接触参数应正确保存");
        ccx_model_free(&model);
        ccx_analysis_spec_free(&spec);
    }
    {
        const char *bad =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n"
            "1.e-4,-0.1\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造非正指数接触参数输入失败");
        expect_parse_error("ct_err_exponential.inp", text, "c0",
                           "非正指数接触参数应明确报错");
    }
    {
        const char *bad =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000.,0.1,0.001,2.0\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造多余线性行为字段输入失败");
        expect_parse_error("ct_err_behavior_fields.inp", text, "正法向刚度",
                           "线性行为超过三个字段应明确报错");
    }
    {
        const char *bad =
            "*SURFACE INTERACTION,NAME=SI1\n*FRICTION\n0.,0.1\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造零摩擦系数输入失败");
        expect_parse_error("ct_err_friction_zero.inp", text, "摩擦系数",
                           "非正摩擦系数应明确报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
            "SSLAV,SMAST\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造面面接触输入失败");
        expect_parse_error(
            "ct_err_surface_to_surface.inp", text, "NODE TO SURFACE",
            "SURFACE TO SURFACE 接触类型应明确报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST,TYPE=NODE\nNSLAV\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造节点主面输入失败");
        expect_parse_error("ct_err_master_node.inp", text, "主面",
                           "节点面作为接触主面应明确报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=MISSING,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造缺失相互作用输入失败");
        expect_parse_error("ct_err_missing_interaction.inp", text, "相互作用",
                           "接触对引用未定义相互作用应报错");
    }
    {
        const char *bad = "*TIE,NAME=T1,ADJUST=MAYBE\nNSLAV,SMAST\n";
        const char *surfaces = "*SURFACE,NAME=SMAST\n1,S2\n";
        char combined[1024];
        snprintf(combined, sizeof(combined), "%s%s", surfaces, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, combined,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造绑定 ADJUST 输入失败");
        expect_parse_error("ct_err_tie_adjust.inp", text, "ADJUST",
                           "*TIE 的无效 ADJUST 取值应明确报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST,TYPE=NODE\nNSLAV\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造节点主面绑定输入失败");
        expect_parse_error("ct_err_tie_master_node.inp", text, "主面",
                           "*TIE 使用节点面作为主面应报错");
    }
    {
        char custom[8192];
        snprintf(custom, sizeof(custom),
                 "%s%s%s%s"
                 "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                 "%s*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                 CT_PROPERTIES, CT_CONTACT_NORMAL);
        expect_parse_error("ct_err_surface_after_step.inp", custom, "STEP 之前",
                           "*STEP 之后定义接触面应报错");
    }
    {
        char custom[8192];
        snprintf(custom, sizeof(custom),
                 "%s%s%s%s%s"
                 "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                 "*CLOAD\nNTOP,3,-2.5\n*END STEP\n"
                 "*STEP\n*STATIC\n*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                 CT_PROPERTIES, CT_CONTACT_NORMAL);
        expect_parse_error("ct_err_second_step.inp", custom, "第二个分析步",
                           "接触静力步后第二分析步应报错");
    }
    {
        const char *bad_surfaces =
            "*SURFACE,NAME=SMAST\n1,S1\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO\n"
            "SSLAV,SMAST\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES,
                                    bad_surfaces, "",
                                    "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造超容差绑定输入失败");
        expect_analysis_error("ct_err_tie_tolerance.inp", text, "位置容差",
                              "绑定从节点超出位置容差应报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造缺少接触行为输入失败");
        /* 当前输入无行为定义但语法有效，求解前应明确拒绝。 */
        {
            CcxStaticResult result;
            CcxError local_error;
            int local_status;
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_static_result_init(&result);
            ccx_error_init(&local_error);
            local_status = run_contact_case(
                "ct_err_missing_behavior.inp", text, &model, &spec, &result,
                &local_error);
            CT_CHECK(local_status != CCX_OK &&
                         strstr(local_error.message, "SURFACE BEHAVIOR") !=
                             NULL,
                     "接触相互作用缺少线性行为应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        char custom[8192];
        CcxEigenResult eigen_result;
        snprintf(custom, sizeof(custom),
                 "%s%s%s%s%s"
                 "*STEP\n*FREQUENCY\n1\n*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                 CT_PROPERTIES, CT_CONTACT_NORMAL);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_eigen_result_init(&eigen_result);
        ccx_error_init(&error);
        status = parse_contact_case("ct_err_eigen_contact.inp", custom, &model,
                                    &spec, &error);
        CT_CHECK(status == CCX_OK, "带接触的频率输入应能解析");
        if (status == CCX_OK) {
            status = ccx_analyze_eigen(&model, &spec, &eigen_result, &error);
            CT_CHECK(status != CCX_OK && strstr(error.message, "接触") != NULL,
                     "模态或屈曲应拒绝接触模型");
        }
        ccx_eigen_result_free(&eigen_result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查三维向量长度。
 * vector：三维向量。返回值：欧氏范数。
 */
static double vector_length(const double vector[3])
{
    return sqrt(vector[0] * vector[0] + vector[1] * vector[1] +
                vector[2] * vector[2]);
}

/*
 * 测试主面投影、法向间隙、面积加权罚接触和摩擦增量状态。
 */
static void test_contact_projection_and_friction(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxSurface *master;
    ccx_int slave_node;
    double *u_global;
    CcxContactProjection projection;
    double point[3];
    double force[CCX_CONTACT_MAX_LOCAL_NODES][3];
    double tangent[CCX_CONTACT_LOCAL_DOFS][CCX_CONTACT_LOCAL_DOFS];
    ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES];
    ccx_int local_count;
    CcxContactNodeState committed;
    CcxContactNodeState trial;
    ccx_int i;
    int a;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES,
                                CT_CONTACT_NORMAL, "", "0.1,1.,1e-6,0.1\n",
                                "NTOP,3,-2.5\n"),
               "构造投影测试输入失败");
    status = parse_contact_case("ct_projection.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, "投影测试模型应解析成功");
    master = &model.surfaces[ccx_model_find_surface(&model, "SMAST")];
    slave_node = ccx_model_find_node(&model, 9);
    CT_REQUIRE(slave_node != CCX_INDEX_NONE && master->face_count == 1,
               "应找到主面和从节点");
    u_global = (double *)calloc((size_t)model.node_count * 6,
                                sizeof(*u_global));
    CT_REQUIRE(u_global != NULL, "分配投影位移数组失败");

    point[0] = 0.25;
    point[1] = 0.75;
    point[2] = 1.5;
    status = ccx_contact_project_point(master, &model, u_global, point,
                                       &projection, &error);
    CT_CHECK(status == CCX_OK, "面上方点投影应成功");
    CT_CHECK(fabs(projection.distance - 0.5) < 1.0e-10,
             "面上方 0.5 距离投影距离应为 0.5");
    CT_CHECK(fabs(projection.point[0] - 0.25) < 1.0e-10 &&
                 fabs(projection.point[1] - 0.75) < 1.0e-10 &&
                 fabs(projection.point[2] - 1.0) < 1.0e-10,
             "投影点应落在主面内部");
    CT_CHECK(fabs(projection.normal[0]) < 1.0e-12 &&
                 fabs(projection.normal[1]) < 1.0e-12 &&
                 fabs(projection.normal[2] - 1.0) < 1.0e-12,
             "主面朝外法向应为 +z");
    CT_CHECK(fabs(vector_length(projection.tangent1) - 1.0) < 1.0e-12 &&
                 fabs(vector_length(projection.tangent2) - 1.0) < 1.0e-12 &&
                 fabs(projection.tangent1[0] * projection.tangent2[0] +
                      projection.tangent1[1] * projection.tangent2[1] +
                      projection.tangent1[2] * projection.tangent2[2]) <
                     1.0e-12,
             "投影点局部切向基应为单位正交向量");
    CT_CHECK(fabs(projection.tangent1[0] * projection.normal[0] +
                  projection.tangent1[1] * projection.normal[1] +
                  projection.tangent1[2] * projection.normal[2]) < 1.0e-12 &&
                 fabs(projection.tangent2[0] * projection.normal[0] +
                      projection.tangent2[1] * projection.normal[1] +
                      projection.tangent2[2] * projection.normal[2]) <
                     1.0e-12,
             "局部切向基应与主面法向正交");
    CT_CHECK(fabs(projection.xi + 0.5) < 1.0e-8 &&
                 fabs(projection.eta - 0.5) < 1.0e-8,
             "面自然坐标应为 (-0.5,0.5)");
    {
        double weight_sum = 0.0;
        for (i = 0; i < projection.master_node_count; ++i) {
            weight_sum += projection.weights[i];
        }
        CT_CHECK(fabs(weight_sum - 1.0) < 1.0e-12,
                 "主面形函数权重和应为 1");
    }

    point[0] = 1.5;
    point[1] = 0.5;
    point[2] = 1.25;
    status = ccx_contact_project_point(master, &model, u_global, point,
                                       &projection, &error);
    CT_CHECK(status == CCX_OK && fabs(projection.point[0] - 1.0) < 1.0e-8 &&
                 fabs(projection.point[1] - 0.5) < 1.0e-8 &&
                 fabs(projection.distance - sqrt(0.3125)) < 1.0e-8,
             "面外点应投影到主面边界");
    point[0] = 0.5;
    point[1] = 0.5;
    point[2] = 0.9;
    status = ccx_contact_project_point(master, &model, NULL, point,
                                       &projection, &error);
    CT_CHECK(status == CCX_OK && fabs(projection.distance - 0.1) < 1.0e-10 &&
                 fabs(projection.normal[2] - 1.0) < 1.0e-12,
             "参考构型投影应给出正确法向和距离");

    memset(&committed, 0, sizeof(committed));
    committed.face_index = CCX_INDEX_NONE;
    for (a = 0; a < 3; ++a) {
        u_global[slave_node * 6 + a] = 0.0;
    }
    u_global[slave_node * 6 + 2] = -0.01;
    status = ccx_contact_evaluate_node(
        &model, master, slave_node, u_global, &committed, 0, 0.25, 100000.0,
        1, 0.5, 10000.0, 0, &trial, &local_count, local_nodes, force, tangent,
        &error);
    CT_CHECK(status == CCX_OK && trial.active == 1 && local_count == 5,
             "法向过盈应从节点接触激活");
    CT_CHECK(fabs(trial.gap + 0.01) < 1.0e-12 &&
                 fabs(trial.pressure - 1000.0) < 1.0e-8,
             "法向间隙 -0.01 应对应 1000 压力");
    CT_CHECK(fabs(force[0][2] + 250.0) < 1.0e-8 &&
                 fabs(force[0][0]) < 1.0e-10,
             "面积 0.25 的从节点法向残差力应为 -250");
    CT_CHECK(fabs(tangent[2][2] - 25000.0) < 1.0e-6 &&
                 fabs(tangent[0][0] - 2500.0) < 1.0e-6,
             "法向和粘着切向局部切线应按面积加权");
    {
        double sum[3] = {0.0, 0.0, 0.0};
        for (i = 0; i < local_count; ++i) {
            for (a = 0; a < 3; ++a) {
                sum[a] += force[i][a];
            }
        }
        CT_CHECK(vector_length(sum) < 1.0e-8,
                 "接触局部节点残差力合力应为零");
    }
    committed = trial;

    u_global[slave_node * 6 + 0] = 0.002;
    u_global[slave_node * 6 + 2] = -0.01;
    status = ccx_contact_evaluate_node(
        &model, master, slave_node, u_global, &committed, 0, 0.25, 100000.0,
        1, 0.5, 10000.0, 0, &trial, &local_count, local_nodes, force, tangent,
        &error);
    CT_CHECK(status == CCX_OK && trial.active == 1 && trial.stick == 1 &&
                 trial.slip == 0.0,
             "切向位移 0.002 时应保持粘着");
    CT_CHECK(fabs(trial.traction[0] + 20.0) < 1.0e-8 &&
                 fabs(force[0][0] - 5.0) < 1.0e-8 &&
                 fabs(trial.pressure - 1000.0) < 1.0e-8,
             "粘着切向应力 -20 对应从节点残差力 +5");
    committed = trial;

    u_global[slave_node * 6 + 0] = 0.2;
    u_global[slave_node * 6 + 2] = -0.01;
    status = ccx_contact_evaluate_node(
        &model, master, slave_node, u_global, &committed, 0, 0.25, 100000.0,
        1, 0.5, 10000.0, 0, &trial, &local_count, local_nodes, force, tangent,
        &error);
    CT_CHECK(status == CCX_OK && trial.active == 1 && trial.stick == 0,
             "超过摩擦容量后应进入滑动状态");
    CT_CHECK(fabs(trial.traction[0] + 500.0) < 1.0e-8 &&
                 fabs(force[0][0] - 125.0) < 1.0e-8,
             "滑动切向应力应限制为 -mu*p=-500");
    CT_CHECK(fabs(trial.slip - 0.15) < 1.0e-9,
             "滑动累计滑移量应为 0.15");
    {
        double expected1 =
            trial.traction[0] * trial.tangent1[0] +
            trial.traction[1] * trial.tangent1[1] +
            trial.traction[2] * trial.tangent1[2];
        double expected2 =
            trial.traction[0] * trial.tangent2[0] +
            trial.traction[1] * trial.tangent2[1] +
            trial.traction[2] * trial.tangent2[2];
        CT_CHECK(fabs(trial.local_traction[0] - expected1) < 1.0e-8 &&
                     fabs(trial.local_traction[1] - expected2) < 1.0e-8,
                 "局部切向接触应力应为物理切向应力在局部基上的投影");
        CT_CHECK(fabs(fabs(trial.local_relative[0]) - 0.2) < 1.0e-10 &&
                     fabs(trial.local_relative[1]) < 1.0e-10,
                 "局部切向相对位移应只含切向滑动分量");
    }
    committed = trial;

    u_global[slave_node * 6 + 0] = 0.195;
    u_global[slave_node * 6 + 2] = -0.01;
    status = ccx_contact_evaluate_node(
        &model, master, slave_node, u_global, &committed, 0, 0.25, 100000.0,
        1, 0.5, 10000.0, 0, &trial, &local_count, local_nodes, force, tangent,
        &error);
    CT_CHECK(status == CCX_OK && trial.stick == 1 &&
                 fabs(trial.slip - 0.15) < 1.0e-9,
             "反向小幅卸载应回到粘着且滑移不变");
    CT_CHECK(fabs(trial.traction[0] + 450.0) < 1.0e-8 &&
                 fabs(force[0][0] - 112.5) < 1.0e-8,
             "反向卸载后切向应力应为 -450");
    committed = trial;

    u_global[slave_node * 6 + 0] = 0.195;
    u_global[slave_node * 6 + 2] = 0.01;
    status = ccx_contact_evaluate_node(
        &model, master, slave_node, u_global, &committed, 0, 0.25, 100000.0,
        1, 0.5, 10000.0, 0, &trial, &local_count, local_nodes, force, tangent,
        &error);
    CT_CHECK(status == CCX_OK && trial.active == 0 && local_count == 0 &&
                 trial.pressure == 0.0 && trial.traction[0] == 0.0,
             "间隙为正时应分离并清除接触力");
    CT_CHECK(fabs(trial.slip - 0.15) < 1.0e-9,
             "分离后累计滑移历史应保留");
    CT_CHECK(trial.local_traction[0] == 0.0 &&
                 trial.local_traction[1] == 0.0,
             "分离状态局部切向接触应力应为零");
    CT_CHECK(fabs(fabs(trial.local_relative[0]) - 0.195) < 1.0e-10,
             "分离状态仍应按当前投影记录局部相对位移");

    free(u_global);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查接触状态数组中所有记录均激活且压力为正。
 * result：静力结果；message：断言说明。
 */
static void check_all_contact_active(const CcxStaticResult *result,
                                     const char *message)
{
    ccx_int i;
    for (i = 0; i < result->contact_status_count; ++i) {
        CT_CHECK(result->contact_statuses[i].active == 1 &&
                     result->contact_statuses[i].pressure > 0.0,
                 message);
    }
}

/*
 * 测试无摩擦双立方体压缩接触的位移、间隙、压力和反力。
 */
static void test_contact_normal_block(void)
{
    char text[16384];
    char path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES,
                                CT_CONTACT_NORMAL, "", "0.1,1.,1e-6,0.1\n",
                                "NTOP,3,-2.5\n"),
               "构造法向接触块输入失败");
    status = run_contact_case("ct_normal_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, "法向接触块应求解成功");
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.is_material_nonlinear == 0,
             "法向接触结果应标记接触非线性");
    CT_CHECK(result.contact_status_count == 4,
             "四个从节点应写出四条接触状态");
    check_all_contact_active(&result, "全部从节点应保持激活接触");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(fabs(state->gap + 1.0e-5) < 1.0e-9 &&
                     fabs(state->pressure - 10.0) < 1.0e-6,
                 "接触间隙应为 -1e-5 且压力应为 10");
        CT_CHECK(vector_length(state->traction) < 1.0e-8,
                 "无摩擦接触切向应力应为零");
        CT_CHECK(state->stick == 1 && state->slip == 0.0,
                 "无摩擦接触应标记粘着且无滑移");
    }
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.007438571) < 1.0e-7,
             "从节点竖向位移应为 -0.00743857");
    CT_CHECK(fabs(result.displacements[12 * 3 + 2] + 0.014867142) < 1.0e-7,
             "顶部节点竖向位移应为 -0.01486714");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5,
             "底部固定面竖向反力总和应为 10");
    CT_CHECK(result.max_free_residual < 1.0e-6 &&
                 result.increment_count >= 10 && result.iteration_count > 0,
             "接触增量求解应满足残差并完成多个增量");
    CT_CHECK(fabs(result.reactions[4 * 3 + 2]) < 1.0e-7,
             "无摩擦接触主面自由节点的竖向反力应为零");
    snprintf(path, sizeof(path), "%s/ct_normal_out", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_CHECK(status == CCX_OK, "接触结果文件应能写出");
    snprintf(path, sizeof(path), "%s/ct_normal_out.dat", g_ct_workdir);
    CT_CHECK(file_contains(path, "contact status") &&
                 file_contains(path, "pressure"),
             "接触 DAT 应包含接触状态表");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 HARD 压力-过盈行为按默认 50 倍弹性模量罚刚度求解。
 */
static void test_contact_hard_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n";
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 HARD 接触块输入失败");
    status = run_contact_case("ct_hard_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4,
             "HARD 接触应写出四条从节点状态");
    check_all_contact_active(&result, "HARD 接触从节点应全部激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(fabs(state->pressure - 10.0) < 1.0e-6 &&
                     fabs(state->gap + 2.0e-4) < 1.0e-8,
                 "HARD 接触应以 50E 罚刚度给出压力与间隙");
    }
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-6,
             "HARD 接触反力应平衡且满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试指数压力-过盈接触关系 p = p0*exp(-beta*g)，beta = ln(100)/c0。
 */
static void test_contact_exponential_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n"
        "1.e-4,0.01\n";
    double beta = log(100.0) / 1.0e-4;
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造指数接触块输入失败");
    status = run_contact_case("ct_exponential_block.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4,
             "指数接触应写出四条从节点状态");
    check_all_contact_active(&result, "指数接触从节点应全部激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double expected_gap = -log(10.0 / 0.01) / beta;
        CT_CHECK(fabs(state->pressure - 10.0) < 1.0e-6 &&
                     fabs(state->gap - expected_gap) < 1.0e-8,
                 "指数接触压力和间隙应满足压力-过盈曲线");
        CT_CHECK(fabs(state->pressure -
                      0.01 * exp(-beta * state->gap)) < 1.0e-6,
                 "指数接触压力应等于 p0*exp(-beta*g)");
    }
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-6,
             "指数接触反力应平衡且满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试粘着摩擦接触块的压力分布、切向应力和整体反力。
 */
static void test_contact_friction_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *boundary =
        "*BOUNDARY\nNBOTALL,1,3\nNYFIX,2,2\n";
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n100000.\n"
        "*FRICTION\n0.5,10000.\n";
    double pressure_sum = 0.0;
    double traction_sum = 0.0;
    double reaction_x = 0.0;
    double reaction_z = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    {
        char custom[16384];
        snprintf(custom, sizeof(custom),
                 "%s%s*NSET,NSET=NYFIX\n9,10,11,12,13,14,15,16\n%s%s%s"
                 "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                 "*CLOAD\nNTOP,3,-2.5\nNTOP,1,0.25\n"
                 "*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, boundary, CT_PROPERTIES,
                 contact);
        CT_REQUIRE(strlen(custom) < sizeof(text), "摩擦接触输入过长");
        memcpy(text, custom, strlen(custom) + 1);
    }
    status = run_contact_case("ct_friction_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, "粘着摩擦接触块应求解成功");
    CT_CHECK(result.contact_status_count == 4 &&
                 result.is_contact_nonlinear == 1,
             "摩擦接触应产生四条状态");
    check_all_contact_active(&result, "摩擦接触从节点应全部激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(state->stick == 1 && fabs(state->slip) < 1.0e-12,
                 "未超过摩擦容量时应粘着且滑移为零");
        CT_CHECK(state->pressure > 0.0 &&
                     fabs(state->pressure * 0.01 -
                          -state->gap * 100000.0 * 0.01) < 1.0e-7,
                 "接触压力应满足线性压力-过盈关系");
        pressure_sum += state->pressure * 0.25;
        traction_sum += state->traction[0] * 0.25;
    }
    CT_CHECK(fabs(pressure_sum - 10.0) < 1.0e-5,
             "四个从节点压力合力应为 10");
    CT_CHECK(fabs(traction_sum + 1.0) < 1.0e-5,
             "物理切向接触应力合力应平衡 1 的水平载荷");
    for (i = 0; i < 8; ++i) {
        reaction_x += result.reactions[i * 3 + 0];
        reaction_z += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_x + 1.0) < 1.0e-5 &&
                 fabs(reaction_z - 10.0) < 1.0e-5,
             "固定底面反力应平衡水平和竖向载荷");
    CT_CHECK(result.max_free_residual < 1.0e-5,
             "摩擦接触求解应满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试绑定双立方体压缩的位移连续性和反力平衡。
 */
static void test_tie_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *tie =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n";
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, tie, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造绑定块输入失败");
    status = run_contact_case("ct_tie_block.inp", text, &model, &spec, &result,
                              &error);
    CT_REQUIRE(status == CCX_OK, "绑定双立方体应求解成功");
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.contact_status_count == 0,
             "绑定结果应标记接触非线性且没有接触对状态");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.007428571) < 1.0e-5,
             "绑定从节点竖向位移应接近整体压缩解析值");
    CT_CHECK(fabs(result.displacements[12 * 3 + 2] + 0.014857142) < 1.0e-5,
             "绑定顶部节点位移应接近总高度压缩解析值");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] -
                  result.displacements[4 * 3 + 2]) < 1.0e-5,
             "绑定从节点与主面节点竖向位移应连续");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-5,
             "绑定块反力应平衡且残差收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 *TIE,ADJUST=YES：初始有间隙的从面在零外载下被拉到主面投影位置。
 */
static void test_tie_adjust_block(void)
{
    const char *input =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,1.02\n10,1,0,1.02\n11,1,1,1.02\n12,0,1,1.02\n"
        "13,0,0,2.02\n14,1,0,2.02\n15,1,1,2.02\n16,0,1,2.02\n"
        "*NSET,NSET=NSLAV\n9,10,11,12\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,POSITION TOLERANCE=0.05,ADJUST=YES\nSSLAV,SMAST\n"
        "*STEP\n*STATIC\n*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct_tie_adjust.inp", input, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(model.tie_count == 1 && model.ties[0].adjust == 1,
             "*TIE,ADJUST=YES 应正确解析");
    for (i = 0; i < 4; ++i) {
        CT_CHECK(fabs(result.displacements[(8 + i) * 3 + 2] + 0.02) <
                     1.0e-6,
                 "ADJUST=YES 应从节点拉向主面投影点");
        CT_CHECK(fabs(result.displacements[(12 + i) * 3 + 2] + 0.02) <
                     1.0e-6,
                 "ADJUST=YES 时从面整体随绑定移动");
    }
    CT_CHECK(result.max_free_residual < 1.0e-6,
             "ADJUST=YES 绑定解应满足平衡残差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试接触与几何非线性组合的大变形压缩。
 */
static void test_contact_nlgeom_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_top = -2.0 * 100.0 / 1346.153846153846 - 1.0e-4;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES,
                                CT_CONTACT_NORMAL, ",NLGEOM",
                                "0.05,1.,1e-6,0.05\n", "NTOP,3,-25.\n"),
               "构造几何非线性接触输入失败");
    status = run_contact_case("ct_nlgeom_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, "几何非线性接触块应求解成功");
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.increment_count >= 20,
             "几何非线性接触应完成多个增量");
    CT_CHECK(result.contact_status_count == 4,
             "几何非线性接触应有四条状态");
    check_all_contact_active(&result, "大变形压缩下接触应保持激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(fabs(state->pressure - 100.0) < 1.0e-4 &&
                     fabs(state->gap + 1.0e-4) < 1.0e-7,
                 "大变形接触压力和过盈应满足线性罚关系");
    }
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.08485687) < 1.0e-5,
             "大变形接触从节点位移应与试算基线一致");
    CT_CHECK(fabs(result.displacements[12 * 3 + 2] - linear_top) >
                 0.05 * fabs(linear_top),
             "大变形接触顶部位移应明显偏离小变形线性解");
    CT_CHECK(fabs(result.displacements[12 * 3 + 2] + 0.1696137) < 1.0e-5,
             "大变形接触顶部节点位移应与试算基线一致");
    CT_CHECK(result.max_free_residual < 1.0e-5,
             "大变形接触求解应满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试接触与几何非线性、J2 塑性材料组合的压缩。
 */
static void test_contact_plastic_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *elements =
        "*ELEMENT,TYPE=C3D8,ELSET=EBOT\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=ETOP\n2,9,10,11,12,13,14,15,16\n";
    const char *properties =
        "*MATERIAL,NAME=ELASTIC\n*ELASTIC\n200000.,0.3\n"
        "*MATERIAL,NAME=PLASTIC\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n"
        "*SOLID SECTION,ELSET=EBOT,MATERIAL=ELASTIC\n"
        "*SOLID SECTION,ELSET=ETOP,MATERIAL=PLASTIC\n";
    double reaction_sum = 0.0;
    double pressure_sum = 0.0;
    double maximum_plastic = 0.0;
    ccx_int ip;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), elements,
                                CT_BOUNDARY_STACK, properties,
                                CT_CONTACT_NORMAL, ",NLGEOM",
                                "0.05,1.,1e-6,0.05\n", "NTOP,3,-125.0\n"),
               "构造接触塑性组合输入失败");
    status = run_contact_case("ct_plastic_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, "接触塑性组合块应求解成功");
    CT_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1 &&
                 result.is_contact_nonlinear == 1,
             "组合算例应同时标记材料、几何和接触非线性");
    CT_CHECK(result.contact_status_count == 4,
             "组合算例应有四条接触状态");
    check_all_contact_active(&result, "组合算例接触应保持激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        CT_CHECK(fabs(result.contact_statuses[i].pressure - 500.0) < 1.0e-3,
                 "组合算例接触压力应为 500");
        pressure_sum += result.contact_statuses[i].pressure * 0.25;
    }
    CT_CHECK(fabs(pressure_sum - 500.0) < 1.0e-3,
             "组合算例接触压力合力应为 500");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 500.0) < 1.0e-4,
             "组合算例底面反力总和应为 500");
    for (ip = result.element_ip_offset[1];
         ip < result.element_ip_offset[1] + result.element_ip_count[1]; ++ip) {
        if (result.element_equivalent_plastic_strain[ip] > maximum_plastic) {
            maximum_plastic = result.element_equivalent_plastic_strain[ip];
        }
    }
    CT_CHECK(maximum_plastic > 1.0e-5,
             "顶部塑性单元应产生非零等效塑性应变");
    CT_CHECK(result.max_free_residual < 1.0e-5,
             "接触塑性组合求解应满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 *SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED 与 *CLEARANCE 的解析、
 * 模型字段保存、错误输入和不允许的组合。
 */
static void test_contact_clearance_and_tied_parser(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    const char *tied =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n";
    const char *linear =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n100000.\n";
    const char *clearance =
        "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=-0.02\n";
    int status;

    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, tied, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 TIED 接触输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case("ct_tied_parse.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, "TIED 接触输入应解析成功");
    CT_CHECK(model.interaction_count == 1 &&
                 model.interactions[0].behavior_defined == 1 &&
                 model.interactions[0].behavior_tied == 1 &&
                 model.interactions[0].behavior_linear == 0 &&
                 model.interactions[0].behavior_hard == 0,
             "TIED 行为标志应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, clearance);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造 CLEARANCE 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_clear_parse.inp", text, &model, &spec,
                                    &error);
        CT_REQUIRE(status == CCX_OK, "*CLEARANCE 输入应解析成功");
        CT_CHECK(model.contact_pair_count == 1 &&
                     model.contact_pairs[0].clearance_defined == 1 &&
                     fabs(model.contact_pairs[0].clearance + 0.02) < 1.0e-12,
                 "*CLEARANCE 值应保存到对应接触对");
        ccx_model_free(&model);
        ccx_analysis_spec_free(&spec);
    }

    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s0.1\n", tied, "");
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造带数据行 TIED 输入失败");
        expect_parse_error("ct_err_tied_data.inp", text, "不接受数据行",
                           "TIED 压力-过盈关系不应接受数据行");
    }
    {
        const char *bad =
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV\n";
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造缺少 VALUE 的 CLEARANCE 输入失败");
        expect_parse_error("ct_err_clearance_missing.inp", text,
                           "MASTER、SLAVE 和 VALUE",
                           "*CLEARANCE 缺少选项应明确报错");
    }
    {
        const char *bad =
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=abc\n";
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造非法 CLEARANCE 值输入失败");
        expect_parse_error("ct_err_clearance_value.inp", text, "有限数",
                           "非数值 *CLEARANCE 值应明确报错");
    }
    {
        const char *bad =
            "*CLEARANCE,MASTER=NOPE,SLAVE=SSLAV,VALUE=0.01\n";
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造未知面 CLEARANCE 输入失败");
        expect_parse_error("ct_err_clearance_surface.inp", text, "不存在的面",
                           "*CLEARANCE 引用未知面应明确报错");
    }
    {
        const char *bad =
            "*CLEARANCE,MASTER=SSLAV,SLAVE=SMAST,VALUE=0.01\n";
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造反向面 CLEARANCE 输入失败");
        expect_parse_error("ct_err_clearance_pair.inp", text,
                           "没有匹配的接触对",
                           "*CLEARANCE 主从面交换后应找不到接触对");
    }
    {
        const char *bad =
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=0.01\n"
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=0.02\n";
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造重复 CLEARANCE 输入失败");
        expect_parse_error("ct_err_clearance_dup.inp", text, "重复",
                           "同一接触对重复 *CLEARANCE 应明确报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n"
            "*FRICTION\n0.2\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造 TIED 加摩擦输入失败");
        expect_analysis_error("ct_err_tied_friction.inp", text, "FRICTION",
                              "TIED 接触与 *FRICTION 组合应明确报错");
    }
    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", tied, clearance);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造 TIED 加 CLEARANCE 输入失败");
        expect_analysis_error("ct_err_tied_clearance.inp", text, "CLEARANCE",
                              "TIED 接触与 *CLEARANCE 组合应明确报错");
    }
}

/*
 * 测试 *CLEARANCE 在位移控制压缩中把初始间隙目标设为指定值。
 */
static void test_contact_clearance_block(void)
{
    const char *contact_clearance =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";
    const char *clearance =
        "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=0.1\n";
    char text[16384];
    char contact[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double pressure_sum = 0.0;
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    snprintf(contact, sizeof(contact), "%s%s", contact_clearance, clearance);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.05,1.,1e-6,0.05\n"
                        "*BOUNDARY\nNTOP,3,3,-0.15\n"
                        "*NODE PRINT,NSET=NSLAV\nU,RF\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, contact) < (int)sizeof(text),
               "构造 CLEARANCE 位移控制输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct_clearance_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.is_contact_nonlinear == 1 &&
                 result.contact_status_count == 4,
             "CLEARANCE 接触应写出四条从节点状态");
    check_all_contact_active(&result, "CLEARANCE 接触闭合后从节点应激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(fabs(state->pressure - 33.63121) < 1.0e-3 &&
                     fabs(state->gap + state->pressure / 1.0e6) < 1.0e-9,
                 "CLEARANCE 闭合后压力应满足线性罚关系");
        pressure_sum += state->pressure * 0.25;
    }
    CT_CHECK(fabs(pressure_sum - 33.63121) < 1.0e-3,
             "CLEARANCE 接触压力合力应符合两立方体串联解析值");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.1250168) < 1.0e-5,
             "0.1 初始间隙下界面节点位移应比无间隙多闭合约 0.05");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 33.63121) < 1.0e-3 &&
                 result.max_free_residual < 1.0e-6,
             "CLEARANCE 接触底面反力应平衡且残差收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 PRESSURE-OVERCLOSURE=TIED 接触对按绑定罚函数约束两侧位移。
 */
static void test_contact_tied_block(void)
{
    const char *tied =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, tied, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 TIED 接触块输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct_tied_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.contact_status_count == 0,
             "TIED 接触应标记接触非线性且不产生普通接触状态");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.007429635) < 1.0e-7 &&
                 fabs(result.displacements[4 * 3 + 2] + 0.007428571) < 1.0e-7,
             "TIED 接触两侧节点竖向位移应符合绑定罚函数解");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] -
                  result.displacements[4 * 3 + 2]) < 2.0e-6,
             "TIED 接触两侧节点竖向位移应连续");
    CT_CHECK(fabs(result.displacements[12 * 3 + 2] + 0.014857142) < 1.0e-5,
             "TIED 接触顶部节点位移应接近整体压缩解析值");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-5,
             "TIED 接触反力应平衡且残差收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}


/*
 * 测试 LINEAR 第二、第三字段和 TABULAR 数据行的解析正例与错误边界。
 */
static void test_contact_behavior_fields_parser(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int interaction;
    int status;

    {
        const char *contact =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "100000.,0.5\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造两字段 LINEAR 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_linear_two_fields.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].behavior_linear == 1 &&
                     model.interactions[interaction].linear_extended == 1 &&
                     fabs(model.interactions[interaction].normal_stiffness -
                          100000.0) < 1.0e-9 &&
                     fabs(model.interactions[interaction].linear_tension -
                          0.5) < 1.0e-12 &&
                     fabs(model.interactions[interaction].linear_c0 -
                          1.0e-3) < 1.0e-14,
                 "两字段 LINEAR 应保存刚度、张拉值和默认 c0");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *contact =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "100000.,0.5,0.02\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造三字段 LINEAR 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_linear_three_fields.inp", text,
                                    &model, &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].linear_extended == 1 &&
                     fabs(model.interactions[interaction].linear_tension -
                          0.5) < 1.0e-12 &&
                     fabs(model.interactions[interaction].linear_c0 - 0.02) <
                         1.0e-14,
                 "三字段 LINEAR 应保存张拉值和显式 c0");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES,
                                    CT_CONTACT_NORMAL, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造单字段 LINEAR 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_linear_one_field.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].behavior_linear == 1 &&
                     model.interactions[interaction].linear_extended == 0 &&
                     model.interactions[interaction].linear_tension == 0.0 &&
                     model.interactions[interaction].linear_c0 == 0.0,
                 "单字段 LINEAR 应保持既有扩展未启用标志");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *contact =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "-2.,-0.01\n"
            "0.,0.\n"
            "5.,0.02\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造三点 TABULAR 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_tabular_parser.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].behavior_defined == 1 &&
                     model.interactions[interaction].behavior_tabular == 1 &&
                     model.interactions[interaction].behavior_linear == 0 &&
                     model.interactions[interaction].behavior_hard == 0 &&
                     model.interactions[interaction].behavior_exponential ==
                         0 &&
                     model.interactions[interaction].behavior_tied == 0 &&
                     model.interactions[interaction].tabular_count == 3,
                 "TABULAR 行为标志和点数应正确");
        if (interaction != CCX_INDEX_NONE) {
            const CcxContactTabularPoint *points =
                model.interactions[interaction].tabular_points;
            CT_CHECK(points != NULL &&
                         fabs(points[0].pressure + 2.0) < 1.0e-12 &&
                         fabs(points[0].overclosure + 0.01) < 1.0e-12 &&
                         fabs(points[1].pressure) < 1.0e-12 &&
                         fabs(points[1].overclosure) < 1.0e-12 &&
                         fabs(points[2].pressure - 5.0) < 1.0e-12 &&
                         fabs(points[2].overclosure - 0.02) < 1.0e-12,
                     "TABULAR 数据应按压力和过盈量顺序保存");
        }
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *one_point =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n0.,0.\n";
        expect_behavior_error("ct_err_tabular_one_point.inp", one_point,
                              "至少需要两个数据点",
                              "TABULAR 少于两个数据点应报错");
        const char *duplicate_x =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,0.\n10.,0.\n";
        expect_behavior_error("ct_err_tabular_duplicate_x.inp", duplicate_x,
                              "严格递增",
                              "TABULAR 过盈量重复应报错");
        const char *decreasing_x =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,0.02\n10.,0.01\n";
        expect_behavior_error("ct_err_tabular_decreasing.inp", decreasing_x,
                              "严格递增",
                              "TABULAR 过盈量递减应报错");
        const char *bad_count =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,0.,1.\n1.,0.01\n";
        expect_behavior_error("ct_err_tabular_field_count.inp", bad_count,
                              "两个有限数",
                              "TABULAR 行字段数量错误应报错");
        const char *nonfinite =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "nan,0.\n1.,0.01\n";
        expect_behavior_error("ct_err_tabular_nonfinite.inp", nonfinite,
                              "两个有限数",
                              "TABULAR 非有限数应报错");
    }
    {
        const char *bad_tension =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000.,-1.\n";
        expect_behavior_error("ct_err_linear_tension.inp", bad_tension,
                              "张拉值",
                              "LINEAR 第二字段非正应报错");
        const char *bad_c0 =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000.,1.,0.\n";
        expect_behavior_error("ct_err_linear_c0.inp", bad_c0, "c0",
                              "LINEAR 第三字段非正应报错");
        const char *nonfinite_tension =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000.,1e999\n";
        expect_behavior_error("ct_err_linear_tension_nonfinite.inp",
                              nonfinite_tension, "张拉值",
                              "LINEAR 第二字段非有限应报错");
        const char *no_data =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n";
        expect_behavior_error("ct_err_linear_no_data.inp", no_data,
                              "只能有一行数据",
                              "LINEAR 缺少数据行应报错");
    }
    {
        const char *tied_data =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n1000.\n";
        expect_behavior_error("ct_err_tied_data.inp", tied_data,
                              "不接受数据行",
                              "TIED 数据行应报错");
        const char *duplicate_behavior =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,0.\n1.,0.01\n";
        expect_behavior_error("ct_err_duplicate_behavior.inp",
                              duplicate_behavior, "重复定义",
                              "TIED 与 TABULAR 重复定义应报错");
        const char *unknown_option =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR,FOO=1\n"
            "0.,0.\n1.,0.01\n";
        expect_behavior_error("ct_err_behavior_option.inp", unknown_option,
                              "不支持选项",
                              "SURFACE BEHAVIOR 未知选项应报错");
        const char *unknown_value =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=MORTAR\n0.,0.\n";
        expect_behavior_error("ct_err_behavior_value.inp", unknown_value,
                              "只支持",
                              "SURFACE BEHAVIOR 未知压力-过盈值应报错");
    }
}

/*
 * 测试 TABULAR 单节点压力插值、端点外推、激活阈值和切线装配。
 */
static void test_contact_tabular_law(void)
{
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
        "0.,0.\n"
        "10.,0.01\n"
        "40.,0.03\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxError error;
    double *force;
    double *tangent;
    ccx_int dof_count;
    ccx_int node;
    ccx_int diag_dof;
    double area;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 TABULAR 规律测试输入失败");
    status = ct_build_contact_workspace("ct_tabular_law.inp", text, &model,
                                        &spec, &workspace, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    dof_count = (ccx_int)model.node_count * 6;
    force = (double *)calloc((size_t)dof_count, sizeof(*force));
    tangent = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                               sizeof(*tangent));
    CT_REQUIRE(force != NULL && tangent != NULL, "分配接触法规测试数组失败");
    node = workspace.pairs[0].slave_nodes[0];
    diag_dof = node * 6 + 2;
    area = workspace.pairs[0].slave_areas[0];

    status = ct_assemble_at_gap(&workspace, 0, -0.02, force, tangent, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                 fabs(workspace.pairs[0].trial[0].gap + 0.02) < 1.0e-10 &&
                 fabs(workspace.pairs[0].trial[0].pressure - 25.0) < 1.0e-8,
             "TABULAR 中点过盈 0.02 应插值压力 25");
    CT_CHECK(fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                          (size_t)diag_dof] -
                  area * 1500.0) < 1.0e-6,
             "TABULAR 中点切线应为面积乘第二段斜率 1500");
    CT_CHECK(fabs(force[diag_dof] + area * 25.0) < 1.0e-9,
             "TABULAR 从节点法向力应为负压力乘面积");

    status = ct_assemble_at_gap(&workspace, 0, -1.0e-5, force, tangent,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(fabs(workspace.pairs[0].trial[0].pressure - 0.01) < 1.0e-10 &&
                 fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                              (size_t)diag_dof] -
                      area * 1000.0) < 1.0e-6,
             "TABULAR 第一段压力 0.01 和切线 1000 应正确");

    status = ct_assemble_at_gap(&workspace, 0, -0.04, force, tangent, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                 fabs(workspace.pairs[0].trial[0].pressure - 40.0) < 1.0e-9 &&
                 fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                              (size_t)diag_dof]) < 1.0e-10,
             "TABULAR 上端点外侧压力应保持常值且切线为零");

    status = ct_assemble_at_gap(&workspace, 0, 0.0002, force, tangent,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                 fabs(workspace.pairs[0].trial[0].gap - 0.0002) < 1.0e-10 &&
                 fabs(workspace.pairs[0].trial[0].pressure) < 1.0e-12 &&
                 fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                              (size_t)diag_dof]) < 1.0e-10,
             "TABULAR 阈值内负过盈外推压力应保持端点常值 0");
    CT_CHECK(fabs(force[diag_dof]) < 1.0e-12,
             "TABULAR 端点外推零压力不产生法向力");

    status = ct_assemble_at_gap(&workspace, 0, 0.001, force, tangent, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(workspace.pairs[0].trial[0].active == 0 &&
                 workspace.pairs[0].trial[0].pressure == 0.0 &&
                 fabs(force[diag_dof]) < 1.0e-12,
             "TABULAR 超过 c0*sqrt(area) 阈值后应失活且无接触力");

    free(force);
    free(tangent);
    ccx_contact_workspace_free(&workspace);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 LINEAR 第二、第三字段的单节点压力、切线和激活阈值。
 */
static void test_contact_linear_fields_law(void)
{
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
        "1000000.,1.0,0.01\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxError error;
    double *force;
    double *tangent;
    ccx_int dof_count;
    ccx_int node;
    ccx_int diag_dof;
    double area;
    double pi = 3.14159265358979323846;
    double stiffness = 1000000.0;
    double tension = 1.0;
    double epsilon = tension * pi / stiffness;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 LINEAR 字段规律测试输入失败");
    status = ct_build_contact_workspace("ct_linear_fields_law.inp", text,
                                        &model, &spec, &workspace, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    dof_count = (ccx_int)model.node_count * 6;
    force = (double *)calloc((size_t)dof_count, sizeof(*force));
    tangent = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                               sizeof(*tangent));
    CT_REQUIRE(force != NULL && tangent != NULL, "分配线性字段测试数组失败");
    node = workspace.pairs[0].slave_nodes[0];
    diag_dof = node * 6 + 2;
    area = workspace.pairs[0].slave_areas[0];
    {
        double overclosure = 1.0e-5;
        double ratio = overclosure / epsilon;
        double factor = 0.5 + atan(ratio) / pi;
        double expected_pressure = stiffness * overclosure * factor;
        double expected_tangent =
            stiffness * (factor + ratio / (pi * (1.0 + ratio * ratio)));
        status = ct_assemble_at_gap(&workspace, 0, -overclosure, force,
                                    tangent, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                     fabs(workspace.pairs[0].trial[0].pressure -
                          expected_pressure) < 1.0e-8,
                 "LINEAR 压缩侧压力应符合 arctan 张拉截断公式");
        CT_CHECK(fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                              (size_t)diag_dof] -
                      area * expected_tangent) < 1.0e-5,
                 "LINEAR 压缩侧切线应符合解析导数并乘面积");
        CT_CHECK(fabs(force[diag_dof] + area * expected_pressure) < 1.0e-8,
                 "LINEAR 从节点法向力应符合面积加权压力");
    }
    {
        double overclosure = -1.0e-5;
        double ratio = overclosure / epsilon;
        double factor = 0.5 + atan(ratio) / pi;
        double expected_pressure = stiffness * overclosure * factor;
        double expected_tangent =
            stiffness * (factor + ratio / (pi * (1.0 + ratio * ratio)));
        status = ct_assemble_at_gap(&workspace, 0, -overclosure, force,
                                    tangent, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                     expected_pressure < 0.0 &&
                     fabs(workspace.pairs[0].trial[0].pressure -
                          expected_pressure) < 1.0e-8,
                 "LINEAR 张拉侧应产生负压力和有限张拉力");
        CT_CHECK(fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                              (size_t)diag_dof] -
                      area * expected_tangent) < 1.0e-5,
                 "LINEAR 张拉侧切线应符合解析导数");
    }
    status = ct_assemble_at_gap(&workspace, 0, 0.004, force, tangent, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                 workspace.pairs[0].trial[0].pressure < 0.0 &&
                 workspace.pairs[0].trial[0].pressure > -tension,
             "LINEAR 显式 c0 阈值 0.005 内正间隙仍保持张拉激活");
    status = ct_assemble_at_gap(&workspace, 0, 0.006, force, tangent, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(workspace.pairs[0].trial[0].active == 0 &&
                 workspace.pairs[0].trial[0].pressure == 0.0,
             "LINEAR 超过 c0*sqrt(area) 阈值后应失活");

    free(force);
    free(tangent);
    ccx_contact_workspace_free(&workspace);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        const char *two_fields =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000000.,1.0\n";
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES,
                                    two_fields, "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造两字段 LINEAR 规律测试输入失败");
        status = ct_build_contact_workspace("ct_linear_default_c0.inp", text,
                                            &model, &spec, &workspace,
                                            &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        dof_count = (ccx_int)model.node_count * 6;
        force = (double *)calloc((size_t)dof_count, sizeof(*force));
        tangent = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                   sizeof(*tangent));
        CT_REQUIRE(force != NULL && tangent != NULL,
                   "分配默认 c0 测试数组失败");
        status = ct_assemble_at_gap(&workspace, 0, 0.0004, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                     workspace.pairs[0].trial[0].pressure < 0.0,
                 "两字段 LINEAR 默认 c0=1e-3 阈值 5e-4 内应张拉激活");
        status = ct_assemble_at_gap(&workspace, 0, 0.0006, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 0,
                 "两字段 LINEAR 默认 c0 阈值外应失活");
        free(force);
        free(tangent);
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}


/*
 * 测试 TABULAR 接触双立方体整分析：非线性表、线性等效表、摩擦、CLEARANCE
 * 和几何非线性路径。
 */
static void test_contact_tabular_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *prefix =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n";
    double reaction_sum;
    double pressure_sum;
    double traction_sum;
    double reaction_x;
    double reaction_z;
    ccx_int i;
    int status;

    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s0.,0.\n20.,0.01\n60.,0.03\n",
                 prefix);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造非线性 TABULAR 块输入失败");
        status = run_contact_case("ct_tabular_block.inp", text, &model, &spec,
                                  &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(result.contact_status_count == 4 &&
                     result.is_contact_nonlinear == 1,
                 "TABULAR 块应写出四条接触状态");
        check_all_contact_active(&result, "非线性 TABULAR 从节点应全部激活");
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(fabs(state->pressure - 10.0) < 1.0e-5 &&
                         fabs(state->gap + 0.005) < 1.0e-8,
                     "TABULAR 非线性段应给出压力 10 和间隙 -0.005");
        }
        reaction_sum = 0.0;
        for (i = 0; i < 4; ++i) {
            reaction_sum += result.reactions[i * 3 + 2];
        }
        CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                     result.max_free_residual < 1.0e-5,
                 "TABULAR 非线性块反力应平衡且残差收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s0.,0.\n40000.,0.04\n", prefix);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造线性等效 TABULAR 块输入失败");
        status = run_contact_case("ct_tabular_linear_equiv.inp", text, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(fabs(state->pressure - 10.0) < 1.0e-5 &&
                         fabs(state->gap + 1.0e-5) < 1.0e-8,
                     "线性等效 TABULAR 应重现 LINEAR 压力 10 和间隙 -1e-5");
        }
        CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.007438571) <
                         1.0e-7 &&
                     fabs(result.displacements[12 * 3 + 2] + 0.014867142) <
                         1.0e-7,
                 "线性等效 TABULAR 位移应与既有 LINEAR 双立方体一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        char contact[1024];
        char custom[16384];
        const char *boundary =
            "*BOUNDARY\nNBOTALL,1,3\nNYFIX,2,2\n";
        snprintf(contact, sizeof(contact),
                 "%s0.,0.\n10000.,0.1\n*FRICTION\n0.5\n", prefix);
        snprintf(custom, sizeof(custom),
                 "%s%s*NSET,NSET=NYFIX\n9,10,11,12,13,14,15,16\n%s%s%s"
                 "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                 "*CLOAD\nNTOP,3,-2.5\nNTOP,1,0.25\n"
                 "*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, boundary, CT_PROPERTIES,
                 contact);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("ct_tabular_friction.inp", custom, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        pressure_sum = 0.0;
        traction_sum = 0.0;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(state->active == 1 && state->stick == 1 &&
                         state->pressure > 0.0 &&
                         fabs(state->pressure + 100000.0 * state->gap) <
                             1.0e-4,
                     "TABULAR 摩擦应保持激活粘着并满足线性表压力关系");
            pressure_sum += state->pressure * 0.25;
            traction_sum += state->traction[0] * 0.25;
        }
        reaction_x = 0.0;
        reaction_z = 0.0;
        for (i = 0; i < 8; ++i) {
            reaction_x += result.reactions[i * 3 + 0];
            reaction_z += result.reactions[i * 3 + 2];
        }
        CT_CHECK(fabs(pressure_sum - 10.0) < 1.0e-5 &&
                     fabs(traction_sum + 1.0) < 1.0e-5,
                 "TABULAR 摩擦法向与切向合力应平衡外载");
        CT_CHECK(fabs(reaction_x + 1.0) < 1.0e-5 &&
                     fabs(reaction_z - 10.0) < 1.0e-5 &&
                     result.max_free_residual < 1.0e-5,
                 "TABULAR 摩擦反力应平衡且残差收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        char contact[1024];
        const char *clearance =
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=0.1\n";
        snprintf(contact, sizeof(contact), "%s0.,0.\n100000.,0.1\n%s",
                 prefix, clearance);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        CT_REQUIRE(snprintf(text, sizeof(text),
                            "%s%s%s%s%s"
                            "*STEP\n*STATIC\n0.05,1.,1e-6,0.05\n"
                            "*BOUNDARY\nNTOP,3,3,-0.15\n"
                            "*NODE PRINT,NSET=NSLAV\nU,RF\n*END STEP\n",
                            CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                            CT_PROPERTIES, contact) < (int)sizeof(text),
                   "构造 TABULAR CLEARANCE 输入失败");
        status = run_contact_case("ct_tabular_clearance.inp", text, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        pressure_sum = 0.0;
        reaction_sum = 0.0;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(state->active == 1 &&
                         fabs(state->pressure - 33.63121) < 1.0e-3 &&
                         fabs(state->gap + state->pressure / 1.0e6) <
                             1.0e-9,
                     "TABULAR CLEARANCE 闭合后应与等效线性律一致");
            pressure_sum += state->pressure * 0.25;
        }
        for (i = 0; i < 4; ++i) {
            reaction_sum += result.reactions[i * 3 + 2];
        }
        CT_CHECK(fabs(pressure_sum - 33.63121) < 1.0e-3 &&
                     fabs(reaction_sum - 33.63121) < 1.0e-3,
                 "TABULAR CLEARANCE 压力与反力应平衡");
        CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.1250168) < 1.0e-5 &&
                     result.max_free_residual < 1.0e-6,
                 "TABULAR CLEARANCE 位移和残差应与等效线性律一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s0.,0.\n20000.,0.02\n", prefix);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    ",NLGEOM", "0.05,1.,1e-6,0.05\n",
                                    "NTOP,3,-25.\n"),
                   "构造 TABULAR NLGEOM 块输入失败");
        status = run_contact_case("ct_tabular_nlgeom.inp", text, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(state->active == 1 &&
                         fabs(state->pressure - 100.0) < 1.0e-4 &&
                         fabs(state->gap + 1.0e-4) < 1.0e-7,
                     "TABULAR NLGEOM 应重现等效线性压力与过盈");
        }
        CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.08485687) <
                         1.0e-5 &&
                     fabs(result.displacements[12 * 3 + 2] + 0.1696137) <
                         1.0e-5 &&
                     result.max_free_residual < 1.0e-5,
                 "TABULAR NLGEOM 位移和残差应与既有接触一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试 LINEAR 第二、第三字段双立方体整分析：压缩、张拉和摩擦组合。
 */
static void test_contact_linear_fields_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *prefix =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
        "1000000.,1.0,0.01\n";
    const double pi = 3.14159265358979323846;
    const double stiffness = 1000000.0;
    const double epsilon = 1.0 * pi / stiffness;
    double reaction_sum;
    double pressure_sum;
    double traction_sum;
    double reaction_x;
    double reaction_z;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, prefix, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 LINEAR 字段压缩块输入失败");
    status = run_contact_case("ct_linear_fields_block.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4 &&
                 result.is_contact_nonlinear == 1,
             "LINEAR 字段压缩应写出四条接触状态");
    check_all_contact_active(&result, "LINEAR 字段压缩从节点应全部激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double overclosure = -state->gap;
        double ratio = overclosure / epsilon;
        double expected =
            stiffness * overclosure * (0.5 + atan(ratio) / pi);
        CT_CHECK(fabs(state->pressure - expected) < 1.0e-6 &&
                     fabs(state->pressure - 10.0) < 1.0e-4,
                 "LINEAR 字段压缩压力应满足扩展公式且合力平衡外载");
    }
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-6,
             "LINEAR 字段压缩反力应平衡且残差收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, prefix, "",
                                "0.05,1.,1e-7,0.05\n", "NTOP,3,0.125\n"),
               "构造 LINEAR 字段张拉块输入失败");
    status = run_contact_case("ct_linear_fields_tension.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    pressure_sum = 0.0;
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double overclosure = -state->gap;
        double ratio = overclosure / epsilon;
        double expected =
            stiffness * overclosure * (0.5 + atan(ratio) / pi);
        CT_CHECK(state->active == 1 && state->gap > 0.0 &&
                     state->pressure < 0.0 &&
                     fabs(state->pressure - expected) < 1.0e-6,
                 "LINEAR 字段张拉状态应满足扩展公式并产生负压力");
        pressure_sum += state->pressure * 0.25;
    }
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(pressure_sum + 0.5) < 1.0e-4 &&
                 fabs(reaction_sum + 0.5) < 1.0e-4 &&
                 result.max_free_residual < 1.0e-5,
             "LINEAR 字段张拉接触合力应平衡上拉载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        char custom[16384];
        const char *boundary =
            "*BOUNDARY\nNBOTALL,1,3\nNYFIX,2,2\n";
        const char *contact =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "100000.,1.0,0.01\n"
            "*FRICTION\n0.5,10000.\n";
        snprintf(custom, sizeof(custom),
                 "%s%s*NSET,NSET=NYFIX\n9,10,11,12,13,14,15,16\n%s%s%s"
                 "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                 "*CLOAD\nNTOP,3,-2.5\nNTOP,1,0.25\n"
                 "*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, boundary, CT_PROPERTIES,
                 contact);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("ct_linear_fields_friction.inp", custom,
                                  &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        pressure_sum = 0.0;
        traction_sum = 0.0;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            {
                double overclosure = -state->gap;
                double ratio = overclosure / (3.14159265358979323846 / 100000.0);
                double expected =
                    100000.0 * overclosure * (0.5 + atan(ratio) /
                                                       3.14159265358979323846);
                CT_CHECK(state->active == 1 && state->stick == 1 &&
                             state->pressure > 0.0 &&
                             fabs(state->pressure - expected) < 1.0e-4,
                         "LINEAR 字段摩擦应保持激活粘着并满足扩展压力公式");
            }
            pressure_sum += state->pressure * 0.25;
            traction_sum += state->traction[0] * 0.25;
        }
        reaction_x = 0.0;
        reaction_z = 0.0;
        for (i = 0; i < 8; ++i) {
            reaction_x += result.reactions[i * 3 + 0];
            reaction_z += result.reactions[i * 3 + 2];
        }
        CT_CHECK(fabs(pressure_sum - 10.0) < 1.0e-4 &&
                     fabs(traction_sum + 1.0) < 1.0e-4,
                 "LINEAR 字段摩擦法向与切向合力应平衡外载");
        CT_CHECK(fabs(reaction_x + 1.0) < 1.0e-4 &&
                     fabs(reaction_z - 10.0) < 1.0e-4 &&
                     result.max_free_residual < 1.0e-5,
                 "LINEAR 字段摩擦反力应平衡且残差收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}


/*
 * 测试 TABULAR 接触在三角振幅加载-卸载路径后的状态与位移回归。
 */
static void test_contact_tabular_unloading(void)
{
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
        "0.,0.\n20.,0.01\n60.,0.03\n"
        "*AMPLITUDE,NAME=UNLOAD\n0.,0.,1.,1.,2.,0.\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,2.,1e-6,0.1\n"
                        "*CLOAD,AMPLITUDE=UNLOAD\nNTOP,3,-2.5\n"
                        "*NODE PRINT,NSET=NSLAV\nU,RF\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, contact) < (int)sizeof(text),
               "构造 TABULAR 加载卸载输入失败");
    status = run_contact_case("ct_tabular_unloading.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4 &&
                 result.is_contact_nonlinear == 1,
             "TABULAR 加载卸载应写出四条接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(fabs(state->pressure) < 1.0e-5 &&
                     fabs(state->gap) < 1.0e-7,
                 "TABULAR 卸载到零载荷后压力和间隙应回到零");
    }
    for (i = 0; i < 8; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum) < 1.0e-5 &&
                 fabs(result.displacements[12 * 3 + 2]) < 1.0e-7 &&
                 result.max_free_residual < 1.0e-5,
             "TABULAR 卸载后位移和反力应回到零并满足残差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造含标准接触模型的测试输入并期望解析失败。
 * name：测试文件名；step_text：从 *STEP 开始的步文本；token：期望错误子串；
 * message：断言说明。
 */
static void expect_contact_output_error(const char *name,
                                        const char *step_text,
                                        const char *token,
                                        const char *message)
{
    char text[16384];

    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s%s", CT_STACK_PREFIX, CT_ELEMENTS,
                        CT_BOUNDARY_STACK, CT_PROPERTIES, CT_CONTACT_NORMAL,
                        step_text) < (int)sizeof(text),
               "构造接触输出错误输入失败");
    expect_parse_error(name, text, token, message);
}

/*
 * 测试 *CONTACT PRINT 与 *CONTACT FILE 的选项、分量解析及错误边界。
 */
static void test_contact_output_parser(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT,FREQUENCY=2,SLAVE=SSLAV,"
                        "MASTER=SMAST\nCDIS,CSTR\n"
                        "*CONTACT FILE,FREQUENCY=3,OUTPUT=3D,NSET=NSLAV\n"
                        "CDISP,CSTRESS\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造接触输出解析输入失败");
    status = parse_contact_case("ct_output_parse.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(spec.contact_print_cdis == 1 &&
                 spec.contact_print_cstr == 1 &&
                 fabs(spec.contact_print_frequency - 2.0) < 1.0e-12 &&
                 strcmp(spec.contact_print_slave, "SSLAV") == 0 &&
                 strcmp(spec.contact_print_master, "SMAST") == 0,
             "*CONTACT PRINT 分量、频率和面过滤选项应正确保存");
    CT_CHECK(spec.contact_file_cdisp == 1 &&
                 spec.contact_file_cstress == 1 &&
                 fabs(spec.contact_file_frequency - 3.0) < 1.0e-12 &&
                 strcmp(spec.contact_file_nset, "NSLAV") == 0,
             "*CONTACT FILE 分量、频率和 NSET 过滤选项应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n"
                        "*CONTACT PRINT\nCDISP,CSTRESS\n"
                        "*CONTACT FILE\nCDIS,CSTR\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造接触输出别名输入失败");
    status = parse_contact_case("ct_output_alias.inp", text, &model, &spec,
                                &error);
    CT_CHECK(status == CCX_OK &&
                 spec.contact_print_cdis == 1 &&
                 spec.contact_print_cstr == 1 &&
                 spec.contact_file_cdisp == 1 &&
                 spec.contact_file_cstress == 1,
             "CDIS/CSTR 与 CDISP/CSTRESS 别名应等价解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n"
                        "*CONTACT PRINT,FREQUENCY=0\n"
                        "*CONTACT FILE,FREQUENCY=0\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造接触输出零频率输入失败");
    status = parse_contact_case("ct_output_zero_freq.inp", text, &model,
                                &spec, &error);
    CT_CHECK(status == CCX_OK &&
                 spec.contact_print_frequency == 0.0 &&
                 spec.contact_file_frequency == 0.0 &&
                 spec.contact_print_cdis == 0 &&
                 spec.contact_file_cdisp == 0,
             "FREQUENCY=0 时接触输出块应允许省略分量行并关闭输出");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    {
        const char *surfaces =
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*SURFACE,NAME=SMAST\n1,S2\n";
        CT_REQUIRE(snprintf(text, sizeof(text),
                            "%s%s%s%s%s"
                            "*STEP\n*STATIC\n"
                            "*CONTACT PRINT,SLAVE=SSLAV,MASTER=SMAST,"
                            "FREQUENCY=2\n"
                            "CDIS,CSTR\n"
                            "*CONTACT FILE,NSET=NSLAV,FREQUENCY=3\n"
                            "CDISP,CSTRESS\n*END STEP\n"
                            "*STEP\n*FREQUENCY\n1\n*END STEP\n",
                            CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                            CT_PROPERTIES, surfaces) < (int)sizeof(text),
                   "构造接触输出步复位输入失败");
    }
    status = parse_contact_case("ct_output_step_reset.inp", text, &model,
                                &spec, &error);
    CT_CHECK(status == CCX_OK &&
                 spec.contact_print_cdis == 0 &&
                 spec.contact_print_cstr == 0 &&
                 spec.contact_file_cdisp == 0 &&
                 spec.contact_file_cstress == 0 &&
                 fabs(spec.contact_print_frequency - 1.0) < 1.0e-12 &&
                 fabs(spec.contact_file_frequency - 1.0) < 1.0e-12 &&
                 spec.contact_print_slave[0] == '\0' &&
                 spec.contact_print_master[0] == '\0' &&
                 spec.contact_file_nset[0] == '\0',
             "第二分析步开始时应复位接触输出分量、频率和过滤条件");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_contact_output_error(
        "ct_err_print_label.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT\nCNUM\n*END STEP\n", "CNUM",
        "*CONTACT PRINT 的 CNUM 应明确报未实现");
    expect_contact_output_error(
        "ct_err_print_cels.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT\nCELS\n*END STEP\n", "CELS",
        "*CONTACT PRINT 的 CELS 应明确报未实现");
    expect_contact_output_error(
        "ct_err_print_option.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT,TOTALS=YES\nCDIS\n*END STEP\n",
        "不支持选项", "*CONTACT PRINT 的未知选项应报错");
    expect_contact_output_error(
        "ct_err_print_slave.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT,SLAVE=NOPE\nCDIS\n*END STEP\n",
        "不存在的从面", "*CONTACT PRINT 的未知从面应报错");
    expect_contact_output_error(
        "ct_err_print_master.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT,MASTER=NOPE\nCDIS\n*END STEP\n",
        "不存在的主面", "*CONTACT PRINT 的未知主面应报错");
    expect_contact_output_error(
        "ct_err_print_empty.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT\n*END STEP\n", "缺少输出分量行",
        "*CONTACT PRINT 缺少分量行应报错");
    expect_contact_output_error(
        "ct_err_print_dup.inp",
        "*STEP\n*STATIC\n*CONTACT PRINT\nCDIS\n"
        "*CONTACT PRINT\nCSTR\n*END STEP\n", "重复定义",
        "*CONTACT PRINT 重复定义应报错");
    expect_contact_output_error(
        "ct_err_file_label.inp",
        "*STEP\n*STATIC\n*CONTACT FILE\nFOO\n*END STEP\n", "不支持输出项",
        "*CONTACT FILE 的未知分量应报错");
    expect_contact_output_error(
        "ct_err_file_cels.inp",
        "*STEP\n*STATIC\n*CONTACT FILE\nCELS\n*END STEP\n", "CELS",
        "*CONTACT FILE 的 CELS 应明确报未实现");
    expect_contact_output_error(
        "ct_err_file_option.inp",
        "*STEP\n*STATIC\n*CONTACT FILE,GLOBAL=YES\nCSTRESS\n*END STEP\n",
        "不支持选项", "*CONTACT FILE 的未知选项应报错");
    expect_contact_output_error(
        "ct_err_file_nset.inp",
        "*STEP\n*STATIC\n*CONTACT FILE,NSET=NOPE\nCSTRESS\n*END STEP\n",
        "不存在的节点集合", "*CONTACT FILE 的未知 NSET 应报错");
    expect_contact_output_error(
        "ct_err_file_freq.inp",
        "*STEP\n*STATIC\n*CONTACT FILE,FREQUENCY=-1\nCSTRESS\n*END STEP\n",
        "FREQUENCY", "*CONTACT FILE 的非法频率应报错");
    expect_contact_output_error(
        "ct_err_file_output.inp",
        "*STEP\n*STATIC\n*CONTACT FILE,OUTPUT=2D\nCSTRESS\n*END STEP\n",
        "OUTPUT=3D", "*CONTACT FILE 的 OUTPUT=2D 应报错");
    expect_contact_output_error(
        "ct_err_file_empty.inp",
        "*STEP\n*STATIC\n*CONTACT FILE\n*END STEP\n", "缺少输出分量行",
        "*CONTACT FILE 缺少分量行应报错");
    expect_contact_output_error(
        "ct_err_file_dup.inp",
        "*STEP\n*STATIC\n*CONTACT FILE\nCSTRESS\n"
        "*CONTACT FILE\nCDISP\n*END STEP\n", "重复定义",
        "*CONTACT FILE 重复定义应报错");
    expect_contact_output_error(
        "ct_err_contact_dynamic.inp",
        "*STEP\n*DYNAMIC\n0.1,1.\n*CONTACT PRINT\nCDIS\n*END STEP\n",
        "静力分析步", "*CONTACT PRINT 在动力步应报错");
    expect_contact_output_error(
        "ct_err_contact_freq.inp",
        "*STEP\n*FREQUENCY\n1\n*CONTACT FILE\nCSTRESS\n*END STEP\n",
        "静力分析步", "*CONTACT FILE 在频率步应报错");

    {
        char prefix_block[16384];
        CT_REQUIRE(snprintf(prefix_block, sizeof(prefix_block),
                            "%s%s%s%s%s"
                            "*CONTACT PRINT\nCDIS\n"
                            "*STEP\n*STATIC\n*END STEP\n",
                            CT_STACK_PREFIX, CT_ELEMENTS,
                            CT_BOUNDARY_STACK, CT_PROPERTIES,
                            CT_CONTACT_NORMAL) <
                       (int)sizeof(prefix_block),
                   "构造步外接触输出输入失败");
        expect_parse_error("ct_err_contact_outside.inp", prefix_block,
                           "静力分析步",
                           "*CONTACT PRINT 位于分析步外应报错");
    }
    {
        char no_contact[16384];
        CT_REQUIRE(snprintf(no_contact, sizeof(no_contact),
                            "%s%s%s%s"
                            "*STEP\n*STATIC\n*CONTACT FILE\nCSTRESS\n"
                            "*END STEP\n",
                            CT_STACK_PREFIX, CT_ELEMENTS,
                            CT_BOUNDARY_STACK, CT_PROPERTIES) <
                       (int)sizeof(no_contact),
                   "构造无接触对输出输入失败");
        expect_parse_error("ct_err_contact_no_pair.inp", no_contact,
                           "需要定义 *CONTACT PAIR",
                           "无接触对的接触输出请求应报错");
    }
}

/*
 * 测试接触结果在 DAT 与 FRD 中的块格式和数值一致性（无摩擦法向接触）。
 */
static void test_contact_output_blocks(void)
{
    char text[16384];
    char path[1024];
    char dat_path[1200];
    char frd_path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT\nCDIS,CSTR\n"
                        "*CONTACT FILE\nCDISP,CSTRESS\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造接触输出块输入失败");
    status = run_contact_case("ct_output_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4,
             "接触输出测试应产生四条从节点状态");
    snprintf(path, sizeof(path), "%s/ct_output_normal", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    CT_CHECK(file_contains(dat_path, "contact status") &&
                 file_contains(dat_path,
                               "relative contact displacement (slave node,"
                               "normal,tang1,tang2) for all contact elements") &&
                 file_contains(dat_path,
                               "contact stress (slave node,press,tang1,tang2)"
                               " for all contact elements"),
             "DAT 应保留接触状态表并包含 CDIS 与 CSTR 接触输出块标题");
    CT_CHECK(file_contains(frd_path, " -4  CONTACT     6    1") &&
                 file_contains(frd_path, " -5  COPEN       1    1    0    0") &&
                 file_contains(frd_path, " -5  CSLIP1      1    1    0    0") &&
                 file_contains(frd_path, " -5  CSLIP2      1    1    0    0") &&
                 file_contains(frd_path, " -5  CPRESS      1    1    0    0") &&
                 file_contains(frd_path, " -5  CSHEAR1     1    1    0    0") &&
                 file_contains(frd_path, " -5  CSHEAR2     1    1    0    0"),
             "FRD 应包含 CONTACT 块及六个规定分量名");
    CT_CHECK(dat_contact_lookup(dat_path,
                                "relative contact displacement (slave node",
                                0, NULL, 0) == 4 &&
                 dat_contact_lookup(dat_path,
                                    "contact stress (slave node", 0, NULL,
                                    0) == 4,
             "DAT 接触位移与接触应力块应各有四个从节点行");
    CT_CHECK(count_frd_contact_rows(frd_path) == 4,
             "FRD CONTACT 块应包含四个从节点行");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *contact = &result.contact_statuses[i];
        ccx_int node_id = model.nodes[contact->slave_node_index].id;
        double row[6];
        double dat[3];

        CT_CHECK(dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave node",
                                    node_id, dat, 1) == 1 &&
                     fabs(dat[0] - contact->gap) < 1.0e-4 &&
                     fabs(dat[1] - contact->local_relative[0]) < 1.0e-4 &&
                     fabs(dat[2] - contact->local_relative[1]) < 1.0e-4,
                 "DAT CDIS 行应输出从节点间隙与局部相对位移");
        CT_CHECK(dat_contact_lookup(dat_path,
                                    "contact stress (slave node", node_id,
                                    dat, 1) == 1 &&
                     fabs(dat[0] - contact->pressure) < 1.0e-4 &&
                     fabs(dat[1] - contact->local_traction[0]) < 1.0e-4 &&
                     fabs(dat[2] - contact->local_traction[1]) < 1.0e-4,
                 "DAT CSTR 行应输出从节点压力与局部切向应力");
        CT_CHECK(frd_contact_row(frd_path, node_id, row) == 1 &&
                     fabs(row[0] - contact->gap) < 1.0e-4 &&
                     fabs(row[1] - contact->local_relative[0]) < 1.0e-4 &&
                     fabs(row[2] - contact->local_relative[1]) < 1.0e-4 &&
                     fabs(row[3] - contact->pressure) < 1.0e-4 &&
                     fabs(row[4] - contact->local_traction[0]) < 1.0e-4 &&
                     fabs(row[5] - contact->local_traction[1]) < 1.0e-4,
                 "FRD CONTACT 行应按六分量输出间隙、局部滑移、压力与局部剪切");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试未接触从节点的零应力/间隙输出以及 NSET、SLAVE、MASTER 过滤。
 */
static void test_contact_output_inactive_and_filters(void)
{
    char text[16384];
    char path[1024];
    char dat_path[1200];
    char frd_path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *extra_nset = "*NSET,NSET=NSLAV2\n9,10,11,12,13\n";
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV2\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";
    const CcxContactStatus *inactive = NULL;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT,SLAVE=SSLAV,MASTER=SMAST\n"
                        "CDIS,CSTR\n"
                        "*CONTACT FILE\nCDISP,CSTRESS\n*END STEP\n",
                        CT_STACK_PREFIX, extra_nset, CT_ELEMENTS,
                        CT_BOUNDARY_STACK, CT_PROPERTIES, contact) <
                       (int)sizeof(text),
               "构造未接触从节点输出输入失败");
    status = run_contact_case("ct_output_inactive.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 5,
             "五节点从面应产生五条接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        if (model.nodes[result.contact_statuses[i].slave_node_index].id ==
            13) {
            inactive = &result.contact_statuses[i];
        }
    }
    CT_REQUIRE(inactive != NULL, "应找到节点 13 的接触状态");
    CT_CHECK(inactive->active == 0 && inactive->gap > 0.9 &&
                 inactive->pressure == 0.0 &&
                 inactive->local_traction[0] == 0.0 &&
                 inactive->local_traction[1] == 0.0,
             "节点 13 应处于分离状态且压力和局部切向应力为零");
    snprintf(path, sizeof(path), "%s/ct_output_inactive", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    CT_CHECK(count_frd_contact_rows(frd_path) == 5 &&
                 dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave node",
                                    0, NULL, 0) == 5,
             "未过滤时 FRD 与 DAT 应输出全部五个从节点");
    {
        double row[6];
        double dat[3];
        CT_CHECK(frd_contact_row(frd_path, 13, row) == 1 &&
                     fabs(row[0] - inactive->gap) < 1.0e-4 &&
                     fabs(row[1] - inactive->local_relative[0]) < 1.0e-4 &&
                     fabs(row[2] - inactive->local_relative[1]) < 1.0e-4 &&
                     row[3] == 0.0 && row[4] == 0.0 && row[5] == 0.0,
                 "未接触从节点 FRD 行应输出间隙且压力/剪切为零");
        CT_CHECK(dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave node",
                                    13, dat, 1) == 1 &&
                     fabs(dat[0] - inactive->gap) < 1.0e-4,
                 "未接触从节点 DAT CDIS 行应输出间隙");
        CT_CHECK(dat_contact_lookup(dat_path,
                                    "contact stress (slave node", 13, dat,
                                    1) == 1 &&
                     dat[0] == 0.0 && dat[1] == 0.0 && dat[2] == 0.0,
                 "未接触从节点 DAT CSTR 行应输出零压力和零剪切");
    }

    snprintf(spec.contact_file_nset, sizeof(spec.contact_file_nset),
             "NSLAV");
    snprintf(spec.contact_print_slave, sizeof(spec.contact_print_slave),
             "SMAST");
    spec.contact_print_master[0] = '\0';
    snprintf(path, sizeof(path), "%s/ct_output_filter_nomatch",
             g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    {
        double filtered[6];
        CT_CHECK(count_frd_contact_rows(frd_path) == 4 &&
                     frd_contact_row(frd_path, 13, filtered) == 0,
                 "CONTACT FILE 的 NSET 过滤应排除节点 13");
    }
    CT_CHECK(dat_contact_lookup(dat_path,
                                "contact stress (slave node", 0, NULL,
                                0) == 0 &&
                 dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave "
                                    "node", 0, NULL, 0) == 0,
             "不匹配的 SLAVE 面过滤应输出零行接触打印块");
    snprintf(spec.contact_print_slave, sizeof(spec.contact_print_slave),
             "SSLAV");
    snprintf(spec.contact_print_master, sizeof(spec.contact_print_master),
             "SMAST");
    snprintf(path, sizeof(path), "%s/ct_output_filter_match", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(dat_contact_lookup(dat_path,
                                "contact stress (slave node", 0, NULL,
                                0) == 5 &&
                 dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave "
                                    "node", 0, NULL, 0) == 5,
             "匹配的 SLAVE/MASTER 面过滤应保留全部五个从节点");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试摩擦滑动接触状态的局部切向应力、相对滑移及 DAT/FRD 输出分量。
 */
static void test_contact_output_friction_sliding(void)
{
    char text[16384];
    char path[1024];
    char dat_path[1200];
    char frd_path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *boundary =
        "*BOUNDARY\nNBASE,1,3\n"
        "*NSET,NSET=NYFIX\n9,10,11,12,13,14,15,16\n"
        "*BOUNDARY\nNYFIX,2,2\nNTOPCUBE,1,1,0.2\n";
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n100000.\n"
        "*FRICTION\n0.5,10000.\n";
    int sliding_count = 0;
    int nonzero_shear = 0;
    int nonzero_slip = 0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT\nCDIS,CSTR\n"
                        "*CONTACT FILE\nCDISP,CSTRESS\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, boundary,
                        CT_PROPERTIES, contact) < (int)sizeof(text),
               "构造摩擦滑动输出输入失败");
    status = run_contact_case("ct_output_sliding.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 4,
               "摩擦滑动应产生四条接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double expected_t1 =
            state->traction[0] * state->tangent1[0] +
            state->traction[1] * state->tangent1[1] +
            state->traction[2] * state->tangent1[2];
        double expected_t2 =
            state->traction[0] * state->tangent2[0] +
            state->traction[1] * state->tangent2[1] +
            state->traction[2] * state->tangent2[2];
        double expected_r1 =
            state->relative_displacement[0] * state->tangent1[0] +
            state->relative_displacement[1] * state->tangent1[1] +
            state->relative_displacement[2] * state->tangent1[2];
        double expected_r2 =
            state->relative_displacement[0] * state->tangent2[0] +
            state->relative_displacement[1] * state->tangent2[1] +
            state->relative_displacement[2] * state->tangent2[2];

        CT_CHECK(state->active == 1 &&
                     fabs(sqrt(state->tangent1[0] * state->tangent1[0] +
                               state->tangent1[1] * state->tangent1[1] +
                               state->tangent1[2] * state->tangent1[2]) -
                          1.0) < 1.0e-10 &&
                     fabs(sqrt(state->tangent2[0] * state->tangent2[0] +
                               state->tangent2[1] * state->tangent2[1] +
                               state->tangent2[2] * state->tangent2[2]) -
                          1.0) < 1.0e-10,
                 "滑动接触局部切向基应保持单位化");
        CT_CHECK(fabs(state->local_traction[0] - expected_t1) < 1.0e-8 &&
                     fabs(state->local_traction[1] - expected_t2) < 1.0e-8 &&
                     fabs(state->local_relative[0] - expected_r1) < 1.0e-8 &&
                     fabs(state->local_relative[1] - expected_r2) < 1.0e-8,
                 "滑动接触局部量应为整体量在局部切向基上的投影");
        if (state->stick == 0 && state->slip > 0.0) {
            ++sliding_count;
        }
        if (fabs(state->local_traction[0]) > 0.1 ||
            fabs(state->local_traction[1]) > 0.1) {
            ++nonzero_shear;
        }
        if (fabs(state->local_relative[0]) > 0.01 ||
            fabs(state->local_relative[1]) > 0.01) {
            ++nonzero_slip;
        }
    }
    CT_CHECK(sliding_count > 0 && nonzero_shear > 0 && nonzero_slip > 0,
             "位移控制摩擦接触应进入滑动并产生非零局部剪切/滑移分量");
    snprintf(path, sizeof(path), "%s/ct_output_sliding", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        ccx_int node_id = model.nodes[state->slave_node_index].id;
        double row[6];
        double dat[3];

        CT_CHECK(dat_contact_lookup(dat_path,
                                    "contact stress (slave node", node_id,
                                    dat, 1) == 1 &&
                     fabs(dat[0] - state->pressure) < 1.0e-3 &&
                     fabs(dat[1] - state->local_traction[0]) < 1.0e-3 &&
                     fabs(dat[2] - state->local_traction[1]) < 1.0e-3,
                 "滑动接触 DAT CSTR 应输出压力和局部切向应力");
        CT_CHECK(dat_contact_lookup(dat_path,
                                    "relative contact displacement (slave node",
                                    node_id, dat, 1) == 1 &&
                     fabs(dat[0] - state->gap) < 1.0e-4 &&
                     fabs(dat[1] - state->local_relative[0]) < 1.0e-3 &&
                     fabs(dat[2] - state->local_relative[1]) < 1.0e-3,
                 "滑动接触 DAT CDIS 应输出间隙和局部切向相对位移");
        CT_CHECK(frd_contact_row(frd_path, node_id, row) == 1 &&
                     fabs(row[0] - state->gap) < 1.0e-4 &&
                     fabs(row[1] - state->local_relative[0]) < 1.0e-3 &&
                     fabs(row[2] - state->local_relative[1]) < 1.0e-3 &&
                     fabs(row[3] - state->pressure) < 1.0e-3 &&
                     fabs(row[4] - state->local_traction[0]) < 1.0e-3 &&
                     fabs(row[5] - state->local_traction[1]) < 1.0e-3,
                 "滑动接触 FRD CONTACT 行应输出局部切向剪切和滑移");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行全部阶段7接触与绑定测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_ct_workdir = argv[1];
    }
    test_contact_parser();
    test_contact_projection_and_friction();
    test_contact_normal_block();
    test_contact_hard_block();
    test_contact_exponential_block();
    test_contact_friction_block();
    test_tie_block();
    test_tie_adjust_block();
    test_contact_nlgeom_block();
    test_contact_plastic_block();
    test_contact_clearance_and_tied_parser();
    test_contact_clearance_block();
    test_contact_tied_block();
    test_contact_behavior_fields_parser();
    test_contact_tabular_law();
    test_contact_linear_fields_law();
    test_contact_tabular_block();
    test_contact_tabular_unloading();
    test_contact_linear_fields_block();
    test_contact_output_parser();
    test_contact_output_blocks();
    test_contact_output_inactive_and_filters();
    test_contact_output_friction_sliding();
    if (g_ct_failures == 0) {
        printf("接触非线性测试通过：%d 项检查\n", g_ct_checks);
    } else {
        printf("接触非线性测试失败：%d/%d 项检查未通过\n",
               g_ct_failures, g_ct_checks);
    }
    return g_ct_failures == 0 ? 0 : 1;
}
