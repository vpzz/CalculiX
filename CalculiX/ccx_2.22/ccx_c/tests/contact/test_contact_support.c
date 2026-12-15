#include "test_contact_common.h"

/* 当前测试累计检查数和失败数。 */
int g_ct_checks = 0;

int g_ct_failures = 0;

const char *g_ct_workdir = ".";

/*
 * 构造两个叠放立方体的完整输入文本。
 * buffer、size：输出缓冲区和容量；elements：单元块；boundary：边界块；
 * properties：材料和截面块；contact：接触或绑定块；step_options：*STEP 选项；
 * increment：*STATIC 数据行；loads：*CLOAD 数据行。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
int build_stack_case(char *buffer, size_t size, const char *elements,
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
int file_contains(const char *path, const char *needle)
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
int parse_frd_contact_line(const char *line, long long *node_id,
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
int frd_contact_row(const char *path, ccx_int node_id,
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
int count_frd_contact_rows(const char *path)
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
int parse_dat_contact_line(const char *line, long long *node_id,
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
int dat_contact_lookup(const char *path, const char *header,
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

/*
 * 收集一个整体自由度的接触力贡献。
 * context：CtLawSink 指针；dof：整体自由度索引；value：力增量。
 */
void ct_law_force_sink(void *context, ccx_int dof, double value)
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
void ct_law_entry_sink(void *context, ccx_int row, ccx_int col,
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
int ct_build_contact_workspace(const char *name, const char *text,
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
int ct_assemble_at_gap(CcxContactWorkspace *workspace,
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
int parse_contact_case(const char *name, const char *text,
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
int run_contact_case(const char *name, const char *text,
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
void expect_parse_error(const char *name, const char *text,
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
void expect_analysis_error(const char *name, const char *text,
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
void expect_behavior_error(const char *name, const char *contact,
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
 * 检查三维向量长度。
 * vector：三维向量。返回值：欧氏范数。
 */
double vector_length(const double vector[3])
{
    return sqrt(vector[0] * vector[0] + vector[1] * vector[1] +
                vector[2] * vector[2]);
}

/*
 * 检查接触状态数组中所有记录均激活且压力为正。
 * result：静力结果；message：断言说明。
 */
void check_all_contact_active(const CcxStaticResult *result,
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
 * 构造含标准接触模型的测试输入并期望解析失败。
 * name：测试文件名；step_text：从 *STEP 开始的步文本；token：期望错误子串；
 * message：断言说明。
 */
void expect_contact_output_error(const char *name,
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
