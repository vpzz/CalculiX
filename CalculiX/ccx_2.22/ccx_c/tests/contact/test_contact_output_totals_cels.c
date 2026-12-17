#include "test_contact_common.h"

/*
 * 判断一行文本是否仅含空白字符。
 * line：待检查行。返回值：空白行返回 1，否则返回 0。
 */
static int ct71_line_blank(const char *line)
{
    const char *p = line;

    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') {
        ++p;
    }
    return *p == '\0';
}

/*
 * 在文本文件中查找第一处包含指定子串的行号。
 * path：文件路径；needle：子串。返回值：从 1 开始的行号，未找到或无法
 * 打开文件返回 0。
 */
static int ct71_find_line(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int number = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        ++number;
        if (strstr(line, needle) != NULL) {
            fclose(file);
            return number;
        }
    }
    fclose(file);
    return 0;
}

/*
 * 读取指定标题行之后的第一个非空数值行并解析一个实数。
 * path：文件路径；needle：标题子串；header：输出标题行；header_size：
 * 标题缓冲区大小；value_line：输出数值行；value_size：数值行缓冲区大小；
 * value：输出实数值。
 * 返回值：找到标题并成功解析返回 1，否则返回 0。
 */
static int ct71_header_double(const char *path, const char *needle,
                              char *header, size_t header_size,
                              char *value_line, size_t value_size,
                              double *value)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        char *end;

        if (!in_block) {
            if (strstr(line, needle) != NULL) {
                if (header != NULL) {
                    snprintf(header, header_size, "%s", line);
                }
                in_block = 1;
            }
            continue;
        }
        if (ct71_line_blank(line)) {
            continue;
        }
        if (value_line != NULL) {
            snprintf(value_line, value_size, "%s", line);
        }
        *value = strtod(line, &end);
        if (end == line) {
            fclose(file);
            return 0;
        }
        while (*end == ' ' || *end == '\t' || *end == '\n' ||
               *end == '\r') {
            ++end;
        }
        if (*end != '\0') {
            fclose(file);
            return 0;
        }
        fclose(file);
        return 1;
    }
    fclose(file);
    return 0;
}

/*
 * 读取指定标题行之后第一个非空整数行。
 * path：文件路径；needle：标题子串；value：输出整数值。
 * 返回值：解析成功返回 1，否则返回 0。
 */
static int ct71_header_int(const char *path, const char *needle,
                           ccx_int *value)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        char *end;
        long long parsed;

        if (!in_block) {
            if (strstr(line, needle) != NULL) {
                in_block = 1;
            }
            continue;
        }
        if (ct71_line_blank(line)) {
            continue;
        }
        parsed = strtoll(line, &end, 10);
        if (end == line) {
            fclose(file);
            return 0;
        }
        while (*end == ' ' || *end == '\t' || *end == '\n' ||
               *end == '\r') {
            ++end;
        }
        if (*end != '\0') {
            fclose(file);
            return 0;
        }
        *value = (ccx_int)parsed;
        fclose(file);
        return 1;
    }
    fclose(file);
    return 0;
}

/*
 * 读取 DAT 文件中 CELS 逐从节点块的全部节点号和能量值。
 * path：文件路径；ids：输出节点号数组；values：输出能量数组；max：数组
 * 容量。每行必须恰为节点号和一个实数。
 * 返回值：数据行数，未找到块头或格式错误返回 -1。
 */
static int ct71_dat_cels_rows(const char *path, ccx_int *ids,
                              double *values, int max)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int count = 0;

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        char *end;
        char *cursor;
        long long id;
        double value;

        if (!in_block) {
            if (strstr(line,
                       "contact spring energy (slave node,energy)") !=
                NULL) {
                in_block = 1;
            }
            continue;
        }
        if (ct71_line_blank(line)) {
            continue;
        }
        id = strtoll(line, &end, 10);
        if (end == line) {
            break;
        }
        cursor = end;
        value = strtod(cursor, &end);
        if (end == cursor) {
            break;
        }
        while (*end == ' ' || *end == '\t' || *end == '\n' ||
               *end == '\r') {
            ++end;
        }
        if (*end != '\0' || count >= max) {
            fclose(file);
            return -1;
        }
        ids[count] = (ccx_int)id;
        values[count] = value;
        ++count;
    }
    fclose(file);
    return in_block ? count : -1;
}

/*
 * 读取 FRD 文件中 CELS 标量块的全部节点号和能量值。
 * path：文件路径；ids：输出节点号数组；values：输出能量数组；max：数组
 * 容量。每行须以 " -1" 开头并给出节点号和一个实数，遇到 " -3" 结束。
 * 返回值：数据行数，未找到 CELS 块头或格式错误返回 -1。
 */
static int ct71_frd_cels_rows(const char *path, ccx_int *ids,
                              double *values, int max)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int count = 0;

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        char *end;
        char *cursor;
        long long id;
        double value;

        if (!in_block) {
            if (strstr(line, " -4  CELS") != NULL) {
                in_block = 1;
            }
            continue;
        }
        if (strncmp(line, " -3", 3) == 0) {
            fclose(file);
            return count;
        }
        if (strncmp(line, " -1", 3) != 0) {
            continue;
        }
        id = strtoll(line + 3, &end, 10);
        if (end == line + 3) {
            fclose(file);
            return -1;
        }
        cursor = end;
        value = strtod(cursor, &end);
        if (end == cursor) {
            fclose(file);
            return -1;
        }
        while (*end == ' ' || *end == '\t' || *end == '\n' ||
               *end == '\r') {
            ++end;
        }
        if (*end != '\0' || count >= max) {
            fclose(file);
            return -1;
        }
        ids[count] = (ccx_int)id;
        values[count] = value;
        ++count;
    }
    fclose(file);
    return -1;
}

/*
 * 统计 FRD 网格节点块（2C 到其后的 -3 之间）的节点行数。
 * path：文件路径。返回值：节点行数，未找到节点块或无法打开返回 -1。
 */
static int ct71_frd_mesh_node_count(const char *path)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_nodes = 0;
    int count = 0;

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (!in_nodes) {
            if (strstr(line, "    2C") != NULL) {
                in_nodes = 1;
            }
            continue;
        }
        if (strncmp(line, " -3", 3) == 0) {
            fclose(file);
            return count;
        }
        if (strncmp(line, " -1", 3) == 0) {
            ++count;
        }
    }
    fclose(file);
    return -1;
}

/*
 * 在按节点号的数组中查找指定节点号对应的能量。
 * ids、values：节点号和能量数组；count：数组长度；node_id：目标节点号；
 * value：找到时输出能量。
 * 返回值：找到返回 1，否则返回 0。
 */
static int ct71_lookup_value(const ccx_int *ids, const double *values,
                             int count, ccx_int node_id, double *value)
{
    int i;

    for (i = 0; i < count; ++i) {
        if (ids[i] == node_id) {
            *value = values[i];
            return 1;
        }
    }
    return 0;
}

/*
 * 计算接触结果中经过指定从节点号集合过滤的接触弹簧能量总和。
 * model：模型；result：静力结果；node_ids：允许的节点号数组；count：
 * 数组长度；total：输出总能量。
 */
static void ct71_sum_selected_energy(const CcxModel *model,
                                     const CcxStaticResult *result,
                                     const ccx_int *node_ids, int count,
                                     double *total)
{
    ccx_int i;

    *total = 0.0;
    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *state = &result->contact_statuses[i];
        ccx_int id = model->nodes[state->slave_node_index].id;
        int k;

        for (k = 0; k < count; ++k) {
            if (node_ids[k] == id) {
                *total += state->contact_energy;
                break;
            }
        }
    }
}

/*
 * 检查 *CONTACT PRINT,TOTALS=YES 时 CDIS/CSTR/CELS 逐从节点块与总接触能块
 * 共存、总能量等于过滤后全部从节点能量之和、块顺序与旧程序总能量标题/
 * 数值格式逐字符一致，并确认 CNUM/CF/CFN/CFS 总量块仍正常输出。
 */
void test_contact_totals_yes_dat(void)
{
    char text[16384];
    char path[1024];
    char dat_path[1200];
    char header[1024];
    char value_line[1024];
    char expected_header[1024];
    char expected_value[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int ids[8];
    double values[8];
    double total = 0.0;
    double parsed_total = 0.0;
    ccx_int cnum = -1;
    ccx_int i;
    int rows;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT,TOTALS=YES\n"
                        "CDIS,CSTR,CELS,CNUM,CF,CFN,CFS\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造 TOTALS=YES 接触输入失败");
    status = run_contact_case("ct71_totals_yes.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 4,
               "TOTALS=YES 模型应产生四条接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        total += result.contact_statuses[i].contact_energy;
    }
    {
        double overclosure = (10.0 / CT_STACK_TOTAL_AREA) / 1000000.0;
        double expected_total =
            0.5 * 1000000.0 * overclosure * overclosure *
            CT_STACK_TOTAL_AREA;
        CT_CHECK(fabs(total - expected_total) < 1.0e-12,
                 "线性双块接触总能量应为 0.5*k*u^2*总面积解析值");
    }
    snprintf(path, sizeof(path), "%s/ct71_totals_yes", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    {
        int cd = ct71_find_line(dat_path,
                                "relative contact displacement (slave node");
        int cs = ct71_find_line(dat_path,
                                "contact stress (slave node");
        int ce = ct71_find_line(dat_path,
                                "contact spring energy (slave node,energy)");
        int ct = ct71_find_line(dat_path,
                                "total contact spring energy for time");
        int cn = ct71_find_line(dat_path,
                                "total number of contact elements for time");
        int cf = ct71_find_line(dat_path,
                                "total surface force (fx,fy,fz)");
        int cfn = ct71_find_line(dat_path,
                                 "total normal surface force (fx,fy,fz)");
        int cfs = ct71_find_line(dat_path,
                                 "total shear surface force (fx,fy,fz)");

        CT_CHECK(cd > 0 && cd < cs && cs < ce && ce < ct && ct < cn &&
                     cn < cf && cf < cfn && cfn < cfs,
                 "TOTALS=YES 块顺序应为 CDIS/CSTR/CELS 逐节点/总能量/"
                 "CNUM/CF/CFN/CFS");
    }
    rows = ct71_dat_cels_rows(dat_path, ids, values, 8);
    CT_CHECK(rows == 4, "TOTALS=YES 应保留四个 CELS 逐从节点行");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        ccx_int id = model.nodes[state->slave_node_index].id;
        double value = -1.0;

        CT_CHECK(ct71_lookup_value(ids, values, rows, id, &value) == 1 &&
                     fabs(value - state->contact_energy) < 1.0e-10,
                 "TOTALS=YES CELS 逐节点行应等于对应接触状态能量");
    }
    CT_CHECK(ct71_header_double(dat_path,
                                "total contact spring energy for time",
                                header, sizeof(header), value_line,
                                sizeof(value_line), &parsed_total) == 1,
             "TOTALS=YES 应写出总接触弹簧能量块");
    snprintf(expected_header, sizeof(expected_header),
             " total contact spring energy for time %14.7E\n",
             spec.step_time);
    snprintf(expected_value, sizeof(expected_value),
             "       %13.6E\n", total);
    CT_CHECK(strcmp(header, expected_header) == 0,
             "总接触能标题格式应与旧程序一致");
    CT_CHECK(strcmp(value_line, expected_value) == 0 &&
                 fabs(parsed_total - total) < 1.0e-11,
             "总接触能数值行应为 7 空格加 %13.6E 格式并等于能量之和");
    CT_CHECK(ct71_header_int(dat_path,
                             "total number of contact elements for time",
                             &cnum) == 1 && cnum == 4,
             "TOTALS=YES 仍应输出 CNUM 总量块");
    CT_CHECK(file_contains(dat_path, "total surface force (fx,fy,fz)") &&
                 file_contains(dat_path,
                               "total normal surface force (fx,fy,fz)") &&
                 file_contains(dat_path,
                               "total shear surface force (fx,fy,fz)"),
             "TOTALS=YES 仍应输出 CF/CFN/CFS 总量统计块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *CONTACT PRINT,TOTALS=ONLY：CDIS/CSTR/CELS 逐从节点块被抑制，
 * 总接触能块、CNUM 和 CF/CFN/CFS 总量块仍输出；并固定仅请求 CDIS/CSTR
 * 且 TOTALS=ONLY 时无接触打印块输出的行为。
 */
void test_contact_totals_only_dat(void)
{
    char text[16384];
    char path[1024];
    char dat_path[1200];
    char header[1024];
    char value_line[1024];
    char expected_header[1024];
    char expected_value[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double total = 0.0;
    double parsed_total = -1.0;
    ccx_int cnum = -1;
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
                        "*CONTACT PRINT,TOTALS=ONLY\n"
                        "CDIS,CSTR,CELS,CNUM,CF,CFN,CFS\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造 TOTALS=ONLY 接触输入失败");
    status = run_contact_case("ct71_totals_only.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 4,
               "TOTALS=ONLY 模型应产生四条接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        total += result.contact_statuses[i].contact_energy;
    }
    snprintf(path, sizeof(path), "%s/ct71_totals_only", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(ct71_find_line(dat_path,
                            "relative contact displacement (slave node") == 0 &&
                 ct71_find_line(dat_path,
                                "contact stress (slave node") == 0 &&
                 ct71_find_line(dat_path,
                                "contact spring energy (slave node,energy)") ==
                     0,
             "TOTALS=ONLY 应抑制 CDIS/CSTR/CELS 逐从节点块");
    CT_CHECK(ct71_header_double(dat_path,
                                "total contact spring energy for time",
                                header, sizeof(header), value_line,
                                sizeof(value_line), &parsed_total) == 1,
             "TOTALS=ONLY 应写出总接触能块");
    snprintf(expected_header, sizeof(expected_header),
             " total contact spring energy for time %14.7E\n",
             spec.step_time);
    snprintf(expected_value, sizeof(expected_value),
             "       %13.6E\n", total);
    CT_CHECK(strcmp(header, expected_header) == 0 &&
                 strcmp(value_line, expected_value) == 0 &&
                 fabs(parsed_total - total) < 1.0e-11,
             "TOTALS=ONLY 总接触能块格式与数值应正确");
    {
        int ct = ct71_find_line(dat_path,
                                "total contact spring energy for time");
        int cn = ct71_find_line(dat_path,
                                "total number of contact elements for time");
        int cf = ct71_find_line(dat_path,
                                "total surface force (fx,fy,fz)");
        int cfn = ct71_find_line(dat_path,
                                 "total normal surface force (fx,fy,fz)");
        int cfs = ct71_find_line(dat_path,
                                 "total shear surface force (fx,fy,fz)");

        CT_CHECK(ct > 0 && ct < cn && cn < cf && cf < cfn && cfn < cfs,
                 "TOTALS=ONLY 总能量块之后应依次写出 CNUM/CF/CFN/CFS");
    }
    CT_CHECK(ct71_header_int(dat_path,
                             "total number of contact elements for time",
                             &cnum) == 1 && cnum == 4,
             "TOTALS=ONLY 不应抑制 CNUM 总量块");
    CT_CHECK(file_contains(dat_path, "total surface force (fx,fy,fz)") &&
                 file_contains(dat_path,
                               "total normal surface force (fx,fy,fz)") &&
                 file_contains(dat_path,
                               "total shear surface force (fx,fy,fz)"),
             "TOTALS=ONLY 不应抑制 CF/CFN/CFS 总量统计块");
    CT_CHECK(file_contains(dat_path, "contact status (slave node"),
             "TOTALS=ONLY 仍应保留既有 contact status 状态表");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT,TOTALS=ONLY\nCDIS,CSTR\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造仅 CDIS/CSTR 的 TOTALS=ONLY 输入失败");
    status = run_contact_case("ct71_totals_only_dis.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s/ct71_totals_only_dis", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(ct71_find_line(dat_path,
                            "relative contact displacement (slave node") == 0 &&
                 ct71_find_line(dat_path,
                                "contact stress (slave node") == 0 &&
                 ct71_find_line(dat_path,
                                "total contact spring energy for time") == 0,
             "仅请求 CDIS/CSTR 且 TOTALS=ONLY 时不应输出任何接触打印块");
    CT_CHECK(file_contains(dat_path, "contact status (slave node"),
             "仅 CDIS/CSTR 且 TOTALS=ONLY 时仍保留接触状态表");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 TOTALS 模式下 SLAVE/MASTER 过滤后的总能量与逐节点行、无匹配过滤
 * 时的有限零值总能量块、未激活从节点零能量，以及 TIED 无接触状态时
 * TOTALS=ONLY 总能量块为零且 FRD CELS 块为空。
 */
void test_contact_totals_filters_zero_and_inactive(void)
{
    const char *extra_pairs =
        "*NSET,NSET=NSLAVA\n9,10\n"
        "*NSET,NSET=NSLAVB\n11,12\n";
    const char *contact_pairs =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAVA,TYPE=NODE\nNSLAVA\n"
        "*SURFACE,NAME=SSLAVB,TYPE=NODE\nNSLAVB\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAVA,SMAST\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAVB,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";
    const char *extra_nset = "*NSET,NSET=NSLAV2\n9,10,11,12,13\n";
    const char *contact_inactive =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV2\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";
    const char *contact_tied =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n";
    char text[16384];
    char path[1024];
    char dat_path[1200];
    char frd_path[1200];
    char value_line[1024];
    char expected_value[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int ids[8];
    double values[8];
    double expected = 0.0;
    double parsed = -1.0;
    ccx_int allowed[2] = {9, 10};
    ccx_int cnum = -1;
    ccx_int i;
    int rows;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT,SLAVE=SSLAVA,MASTER=SMAST,TOTALS=YES\n"
                        "CELS,CNUM\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, extra_pairs, CT_ELEMENTS,
                        CT_BOUNDARY_STACK, CT_PROPERTIES,
                        contact_pairs) < (int)sizeof(text),
               "构造过滤 TOTALS 输入失败");
    status = run_contact_case("ct71_totals_filter.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 4,
               "双接触对模型应产生四条接触状态");
    ct71_sum_selected_energy(&model, &result, allowed, 2, &expected);
    snprintf(path, sizeof(path), "%s/ct71_totals_filter", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    rows = ct71_dat_cels_rows(dat_path, ids, values, 8);
    CT_CHECK(rows == 2 &&
                 ct71_lookup_value(ids, values, rows, 9, &parsed) == 1 &&
                 ct71_lookup_value(ids, values, rows, 10, &parsed) == 1 &&
                 ct71_lookup_value(ids, values, rows, 11, &parsed) == 0,
             "SLAVE 过滤后 CELS 逐节点块应只包含节点 9、10");
    CT_CHECK(ct71_header_double(dat_path,
                                "total contact spring energy for time",
                                NULL, 0, value_line, sizeof(value_line),
                                &parsed) == 1 &&
                 fabs(parsed - expected) < 1.0e-10,
             "过滤后总接触能应等于匹配从节点能量之和");
    CT_CHECK(ct71_header_int(dat_path,
                             "total number of contact elements for time",
                             &cnum) == 1 && cnum == 2,
             "过滤后 CNUM 应为 2");
    snprintf(spec.contact_print_slave, sizeof(spec.contact_print_slave),
             "SMAST");
    spec.contact_print_totals = 2;
    snprintf(path, sizeof(path), "%s/ct71_totals_nomatch", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(ct71_find_line(dat_path,
                            "contact spring energy (slave node,energy)") ==
                 0,
             "TOTALS=ONLY 且无匹配过滤时应无 CELS 逐节点块");
    CT_CHECK(ct71_header_double(dat_path,
                                "total contact spring energy for time",
                                NULL, 0, value_line, sizeof(value_line),
                                &parsed) == 1 &&
                 parsed == 0.0 && isfinite(parsed),
             "无匹配 SLAVE/MASTER 过滤时总接触能应为有限零值");
    snprintf(expected_value, sizeof(expected_value),
             "       %13.6E\n", 0.0);
    CT_CHECK(strcmp(value_line, expected_value) == 0,
             "零总接触能数值行格式应为 7 空格加 %13.6E");
    CT_CHECK(ct71_header_int(dat_path,
                             "total number of contact elements for time",
                             &cnum) == 1 && cnum == 0,
             "无匹配过滤时 CNUM 应为 0");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT,TOTALS=YES\nCELS,CNUM\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, extra_nset, CT_ELEMENTS,
                        CT_BOUNDARY_STACK, CT_PROPERTIES,
                        contact_inactive) < (int)sizeof(text),
               "构造未激活从节点 TOTALS 输入失败");
    status = run_contact_case("ct71_totals_inactive.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 5,
               "五从节点模型应产生五条接触状态");
    expected = 0.0;
    for (i = 0; i < result.contact_status_count; ++i) {
        expected += result.contact_statuses[i].contact_energy;
    }
    snprintf(path, sizeof(path), "%s/ct71_totals_inactive", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    rows = ct71_dat_cels_rows(dat_path, ids, values, 8);
    CT_CHECK(rows == 5 &&
                 ct71_lookup_value(ids, values, rows, 13, &parsed) == 1 &&
                 parsed == 0.0,
             "未激活从节点 13 的 CELS 逐节点能量应为 0");
    CT_CHECK(ct71_header_double(dat_path,
                                "total contact spring energy for time",
                                NULL, 0, value_line, sizeof(value_line),
                                &parsed) == 1 &&
                 fabs(parsed - expected) < 1.0e-10,
             "含未激活从节点的总能量应等于全部状态能量之和");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT,TOTALS=ONLY\nCELS,CNUM\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, contact_tied) < (int)sizeof(text),
               "构造 TIED 接触 TOTALS=ONLY 输入失败");
    status = run_contact_case("ct71_totals_tied.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 0,
             "TIED 接触对不生成普通接触状态记录");
    snprintf(path, sizeof(path), "%s/ct71_totals_tied", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(ct71_find_line(dat_path,
                            "contact spring energy (slave node,energy)") ==
                 0 &&
                 ct71_header_double(dat_path,
                                    "total contact spring energy for time",
                                    NULL, 0, value_line,
                                    sizeof(value_line), &parsed) == 1 &&
                 parsed == 0.0 &&
                 ct71_header_int(dat_path,
                                 "total number of contact elements for time",
                                 &cnum) == 1 && cnum == 0,
             "TIED 无状态模型 TOTALS=ONLY 应输出零总能量与零 CNUM 块");
    spec.contact_file_cels = 1;
    spec.contact_file_frequency = 1.0;
    spec.contact_file_nset[0] = '\0';
    snprintf(path, sizeof(path), "%s/ct71_totals_tied_frd", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    rows = ct71_frd_cels_rows(frd_path, ids, values, 8);
    CT_CHECK(rows == 0 && file_contains(frd_path, " -4  CELS        1    1"),
             "无接触状态的 FRD CELS 块应只含块头且无数据行");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *CONTACT FILE,CELS 的 FRD 标量块头/分量行/节点行格式与数值，
 * 与 CDISP/CSTRESS 六分量 CONTACT 块共存及顺序、NSET 过滤、未激活节点
 * 零能量、同一节点多状态求和、网格节点数不变和无效 NSET 输出错误路径。
 */
void test_contact_file_cels_frd(void)
{
    const char *extra_nset = "*NSET,NSET=NSLAVA\n9,10\n";
    const char *extra_nset5 = "*NSET,NSET=NSLAV2\n9,10,11,12,13\n";
    const char *contact_inactive =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV2\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";
    char text[16384];
    char path[1024];
    char frd_path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int ids[16];
    double values[16];
    double value = -1.0;
    ccx_int i;
    int rows;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT FILE\nCELS\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造 CONTACT FILE CELS 输入失败");
    status = run_contact_case("ct71_file_cels.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 4,
               "CONTACT FILE CELS 模型应产生四条接触状态");
    snprintf(path, sizeof(path), "%s/ct71_file_cels", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    CT_CHECK(file_contains(frd_path, " -4  CELS        1    1") &&
                 file_contains(frd_path, " -5  CELS        1    1    0    0"),
             "FRD 应写出旧程序风格 CELS 块头与分量行");
    CT_CHECK(ct71_frd_mesh_node_count(frd_path) == 16 &&
                 file_contains(frd_path, "    1PSTEP") &&
                 file_contains(frd_path, " 9999"),
             "新增 CELS 块不应改变 FRD 网格节点数、步长头和结束标记");
    rows = ct71_frd_cels_rows(frd_path, ids, values, 16);
    CT_CHECK(rows == 4, "FRD CELS 块应包含四个从节点行");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        ccx_int id = model.nodes[state->slave_node_index].id;

        CT_CHECK(ct71_lookup_value(ids, values, rows, id, &value) == 1 &&
                     fabs(value - state->contact_energy) < 1.0e-9,
                 "FRD CELS 行值应为对应接触状态接触弹簧能量");
        if (i == result.contact_status_count - 1) {
            CT_CHECK(ids[0] == id,
                     "FRD CELS 节点顺序应与旧程序接触单元逆序一致");
        }
    }
    {
        CcxContactStatus *copy = (CcxContactStatus *)calloc(
            5, sizeof(*copy));
        CcxContactStatus *saved = result.contact_statuses;
        ccx_int saved_count = result.contact_status_count;
        double original_energy = result.contact_statuses[0].contact_energy;
        double node9_energy = -1.0;

        CT_REQUIRE(copy != NULL, "分配接触状态副本失败");
        memcpy(copy, result.contact_statuses, 4 * sizeof(*copy));
        copy[4] = result.contact_statuses[0];
        copy[4].contact_energy = 3.0e-5;
        result.contact_statuses = copy;
        result.contact_status_count = 5;
        snprintf(path, sizeof(path), "%s/ct71_file_cels_sum",
                 g_ct_workdir);
        status = ccx_output_write_results(&model, &spec, &result, path,
                                          &error);
        CT_CHECK(status == CCX_OK, error.message);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
        rows = ct71_frd_cels_rows(frd_path, ids, values, 16);
        CT_CHECK(rows == 4 &&
                     ct71_lookup_value(ids, values, rows, 9,
                                       &node9_energy) == 1 &&
                     fabs(node9_energy - (original_energy + 3.0e-5)) <
                         1.0e-9,
                 "同一节点多条接触状态的 CELS 能量应求和且仅输出一行");
        result.contact_statuses = saved;
        result.contact_status_count = saved_count;
        free(copy);
    }
    {
        CcxStaticResult empty_result;

        ccx_static_result_init(&empty_result);
        snprintf(spec.contact_file_nset, sizeof(spec.contact_file_nset),
                 "NOPE");
        snprintf(path, sizeof(path), "%s/ct71_file_cels_badnset",
                 g_ct_workdir);
        status = ccx_output_write_results(&model, &spec, &empty_result,
                                          path, &error);
        CT_CHECK(status != CCX_OK &&
                     strstr(error.message, "节点过滤集合不存在") != NULL,
                 "无效 NSET 的 CELS 输出应返回明确错误");
        ccx_static_result_free(&empty_result);
        spec.contact_file_nset[0] = '\0';
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT FILE\nCDISP,CSTRESS,CELS\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造 CONTACT FILE 组合输入失败");
    status = run_contact_case("ct71_file_cels_combined.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s/ct71_file_cels_combined",
             g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    {
        int lc = ct71_find_line(frd_path, " -4  CONTACT     6    1");
        int le = ct71_find_line(frd_path, " -4  CELS        1    1");
        int lend = ct71_find_line(frd_path, " 9999");

        CT_CHECK(lc > 0 && le > lc && le < lend,
                 "FRD 块顺序应为 CONTACT 六分量块在前、CELS 标量块在后");
    }
    CT_CHECK(count_frd_contact_rows(frd_path) == 4 &&
                 ct71_frd_cels_rows(frd_path, ids, values, 16) == 4,
             "CDISP/CSTRESS 与 CELS 应共存且各输出四个从节点行");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        ccx_int id = model.nodes[state->slave_node_index].id;
        double contact_row[6];

        CT_CHECK(frd_contact_row(frd_path, id, contact_row) == 1 &&
                     fabs(contact_row[3] - state->pressure) < 1.0e-4,
                 "既有 CONTACT 六分量块数据应保持不变");
        CT_CHECK(ct71_lookup_value(ids, values, 4, id, &value) == 1 &&
                     fabs(value - state->contact_energy) < 1.0e-9,
                 "组合输出时 CELS 行值应与接触状态能量一致");
    }
    CT_CHECK(ct71_frd_mesh_node_count(frd_path) == 16,
             "组合输出时网格节点数仍应保持 16");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT FILE,NSET=NSLAVA\nCDISP,CELS\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, extra_nset, CT_ELEMENTS,
                        CT_BOUNDARY_STACK, CT_PROPERTIES,
                        CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造 CONTACT FILE NSET 过滤输入失败");
    status = run_contact_case("ct71_file_cels_nset.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s/ct71_file_cels_nset", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    rows = ct71_frd_cels_rows(frd_path, ids, values, 16);
    CT_CHECK(rows == 2 &&
                 count_frd_contact_rows(frd_path) == 2 &&
                 ct71_lookup_value(ids, values, rows, 9, &value) == 1 &&
                 ct71_lookup_value(ids, values, rows, 10, &value) == 1 &&
                 ct71_lookup_value(ids, values, rows, 11, &value) == 0,
             "NSET 过滤应同时作用于 CONTACT 与 CELS 块并只保留节点 9、10");
    CT_CHECK(ct71_frd_mesh_node_count(frd_path) == 16,
             "NSET 过滤不应改变 FRD 网格节点数");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT FILE\nCELS\n*END STEP\n",
                        CT_STACK_PREFIX, extra_nset5, CT_ELEMENTS,
                        CT_BOUNDARY_STACK, CT_PROPERTIES,
                        contact_inactive) < (int)sizeof(text),
               "构造未激活节点 CONTACT FILE CELS 输入失败");
    status = run_contact_case("ct71_file_cels_inactive.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 5,
               "五从节点模型应产生五条接触状态");
    snprintf(path, sizeof(path), "%s/ct71_file_cels_inactive",
             g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    rows = ct71_frd_cels_rows(frd_path, ids, values, 16);
    CT_CHECK(rows == 5 &&
                 ct71_lookup_value(ids, values, rows, 13, &value) == 1 &&
                 value == 0.0,
             "未激活从节点在 FRD CELS 块中应输出零能量行");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        ccx_int id = model.nodes[state->slave_node_index].id;

        CT_CHECK(ct71_lookup_value(ids, values, rows, id, &value) == 1 &&
                     fabs(value - state->contact_energy) < 1.0e-9,
                 "FRD CELS 未激活模型各节点能量应与状态一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
