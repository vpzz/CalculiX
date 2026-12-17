#include "test_contact_common.h"

/*
 * 判断一行文本是否仅含空白字符。
 * line：待检查行。返回值：空白行返回 1，否则返回 0。
 */
static int ct_line_blank(const char *line)
{
    const char *p = line;

    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') {
        ++p;
    }
    return *p == '\0';
}

/*
 * 从一行文本解析指定数量的实数并确认行尾仅有空白。
 * line：输入行；values：输出数组；count：实数个数。
 * 返回值：解析成功返回 1，格式不符返回 0。
 */
static int ct_parse_numbers(const char *line, double *values, int count)
{
    const char *cursor = line;
    char *end;
    int k;

    for (k = 0; k < count; ++k) {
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
 * 从文件当前行之后读取下一行包含 count 个实数的非空数值行。
 * file：文件流；values：输出数组；count：实数个数。
 * 返回值：读取并解析成功返回 1，否则返回 0。
 */
static int ct_read_next_values(FILE *file, double *values, int count)
{
    char line[1024];

    while (fgets(line, sizeof(line), file) != NULL) {
        if (ct_line_blank(line)) {
            continue;
        }
        if (ct_parse_numbers(line, values, count)) {
            return 1;
        }
        return 0;
    }
    return 0;
}

/*
 * 在文件中查找含指定标题的行，并读取其后的下一行数值。
 * file：文件流；header：标题子串；values：输出数组；count：实数个数。
 * 返回值：找到标题并成功读取返回 1，否则返回 0。
 */
static int ct_skip_to_values(FILE *file, const char *header,
                             double *values, int count)
{
    char line[1024];

    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, header) != NULL) {
            return ct_read_next_values(file, values, count);
        }
    }
    return 0;
}

/*
 * 查找文本文件中第一处包含指定子串的行号。
 * path：文件路径；needle：子串。返回值：从 1 开始的行号，未找到返回 0。
 */
static int ct_file_line_number(const char *path, const char *needle)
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
 * 在 DAT 文件中查找 CELS 块中指定从节点能量或统计行数。
 * path：文件路径；node_id：从节点号；energy：输出能量（find 为 1 时）；
 * find：1 查找节点行，0 统计行数。
 * 返回值：find 为 1 时找到返回 1；find 为 0 时返回数据行数（出错返回 -1）。
 */
static int ct_dat_cels(const char *path, ccx_int node_id, double *energy,
                       int find)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int count = 0;
    int found = 0;

    if (file == NULL) {
        return find ? 0 : -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        long long id;
        double value;
        if (!in_block) {
            if (strstr(line, "contact spring energy (slave node,energy)") !=
                NULL) {
                in_block = 1;
            }
            continue;
        }
        if (ct_line_blank(line)) {
            continue;
        }
        if (sscanf(line, "%lld %lf", &id, &value) == 2) {
            ++count;
            if (find && id == (long long)node_id) {
                if (energy != NULL) {
                    *energy = value;
                }
                found = 1;
                break;
            }
            continue;
        }
        break;
    }
    fclose(file);
    return find ? found : count;
}

/*
 * 读取 DAT 文件中 CNUM 块的总数数值。
 * path：文件路径；count：输出接触单元数量。
 * 返回值：成功返回 1，未找到或格式错误返回 0。
 */
static int ct_dat_cnum(const char *path, ccx_int *count)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (!in_block) {
            if (strstr(line,
                       "total number of contact elements for time") != NULL) {
                in_block = 1;
            }
            continue;
        }
        if (ct_line_blank(line)) {
            continue;
        }
        {
            char *end;
            long long value = strtoll(line, &end, 10);
            if (end == line) {
                fclose(file);
                return 0;
            }
            while (*end == ' ' || *end == '\t' || *end == '\n' ||
                   *end == '\r') {
                ++end;
            }
            if (*end == '\0') {
                *count = (ccx_int)value;
                fclose(file);
                return 1;
            }
        }
        fclose(file);
        return 0;
    }
    fclose(file);
    return 0;
}

/*
 * 读取 DAT 文件中指定 CF/CFN/CFS 统计块的全部数值。
 * path：文件路径；force_header：该统计块的总力标题片段；
 * force：输出总力 3 分量；moment_origin：输出对原点力矩 3 分量；
 * center：输出重心 3 分量；mean_normal：输出平均法向 3 分量；
 * moment_center：输出绕重心力矩 3 分量；area_stats：输出面积、法向力、
 * 切向力大小 3 分量。
 * 返回值：全部解析成功返回 1，否则返回 0。
 */
static int ct_read_stats(const char *path, const char *force_header,
                         double force[3], double moment_origin[3],
                         double center[3], double mean_normal[3],
                         double moment_center[3], double area_stats[3])
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int found = 0;
    double six[6];

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, force_header) != NULL) {
            found = 1;
            break;
        }
    }
    if (!found || !ct_read_next_values(file, six, 6)) {
        fclose(file);
        return 0;
    }
    memcpy(force, six, 3 * sizeof(*force));
    memcpy(moment_origin, six + 3, 3 * sizeof(*moment_origin));
    if (!ct_skip_to_values(file, "center of gravity and mean normal", six,
                           6)) {
        fclose(file);
        return 0;
    }
    memcpy(center, six, 3 * sizeof(*center));
    memcpy(mean_normal, six + 3, 3 * sizeof(*mean_normal));
    if (!ct_skip_to_values(file, "moment about the center of gravity", six,
                           3)) {
        fclose(file);
        return 0;
    }
    memcpy(moment_center, six, 3 * sizeof(*moment_center));
    if (!ct_skip_to_values(file, "area,  normal force", six, 3)) {
        fclose(file);
        return 0;
    }
    memcpy(area_stats, six, 3 * sizeof(*area_stats));
    fclose(file);
    return 1;
}

/*
 * 构造标准叠放双立方体接触规律工作区并分配整体力/切线测试缓冲。
 * name：输入文件名；contact：接触定义块；model、spec、workspace：输出对象；
 * force、tangent：输出按整体自由度数分配的零初始化数组；error：错误对象。
 * 返回值：成功返回 1，构造或分配失败返回 0。
 */
static int ct_law_workspace(const char *name, const char *contact,
                            CcxModel *model, CcxAnalysisSpec *spec,
                            CcxContactWorkspace *workspace, double **force,
                            double **tangent, CcxError *error)
{
    char text[16384];
    ccx_int dof_count;

    if (!build_stack_case(text, sizeof(text), CT_ELEMENTS,
                          CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                          "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n")) {
        return 0;
    }
    if (ct_build_contact_workspace(name, text, model, spec, workspace,
                                   error) != CCX_OK) {
        return 0;
    }
    dof_count = (ccx_int)model->node_count * 6;
    *force = (double *)calloc((size_t)dof_count, sizeof(**force));
    *tangent = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                sizeof(**tangent));
    if (*force == NULL || *tangent == NULL) {
        return 0;
    }
    return 1;
}

/*
 * 检查法向压力-过盈各规律（线性、线性扩展、指数、表格）在装配路径中
 * 填充的从节点接触弹簧能量、从节点面积和主面法向：包括线性解析值、
 * 线性扩展 arctan 积分、指数积分、表格分段梯形与两端外推、负过盈及
 * 未激活状态零能量。
 */
void test_contact_energy_laws_workspace(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxError error;
    double *force = NULL;
    double *tangent = NULL;
    double area;

    {
        const char *contact =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000000.\n";
        double expected;
        int status;

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        CT_REQUIRE(ct_law_workspace("ct_energy_linear.inp", contact,
                                    &model, &spec, &workspace, &force,
                                    &tangent, &error),
                   "构造线性接触能量工作区失败");
        area = workspace.pairs[0].slave_areas[0];
        status = ct_assemble_at_gap(&workspace, 0, -1.0e-5, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        expected = 0.5 * 1000000.0 * 1.0e-10 * area;
        CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                     fabs(workspace.pairs[0].trial[0].contact_energy -
                          expected) < 1.0e-14 &&
                     fabs(workspace.pairs[0].trial[0].slave_area -
                          CT_STACK_NODE_AREA) < 1.0e-12 &&
                     fabs(workspace.pairs[0].trial[0].normal[2] - 1.0) <
                         1.0e-12,
                 "线性 law 0 从节点能量应为 0.5*k*overclosure^2*area");
        status = ct_assemble_at_gap(&workspace, 0, 1.0, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 0 &&
                     workspace.pairs[0].trial[0].contact_energy == 0.0 &&
                     workspace.pairs[0].trial[0].pressure == 0.0 &&
                     fabs(workspace.pairs[0].trial[0].slave_area -
                          CT_STACK_NODE_AREA) < 1.0e-12,
                 "未激活线性接触状态能量和压力应为零且保留面积/法向");
        free(force);
        free(tangent);
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *contact =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000000.,1.0,0.01\n";
        const double pi = 3.14159265358979323846;
        const double stiffness = 1000000.0;
        const double epsilon = pi / stiffness;
        int status;

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        CT_REQUIRE(ct_law_workspace("ct_energy_linear_ext.inp", contact,
                                    &model, &spec, &workspace, &force,
                                    &tangent, &error),
                   "构造线性扩展接触能量工作区失败");
        area = workspace.pairs[0].slave_areas[0];
        {
            double d = 1.0e-5;
            double angle = atan(d / epsilon);
            double density = stiffness *
                             (0.25 * d * d +
                              (0.5 * (d * d + epsilon * epsilon) * angle -
                               0.5 * epsilon * d) /
                                  pi);
            double expected = area * density;
            status = ct_assemble_at_gap(&workspace, 0, -d, force, tangent,
                                        &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                         fabs(workspace.pairs[0].trial[0].contact_energy -
                              expected) < 1.0e-14,
                     "线性扩展压缩侧能量应符合 arctan 压力解析积分");
        }
        {
            double d = -1.0e-6;
            double angle = atan(d / epsilon);
            double density = stiffness *
                             (0.25 * d * d +
                              (0.5 * (d * d + epsilon * epsilon) * angle -
                               0.5 * epsilon * d) /
                                  pi);
            double expected = area * density;
            status = ct_assemble_at_gap(&workspace, 0, -d, force, tangent,
                                        &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                         workspace.pairs[0].trial[0].pressure < 0.0 &&
                         fabs(workspace.pairs[0].trial[0].contact_energy -
                              expected) < 1.0e-15,
                     "线性扩展张拉带能量应符合 arctan 压力解析积分");
        }
        free(force);
        free(tangent);
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *contact =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n"
            "1.e-4,0.01\n";
        int status;

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        CT_REQUIRE(ct_law_workspace("ct_energy_exponential.inp", contact,
                                    &model, &spec, &workspace, &force,
                                    &tangent, &error),
                   "构造指数接触能量工作区失败");
        area = workspace.pairs[0].slave_areas[0];
        {
            double beta = log(100.0) / 1.0e-4;
            double d = 1.0e-5;
            double pressure = 0.01 * exp(beta * d);
            double expected = area * (pressure - 0.01) / beta;
            status = ct_assemble_at_gap(&workspace, 0, -d, force, tangent,
                                        &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(fabs(workspace.pairs[0].trial[0].pressure - pressure) <
                         1.0e-10,
                     "指数接触压力应与公式一致");
            CT_CHECK(fabs(workspace.pairs[0].trial[0].contact_energy -
                          expected) < 1.0e-14,
                     "指数接触能量应为面积乘 (p-p0)/beta 解析积分");
        }
        status = ct_assemble_at_gap(&workspace, 0, 1.0e-3, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 0 &&
                     workspace.pairs[0].trial[0].contact_energy == 0.0,
                 "指数接触超过 c0 失活后能量应为零");
        free(force);
        free(tangent);
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *contact =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,0.\n10.,0.01\n40.,0.03\n";
        int status;

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        CT_REQUIRE(ct_law_workspace("ct_energy_tabular.inp", contact,
                                    &model, &spec, &workspace, &force,
                                    &tangent, &error),
                   "构造表格接触能量工作区失败");
        area = workspace.pairs[0].slave_areas[0];
        status = ct_assemble_at_gap(&workspace, 0, -0.02, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(workspace.pairs[0].trial[0].contact_energy -
                      area * 0.225) < 1.0e-12,
                 "表格接触中点能量应为分段梯形与部分段积分之和");
        status = ct_assemble_at_gap(&workspace, 0, -0.04, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(workspace.pairs[0].trial[0].contact_energy -
                      area * 0.95) < 1.0e-12,
                 "表格接触上端点外推能量应累加末点常值压力段");
        status = ct_assemble_at_gap(&workspace, 0, -1.0e-5, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(workspace.pairs[0].trial[0].contact_energy -
                      area * 5.0e-8) < 1.0e-14,
                 "表格接触第一段小过盈能量应匹配解析值");
        status = ct_assemble_at_gap(&workspace, 0, -0.01, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(workspace.pairs[0].trial[0].contact_energy -
                      area * 0.05) < 1.0e-12,
                 "表格接触内部断点能量应等于首段梯形面积");
        status = ct_assemble_at_gap(&workspace, 0, 0.0002, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                     workspace.pairs[0].trial[0].contact_energy == 0.0,
                 "表格接触负过盈端点外推零压力对应零能量");
        status = ct_assemble_at_gap(&workspace, 0, 0.001, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 0 &&
                     workspace.pairs[0].trial[0].contact_energy == 0.0,
                 "表格接触失活状态能量为零");
        free(force);
        free(tangent);
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *contact =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,-0.01\n10.,0.01\n";
        int status;

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        CT_REQUIRE(ct_law_workspace("ct_energy_tabular_neg.inp", contact,
                                    &model, &spec, &workspace, &force,
                                    &tangent, &error),
                   "构造负首点表格接触能量工作区失败");
        area = workspace.pairs[0].slave_areas[0];
        status = ct_assemble_at_gap(&workspace, 0, -0.005, force, tangent,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(workspace.pairs[0].trial[0].pressure - 7.5) < 1.0e-9 &&
                     fabs(workspace.pairs[0].trial[0].contact_energy -
                          area * 0.05625) < 1.0e-12,
                 "负首点表格能量应遵循旧程序首点初项与分段积分约定");
        free(force);
        free(tangent);
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查线性法向双块接触的 CELS/CNUM/CF/CFN/CFS DAT 块格式、块顺序、
 * 解析能量值、接触单元数量以及总力/力矩/重心/平均法向/法向与切向
 * 力大小，并验证从节点面积与法向字段。
 */
void test_contact_cels_cnum_linear_stats(void)
{
    char text[16384];
    char path[1024];
    char dat_path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double force[3];
    double moment_origin[3];
    double center[3];
    double mean_normal[3];
    double moment_center[3];
    double area_stats[3];
    double z_current;
    ccx_int i;
    ccx_int count;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT\n"
                        "CDIS,CSTR,CELS,CNUM,CF,CFN,CFS\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造接触能量力统计输入失败");
    status = run_contact_case("ct_energy_linear_stats.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 4,
               "线性接触应产生四条状态");
    {
        double overclosure = (10.0 / CT_STACK_TOTAL_AREA) / 1000000.0;
        double node_energy = 0.5 * 1000000.0 * overclosure * overclosure *
                             CT_STACK_NODE_AREA;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(fabs(state->slave_area - CT_STACK_NODE_AREA) < 1.0e-12 &&
                         fabs(state->normal[2] - 1.0) < 1.0e-12 &&
                         fabs(state->contact_energy - node_energy) < 1.0e-14,
                     "接触状态应保存 0.75 面积、法向和线性弹簧解析能量");
        }
    }
    snprintf(path, sizeof(path), "%s/ct_energy_linear_stats", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    {
        int cd_l = ct_file_line_number(
            dat_path, "relative contact displacement (slave node");
        int cs_l = ct_file_line_number(dat_path,
                                       "contact stress (slave node");
        int ce_l = ct_file_line_number(
            dat_path, "contact spring energy (slave node,energy)");
        int cn_l = ct_file_line_number(
            dat_path, "total number of contact elements for time");
        int cf_l = ct_file_line_number(
            dat_path, "total surface force (fx,fy,fz)");
        int cfn_l = ct_file_line_number(
            dat_path, "total normal surface force (fx,fy,fz)");
        int cfs_l = ct_file_line_number(
            dat_path, "total shear surface force (fx,fy,fz)");
        CT_CHECK(cd_l > 0 && cd_l < cs_l && cs_l < ce_l && ce_l < cn_l &&
                     cn_l < cf_l && cf_l < cfn_l && cfn_l < cfs_l,
                 "DAT 接触块顺序应为 CDIS/CSTR/CELS/CNUM/CF/CFN/CFS");
    }
    CT_CHECK(ct_dat_cels(dat_path, 0, NULL, 0) == 4,
             "CELS 块应输出四个从节点行");
    for (i = 9; i <= 12; ++i) {
        double value = 0.0;
        double overclosure = (10.0 / CT_STACK_TOTAL_AREA) / 1000000.0;
        double node_energy = 0.5 * 1000000.0 * overclosure * overclosure *
                             CT_STACK_NODE_AREA;
        CT_CHECK(ct_dat_cels(dat_path, i, &value, 1) == 1 &&
                     fabs(value - node_energy) < 1.0e-10,
                 "CELS 每行应输出从节点号和线性解析能量");
    }
    CT_CHECK(ct_dat_cnum(dat_path, &count) == 1 && count == 4,
             "CNUM 块应输出接触单元总数 4");
    CT_CHECK(ct_read_stats(dat_path, "total surface force (fx,fy,fz)",
                           force, moment_origin, center, mean_normal,
                           moment_center, area_stats) == 1,
             "应能解析 CF 统计块");
    z_current = 1.0 + result.displacements[8 * 3 + 2];
    CT_CHECK(fabs(force[0]) < 1.0e-8 && fabs(force[1]) < 1.0e-8 &&
                 fabs(force[2] - 10.0) < 1.0e-5,
             "CF 总接触力应与外载方向相反且平衡（+z 10）");
    CT_CHECK(fabs(moment_origin[0] - 5.0) < 1.0e-5 &&
                 fabs(moment_origin[1] + 5.0) < 1.0e-5 &&
                 fabs(moment_origin[2]) < 1.0e-5,
             "CF 对原点力矩应为 (5,-5,0)");
    CT_CHECK(fabs(center[0] - 0.5) < 1.0e-6 &&
                 fabs(center[1] - 0.5) < 1.0e-6 &&
                 fabs(center[2] - z_current) < 1.0e-5 &&
                 fabs(mean_normal[0]) < 1.0e-8 &&
                 fabs(mean_normal[1]) < 1.0e-8 &&
                 fabs(mean_normal[2] + 1.0) < 1.0e-8,
             "CF 重心应为变形后从面中心且平均法向指向主面内法向");
    CT_CHECK(fabs(moment_center[0]) < 1.0e-5 &&
                 fabs(moment_center[1]) < 1.0e-5 &&
                 fabs(moment_center[2]) < 1.0e-5,
             "对称接触绕重心力矩应为零");
    CT_CHECK(fabs(area_stats[0] - CT_STACK_TOTAL_AREA) < 1.0e-8 &&
                 fabs(area_stats[1] + 10.0) < 1.0e-5 &&
                 fabs(area_stats[2]) < 1.0e-8,
             "CF 统计面积应为 3、法向力应为 -10（压缩为负）且切向力为零");
    CT_CHECK(ct_read_stats(dat_path,
                           "total normal surface force (fx,fy,fz)",
                           force, moment_origin, center, mean_normal,
                           moment_center, area_stats) == 1 &&
                 fabs(force[2] - 10.0) < 1.0e-5 &&
                 fabs(area_stats[0] - CT_STACK_TOTAL_AREA) < 1.0e-8 &&
                 fabs(area_stats[1] + 10.0) < 1.0e-5 &&
                 fabs(area_stats[2]) < 1.0e-8,
             "CFN 法向力统计应与无摩擦 CF 法向部分一致");
    CT_CHECK(ct_read_stats(dat_path,
                           "total shear surface force (fx,fy,fz)",
                           force, moment_origin, center, mean_normal,
                           moment_center, area_stats) == 1 &&
                 fabs(force[0]) < 1.0e-8 && fabs(force[1]) < 1.0e-8 &&
                 fabs(force[2]) < 1.0e-8 &&
                 fabs(area_stats[0] - CT_STACK_TOTAL_AREA) < 1.0e-8 &&
                 fabs(area_stats[1]) < 1.0e-8 &&
                 fabs(area_stats[2]) < 1.0e-8,
             "CFS 无摩擦切向力应为零但保留面积与几何统计");
    CT_CHECK(file_contains(dat_path, "statistics for slave set all, "
                                     "master set all and time"),
             "未指定过滤时统计块标题应使用 all");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查含摩擦双块接触的 CFS/CF 切向与法向接触力符号、与底部支反力及
 * 外载的平衡、CELS 能量不因摩擦改变，以及四从节点能量和数量输出。
 */
void test_contact_cels_friction_forces(void)
{
    const char *boundary =
        "*BOUNDARY\nNBASE,1,3\n"
        "*NSET,NSET=NYFIX\n9,10,11,12,13,14,15,16\n"
        "*BOUNDARY\nNYFIX,2,2\n";
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n100000.\n"
        "*FRICTION\n0.5,10000.\n";
    char text[16384];
    char path[1024];
    char dat_path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double force[3];
    double moment_origin[3];
    double center[3];
    double mean_normal[3];
    double moment_center[3];
    double area_stats[3];
    double reaction_x = 0.0;
    double reaction_z = 0.0;
    double energy;
    ccx_int count;
    int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\nNTOP,1,0.25\n"
                        "*CONTACT PRINT\nCELS,CNUM,CF,CFN,CFS\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, boundary,
                        CT_PROPERTIES, contact) < (int)sizeof(text),
               "构造摩擦接触能量力输入失败");
    status = run_contact_case("ct_energy_friction.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 4,
               "摩擦接触应产生四条状态");
    for (i = 0; i < 8; ++i) {
        reaction_x += result.reactions[i * 3 + 0];
        reaction_z += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_x + 1.0) < 1.0e-5 &&
                 fabs(reaction_z - 10.0) < 1.0e-5,
             "固定底面反力应平衡外载");
    snprintf(path, sizeof(path), "%s/ct_energy_friction", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    {
        double gap9 = result.contact_statuses[0].gap;
        double expected9 = 0.5 * 100000.0 * gap9 * gap9 *
                           result.contact_statuses[0].slave_area;
        CT_CHECK(ct_dat_cels(dat_path, 9, &energy, 1) == 1 &&
                     fabs(energy - expected9) < 1.0e-10,
                 "含摩擦线性接触 CELS 能量仍为法向弹簧解析值");
    }
    CT_CHECK(ct_dat_cnum(dat_path, &count) == 1 && count == 4,
             "摩擦接触 CNUM 应为 4");
    CT_CHECK(ct_read_stats(dat_path, "total surface force (fx,fy,fz)",
                           force, moment_origin, center, mean_normal,
                           moment_center, area_stats) == 1,
             "应能解析摩擦 CF 统计块");
    CT_CHECK(fabs(force[0] + 1.0) < 1.0e-4 &&
                 fabs(force[1]) < 1.0e-4 &&
                 fabs(force[2] - 10.0) < 1.0e-4,
             "摩擦 CF 总力应等于支反力并平衡外载");
    CT_CHECK(fabs(area_stats[0] - CT_STACK_TOTAL_AREA) < 1.0e-8 &&
                 fabs(area_stats[1] + 10.0) < 1.0e-4,
             "摩擦 CF 面积与法向力应正确");
    CT_CHECK(ct_read_stats(dat_path,
                           "total normal surface force (fx,fy,fz)",
                           force, moment_origin, center, mean_normal,
                           moment_center, area_stats) == 1 &&
                 fabs(force[0]) < 1.0e-4 && fabs(force[2] - 10.0) < 1.0e-4 &&
                 fabs(area_stats[1] + 10.0) < 1.0e-4,
             "摩擦 CFN 应只含法向压力分量");
    CT_CHECK(ct_read_stats(dat_path,
                           "total shear surface force (fx,fy,fz)",
                           force, moment_origin, center, mean_normal,
                           moment_center, area_stats) == 1 &&
                 fabs(force[0] + 1.0) < 1.0e-4 &&
                 fabs(force[1]) < 1.0e-4 &&
                 fabs(force[2]) < 1.0e-4,
             "摩擦 CFS 总切向力应平衡水平外载（-x 1）");
    CT_CHECK(fabs(area_stats[0] - CT_STACK_TOTAL_AREA) < 1.0e-8 &&
                 fabs(area_stats[1]) < 1.0e-4 &&
                 fabs(area_stats[2] - 1.0) < 1.0e-4,
             "摩擦 CFS 法向力应为零且切向力大小为 1");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 SLAVE/MASTER 过滤下的 CELS/CNUM/CF/CFN/CFS 输出：双接触对模型
 * 仅选择匹配从面时输出两条状态、面积与合力减半；不匹配过滤时 CELS/CNUM
 * 为零且统计块输出零值且有限。
 */
void test_contact_cels_force_filters(void)
{
    const char *extra =
        "*NSET,NSET=NSLAVA\n9,10\n"
        "*NSET,NSET=NSLAVB\n11,12\n";
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAVA,TYPE=NODE\nNSLAVA\n"
        "*SURFACE,NAME=SSLAVB,TYPE=NODE\nNSLAVB\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAVA,SMAST\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAVB,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";
    char text[16384];
    char path[1024];
    char dat_path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double force[3];
    double moment_origin[3];
    double center[3];
    double mean_normal[3];
    double moment_center[3];
    double area_stats[3];
    ccx_int count;
    int status;
    int k;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                        "*CLOAD\nNTOP,3,-2.5\n"
                        "*CONTACT PRINT,SLAVE=SSLAVA,MASTER=SMAST\n"
                        "CELS,CNUM,CF,CFN,CFS\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, extra, CT_ELEMENTS,
                        CT_BOUNDARY_STACK, CT_PROPERTIES, contact) <
                       (int)sizeof(text),
               "构造双接触对过滤输入失败");
    status = run_contact_case("ct_energy_filters.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4,
             "双接触对应产生四条从节点状态");
    snprintf(path, sizeof(path), "%s/ct_energy_filter_pair0", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(ct_dat_cels(dat_path, 0, NULL, 0) == 2 &&
                 ct_dat_cels(dat_path, 11, NULL, 1) == 0 &&
                 ct_dat_cels(dat_path, 12, NULL, 1) == 0,
             "SLAVE=SSLAVA 过滤应仅输出节点 9、10 的能量行");
    CT_CHECK(ct_dat_cnum(dat_path, &count) == 1 && count == 2,
             "过滤后 CNUM 应为 2");
    CT_CHECK(ct_read_stats(dat_path, "total surface force (fx,fy,fz)",
                           force, moment_origin, center, mean_normal,
                           moment_center, area_stats) == 1,
             "应能解析单对过滤后的 CF 块");
    CT_CHECK(fabs(force[0]) < 1.0e-8 &&
                 fabs(force[2] - 5.0) < 1.0e-5 &&
                 fabs(area_stats[0] - 2.0 * CT_STACK_NODE_AREA) < 1.0e-8 &&
                 fabs(area_stats[1] + 5.0) < 1.0e-5,
             "单对过滤 CF 面积应为 1.5、总力 +5z、法向力 -5");
    CT_CHECK(fabs(moment_origin[0]) < 1.0e-5 &&
                 fabs(moment_origin[1] + 2.5) < 1.0e-5 &&
                 fabs(moment_origin[2]) < 1.0e-5 &&
                 fabs(center[0] - 0.5) < 1.0e-6,
             "单对过滤力矩与重心应仅统计节点 9、10");
    CT_CHECK(file_contains(dat_path, "statistics for slave set SSLAVA, "
                                     "master set SMAST and time"),
             "过滤统计标题应输出实际主从面名称");
    snprintf(spec.contact_print_slave, sizeof(spec.contact_print_slave),
             "SMAST");
    spec.contact_print_master[0] = '\0';
    snprintf(path, sizeof(path), "%s/ct_energy_filter_none", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(ct_dat_cels(dat_path, 0, NULL, 0) == 0,
             "不匹配过滤 CELS 应仅输出标题无数据行");
    CT_CHECK(ct_dat_cnum(dat_path, &count) == 1 && count == 0,
             "不匹配过滤 CNUM 应为 0");
    CT_CHECK(ct_read_stats(dat_path, "total surface force (fx,fy,fz)",
                           force, moment_origin, center, mean_normal,
                           moment_center, area_stats) == 1,
             "不匹配过滤 CF 仍应输出统计块");
    for (k = 0; k < 3; ++k) {
        CT_CHECK(isfinite(force[k]) && force[k] == 0.0 &&
                     isfinite(moment_origin[k]) &&
                     moment_origin[k] == 0.0 &&
                     isfinite(center[k]) && center[k] == 0.0 &&
                     isfinite(mean_normal[k]) && mean_normal[k] == 0.0 &&
                     isfinite(moment_center[k]) &&
                     moment_center[k] == 0.0 &&
                     isfinite(area_stats[k]) && area_stats[k] == 0.0,
                 "不匹配过滤统计量应全部为零且无 NaN/Inf");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查未激活从节点在 CELS/CNUM/CF 中的零能量、零接触力和计入数量/
 * 面积统计的约定，以及仅含 TIED 接触对时无普通接触状态导致 CELS 空表、
 * CNUM 为零和统计块全零的约定。
 */
void test_contact_cels_inactive_and_tied(void)
{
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
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double force[3];
    double moment_origin[3];
    double center[3];
    double mean_normal[3];
    double moment_center[3];
    double area_stats[3];
    double energy = -1.0;
    double area_sum = 0.0;
    ccx_int count;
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
                        "*CONTACT PRINT\nCELS,CNUM,CF,CFN,CFS\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, extra_nset, CT_ELEMENTS,
                        CT_BOUNDARY_STACK, CT_PROPERTIES,
                        contact_inactive) < (int)sizeof(text),
               "构造未激活从节点接触输出输入失败");
    status = run_contact_case("ct_energy_inactive.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 5,
               "五从节点模型应产生五条接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        area_sum += state->slave_area;
        if (state->slave_node_index == 12) {
            CT_CHECK(state->active == 0 && state->pressure == 0.0 &&
                         state->contact_energy == 0.0 &&
                         state->slave_area > 0.0,
                     "未激活从节点能量和压力应为零并保留代表面积");
        }
    }
    snprintf(path, sizeof(path), "%s/ct_energy_inactive", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(ct_dat_cels(dat_path, 0, NULL, 0) == 5 &&
                 ct_dat_cels(dat_path, 13, &energy, 1) == 1 &&
                 energy == 0.0,
             "未激活从节点 CELS 行应为零且五节点全部输出");
    CT_CHECK(ct_dat_cnum(dat_path, &count) == 1 && count == 5,
             "未激活状态仍计入 CNUM 接触单元数量");
    CT_CHECK(ct_read_stats(dat_path, "total surface force (fx,fy,fz)",
                           force, moment_origin, center, mean_normal,
                           moment_center, area_stats) == 1 &&
                 fabs(area_stats[0] - area_sum) < 1.0e-8 &&
                 fabs(force[2] - 10.0) < 1.0e-5 &&
                 fabs(area_stats[1] + 10.0) < 1.0e-5,
             "接触力统计面积应汇总全部状态而力只来自激活节点");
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
                        "*CONTACT PRINT\nCELS,CNUM,CF,CFN,CFS\n"
                        "*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, contact_tied) < (int)sizeof(text),
               "构造 TIED 接触输出输入失败");
    status = run_contact_case("ct_energy_tied.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 0,
             "TIED 接触对不生成普通接触状态记录");
    snprintf(path, sizeof(path), "%s/ct_energy_tied", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(ct_dat_cels(dat_path, 0, NULL, 0) == 0 &&
                 ct_dat_cnum(dat_path, &count) == 1 && count == 0,
             "TIED 接触 CELS 应无数据行且 CNUM 为零");
    CT_CHECK(ct_read_stats(dat_path, "total surface force (fx,fy,fz)",
                           force, moment_origin, center, mean_normal,
                           moment_center, area_stats) == 1 &&
                 force[0] == 0.0 && force[1] == 0.0 && force[2] == 0.0 &&
                 area_stats[0] == 0.0 && area_stats[1] == 0.0 &&
                 area_stats[2] == 0.0 &&
                 isfinite(moment_origin[0]) && isfinite(center[0]) &&
                 isfinite(mean_normal[0]) && isfinite(moment_center[0]),
             "TIED 接触力统计块应输出有限零值");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
