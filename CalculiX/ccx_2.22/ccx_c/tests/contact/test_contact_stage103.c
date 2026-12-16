#include "test_contact_common.h"

/*
 * 读取 FRD 文件中 CELS 标量块的节点号和能量值。
 * path：FRD 路径；ids、values：输出数组；capacity：数组容量。
 * 返回值：读取到的数据行数，未找到块或格式错误返回 -1。
 */
static int ct103_read_frd_cels(const char *path, ccx_int *ids,
                               double *values, int capacity)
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
        double value;
        long long id;

        if (!in_block) {
            if (strstr(line, " -4  CELS        1    1") != NULL) {
                in_block = 1;
            }
            continue;
        }
        if (strncmp(line, " -3", 3) == 0) {
            break;
        }
        if (strncmp(line, " -1", 3) != 0) {
            continue;
        }
        id = strtoll(line + 3, &end, 10);
        if (end == line + 3) {
            fclose(file);
            return -1;
        }
        value = strtod(end, &end);
        if (end == line + 3 || count >= capacity) {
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
 * 读取 DAT 文件中 CELS 接触弹簧能量逐从节点块。
 * path：DAT 路径；ids、values：输出数组；capacity：数组容量。
 * 返回值：读取到的数据行数，未找到块或格式错误返回 -1。
 */
static int ct103_read_dat_cels(const char *path, ccx_int *ids,
                               double *values, int capacity)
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
        double value;
        long long id;

        if (!in_block) {
            if (strstr(line,
                       "contact spring energy (slave node,energy)") != NULL) {
                in_block = 1;
            }
            continue;
        }
        if (line[0] == '\n' || line[0] == '\r' || line[0] == '\0') {
            if (count > 0) {
                break;
            }
            continue;
        }
        id = strtoll(line, &end, 10);
        if (end == line) {
            if (count > 0) {
                break;
            }
            continue;
        }
        value = strtod(end, &end);
        if (end == line || count >= capacity) {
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
 * 在数组内按节点号查找能量值。
 * 返回值：找到返回 1 并写入 value，否则返回 0。
 */
static int ct103_lookup(const ccx_int *ids, const double *values, int count,
                        ccx_int id, double *value)
{
    int i;

    for (i = 0; i < count; ++i) {
        if (ids[i] == id) {
            *value = values[i];
            return 1;
        }
    }
    return 0;
}

/*
 * 返回文本文件中首次包含指定子串的行号（从 1 开始）。
 * path：文件路径；needle：目标子串。返回值：找到返回行号，否则返回 -1。
 */
static int ct103_line_number(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int number = 0;

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        ++number;
        if (strstr(line, needle) != NULL) {
            fclose(file);
            return number;
        }
    }
    fclose(file);
    return -1;
}

/*
 * 测试 *CONTACT FILE,CELS 与 *CONTACT PRINT,CELS 的 FRD/DAT 能量一致性、
 * 二维平面应变接触的 CELS 块以及无接触状态时的空块行为。
 * 无参数、无返回值；检查结果计入接触测试计数。
 */
void test_contact_stage103_cels_frd_parity(void)
{
    char text[16384];
    char path[1200];
    char dat_path[1400];
    char frd_path[1400];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int ids[16];
    ccx_int dat_ids[16];
    double values[16];
    double dat_values[16];
    ccx_int i;
    int rows;
    int dat_rows;
    int status;

    /* 三维双块：同时请求 CELS 打印与文件输出。 */
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(
                   text, sizeof(text),
                   "%s%s%s%s%s"
                   "*STEP\n*STATIC\n0.05,1.,1e-6,0.05\n"
                   "*CLOAD\nNTOP,3,-2.5\n"
                   "*CONTACT PRINT\nCELS\n"
                   "*CONTACT FILE,FREQUENCY=1\nCDISP,CSTRESS,CELS\n"
                   "*END STEP\n",
                   CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                   CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
               "构造阶段103三维 CELS 输入失败");
    status = run_contact_case("stage103_3d_cels.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 4,
               "三维模型应产生四条接触状态");
    snprintf(path, sizeof(path), "%s/stage103_3d_cels", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(file_contains(frd_path, " -4  CELS        1    1") &&
                 file_contains(frd_path, " -5  CELS        1    1    0    0"),
             "FRD 应写出 CELS 块头与分量行");
    rows = ct103_read_frd_cels(frd_path, ids, values, 16);
    dat_rows = ct103_read_dat_cels(dat_path, dat_ids, dat_values, 16);
    CT_CHECK(rows == 4 && dat_rows == 4,
             "FRD 与 DAT 的 CELS 块应各输出四个从节点行");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        ccx_int id = model.nodes[state->slave_node_index].id;
        double frd_value = 0.0;
        double print_value = 0.0;

        CT_CHECK(ct103_lookup(ids, values, rows, id, &frd_value) == 1 &&
                     ct103_lookup(dat_ids, dat_values, dat_rows, id,
                                  &print_value) == 1 &&
                     fabs(frd_value - state->contact_energy) < 1.0e-7 &&
                     fabs(print_value - state->contact_energy) < 1.0e-7 &&
                     fabs(frd_value - print_value) < 2.0e-6,
                 "FRD CELS 能量应与状态能量及 CONTACT PRINT 能量一致");
    }
    CT_CHECK(rows == 4 &&
                 ids[0] == model.nodes[result.contact_statuses[
                                           result.contact_status_count - 1]
                                           .slave_node_index].id,
             "FRD CELS 行顺序应与旧程序接触单元逆序一致");
    {
        int lc = ct103_line_number(frd_path, " -4  CONTACT     6    1");
        int le = ct103_line_number(frd_path, " -4  CELS        1    1");
        int lend = ct103_line_number(frd_path, " 9999");
        CT_CHECK(lc > 0 && le > lc && le < lend,
                 "FRD 块顺序应为 CONTACT 在前、CELS 在后");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 二维平面应变接触：CELS 能量按厚度 1 与面积测度写出。 */
    {
        const char *input =
            "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "5,0,1\n6,1,1\n7,1,2\n8,0,2\n"
            "*NSET,NSET=NSLAV\n5,6\n*NSET,NSET=NALL\n1,2,3,4,5,6,7,8\n"
            "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
            "*SURFACE,NAME=SMAST\n1,S3\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
            "*BOUNDARY\n1,1,2\n2,1,2\n3,1,1\n4,1,1\n"
            "5,1,1\n6,1,1\n7,1,1\n8,1,1\n"
            "*STEP\n*STATIC\n0.05,1.,1e-6,0.1\n"
            "*CLOAD\n7,2,-0.5\n8,2,-0.5\n"
            "*CONTACT PRINT\nCELS\n"
            "*CONTACT FILE\nCELS\n*END STEP\n";

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("stage103_2d_cels.inp", input, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_REQUIRE(result.contact_status_count == 2,
                   "二维接触模型应产生两条状态");
        snprintf(path, sizeof(path), "%s/stage103_2d_cels", g_ct_workdir);
        status = ccx_output_write_results(&model, &spec, &result, path,
                                          &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
        rows = ct103_read_frd_cels(frd_path, ids, values, 16);
        dat_rows = ct103_read_dat_cels(dat_path, dat_ids, dat_values, 16);
        CT_CHECK(rows == 2 && dat_rows == 2,
                 "二维平面应变 CELS 应输出两条从节点记录");
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            ccx_int id = model.nodes[state->slave_node_index].id;
            double frd_value = 0.0;
            double print_value = 0.0;

            CT_CHECK(state->contact_energy > 0.0 &&
                         ct103_lookup(ids, values, rows, id, &frd_value) ==
                             1 &&
                         ct103_lookup(dat_ids, dat_values, dat_rows, id,
                                      &print_value) == 1 &&
                         fabs(frd_value - state->contact_energy) < 1.0e-7 &&
                         fabs(print_value - state->contact_energy) < 1.0e-7,
                     "二维接触 CELS 能量应与接触状态能量一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 无接触状态时仅输出 CELS 块头/分量行与块结束标记。 */
    {
        CcxStaticResult empty_result;

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        CT_REQUIRE(snprintf(
                       text, sizeof(text),
                       "%s%s%s%s%s*STEP\n*STATIC\n*CONTACT FILE\nCELS\n"
                       "*END STEP\n",
                       CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                       CT_PROPERTIES, CT_CONTACT_NORMAL) < (int)sizeof(text),
                   "构造空接触状态 CELS 输入失败");
        status = parse_contact_case("stage103_empty_cels.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        ccx_static_result_init(&empty_result);
        snprintf(path, sizeof(path), "%s/stage103_empty_cels", g_ct_workdir);
        status = ccx_output_write_results(&model, &spec, &empty_result, path,
                                          &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
        rows = ct103_read_frd_cels(frd_path, ids, values, 16);
        CT_CHECK(rows == 0 &&
                     file_contains(frd_path, " -4  CELS        1    1") &&
                     file_contains(frd_path, " -3"),
                 "无接触状态时 CELS 块应只含块头、分量行和块尾");
        ccx_static_result_free(&empty_result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
