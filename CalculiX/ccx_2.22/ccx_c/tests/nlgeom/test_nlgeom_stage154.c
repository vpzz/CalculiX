#include "test_nlgeom_common.h"
#include "contact.h"

/*
 * 阶段154：多步 NLGEOM 接触静力振幅时间缩放、*STATIC,SOLVER、
 * *BOUNDARY,OP=NEW、*CHANGE FRICTION 与多步 *CONTACT PRINT 输出。
 */
#define S154G_NODES                                                           \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                 \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                 \
    "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"                              \
    "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
#define S154G_BASE                                                            \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"                         \
    "*NSET,NSET=NBASE\n1,2,3,4\n"                                             \
    "*NSET,NSET=NSLAV,FREQUENCY=100\n9,10,11,12\n"                           \
    "*NSET,NSET=NSLAVFILTER\n9,10\n"                                         \
    "*NSET,NSET=NTOP\n13,14,15,16\n"                                          \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1.E5,0.3\n"                               \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"                                  \
    "*SURFACE,NAME=SMAST\n1,S2\n"                                             \
    "*SURFACE INTERACTION,NAME=SI1\n"                                         \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E7\n"                 \
    "*FRICTION\n0.2,80.\n"                                                    \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"      \
    "*BOUNDARY\nNBASE,1,3\n"
#define S154G_STEP1                                                           \
    "*STEP,NLGEOM\n*STATIC,DIRECT,SOLVER=ITERATIVE SCALING\n1.,1.\n"         \
    "*DLOAD,AMPLITUDE=A1\n2,P2,10.\n"                                        \
    "*BOUNDARY\nNTOP,1,2,0.\n"                                               \
    "*CONTACT PRINT,NSET=NSLAV,FREQUENCY=100\nCDISP,CSTRESS\n*END STEP\n"
#define S154G_STEP2                                                           \
    "*STEP\n*STATIC,SOLVER=ITERATIVE SCALING\n0.05,1.\n"                     \
    "*BOUNDARY,OP=NEW\nNBASE,1,3\nNSLAV,2,2,0.01\n"                          \
    "*CONTACT PRINT,NSET=NSLAV,FREQUENCY=100\nCDISP,CSTRESS\n*END STEP\n"
#define S154G_STEP3                                                           \
    "*STEP\n*STATIC,SOLVER=ITERATIVE SCALING\n0.05,1.\n"                     \
    "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n0.1,80.\n"                 \
    "*BOUNDARY,OP=NEW\nNBASE,1,3\nNSLAV,2,2,-0.01\n"                         \
    "*CONTACT PRINT,NSET=NSLAV,FREQUENCY=100\nCDISP,CSTRESS\n*END STEP\n"

/* 统计文本文件中指定子串出现次数。 */
static int s154_count_occurrences(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int count = 0;

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            ++count;
        }
    }
    fclose(file);
    return count;
}

/*
 * 检查指定标题的所有块节点顺序是否均为 expected_nodes。
 * path：DAT 文件；header：块标题子串；expected_nodes：期望节点号；
 * expected_count：每块节点数；expected_blocks：块数量。
 * 返回值：全部匹配返回 1，否则返回 0。
 */
static int s154_check_blocks(const char *path, const char *header,
                             const ccx_int *expected_nodes,
                             int expected_count, int expected_blocks)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int blocks = 0;
    int rows = 0;
    int collecting = 0;
    int ok = 1;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, header) != NULL) {
            if (collecting && rows != expected_count) {
                ok = 0;
            }
            collecting = 1;
            rows = 0;
            ++blocks;
            continue;
        }
        if (!collecting) {
            continue;
        }
        if (line[0] == '\n' || strspn(line, " \t\r\n") == strlen(line)) {
            if (rows > 0) {
                if (rows != expected_count) {
                    ok = 0;
                }
                collecting = 0;
            }
            continue;
        }
        {
            long long node = 0;
            double a = 0.0;
            double b = 0.0;
            double c = 0.0;
            char extra = '\0';
            int parsed = sscanf(line, " %lld %lf %lf %lf %c", &node, &a,
                                &b, &c, &extra);

            if (parsed == 4 && rows < expected_count) {
                if (node != expected_nodes[rows]) {
                    ok = 0;
                }
                ++rows;
            } else if (parsed == 4) {
                ok = 0;
                ++rows;
            } else if (rows > 0) {
                if (rows != expected_count) {
                    ok = 0;
                }
                collecting = 0;
            } else {
                collecting = 0;
            }
        }
    }
    if (collecting && rows != expected_count) {
        ok = 0;
    }
    fclose(file);
    return ok && blocks == expected_blocks;
}

/*
 * 构造多步接触静力输入：三段分析步使用常值振幅 A1、SOLVER=ITERATIVE
 * SCALING、NSET/FREQUENCY 与 CONTACT PRINT,NSET。
 */
static int s154_build_friction(char *buffer, size_t size)
{
    int length = snprintf(
        buffer, size,
        "%s%s*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n%s%s%s",
        S154G_NODES, S154G_BASE, S154G_STEP1, S154G_STEP2, S154G_STEP3);
    return length >= 0 && (size_t)length < size;
}

/* 构造两步无摩擦线性振幅输入：amp_text 为振幅定义文本。 */
static int s154_build_linear_amp(char *buffer, size_t size,
                                 const char *amp_text)
{
    const char *contact =
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E7\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*BOUNDARY\nNBASE,1,3\nNTOP,1,2,0.\n";
    int length;

    /* 去掉 S154G_BASE 中带摩擦的相互作用段落，改用无摩擦定义。 */
    {
        char base[4096];
        const char *cut;
        size_t prefix;

        length = snprintf(base, sizeof(base), "%s%s", S154G_NODES,
                          S154G_BASE);
        if (length < 0 || (size_t)length >= sizeof(base)) {
            return 0;
        }
        cut = strstr(base, "*SURFACE INTERACTION");
        if (cut == NULL) {
            return 0;
        }
        prefix = (size_t)(cut - base);
        length = snprintf(
            buffer, size,
            "%.*s%s%s"
            "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n*DLOAD\n2,P2,10.\n"
            "*CONTACT PRINT,NSET=NSLAV,FREQUENCY=100\nCDISP,CSTRESS\n"
            "*END STEP\n"
            "*STEP\n*STATIC,DIRECT\n0.5,1.\n"
            "*CLOAD,AMPLITUDE=A2\nNTOP,3,-1.\n"
            "*CONTACT PRINT,NSET=NSLAV,FREQUENCY=100\nCDISP,CSTRESS\n"
            "*END STEP\n",
            (int)prefix, base, amp_text, contact);
    }
    return length >= 0 && (size_t)length < size;
}

/* 检查三步接触求解、OP=NEW 边界、摩擦变更与多步接触打印输出。 */
void test_stage154_multistep_contact_amplitude_solve(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxStaticResult third;
    CcxError error;
    char base_path[1024];
    char dat_path[1200];
    ccx_int expected_nodes[4] = {9, 10, 11, 12};
    ccx_int node9;
    int status;

    NL_REQUIRE(s154_build_friction(text, sizeof(text)),
               "构造三步接触振幅输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    ccx_static_result_init(&third);
    status = parse_nl_case("stage154_friction.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.static_three_step_nlgeom == 1 &&
                 model.dload_count == 1 &&
                 model.dloads[0].amplitude_index == 0 &&
                 spec.preload_dloads[0].amplitude_index == 0 &&
                 spec.second_dloads[0].amplitude_index == 0,
             "三步接触 DLOAD 振幅快照应保留 amplitude_index");
    status = ccx_analyze_geometric_static_three_step(
        &model, &spec, &first, &second, &third, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(first.nl_snapshot_count == 1 &&
                 second.nl_snapshot_count >= 2 &&
                 third.nl_snapshot_count >= 2 &&
                 fabs(second.nl_snapshot_times[second.nl_snapshot_count - 1] -
                      1.0) < 1e-9 &&
                 fabs(third.nl_snapshot_times[third.nl_snapshot_count - 1] -
                      1.0) < 1e-9,
             "三步增量快照与步末时间应正确");
    NL_CHECK(first.contact_status_count == 4 &&
                 second.contact_status_count == 4 &&
                 third.contact_status_count == 4,
             "三步均应保留四个从节点接触状态");
    NL_CHECK(first.contact_statuses[0].pressure > 1.0 &&
                 fabs(second.contact_statuses[0].pressure -
                      first.contact_statuses[0].pressure) < 0.05 &&
                 fabs(third.contact_statuses[0].pressure -
                      first.contact_statuses[0].pressure) < 0.05,
             "常值振幅 DLOAD 压力应在三步中持续并保持稳定");
    node9 = ccx_model_find_node(&model, 9);
    NL_REQUIRE(node9 != CCX_INDEX_NONE, "应找到节点 9");
    NL_CHECK(fabs(second.displacements[(size_t)node9 * 3 + 1] - 0.01) <
                 1.0e-4 &&
                 fabs(third.displacements[(size_t)node9 * 3 + 1] + 0.01) <
                     1.0e-4,
             "OP=NEW 边界应在第 2/3 步把 NSLAV y 位移替换为 +/-0.01");
    NL_CHECK(first.max_free_residual < 1.0e-6 &&
                 second.max_free_residual < 1.0e-6 &&
                 third.max_free_residual < 1.0e-6,
             "三步摩擦接触应满足收敛残差");
    snprintf(base_path, sizeof(base_path), "%s/stage154_three_out",
             g_nl_workdir);
    status = ccx_output_write_geometric_three_step_results(
        &model, &spec, &first, &second, &third, base_path, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_path);
    NL_CHECK(file_contains(dat_path, "S T E P       1") &&
                 file_contains(dat_path, "S T E P       2") &&
                 file_contains(dat_path, "S T E P       3") &&
                 file_contains(dat_path, "time 0.1000000E+01") &&
                 file_contains(dat_path, "time 0.2000000E+01") &&
                 file_contains(dat_path, "time 0.3000000E+01"),
             "三步 DAT 应写出步号与累计时间 1/2/3");
    NL_CHECK(s154_count_occurrences(dat_path,
                                    "relative contact displacement (slave node") == 3 &&
                 s154_count_occurrences(dat_path,
                                        "contact stress (slave node") == 3,
             "FREQUENCY=100 应每步仅输出末增量 CDISP/CSTRESS 各一块");
    NL_CHECK(s154_check_blocks(dat_path,
                               "relative contact displacement (slave node",
                               expected_nodes, 4, 3) &&
                 s154_check_blocks(dat_path,
                                   "contact stress (slave node",
                                   expected_nodes, 4, 3),
             "多步接触打印应按节点号升序输出 NSET 过滤后的 9,10,11,12");
    {
        CcxAnalysisSpec local = spec;
        char filter_path[1024];
        char filter_dat[1200];
        ccx_int filtered_nodes[2] = {9, 10};

        local.contact_print_legacy = 1;
        local.contact_print_cdis = 1;
        local.contact_print_cstr = 1;
        local.contact_print_frequency = 100.0;
        local.contact_print_totals = 0;
        snprintf(local.contact_print_nset,
                 sizeof(local.contact_print_nset), "%s", "NSLAVFILTER");
        snprintf(filter_path, sizeof(filter_path), "%s/stage154_filter",
                 g_nl_workdir);
        status = ccx_output_write_results(&model, &local, &first,
                                          filter_path, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(filter_dat, sizeof(filter_dat), "%s.dat", filter_path);
        NL_CHECK(s154_check_blocks(filter_dat,
                                   "relative contact displacement (slave node",
                                   filtered_nodes, 2, 1) &&
                     s154_check_blocks(filter_dat,
                                       "contact stress (slave node",
                                       filtered_nodes, 2, 1),
                 "*CONTACT PRINT,NSET 应只输出集合内节点 9,10");
    }
    ccx_static_result_free(&third);
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查步时间与 TIME=TOTAL TIME 线性振幅在多步中的中间缩放与末值一致。 */
void test_stage154_amplitude_time_base_and_persistence(void)
{
    const char *step_amp = "*AMPLITUDE,NAME=A2\n0.,0.,1.,1.\n";
    const char *total_amp =
        "*AMPLITUDE,NAME=A2,TIME=TOTAL TIME\n0.,0.,2.,1.\n";
    char step_text[8192];
    char total_text[8192];
    CcxModel model_step;
    CcxModel model_total;
    CcxAnalysisSpec spec_step;
    CcxAnalysisSpec spec_total;
    CcxStaticResult first_step;
    CcxStaticResult second_step;
    CcxStaticResult first_total;
    CcxStaticResult second_total;
    CcxError error;
    ccx_int node13;
    int status;
    double mid_step;
    double mid_total;
    double end_step;
    double end_total;

    NL_REQUIRE(s154_build_linear_amp(step_text, sizeof(step_text), step_amp) &&
                   s154_build_linear_amp(total_text, sizeof(total_text),
                                         total_amp),
               "构造线性振幅输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model_step);
    ccx_analysis_spec_init(&spec_step);
    ccx_static_result_init(&first_step);
    ccx_static_result_init(&second_step);
    status = parse_nl_case("stage154_step_amp.inp", step_text, &model_step,
                           &spec_step, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_geometric_static_two_step(
        &model_step, &spec_step, &first_step, &second_step, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    ccx_model_init(&model_total);
    ccx_analysis_spec_init(&spec_total);
    ccx_static_result_init(&first_total);
    ccx_static_result_init(&second_total);
    status = parse_nl_case("stage154_total_amp.inp", total_text, &model_total,
                           &spec_total, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_geometric_static_two_step(
        &model_total, &spec_total, &first_total, &second_total, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(model_step.amplitudes[0].total_time == 0 &&
                 model_total.amplitudes[0].total_time == 1 &&
                 second_step.nl_snapshot_count == 2 &&
                 second_total.nl_snapshot_count == 2,
             "步时间与总时间振幅应正确解析且第二步产生两个增量快照");
    node13 = ccx_model_find_node(&model_step, 13);
    NL_REQUIRE(node13 != CCX_INDEX_NONE, "应找到节点 13");
    mid_step = second_step.nl_snapshots[0].displacements[
        (size_t)node13 * 3 + 2];
    mid_total = second_total.nl_snapshots[0].displacements[
        (size_t)node13 * 3 + 2];
    end_step = second_step.displacements[(size_t)node13 * 3 + 2];
    end_total = second_total.displacements[(size_t)node13 * 3 + 2];
    NL_CHECK(mid_total < mid_step && mid_step < -1.0e-6,
             "TIME=TOTAL TIME 振幅在第二步中点应按总时间 1.5 得到更大比例");
    NL_CHECK(fabs(end_step - end_total) < 1.0e-5 &&
                 fabs(end_step) > 1.0e-6,
             "两种时间基准振幅在步末均到 1，末增量位移应一致");
    NL_CHECK(fabs(first_step.nl_snapshots[0].displacements[
                      (size_t)node13 * 3 + 2] -
                  first_total.nl_snapshots[0].displacements[
                      (size_t)node13 * 3 + 2]) < 1.0e-12,
             "第一步未使用振幅时步时间与总时间算例结果应一致");
    ccx_static_result_free(&second_total);
    ccx_static_result_free(&first_total);
    ccx_analysis_spec_free(&spec_total);
    ccx_model_free(&model_total);
    ccx_static_result_free(&second_step);
    ccx_static_result_free(&first_step);
    ccx_analysis_spec_free(&spec_step);
    ccx_model_free(&model_step);
}

/* 检查无数据振幅曲线与多步 DLOAD 非法振幅载荷的明确错误。 */
void test_stage154_amplitude_rejections(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    int status;
    const char *empty_amp =
        "*AMPLITUDE,NAME=A1\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n*END STEP\n"
        "*STEP\n*STATIC\n1.,1.\n*END STEP\n";
    const char *bad_load =
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n*END STEP\n"
        "*STEP\n*STATIC\n1.,1.\n*DLOAD,AMPLITUDE=A1\n2,GRAV,1.,0.,0.,-1.\n"
        "*END STEP\n";

    NL_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", S154G_NODES,
                        S154G_BASE, empty_amp) < (int)sizeof(text),
               "构造空振幅曲线输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    status = parse_nl_case("stage154_empty_amp.inp", text, &model, &spec,
                           &error);
    if (status == CCX_OK) {
        status = ccx_analyze_geometric_static_two_step(
            &model, &spec, &first, &second, &error);
    }
    NL_CHECK(status != CCX_OK && strstr(error.message, "缺少数据行") != NULL,
             "空 *AMPLITUDE 曲线应明确报错");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", S154G_NODES,
                        S154G_BASE, bad_load) < (int)sizeof(text),
               "构造多步 DLOAD 非法振幅载荷输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("stage154_bad_amp_load.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "P1 到 P6") != NULL,
             "多步 DLOAD 带振幅的 GRAV 载荷应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
