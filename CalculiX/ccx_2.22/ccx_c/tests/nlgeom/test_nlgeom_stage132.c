#include "test_nlgeom_common.h"

/*
 * 阶段132：GAPUNI 间隙单元非线性静力解析、装配与错误边界测试。
 */

/* 构造二节点 GAPUNI 输入文本；gap_line 为 *GAP 数据行，step 为分析步文本。 */
static int stage132_build_input(char *buffer, size_t size,
                                const char *gap_line, const char *step)
{
    int length = snprintf(
        buffer, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=GAPUNI,ELSET=G1\n1,1,2\n"
        "*GAP,ELSET=G1\n%s\n"
        "*BOUNDARY\n1,1,3\n2,1,2\n%s",
        gap_line, step);
    return length > 0 && (size_t)length < size;
}

/* 计算 GAP 本构的力标量 N 与切线系数 c2（与实现独立的测试公式）。 */
static void stage132_gap_law(double overclosure, double k, double finf,
                             double *force, double *tangent)
{
    double eps = CCX_NL_PI * finf / k;
    double ratio = overclosure / eps;

    *force = k * overclosure * (0.5 + atan(ratio) / CCX_NL_PI);
    *tangent = k * ((0.5 + atan(ratio) / CCX_NL_PI) +
                    overclosure / (CCX_NL_PI * eps * (1.0 + ratio * ratio)));
}

/* 用给定间隙线与位移验证 GAPUNI 内力、切线公式及法向不归一化约定。 */
static void stage132_check_internal(const char *name, const char *gap_line,
                                    const double u_local[6], double clearance,
                                    const double normal[3], double k,
                                    double finf)
{
    char text[2048];
    char input_name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxNlElementCache cache;
    CcxError error;
    double f_local[6];
    double k_local[36];
    double relative;
    double overclosure;
    double force;
    double tangent;
    double expected_f[6];
    double expected_k[36];
    int i;
    int j;
    int status;

    snprintf(input_name, sizeof(input_name), "%s.inp", name);
    NL_REQUIRE(stage132_build_input(text, sizeof(text), gap_line,
                                    "*STEP,NLGEOM\n*STATIC\n*END STEP\n"),
               "构造 GAPUNI 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case(input_name, text, &model, &spec, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_gap_internal(&cache, u_local, f_local, k_local, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    relative = normal[0] * (u_local[3] - u_local[0]) +
               normal[1] * (u_local[4] - u_local[1]) +
               normal[2] * (u_local[5] - u_local[2]);
    overclosure = -clearance - relative;
    stage132_gap_law(overclosure, k, finf, &force, &tangent);
    for (i = 0; i < 3; ++i) {
        expected_f[i] = force * normal[i];
        expected_f[3 + i] = -force * normal[i];
    }
    NL_CHECK(array_max_abs_difference(f_local, expected_f, 6) <
                 1.0e-9 * fmax(1.0, array_max_abs_value(expected_f, 6)),
             name);
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            double value = tangent * normal[i] * normal[j];
            expected_k[i * 6 + j] = value;
            expected_k[i * 6 + 3 + j] = -value;
            expected_k[(3 + i) * 6 + j] = -value;
            expected_k[(3 + i) * 6 + 3 + j] = value;
        }
    }
    NL_CHECK(array_max_abs_difference(k_local, expected_k, 36) <
                 1.0e-8 * fmax(1.0, array_max_abs_value(expected_k, 36)),
             "GAPUNI 一致切线应与解析公式一致");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
}

/*
 * 检查 GAPUNI 二节点解析本构：非零间隙、非单位法向、缺省/显式参数与张拉极限。
 */
void test_stage132_gap_analytical(void)
{
    const double n1[3] = {0.0, 0.0, 1.0};
    const double n2[3] = {0.0, 0.0, 2.0};
    const double u1[6] = {0.0, 0.0, 0.0, 0.0, 0.0, -0.3};
    const double u2[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    char text[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxNlElementCache cache;
    CcxError error;
    double f_local[6];
    double k_local[36];
    double force;
    double tangent;
    int status;

    stage132_check_internal("stage132_gap_basic",
                            "0.1,0.,0.,1.,,1000.,0.05", u1, 0.1, n1,
                            1000.0, 0.05);
    stage132_check_internal("stage132_gap_unnormalized",
                            "0.,0.,0.,2.,,1000.,0.05", u1, 0.0, n2,
                            1000.0, 0.05);
    stage132_check_internal("stage132_gap_defaults",
                            "0.,0.,0.,1.", u2, 0.0, n1, 1.0e12, 1.0e-3);
    stage132_check_internal("stage132_gap_ignored_field",
                            "0.,0.,0.,1.,ignored,2000.,0.1", u1, 0.0, n1,
                            2000.0, 0.1);

    NL_REQUIRE(stage132_build_input(text, sizeof(text),
                                    "0.5,0.,0.,1.,,1000.,0.05",
                                    "*STEP,NLGEOM\n*STATIC\n*END STEP\n"),
               "构造张拉极限输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("stage132_gap_open.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_gap_internal(&cache, u2, f_local, k_local, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    stage132_gap_law(-0.5, 1000.0, 0.05, &force, &tangent);
    NL_CHECK(f_local[5] > 0.0 && fabs(f_local[5] - 0.05) < 1.0e-5 &&
                 fabs(f_local[2] + 0.05) < 1.0e-5,
             "大间隙张拉内力应趋近 F_inf 极限");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
}

/* 从 FRD 文件读取指定结果块中某节点分量（固定列宽）。 */
static int stage132_frd_value(const char *path, const char *block,
                              long long node_id, int component,
                              double *value)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            in_block = (strstr(line, block) != NULL) ? 1 : 0;
            continue;
        }
        if (strncmp(line, " -3", 3) == 0) {
            in_block = 0;
            continue;
        }
        if (in_block && strncmp(line, " -1", 3) == 0) {
            char field[16];
            long long id;

            memcpy(field, line + 3, 10);
            field[10] = '\0';
            id = atoll(field);
            if (id != node_id) {
                continue;
            }
            memcpy(field, line + 13 + 12 * component, 12);
            field[12] = '\0';
            *value = strtod(field, NULL);
            found = 1;
            break;
        }
    }
    fclose(file);
    return found;
}

/*
 * 检查单 GAPUNI 与两并行 GAPUNI 的 NLGEOM 静力求解、反力/内力平衡和输出。
 */
void test_stage132_gap_nlgeom_solve(void)
{
    char text[2048];
    char base[1024];
    char path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double force;
    double tangent;
    double overclosure;
    double displacement;
    double frd_value = 0.0;
    int status;

    NL_REQUIRE(stage132_build_input(
                   text, sizeof(text), "0.05,0.,0.,1.,,2000.,0.1",
                   "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,3,-0.2\n"
                   "*NODE FILE\nU,RF\n*NODE PRINT,NSET=NALL\nU,RF\n"
                   "*END STEP\n"),
               "构造单 GAPUNI 求解输入失败");
    status = run_nl_case("stage132_gap_solve.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.max_free_residual < 1.0e-8,
             "GAPUNI NLGEOM 求解应收敛");
    displacement = result.displacements[1 * 3 + 2];
    overclosure = -0.05 - displacement;
    stage132_gap_law(overclosure, 2000.0, 0.1, &force, &tangent);
    NL_CHECK(fabs(force - 0.2) < 1.0e-7 &&
                 fabs(displacement - (-0.05 - overclosure)) < 1.0e-12,
             "单 GAPUNI 位移应满足解析力-位移关系");
    NL_CHECK(fabs(result.internal_forces[1 * 3 + 2] + 0.2) < 1.0e-7 &&
                 fabs(result.reactions[1 * 3 + 2] + 0.2) < 1.0e-7 &&
                 fabs(result.reactions[0 * 3 + 2] - 0.2) < 1.0e-7 &&
                 fabs(result.internal_forces[0 * 3 + 2] - 0.2) < 1.0e-7,
             "GAPUNI 节点内力/反力应包含间隙贡献并满足闭合力平衡");
    snprintf(base, sizeof(base), "%s/stage132_gap_out", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_CHECK(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "displacements") &&
                 file_contains(path, "forces"),
             "*NODE PRINT U,RF 应写出位移和反力块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP") &&
                 file_contains(path, " -4  FORC") &&
                 stage132_frd_value(path, "FORC", 2, 2, &frd_value) &&
                 fabs(frd_value + 0.2) < 1.0e-7,
             "*NODE FILE U,RF 的 DISP/FORC 应写出且反力数值正确");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
             "*ELEMENT,TYPE=GAPUNI,ELSET=G1\n1,1,2\n2,1,2\n"
             "*GAP,ELSET=G1\n0.,0.,0.,1.,,1000.,0.05\n"
             "*BOUNDARY\n1,1,3\n2,1,2\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,3,-0.4\n*END STEP\n");
    status = run_nl_case("stage132_gap_parallel.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    displacement = result.displacements[1 * 3 + 2];
    overclosure = -displacement;
    stage132_gap_law(overclosure, 1000.0, 0.05, &force, &tangent);
    NL_CHECK(fabs(2.0 * force - 0.4) < 1.0e-7 &&
                 fabs(result.internal_forces[1 * 3 + 2] + 0.4) < 1.0e-7 &&
                 fabs(result.reactions[0 * 3 + 2] - 0.4) < 1.0e-7,
             "两个并行 GAPUNI 应累加内力并平衡总载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 解析合法 NLGEOM GAPUNI 输入后按 kind 修改请求，检查校验拒绝信息。 */
static void stage132_check_validation_error(const char *label, int kind)
{
    char text[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    const double raw[6] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    int status;

    NL_REQUIRE(stage132_build_input(
                   text, sizeof(text), "0.,0.,0.,1.,,1000.,0.1",
                   "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,3,-0.1\n*END STEP\n"),
               "构造 GAPUNI 校验输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("stage132_gap_validate.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    if (kind == 1) {
        spec.nlgeom = 0;
    } else if (kind == 2) {
        spec.has_static = 0;
        spec.has_frequency = 1;
    } else if (kind == 3) {
        spec.has_static = 0;
        spec.has_buckle = 1;
    } else if (kind == 4) {
        spec.has_static = 0;
        spec.has_dynamic = 1;
    } else if (kind == 5) {
        spec.has_static = 0;
        spec.has_modal_dynamic = 1;
    } else if (kind == 6) {
        spec.has_static = 0;
        spec.has_steady_state = 1;
    } else if (kind == 7) {
        spec.has_visco = 1;
    } else if (kind == 8) {
        spec.step_count = 2;
    } else if (kind == 9) {
        status = ccx_model_add_material(&model, "M", &error);
        if (status == CCX_OK) {
            status = ccx_model_set_elastic(&model, 0, 1000.0, 0.3, &error);
        }
        if (status == CCX_OK) {
            status = ccx_model_add_plastic_point(&model, 0, 10.0, 0.0,
                                                 &error);
        }
        NL_REQUIRE(status == CCX_OK, error.message);
    } else if (kind == 10) {
        model.contact_pair_count = 1;
    } else if (kind == 11) {
        model.tie_count = 1;
    } else if (kind == 12) {
        model.pretension.defined = 1;
    } else if (kind == 13) {
        status = ccx_model_add_transform(&model, "NALL", 1, raw, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
    } else if (kind == 14) {
        status = ccx_analysis_spec_add_temperature(&spec, 0, 100.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
    }
    status = ccx_analysis_validate_model(&model, &spec, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "GAPUNI") != NULL,
             label);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查分析类型、材料非线性、接触/绑定、预紧、变换、温度与多步组合拒绝。 */
void test_stage132_gap_rejections(void)
{
    const char *labels[] = {
        "线性静力 GAPUNI 应拒绝",
        "频率分析 GAPUNI 应拒绝",
        "屈曲分析 GAPUNI 应拒绝",
        "动力分析 GAPUNI 应拒绝",
        "模态动力 GAPUNI 应拒绝",
        "稳态频响 GAPUNI 应拒绝",
        "VISCO GAPUNI 应拒绝",
        "多分析步 GAPUNI 应拒绝",
        "材料非线性 GAPUNI 应拒绝",
        "接触 GAPUNI 应拒绝",
        "绑定 GAPUNI 应拒绝",
        "预紧 GAPUNI 应拒绝",
        "变换 GAPUNI 应拒绝",
        "温度 GAPUNI 应拒绝"
    };
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int kind;

    for (kind = 1; kind <= 14; ++kind) {
        stage132_check_validation_error(labels[kind - 1], kind);
    }
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    {
        char bad[2048];
        snprintf(bad, sizeof(bad),
                 "*NODE\n1,0,0,0\n2,0,0,1\n"
                 "*ELEMENT,TYPE=GAPUNI,ELSET=G1\n1,1,2\n"
                 "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
        status = parse_nl_case("stage132_gap_missing.inp", bad, &model,
                               &spec, &error);
        NL_CHECK(status != CCX_OK && strstr(error.message, "缺少 *GAP") != NULL,
                 "GAPUNI 缺少 *GAP 应明确拒绝");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    {
        char bad[2048];
        snprintf(bad, sizeof(bad),
                 "*NODE\n1,0,0,0\n2,0,0,1\n"
                 "*ELEMENT,TYPE=GAPUNI,ELSET=G1\n1,1,2\n"
                 "*GAP,ELSET=G1\n0.,0.,0.,0.\n"
                 "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
        status = parse_nl_case("stage132_gap_zero_normal.inp", bad, &model,
                               &spec, &error);
        NL_CHECK(status != CCX_OK && strstr(error.message, "法向") != NULL,
                 "GAPUNI 零法向应明确拒绝");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
