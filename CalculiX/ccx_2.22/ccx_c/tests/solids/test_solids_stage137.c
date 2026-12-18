#include "test_solids_common.h"
#include "output.h"

/*
 * 阶段137 三维实体单步/两步线性静力初始塑性应变特征应变求解测试。
 */
#define S137_S_MESH                                                           \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*NSET,NSET=NLEFT\n1,4,5,8\n*NSET,NSET=NRIGHT\n2,3,6,7\n"
#define S137_S_MAT                                                            \
    "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"                               \
    "*MATERIAL,NAME=M2\n*ELASTIC\n500.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
#define S137_S_DUP_MESH                                                       \
    S137_S_MESH "*ELEMENT,TYPE=C3D8,ELSET=EALL\n2,1,2,3,4,5,6,7,8\n"
#define S137_S_UNIFORM                                                        \
    "1,1,.01,0,0,0,0,0\n1,2,.01,0,0,0,0,0\n"                                 \
    "1,3,.01,0,0,0,0,0\n1,4,.01,0,0,0,0,0\n"                                 \
    "1,5,.01,0,0,0,0,0\n1,6,.01,0,0,0,0,0\n"                                 \
    "1,7,.01,0,0,0,0,0\n1,8,.01,0,0,0,0,0\n"

/* 统计文本文件中指定子串的出现次数。 */
static int s137_count_text(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[2048];
    int count = 0;
    size_t length = strlen(needle);

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        char *cursor = line;

        while ((cursor = strstr(cursor, needle)) != NULL) {
            ++count;
            cursor += length;
        }
    }
    fclose(file);
    return count;
}

/* 检查均匀初始塑性应变自由膨胀位移与零应力，以及零初始应变回归一致。 */
void test_stage137_free_expansion_and_zero(void)
{
    static const char *const free_text =
        S137_S_MESH S137_S_MAT
        "*BOUNDARY\nNLEFT,1,3\n"
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n" S137_S_UNIFORM
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const zero_text =
        S137_S_MESH S137_S_MAT
        "*BOUNDARY\nNLEFT,1,3\n"
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
        "1,1,0,0,0,0,0,0\n1,2,0,0,0,0,0,0\n"
        "*STEP\n*STATIC\n*EL print,ELSET=EALL\nS\n*END STEP\n";
    static const char *const plain_text =
        S137_S_MESH S137_S_MAT
        "*BOUNDARY\nNLEFT,1,3\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxModel model_plain;
    CcxAnalysisSpec spec_plain;
    CcxStaticResult result_plain;
    CcxError error;
    int status;
    int node;
    int point;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("stage137_free.inp", free_text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 8; ++node) {
        double x = model.nodes[node].xyz[0];

        SOLID_CHECK(fabs(result.displacements[node * 3] - 0.01 * x) < 1e-9 &&
                        fabs(result.displacements[node * 3 + 1]) < 1e-9 &&
                        fabs(result.displacements[node * 3 + 2]) < 1e-9,
                    "自由膨胀位移应等于初始应变场 u_x=0.01*x");
    }
    for (point = 0; point < 8; ++point) {
        int c;

        for (c = 0; c < 6; ++c) {
            SOLID_CHECK(fabs(result.element_stress[point * 6 + c]) < 1e-9,
                        "均匀初始塑性应变自由膨胀应力应近零");
        }
    }
    SOLID_CHECK(result.max_free_residual < 1e-9,
                "初始塑性应变等效载荷平衡残差应近零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("stage137_zero.inp", zero_text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    ccx_model_init(&model_plain);
    ccx_analysis_spec_init(&spec_plain);
    ccx_static_result_init(&result_plain);
    status = parse_solid_case("stage137_plain.inp", plain_text, &model_plain,
                              &spec_plain, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model_plain, &spec_plain, &result_plain,
                                &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 24; ++node) {
        SOLID_CHECK(result.displacements[node] ==
                        result_plain.displacements[node],
                    "零初始塑性应变位移应与无关键字结果完全一致");
    }
    for (node = 0; node < 48; ++node) {
        SOLID_CHECK(result.element_stress[node] ==
                        result_plain.element_stress[node],
                    "零初始塑性应变应力应与无关键字结果完全一致");
    }
    ccx_static_result_free(&result_plain);
    ccx_analysis_spec_free(&spec_plain);
    ccx_model_free(&model_plain);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查全固定边界的解析约束应力及张量剪应变 2 倍换算。 */
void test_stage137_constrained_analytic_stress(void)
{
    static const char *const text =
        S137_S_MESH S137_S_MAT
        "*BOUNDARY\nNALL,1,3\n"
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
        "1,1,.01,.02,.03,.01,.02,.03\n1,2,.01,.02,.03,.01,.02,.03\n"
        "1,3,.01,.02,.03,.01,.02,.03\n1,4,.01,.02,.03,.01,.02,.03\n"
        "1,5,.01,.02,.03,.01,.02,.03\n1,6,.01,.02,.03,.01,.02,.03\n"
        "1,7,.01,.02,.03,.01,.02,.03\n1,8,.01,.02,.03,.01,.02,.03\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double young = 1000.0;
    double nu = 0.3;
    double lambda = young * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
    double shear = young / (2.0 * (1.0 + nu));
    double c11 = lambda + 2.0 * shear;
    double expected[6];
    int point;
    int c;
    int status;

    expected[0] = -(c11 * 0.01 + lambda * (0.02 + 0.03));
    expected[1] = -(c11 * 0.02 + lambda * (0.01 + 0.03));
    expected[2] = -(c11 * 0.03 + lambda * (0.01 + 0.02));
    expected[3] = -shear * (2.0 * 0.01);
    expected[4] = -shear * (2.0 * 0.02);
    expected[5] = -shear * (2.0 * 0.03);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("stage137_constrained.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (point = 0; point < 8; ++point) {
        for (c = 0; c < 6; ++c) {
            SOLID_CHECK(fabs(result.element_stress[point * 6 + c] -
                             expected[c]) < 1e-7,
                        "全约束初始应变应力应等于 -C*eps0（剪应变按 2 倍）");
        }
        SOLID_CHECK(fabs(result.displacements[0]) < 1e-12,
                    "全固定边界位移应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查两步累加状态隔离、多积分点增量、材料切换与两步 DAT 输出。 */
void test_stage137_two_step_accumulation_and_output(void)
{
    static const char *const text =
        S137_S_MESH S137_S_MAT
        "*BOUNDARY\nNLEFT,1,3\n"
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n" S137_S_UNIFORM
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n"
        "*STEP\n*STATIC\n*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2\n"
        "*INITIAL STRAIN INCREASE\n"
        "1,1,.005,0,0,0,0,0\n1,2,.005,0,0,0,0,0\n"
        "1,3,.005,0,0,0,0,0\n1,4,.005,0,0,0,0,0\n"
        "1,5,.005,0,0,0,0,0\n1,6,.005,0,0,0,0,0\n"
        "1,7,.005,0,0,0,0,0\n1,8,.005,0,0,0,0,0\n"
        "*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const nonuniform =
        S137_S_DUP_MESH S137_S_MAT
        "*BOUNDARY\nNALL,1,3\n"
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
        "1,1,.01,0,0,0,0,0\n2,1,.02,0,0,0,0,0\n"
        "*STEP\n*STATIC\n*END STEP\n"
        "*STEP\n*STATIC\n*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2\n"
        "*INITIAL STRAIN INCREASE\n"
        "1,1,.005,0,0,0,0,0\n1,1,.002,0,0,0,0,0\n"
        "2,2,0,.02,0,0,0,0\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    char base[1024];
    char dat_path[1100];
    int status;
    int node;
    int point;
    double lambda1 = 1000.0 * 0.3 / (1.3 * 0.4);
    double shear1 = 1000.0 / 2.6;
    double c11_1 = lambda1 + 2.0 * shear1;
    double lambda2 = 500.0 * 0.3 / (1.3 * 0.4);
    double shear2 = 500.0 / 2.6;
    double c11_2 = lambda2 + 2.0 * shear2;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    status = parse_solid_case("stage137_two_step.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static_two_step(&model, &spec, &first, &second,
                                         &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 8; ++node) {
        double x = model.nodes[node].xyz[0];

        SOLID_CHECK(fabs(first.displacements[node * 3] - 0.01 * x) < 1e-9 &&
                        fabs(second.displacements[node * 3] - 0.015 * x) <
                            1e-9,
                    "第一步位移应用原初始应变，第二步累加增量");
    }
    for (point = 0; point < 8; ++point) {
        SOLID_CHECK(fabs(first.element_stress[point * 6]) < 1e-9 &&
                        fabs(second.element_stress[point * 6]) < 1e-9,
                    "两步自由膨胀应力均应近零且第一步不受增量影响");
    }
    SOLID_REQUIRE(snprintf(base, sizeof(base), "%s/stage137_out",
                           g_solid_workdir) < (int)sizeof(base) &&
                      base[0] != '\0',
                  "构造输出路径失败");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    status = ccx_output_write_two_static_results(&model, &spec, &first,
                                                  &second, base, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(s137_count_text(dat_path, "S T E P       1") == 1 &&
                    s137_count_text(dat_path, "S T E P       2") == 1 &&
                    s137_count_text(dat_path, "stresses (") == 2,
                "两步初始应变 DAT 应写出第一、第二步应力块");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    status = parse_solid_case("stage137_nonuniform.inp", nonuniform, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static_two_step(&model, &spec, &first, &second,
                                         &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(first.element_stress[0] + c11_1 * 0.01) < 1e-7 &&
                    fabs(first.element_stress[48] + c11_1 * 0.02) < 1e-7 &&
                    fabs(first.element_stress[54]) < 1e-9,
                "第一步两单元应按各自积分点初始应变产生应力");
    SOLID_CHECK(fabs(second.element_stress[0] + c11_2 * 0.017) < 1e-7 &&
                    fabs(second.element_stress[48] + c11_2 * 0.02) < 1e-7 &&
                    fabs(second.element_stress[55] + c11_2 * 0.02) < 1e-7 &&
                    fabs(second.element_stress[54] + lambda2 * 0.02) < 1e-7 &&
                    fabs(second.element_stress[60]) < 1e-9,
                "第二步多单元/多积分点增量累加与材料切换应同时生效");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查初始塑性应变与 NLGEOM、材料非线性、接触、振幅、温度载荷组合拒绝。 */
void test_stage137_unsupported_combinations(void)
{
    static const char *const nlgeom =
        S137_S_MESH S137_S_MAT
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n" S137_S_UNIFORM
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const plastic =
        S137_S_MESH
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*PLASTIC\n200.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n" S137_S_UNIFORM
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const amplitude =
        S137_S_MESH S137_S_MAT
        "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n" S137_S_UNIFORM
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const temperature =
        S137_S_MESH S137_S_MAT
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n" S137_S_UNIFORM
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,20.\n*END STEP\n";
    static const char *const contact =
        S137_S_MESH S137_S_MAT
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNLEFT\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n" S137_S_UNIFORM
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const pretension =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
        "*SURFACE,NAME=S1\n1,S2\n"
        "*PRE-TENSION SECTION,SURFACE=S1,NODE=9\n"
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n" S137_S_UNIFORM
        "*STEP\n*STATIC\n*END STEP\n";
    const char *const texts[6] = {nlgeom, plastic, amplitude, temperature,
                                  contact, pretension};
    const char *const names[6] = {
        "stage137_nlgeom.inp", "stage137_plastic.inp",
        "stage137_amplitude.inp", "stage137_temperature.inp",
        "stage137_contact.inp", "stage137_pretension.inp"};
    size_t i;

    for (i = 0; i < 6; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        int status;

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case(names[i], texts[i], &model, &spec, &error);
        if (status == CCX_OK) {
            status = ccx_analyze_static(&model, &spec, &result, &error);
        }
        SOLID_CHECK(status != CCX_OK &&
                        strstr(error.message, "初始塑性应变") != NULL,
                    "初始塑性应变与不支持分析或组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
