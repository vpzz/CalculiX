#include "test_solids_common.h"
#include "output.h"

/* 阶段156 稳态耦合温度-位移数值测试：顺序稳态导热、热弹性解析、两步混合与错误。 */
#define S156_CUBE_NODES                                                       \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
#define S156_CUBE_ELEM                                                        \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
#define S156_CUBE_MAT                                                         \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"               \
    "*EXPANSION\n1.E-5\n*CONDUCTIVITY\n1.\n*SPECIFIC HEAT\n1.\n"            \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S156_FREE_BC                                                          \
    "*BOUNDARY\n1,1,3\n2,2,3\n4,3,3\n"
#define S156_INIT(TEMP)                                                       \
    "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL," TEMP "\n"
#define S156_PRINT                                                            \
    "*NODE PRINT,NSET=NALL\nU,NT\n*EL PRINT,ELSET=EALL\nS\n"

/* 解析并求解稳态耦合输入。 */
static int s156_solve(const char *name, const char *text, CcxModel *model,
                      CcxAnalysisSpec *spec, CcxCoupledSteadyResult *result,
                      CcxError *error)
{
    int status = parse_solid_case(name, text, model, spec, error);

    if (status == CCX_OK) {
        status = ccx_analyze_coupled_steady(model, spec, result, error);
    }
    return status;
}

/* 断言错误输入在解析或求解阶段失败且信息包含指定关键字。 */
static void s156_expect_failure(const char *name, const char *text,
                                const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxCoupledSteadyResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_coupled_steady_result_init(&result);
    status = s156_solve(name, text, &model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK, "错误稳态耦合输入应被拒绝");
    if (status != CCX_OK && strstr(error.message, needle) == NULL) {
        fprintf(stderr, "  %s 错误信息不符：%s\n", name, error.message);
    }
    if (status != CCX_OK) {
        SOLID_CHECK(strstr(error.message, needle) != NULL,
                    "错误信息应指出预期问题");
    }
    ccx_coupled_steady_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查文本文件中是否包含指定子串。 */
static int s156_file_contains(const char *path, const char *needle)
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
 * 单步稳态自由热膨胀：温度边界统一 100，无约束热膨胀位移 αΔT*x 且应力为零；
 * 检查两增量温度 50/100、时间 0.5/1.0、位移与 DAT 输出。
 */
void test_stage156_steady_free_expansion(void)
{
    static const char *const text =
        S156_CUBE_NODES S156_CUBE_ELEM S156_CUBE_MAT S156_FREE_BC
        S156_INIT("0.")
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n"
        ".5,1.\n*BOUNDARY\nNALL,11,11,100.\n" S156_PRINT "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxCoupledSteadyResult result;
    CcxError error;
    double max_stress = 0.0;
    char base[1024];
    char path[1100];
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_coupled_steady_result_init(&result);
    status = s156_solve("stage156_free.inp", text, &model, &spec, &result,
                        &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(result.increment_count == 2 &&
                      result.increment_times != NULL &&
                      result.increment_temperatures != NULL &&
                      result.increment_results != NULL,
                  "稳态耦合应输出两个增量");
    SOLID_CHECK(fabs(result.increment_times[0] - 0.5) < 1e-12 &&
                    fabs(result.increment_times[1] - 1.0) < 1e-12,
                "稳态增量时间应为 0.5 与 1.0");
    SOLID_CHECK(fabs(result.increment_temperatures[0] - 50.0) < 1e-10 &&
                    fabs(result.increment_temperatures[7] - 50.0) < 1e-10 &&
                    fabs(result.increment_temperatures[8] - 100.0) < 1e-10 &&
                    fabs(result.increment_temperatures[15] - 100.0) < 1e-10,
                "两增量温度应为 50 与 100");
    SOLID_CHECK(fabs(result.increment_results[0].displacements[18] -
                     5.0e-4) < 1e-12,
                "第一增量节点 7 位移应为自由热膨胀一半");
    for (i = 0; i < 8 * 6; ++i) {
        double value = fabs(result.increment_results[1].element_stress[i]);
        if (value > max_stress) {
            max_stress = value;
        }
    }
    SOLID_CHECK(fabs(result.increment_results[1].displacements[18] -
                     1.0e-3) < 1e-12 &&
                    fabs(result.increment_results[1].displacements[20] -
                         1.0e-3) < 1e-12 &&
                    max_stress < 1e-6,
                "最终自由热膨胀位移应为 αΔT 且应力为零");
    snprintf(base, sizeof(base), "%s/stage156_free", g_solid_workdir);
    snprintf(path, sizeof(path), "%s.dat", base);
    status = ccx_output_write_coupled_steady_results(&model, &spec, &result,
                                                     base, &error);
    SOLID_CHECK(status == CCX_OK && s156_file_contains(path, "S T E P       1") &&
                    s156_file_contains(path, "INCREMENT     2") &&
                    s156_file_contains(path, "temperatures for set") &&
                    s156_file_contains(path, "stresses ("),
                "稳态耦合 DAT 应包含两部增量与温度/应力块");
    ccx_coupled_steady_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 单步稳态受限热应力：全部节点 x 位移固定、横向自由，ΔT=100 时解析
 * σxx=-EαΔT=-1、σyy=σzz=0，横向自由膨胀位移为 (1+ν)αΔT=1.3e-3。
 */
void test_stage156_steady_constrained_stress(void)
{
    static const char *const text =
        S156_CUBE_NODES S156_CUBE_ELEM S156_CUBE_MAT
        S156_INIT("0.")
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n"
        ".5,1.\n*BOUNDARY\nNALL,1,1\n1,2,3\n5,2,2\n"
        "NALL,11,11,100.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxCoupledSteadyResult result;
    CcxError error;
    const double *stress;
    double max_shear = 0.0;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_coupled_steady_result_init(&result);
    status = s156_solve("stage156_stress.inp", text, &model, &spec, &result,
                        &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(result.increment_count >= 1 &&
                      result.increment_results[result.increment_count - 1]
                              .element_stress != NULL,
                  "受限热应力应得到静力结果");
    stress = result.increment_results[result.increment_count - 1]
                 .element_stress;
    SOLID_CHECK(fabs(stress[0] + 1.0) < 1e-10 &&
                    fabs(stress[1]) < 1e-10 && fabs(stress[2]) < 1e-10,
                "单轴受限稳态热应力 σxx 应为 -EαΔT=-1");
    for (i = 3; i < 8 * 6; ++i) {
        if (i % 6 >= 3) {
            double value = fabs(stress[i]);
            if (value > max_shear) {
                max_shear = value;
            }
        }
    }
    SOLID_CHECK(max_shear < 1e-10, "受限热应力剪应力分量应为零");
    SOLID_CHECK(fabs(result.increment_results[result.increment_count - 1]
                         .displacements[14] -
                     1.3e-3) < 1e-12,
                "横向自由膨胀位移应为 (1+ν)αΔT=1.3e-3");
    ccx_coupled_steady_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 静态+耦合稳态两步混合：第一静力步由初始 100 降至 0 收缩，第二稳态步
 * 温度边界 100 从 0 ramp 到 100；两增量温度 50/100、位移 -5e-4/0，并检查
 * STEP/INCREMENT 输出继承。
 */
void test_stage156_mixed_two_step(void)
{
    static const char *const text =
        S156_CUBE_NODES S156_CUBE_ELEM S156_CUBE_MAT S156_FREE_BC
        S156_INIT("100.")
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,0.\n" S156_PRINT "*END STEP\n"
        "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n"
        ".5,1.\n*BOUNDARY\n1,11,11,100.\n" S156_PRINT "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxCoupledSteadyResult result;
    CcxError error;
    double max_stress = 0.0;
    char base[1024];
    char path[1100];
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_coupled_steady_result_init(&result);
    status = s156_solve("stage156_mixed.inp", text, &model, &spec, &result,
                        &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.has_first_step == 1 &&
                    fabs(result.first_step.displacements[20] + 1.0e-3) <
                        1e-12,
                "第一静力步收缩位移应为 -αΔT=-1e-3");
    SOLID_REQUIRE(result.increment_count == 2 &&
                      result.increment_results != NULL,
                  "混合序列第二稳态步应有两个增量");
    SOLID_CHECK(fabs(result.increment_times[0] - 0.5) < 1e-12 &&
                    fabs(result.increment_times[1] - 1.0) < 1e-12,
                "第二分析步增量时间应为 0.5 与 1.0");
    SOLID_CHECK(fabs(result.increment_temperatures[0] - 50.0) < 1e-10 &&
                    fabs(result.increment_temperatures[7] - 50.0) < 1e-10 &&
                    fabs(result.increment_temperatures[8] - 100.0) < 1e-10 &&
                    fabs(result.increment_temperatures[15] - 100.0) < 1e-10,
                "第二分析步温度应从第一步 0 连续过渡到 50 与 100");
    SOLID_CHECK(fabs(result.increment_results[0].displacements[20] +
                     5.0e-4) < 1e-8 &&
                    fabs(result.increment_results[1].displacements[20]) <
                        1e-8,
                "第二分析步位移应继承第一步并随温度恢复到零");
    for (i = 0; i < 8 * 6; ++i) {
        double value = fabs(result.increment_results[1].element_stress[i]);
        if (value > max_stress) {
            max_stress = value;
        }
    }
    SOLID_CHECK(max_stress < 1e-5, "温度恢复初始值后应力应接近零");
    snprintf(base, sizeof(base), "%s/stage156_mixed", g_solid_workdir);
    snprintf(path, sizeof(path), "%s.dat", base);
    status = ccx_output_write_coupled_steady_results(&model, &spec, &result,
                                                     base, &error);
    SOLID_CHECK(status == CCX_OK && s156_file_contains(path, "S T E P       1") &&
                    s156_file_contains(path, "S T E P       2") &&
                    s156_file_contains(path, "INCREMENT     2") &&
                    s156_file_contains(path, "1.5000000E+00") &&
                    s156_file_contains(path, "2.0000000E+00"),
                "混合序列 DAT 应写出 STEP1/STEP2 与累计时间 1.5/2.0");
    ccx_coupled_steady_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查稳态耦合缺初始温度、二维单元、C3D8I、不支持振幅与接触组合错误。 */
void test_stage156_steady_errors(void)
{
    static const char *const no_init =
        S156_CUBE_NODES S156_CUBE_ELEM S156_CUBE_MAT S156_FREE_BC
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n.5,1.\n"
        "*BOUNDARY\nNALL,11,11,100.\n*END STEP\n";
    static const char *const plane =
        "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*EXPANSION\n1.E-5\n*CONDUCTIVITY\n1.\n*SPECIFIC HEAT\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n" S156_INIT("0.")
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n.5,1.\n"
        "*BOUNDARY\nNALL,11,11,100.\n*END STEP\n";
    static const char *const c3d8i =
        S156_CUBE_NODES
        "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        S156_CUBE_MAT S156_FREE_BC S156_INIT("0.")
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n.5,1.\n"
        "*BOUNDARY\nNALL,11,11,100.\n*END STEP\n";
    static const char *const amplitude =
        S156_CUBE_NODES S156_CUBE_ELEM S156_CUBE_MAT S156_INIT("0.")
        "*STEP,AMPLITUDE=RAMP\n*COUPLED TEMPERATURE-DISPLACEMENT,"
        "STEADY STATE\n.5,1.\n*BOUNDARY\nNALL,11,11,100.\n*END STEP\n";
    static const char *const contact =
        S156_CUBE_NODES S156_CUBE_ELEM S156_CUBE_MAT S156_FREE_BC
        S156_INIT("0.")
        "*NSET,NSET=NSLAV\n1\n*SURFACE,NAME=SMAST\n1,S1\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E7,3.\n"
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n.5,1.\n"
        "*BOUNDARY\nNALL,11,11,100.\n*END STEP\n";

    s156_expect_failure("stage156_noinit.inp", no_init, "初始温度");
    s156_expect_failure("stage156_plane.inp", plane, "二维");
    s156_expect_failure("stage156_c3d8i.inp", c3d8i, "不支持 C3D8I");
    s156_expect_failure("stage156_amplitude.inp", amplitude, "AMPLITUDE");
    s156_expect_failure("stage156_contact.inp", contact, "暂不支持接触");
}
