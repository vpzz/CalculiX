#include "test_solids_common.h"
/* 阶段144 强制对流 *FILM（F#FC 环境节点）稳态/瞬态数值测试。 */
#define S144_CUBE \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n" \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n" \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n" \
    "*NSET,NSET=FIX\n1,4,5,8\n"
#define S144_CUBE9 \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n" \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,3.,3.,3.\n" \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n" \
    "*NSET,NSET=FIX\n1,4,5,8\n"
#define S144_MAT \
    "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n3.\n*DENSITY\n2.\n" \
    "*SPECIFIC HEAT\n3.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S144_LOADS "*DFLUX\n1,S2,-10.\n*CFLUX\n2,0,5.\n"
#define S144_FILM6 \
    "*FILM\n1,F1,10.,4.\n1,F2,10.,4.\n1,F3,10.,4.\n" \
    "1,F4,10.,4.\n1,F5,10.,4.\n1,F6,10.,4.\n"
#define S144_FILM6FC \
    "*FILM\n1,F1FC,9,4.\n1,F2FC,9,4.\n1,F3FC,9,4.\n" \
    "1,F4FC,9,4.\n1,F5FC,9,4.\n1,F6FC,9,4.\n"
/* 解析并求解热传导输入。 */
static int s144_solve(const char *name, const char *text, CcxModel *model,
                      CcxAnalysisSpec *spec, CcxHeatResult *result,
                      CcxError *error)
{
    int status = parse_solid_case(name, text, model, spec, error);

    if (status == CCX_OK) {
        status = ccx_analyze_heat(model, spec, result, error);
    }
    return status;
}
/* 断言错误输入在解析或求解阶段失败且信息包含指定子串。 */
static void s144_expect_failure(const char *name, const char *text,
                                const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    int status;
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s144_solve(name, text, &model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK, "错误强制对流热输入应被拒绝");
    if (status != CCX_OK) {
        if (strstr(error.message, needle) == NULL) {
            fprintf(stderr, "  %s 错误信息不符：%s\n", name, error.message);
        }
        SOLID_CHECK(strstr(error.message, needle) != NULL,
                    "错误信息应指出预期问题");
    }
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 稳态强制对流环境节点固定温度应与普通 *FILM 常数环境温度一致。 */
void test_stage144_steady_forced_film(void)
{
    static const char *const ordinary =
        S144_CUBE S144_MAT "*STEP\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
        "*BOUNDARY\nFIX,11,11,5.\n*FILM\n1,F1,-12.,10.\n"
        S144_LOADS "*END STEP\n";
    static const char *const forced =
        S144_CUBE9 S144_MAT
        "*STEP,THERMAL NETWORK\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
        "*BOUNDARY\nFIX,11,11,5.\n9,11,11,-12.\n*FILM\n1,F1FC,9,10.\n"
        S144_LOADS "*END STEP\n";
    CcxModel m0;
    CcxAnalysisSpec s0;
    CcxHeatResult r0;
    CcxModel m1;
    CcxAnalysisSpec s1;
    CcxHeatResult r1;
    CcxError e0;
    CcxError e1;
    int status;
    int i;
    ccx_error_init(&e0);
    ccx_error_init(&e1);
    ccx_model_init(&m0);
    ccx_model_init(&m1);
    ccx_analysis_spec_init(&s0);
    ccx_analysis_spec_init(&s1);
    ccx_heat_result_init(&r0);
    ccx_heat_result_init(&r1);
    status = s144_solve("s144_steady_ord.inp", ordinary, &m0, &s0, &r0, &e0);
    SOLID_REQUIRE(status == CCX_OK, e0.message);
    status = s144_solve("s144_steady_fc.inp", forced, &m1, &s1, &r1, &e1);
    SOLID_REQUIRE(status == CCX_OK, e1.message);
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(r0.temperatures[i] - r1.temperatures[i]) < 1e-9,
                    "稳态强制对流应与常数环境温度普通 FILM 结果一致");
    }
    SOLID_CHECK(fabs(r1.temperatures[8] + 12.0) < 1e-12,
                "无单元连接的环境节点应保持固定温度 -12");
    SOLID_CHECK(r1.free_dof_count == 4 && r0.free_dof_count == 4,
                "固定环境节点应从自由系统消元");
    ccx_heat_result_free(&r0);
    ccx_heat_result_free(&r1);
    ccx_analysis_spec_free(&s0);
    ccx_analysis_spec_free(&s1);
    ccx_model_free(&m0);
    ccx_model_free(&m1);
}
/* 瞬态强制对流常数/阶跃环境温度与普通 *FILM 逐步等价的多增量验证。 */
void test_stage144_transient_forced_step(void)
{
    static const char *const ordinary =
        S144_CUBE S144_MAT "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*STEP\n*HEAT TRANSFER\n.5,2.,.5,.5\n"
        "*BOUNDARY\nFIX,11,11,5.\n" S144_FILM6 "*END STEP\n";
    static const char *const forced =
        S144_CUBE9 S144_MAT "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*STEP\n*HEAT TRANSFER\n.5,2.,.5,.5\n"
        "*BOUNDARY\nFIX,11,11,5.\n9,11,11,10.\n" S144_FILM6FC "*END STEP\n";
    CcxModel m0;
    CcxAnalysisSpec s0;
    CcxHeatResult r0;
    CcxModel m1;
    CcxAnalysisSpec s1;
    CcxHeatResult r1;
    CcxError e0;
    CcxError e1;
    int status;
    int inc;
    int i;
    ccx_error_init(&e0);
    ccx_error_init(&e1);
    ccx_model_init(&m0);
    ccx_model_init(&m1);
    ccx_analysis_spec_init(&s0);
    ccx_analysis_spec_init(&s1);
    ccx_heat_result_init(&r0);
    ccx_heat_result_init(&r1);
    status = s144_solve("s144_tr_ord.inp", ordinary, &m0, &s0, &r0, &e0);
    SOLID_REQUIRE(status == CCX_OK, e0.message);
    status = s144_solve("s144_tr_fc.inp", forced, &m1, &s1, &r1, &e1);
    SOLID_REQUIRE(status == CCX_OK, e1.message);
    SOLID_CHECK(r0.increment_count == 4 && r1.increment_count == 4,
                "固定步长瞬态强制对流算例应有 4 个增量");
    for (inc = 0; inc < 4; ++inc) {
        for (i = 0; i < 8; ++i) {
            SOLID_CHECK(fabs(r0.increment_temperatures[inc * 8 + i] -
                             r1.increment_temperatures[inc * 9 + i]) < 1e-9,
                        "瞬态强制对流应逐步等于常数环境温度普通 FILM");
        }
        SOLID_CHECK(fabs(r1.increment_temperatures[inc * 9 + 8] - 10.0) <
                        1e-12,
                    "阶跃边界环境节点应保持固定温度 10");
    }
    ccx_heat_result_free(&r0);
    ccx_heat_result_free(&r1);
    ccx_analysis_spec_free(&s0);
    ccx_analysis_spec_free(&s1);
    ccx_model_free(&m0);
    ccx_model_free(&m1);
}
/* 瞬态 RAMP 环境节点随初始温度线性过渡并与普通 FILM RAMP 语义等价。 */
void test_stage144_transient_forced_ramp(void)
{
    static const char *const ordinary =
        S144_CUBE S144_MAT "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,AMPLITUDE=RAMP\n*HEAT TRANSFER\n.5,2.,.5,.5\n"
        "*BOUNDARY\nFIX,11,11,5.\n*FILM\n1,F1,-12.,4.\n*END STEP\n";
    static const char *const forced =
        S144_CUBE9 S144_MAT "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,INC=100,AMPLITUDE=RAMP,THERMAL NETWORK\n"
        "*HEAT TRANSFER\n.5,2.,.5,.5\n"
        "*BOUNDARY\nFIX,11,11,5.\n9,11,11,-12.\n"
        "*FILM\n1,F1FC,9,4.\n*END STEP\n";
    CcxModel m0;
    CcxAnalysisSpec s0;
    CcxHeatResult r0;
    CcxModel m1;
    CcxAnalysisSpec s1;
    CcxHeatResult r1;
    CcxError e0;
    CcxError e1;
    int status;
    int inc;
    int i;
    ccx_error_init(&e0);
    ccx_error_init(&e1);
    ccx_model_init(&m0);
    ccx_model_init(&m1);
    ccx_analysis_spec_init(&s0);
    ccx_analysis_spec_init(&s1);
    ccx_heat_result_init(&r0);
    ccx_heat_result_init(&r1);
    status = s144_solve("s144_ramp_ord.inp", ordinary, &m0, &s0, &r0, &e0);
    SOLID_REQUIRE(status == CCX_OK, e0.message);
    status = s144_solve("s144_ramp_fc.inp", forced, &m1, &s1, &r1, &e1);
    SOLID_REQUIRE(status == CCX_OK, e1.message);
    SOLID_CHECK(s1.thermal_network == 1 && r1.increment_count == 4,
                "THERMAL NETWORK 瞬态 RAMP 应正常求解并给出 4 个增量");
    for (inc = 0; inc < 4; ++inc) {
        double time = r1.increment_times[inc];
        double ambient = -12.0 * time / 2.0;

        SOLID_CHECK(fabs(r1.increment_temperatures[inc * 9 + 8] - ambient) <
                        1e-9,
                    "环境节点温度应按 RAMP 从初温 0 线性过渡到 -12");
        for (i = 0; i < 8; ++i) {
            SOLID_CHECK(fabs(r0.increment_temperatures[inc * 8 + i] -
                             r1.increment_temperatures[inc * 9 + i]) < 1e-9,
                        "RAMP 强制对流应逐步等于普通 FILM RAMP 结果");
        }
    }
    ccx_heat_result_free(&r0);
    ccx_heat_result_free(&r1);
    ccx_analysis_spec_free(&s0);
    ccx_analysis_spec_free(&s1);
    ccx_model_free(&m0);
    ccx_model_free(&m1);
}
/* 缺少环境节点边界、二维目标与非法选项的错误边界。 */
void test_stage144_errors(void)
{
    static const char *const steady_free =
        S144_CUBE9 S144_MAT
        "*STEP,THERMAL NETWORK\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
        "*BOUNDARY\nFIX,11,11,5.\n*FILM\n1,F1FC,9,10.\n*END STEP\n";
    static const char *const transient_free =
        S144_CUBE9 S144_MAT "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*STEP\n*HEAT TRANSFER\n.5,1.,.5,.5\n"
        "*BOUNDARY\nFIX,11,11,5.\n*FILM\n1,F1FC,9,4.\n*END STEP\n";
    static const char *const cax =
        "*NODE,NSET=NALL\n1,1.,0.\n2,2.,0.\n3,2.,1.\n4,1.,1.\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n3.\n*DENSITY\n2.\n"
        "*SPECIFIC HEAT\n3.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.01\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP\n*HEAT TRANSFER\n.5,1.,.5,.5\n"
        "*BOUNDARY\n1,11,11,0.\n2,11,11,0.\n"
        "*FILM\n1,F1FC,1,4.\n*END STEP\n";
    s144_expect_failure("s144_free_steady.inp", steady_free,
                        "环境节点必须通过");
    s144_expect_failure("s144_free_trans.inp", transient_free,
                        "环境节点必须通过");
    s144_expect_failure("s144_cax_fc.inp", cax, "仅支持三维实体单元");
}
