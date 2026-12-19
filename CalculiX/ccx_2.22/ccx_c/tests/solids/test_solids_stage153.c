#include "test_solids_common.h"
/* 阶段153 纯热传导间隙导热数值测试：稳态串联热阻、瞬态趋近稳态、C3D8I 等价与错误边界。 */
#define S153_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"                               \
    "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"                               \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"                          \
    "*NSET,NSET=NLEFT\n1,2,3,4\n*NSET,NSET=NRIGHT\n13,14,15,16\n"            \
    "*SURFACE,NAME=SMAST\n1,S2\n*SURFACE,NAME=SSLAV\n2,S1\n"
#define S153_MAT                                                              \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.E-5\n"            \
    "*CONDUCTIVITY\n1.\n*DENSITY\n1.\n*SPECIFIC HEAT\n1.\n"                  \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S153_PAIR                                                             \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"      \
    "*SURFACE INTERACTION,NAME=SI1\n"                                        \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E7,3.\n"
#define S153_FIX                                                              \
    "*BOUNDARY\nNLEFT,11,11,0.\nNRIGHT,11,11,100.\n"
#define S153_MECH "*BOUNDARY\nNLEFT,1,3\n"
#define S153_STEP                                                             \
    "*STEP\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n" S153_FIX "*END STEP\n"

/* 解析并求解热传导输入。 */
static int s153_solve(const char *name, const char *text, CcxModel *model,
                      CcxAnalysisSpec *spec, CcxHeatResult *result,
                      CcxError *error)
{
    int status = parse_solid_case(name, text, model, spec, error);

    if (status == CCX_OK) {
        status = ccx_analyze_heat(model, spec, result, error);
    }
    return status;
}

/* 断言错误热接触输入在解析或求解阶段失败且包含指定信息。 */
static void s153_expect_failure(const char *name, const char *text,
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
    status = s153_solve(name, text, &model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK, "错误间隙导热输入应被拒绝");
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

/* 稳态两方块串联热阻：R=1+1/(hA)+1=2.5，Q=40，界面温度 40/60 与 HFL=-40。 */
void test_stage153_steady_gap_analytic(void)
{
    static const char *const text =
        S153_MESH S153_MECH S153_MAT S153_PAIR
        "*GAP CONDUCTANCE\n2.\n"
        "*STEP\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
        S153_FIX "*NODE PRINT,NSET=NALL\nNT\n*EL PRINT,ELSET=EALL\nHFL\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s153_solve("stage153_steady.inp", text, &model, &spec, &result,
                        &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(model.constraint_count == 4,
                  "纯热模型应保留被忽略的步前机械位移约束");
    for (i = 0; i < 4; ++i) {
        SOLID_CHECK(fabs(result.temperatures[i]) < 1e-10,
                    "下块底面固定温度应为 0");
        SOLID_CHECK(fabs(result.temperatures[12 + i] - 100.0) < 1e-8,
                    "上块顶面固定温度应为 100");
        SOLID_CHECK(fabs(result.temperatures[4 + i] - 40.0) < 1e-7,
                    "接触下侧主面温度应为 40");
        SOLID_CHECK(fabs(result.temperatures[8 + i] - 60.0) < 1e-7,
                    "接触上侧从面温度应为 60");
    }
    for (i = 0; i < result.element_count; ++i) {
        int p;
        for (p = 0; p < result.element_ip_count[i]; ++p) {
            size_t base =
                (size_t)(result.element_ip_offset[i] + p) * 3;
            SOLID_CHECK(fabs(result.element_fluxes[base]) < 1e-8 &&
                            fabs(result.element_fluxes[base + 1]) < 1e-8 &&
                            fabs(result.element_fluxes[base + 2] + 40.0) <
                                1e-7,
                        "串联导热 HFL 应为 qx=qy=0、qz=-40");
        }
    }
    SOLID_CHECK(result.max_free_residual < 1e-8,
                "稳态间隙导热自由方程残差应接近零");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 瞬态间隙导热多增量：温度单调上升并在长时间后趋近稳态 40/60。 */
void test_stage153_transient_contact(void)
{
    static const char *const text =
        S153_MESH S153_MAT S153_PAIR "*GAP CONDUCTANCE\n2.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP\n*HEAT TRANSFER\n.4,8.,.4,.4\n"
        S153_FIX "*NODE PRINT,NSET=NALL\nNT\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    ccx_int inc;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s153_solve("stage153_transient.inp", text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.transient == 1 && result.increment_count == 20 &&
                    fabs(result.increment_times[19] - 8.0) < 1e-12,
                "固定增量瞬态算例应含 20 个增量并到达时间 8.0");
    for (inc = 1; inc < 20; ++inc) {
        const double *prev =
            result.increment_temperatures + (size_t)(inc - 1) * 16;
        const double *cur =
            result.increment_temperatures + (size_t)inc * 16;

        SOLID_CHECK(cur[4] >= prev[4] - 1e-12 &&
                        cur[8] >= prev[8] - 1e-12 &&
                        fabs(result.increment_times[inc] -
                             result.increment_times[inc - 1] - 0.4) < 1e-12,
                    "瞬态接触两侧温度应单调上升且时间增量固定为 0.4");
    }
    {
        const double *last =
            result.increment_temperatures + (size_t)19 * 16;
        SOLID_CHECK(fabs(last[4] - 40.0) < 1e-3 &&
                        fabs(last[8] - 60.0) < 1e-3,
                    "瞬态末增量应趋近稳态界面温度 40/60");
    }
    SOLID_CHECK(result.max_free_residual < 1e-6,
                "瞬态间隙导热自由方程残差应较小");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* C3D8I 热容/导热按 C3D8 处理：瞬态温度历史与热流应与 C3D8 完全等价。 */
void test_stage153_c3d8i_equivalence(void)
{
    static const char *const before =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*NSET,NSET=FIX\n1,4,5,8\n";
    static const char *const after =
        "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n3.\n*DENSITY\n1.\n"
        "*SPECIFIC HEAT\n6.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP\n*HEAT TRANSFER\n.1,.5,.1,.1\n"
        "*BOUNDARY\nFIX,11,11,0.\n7,11,11,100.\n"
        "*NODE PRINT,NSET=NALL\nNT\n*END STEP\n";
    char text8[2048];
    char texti[2048];
    CcxModel m8;
    CcxModel mi;
    CcxAnalysisSpec s8;
    CcxAnalysisSpec si;
    CcxHeatResult r8;
    CcxHeatResult ri;
    CcxError e8;
    CcxError ei;
    ccx_int inc;
    int i;
    int status;

    ccx_error_init(&e8);
    ccx_error_init(&ei);
    ccx_model_init(&m8);
    ccx_model_init(&mi);
    ccx_analysis_spec_init(&s8);
    ccx_analysis_spec_init(&si);
    ccx_heat_result_init(&r8);
    ccx_heat_result_init(&ri);
    SOLID_REQUIRE(snprintf(text8, sizeof(text8),
                           "%s*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
                           "1,1,2,3,4,5,6,7,8\n%s",
                           before, after) < (int)sizeof(text8),
                  "构造 C3D8 瞬态输入失败");
    SOLID_REQUIRE(snprintf(texti, sizeof(texti),
                           "%s*ELEMENT,TYPE=C3D8I,ELSET=EALL\n"
                           "1,1,2,3,4,5,6,7,8\n%s",
                           before, after) < (int)sizeof(texti),
                  "构造 C3D8I 瞬态输入失败");
    status = s153_solve("stage153_c3d8.inp", text8, &m8, &s8, &r8, &e8);
    SOLID_REQUIRE(status == CCX_OK, e8.message);
    status = s153_solve("stage153_c3d8i.inp", texti, &mi, &si, &ri, &ei);
    SOLID_REQUIRE(status == CCX_OK, ei.message);
    SOLID_CHECK(m8.node_count == 8 && mi.node_count == 11 &&
                    r8.increment_count == 5 &&
                    ri.increment_count == r8.increment_count,
                "C3D8I 解析应展开 3 个内部节点且瞬态增量数一致");
    for (inc = 0; inc < r8.increment_count; ++inc) {
        SOLID_CHECK(fabs(r8.increment_times[inc] -
                             ri.increment_times[inc]) < 1e-12,
                    "C3D8I 与 C3D8 瞬态时间应一致");
        for (i = 0; i < 8; ++i) {
            double t8 = r8.increment_temperatures[(size_t)inc * 8 + i];
            double ti = ri.increment_temperatures[(size_t)inc * 11 + i];

            SOLID_CHECK(fabs(t8 - ti) < 1e-10,
                        "C3D8I 热瞬态角节点温度应与 C3D8 等价");
        }
    }
    SOLID_CHECK(r8.element_ip_count[0] == 8 &&
                    ri.element_ip_count[0] == 8,
                "C3D8I 与 C3D8 均应使用 8 个热积分点");
    for (i = 0; i < 24; ++i) {
        SOLID_CHECK(fabs(r8.element_fluxes[i] -
                             ri.element_fluxes[i]) < 1e-10,
                    "C3D8I 积分点热流应与 C3D8 等价");
    }
    ccx_heat_result_free(&r8);
    ccx_analysis_spec_free(&s8);
    ccx_model_free(&m8);
    ccx_heat_result_free(&ri);
    ccx_analysis_spec_free(&si);
    ccx_model_free(&mi);
}

/* 间隙导热接触对缺定义、摩擦/绑定/热-机械耦合拒绝与压力表错误边界。 */
void test_stage153_contact_errors(void)
{
    static const char *const no_gap =
        S153_MESH S153_MAT S153_PAIR S153_STEP;
    static const char *const friction =
        S153_MESH S153_MAT S153_PAIR "*GAP CONDUCTANCE\n2.\n"
        "*FRICTION\n0.2\n" S153_STEP;
    static const char *const tie =
        S153_MESH S153_MAT S153_PAIR "*GAP CONDUCTANCE\n2.\n"
        "*TIE,NAME=T1\nSSLAV,SMAST\n" S153_STEP;
    static const char *const unknown =
        S153_MESH S153_MAT
        "*CONTACT PAIR,INTERACTION=SI2\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E7,3.\n"
        "*GAP CONDUCTANCE\n2.\n" S153_STEP;
    static const char *const coupled =
        S153_MESH S153_MAT
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT\n1.,1.\n*END STEP\n";
    static const char *const bad_table =
        S153_MESH S153_MAT S153_PAIR "*GAP CONDUCTANCE\n"
        "2.,100.\n1.,100.\n" S153_STEP;

    s153_expect_failure("s153_nogap.inp", no_gap, "GAP CONDUCTANCE");
    s153_expect_failure("s153_friction.inp", friction, "FRICTION");
    s153_expect_failure("s153_tie.inp", tie, "绑定");
    s153_expect_failure("s153_unknown.inp", unknown, "未定义的相互作用");
    s153_expect_failure("s153_coupled.inp", coupled, "尚未支持");
    s153_expect_failure("s153_badtable.inp", bad_table, "严格递增");
}
