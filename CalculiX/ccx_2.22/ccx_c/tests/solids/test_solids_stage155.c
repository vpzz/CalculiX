#include "test_solids_common.h"
/* 阶段155 瞬态耦合温度-位移数值测试：无接触热膨胀、间隙导热、接触刚度与错误边界。 */
#define S155_CUBE_NODES                                                       \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"               \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                               \
    "9,2,0,0\n10,2,1,0\n11,2,0,1\n12,2,1,1\n"
#define S155_CUBE_ELEM                                                         \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                   \
    "2,2,9,10,3,6,11,12,7\n"
#define S155_CUBE_SETS                                                         \
    "*NSET,NSET=NLEFT\n1,4,5,8\n*NSET,NSET=NRIGHT\n9,10,11,12\n"
#define S155_CUBE_MAT                                                         \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n*EXPANSION\n"   \
    "1.E-5\n*CONDUCTIVITY\n1.\n*SPECIFIC HEAT\n1.\n"                        \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S155_CUBE_INIT "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
#define S155_CUBE_BASE \
    S155_CUBE_NODES S155_CUBE_ELEM S155_CUBE_MAT S155_CUBE_SETS S155_CUBE_INIT
#define S155_CUBE_STEP                                                        \
    "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n.01,.5,0.,.05\n"      \
    "*BOUNDARY\nNLEFT,1,3\nNLEFT,11,11,0.\nNRIGHT,11,11,100.\n*END STEP\n"
#define S155_CUBE_DECK S155_CUBE_BASE S155_CUBE_STEP

#define S155_CONTACT_PRE                                                      \
    "*NODE,NSET=NALL\n"                                                       \
    "1,1.,1.,0.\n2,1.,0.,0.\n3,1.,0.,1.\n4,1.,1.,1.\n"                     \
    "5,0.,1.,0.\n6,0.,0.,0.\n7,0.,0.,1.\n8,0.,1.,1.\n"                     \
    "9,.5,.641421,1.02\n10,.641421,.5,1.02\n11,.641421,.5,1.22\n"           \
    "12,.5,.641421,1.22\n13,.358579,.5,1.02\n14,.5,.358579,1.02\n"          \
    "15,.5,.358579,1.22\n16,.358579,.5,1.22\n"                               \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                    \
    "2,9,10,11,12,13,14,15,16\n"                                             \
    "*NSET,NSET=NFIX1\n1,2,5,6\n*NSET,NSET=NFIX2\n11,12,15,16\n"            \
    "*BOUNDARY\nNFIX1,1,3\nNFIX2,3,3\n15,1,2\n12,1,1\n"                     \
    "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n*DENSITY\n1.\n"              \
    "*EXPANSION\n60.E-6\n*CONDUCTIVITY\n1.\n*SPECIFIC HEAT\n1.E-4\n"        \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                               \
    "*ELSET,ELSET=EMAST\n1\n*NSET,NSET=NSLAV\n9,10,13,14\n"                 \
    "*SURFACE,NAME=SMAST\nEMAST,S5\n"                                       \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"                                \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"     \
    "*SURFACE INTERACTION,NAME=SI1\n"                                       \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
#define S155_CONTACT_POST                                                     \
    "*GAP CONDUCTANCE\n1.\n*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n" \
    "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n.000001,.0006,0.,.00005\n" \
    "*CONTROLS,PARAMETERS=TIME INCREMENTATION\n100,100,9,100,10,4,,5\n"      \
    ".25,.5,.75,.85,,,1.5,,\n"                                             \
    "*BOUNDARY\nNFIX1,11,11,0.\nNFIX2,11,11,2000.\n"                        \
    "*CONTACT PRINT\nCDIS\n*END STEP\n"
#define S155_CONTACT8 S155_CONTACT_PRE "1.e-20,3.\n" S155_CONTACT_POST
#define S155_CONTACT9 S155_CONTACT_PRE "1.e7,3.\n" S155_CONTACT_POST

/* 解析并求解一个耦合温度-位移输入。 */
static int s155_solve(const char *name, const char *text, CcxModel *model,
                      CcxAnalysisSpec *spec, CcxCoupledResult *result,
                      CcxError *error)
{
    int status = parse_solid_case(name, text, model, spec, error);

    if (status == CCX_OK) {
        status = ccx_analyze_coupled(model, spec, result, error);
    }
    return status;
}

/* 断言错误耦合输入在解析或求解阶段失败且错误信息包含指定关键字。 */
static void s155_expect_failure(const char *name, const char *text,
                                const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxCoupledResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_coupled_result_init(&result);
    status = s155_solve(name, text, &model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK, "错误耦合输入应被拒绝");
    if (status != CCX_OK && strstr(error.message, needle) == NULL) {
        fprintf(stderr, "  %s 错误信息不符：%s\n", name, error.message);
    }
    if (status != CCX_OK) {
        SOLID_CHECK(strstr(error.message, needle) != NULL,
                    "错误信息应指出预期问题");
    }
    ccx_coupled_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 无接触单单元热传导 + 自由热膨胀：检查增量历史、温度与位移响应。 */
void test_stage155_coupled_no_contact(void)
{
    static const char *const text = S155_CUBE_DECK;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxCoupledResult result;
    CcxError error;
    double max_u = 0.0;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_coupled_result_init(&result);
    status = s155_solve("stage155_cube.inp", text, &model, &spec, &result,
                        &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(result.increment_count >= 2 &&
                      result.increment_times != NULL &&
                      result.increment_temperatures != NULL &&
                      result.increment_displacements != NULL,
                  "耦合结果应保存多增量历史");
    SOLID_CHECK(fabs(result.increment_times[result.increment_count - 1] -
                     0.5) < 1e-10,
                "最终时间应等于分析步总时间 0.5");
    SOLID_CHECK(result.increment_count > 1 &&
                    result.increment_times[0] > 0.0 &&
                    result.increment_times[result.increment_count - 1] >
                        result.increment_times[0],
                "自适应增量时间应单调增长到总时间");
    SOLID_CHECK(fabs(result.temperatures[0]) < 1e-10 &&
                    fabs(result.temperatures[8] - 100.0) < 1e-8,
                "固定温度节点应保持 0 与 100");
    SOLID_CHECK(result.temperatures[1] > 1.0e-3 &&
                    result.temperatures[1] < 100.0,
                "自由节点应通过导热升温且不超过边界温度");
    for (i = 0; i < 3; i++) {
        SOLID_CHECK(isfinite(result.displacements[i]) &&
                        isfinite(result.velocities[i]),
                    "位移与速度必须为有限数");
    }
    for (i = 0; i < model.node_count * 3; i++) {
        if (fabs(result.displacements[i]) > max_u) {
            max_u = fabs(result.displacements[i]);
        }
    }
    SOLID_CHECK(max_u > 1e-8, "热载荷应产生非零位移");
    SOLID_CHECK(result.max_free_residual >= 0.0 &&
                    result.max_free_residual < 1.0,
                "最终增量平衡残差应有限且合理");
    SOLID_CHECK(result.contact_record_count == 0,
                "无接触模型不应产生接触状态记录");
    ccx_coupled_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 间隙导热模型：接触历史、下块升温与高/低刚度接触穿透差异。 */
void test_stage155_coupled_contact(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxCoupledResult result8;
    CcxCoupledResult result9;
    CcxError error;
    double min_gap8 = 0.0;
    double min_gap9 = 0.0;
    double lower_temp = 0.0;
    ccx_int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_coupled_result_init(&result8);
    status = s155_solve("stage155_contact8.inp", S155_CONTACT8, &model,
                        &spec, &result8, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(result8.increment_count > 10 &&
                      result8.increment_times != NULL &&
                      result8.contact_history != NULL &&
                      result8.contact_statuses != NULL,
                  "接触耦合模型应保存增量与接触历史");
    SOLID_CHECK(fabs(result8.increment_times[result8.increment_count - 1] -
                     0.0006) < 1e-10,
                "接触模型最终时间应为 0.0006");
    for (i = 0; i < result8.contact_offsets[result8.increment_count]; i++) {
        const CcxContactStatus *state = &result8.contact_history[i];
        if (state->gap < min_gap8) {
            min_gap8 = state->gap;
        }
    }
    SOLID_CHECK(min_gap8 < -1.0e-4, "低刚度接触应出现明显穿透");
    for (i = 0; i < model.node_count; i++) {
        if (model.nodes[i].id == 4 || model.nodes[i].id == 8) {
            if (result8.temperatures[i] > lower_temp) {
                lower_temp = result8.temperatures[i];
            }
        }
    }
    SOLID_CHECK(lower_temp > 1.0e-3,
                "间隙导热应使下块节点温度升高");
    ccx_coupled_result_free(&result8);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_coupled_result_init(&result9);
    status = s155_solve("stage155_contact9.inp", S155_CONTACT9, &model,
                        &spec, &result9, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(result9.contact_history != NULL &&
                      result9.contact_offsets != NULL,
                  "高刚度接触应保存接触历史");
    for (i = 0; i < result9.contact_offsets[result9.increment_count]; i++) {
        const CcxContactStatus *state = &result9.contact_history[i];
        if (state->gap < min_gap9) {
            min_gap9 = state->gap;
        }
    }
    SOLID_CHECK(min_gap9 < 0.0 &&
                    fabs(min_gap9) < fabs(min_gap8),
                "高刚度接触穿透应小于低刚度接触穿透");
    SOLID_CHECK(result9.contact_record_count > 0 &&
                    result9.contact_offsets[result9.increment_count] > 0,
                "最终增量应包含激活接触记录");
    ccx_coupled_result_free(&result9);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 错误组合：STEADY STATE 求解拒绝、C3D8I、缺初始温度与二维单元。 */
void test_stage155_coupled_errors(void)
{
    static const char *const steady =
        S155_CUBE_BASE
        "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n"
        ".01,.1\n*BOUNDARY\nNLEFT,1,3\nNLEFT,11,11,0.\n"
        "NRIGHT,11,11,100.\n*END STEP\n";
    static const char *const c3d8i =
        S155_CUBE_NODES "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        S155_CUBE_MAT S155_CUBE_SETS S155_CUBE_INIT S155_CUBE_STEP;
    static const char *const no_init =
        S155_CUBE_NODES S155_CUBE_ELEM S155_CUBE_MAT S155_CUBE_SETS
        S155_CUBE_STEP;
    static const char *const plane =
        "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n" S155_CUBE_MAT
        S155_CUBE_INIT
        "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n.01,.1\n"
        "*BOUNDARY\nNALL,11,11,0.\n*END STEP\n";

    s155_expect_failure("stage155_steady.inp", steady, "尚未支持");
    s155_expect_failure("stage155_c3d8i.inp", c3d8i, "不支持 C3D8I");
    s155_expect_failure("stage155_noinit.inp", no_init, "尚未支持");
    s155_expect_failure("stage155_plane.inp", plane, "二维");
}
