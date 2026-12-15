#include "test_nlgeom_common.h"

/*
 * 测试桁架非线性静力温度载荷：自由膨胀、零温差、约束热应力和温度相关材料。
 */
void test_nlgeom_nonsolid_temperature_truss(void)
{
    static const char *const free_constant =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const zero_delta =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,50.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,50.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const constrained_chain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n3,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const temp_dependent_free =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n200.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\n2,200.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const temp_dependent_constrained =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n200.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n3,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal = 1.0e-5 * 100.0;
    double expected = sqrt(1.0 + 2.0 * thermal) - 1.0;
    double expected_dep;
    double thermal_dep = 2.0e-5 * 100.0;
    int i;
    int status;

    status = run_nl_case("nl_truss_temp_free.inp", free_constant, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - expected) < 1.0e-10,
             "桁架自由热膨胀位移应等于 Green-Lagrange 精确解");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-8 &&
                 result.max_free_residual < 1.0e-8,
             "桁架自由热膨胀应力和自由方程残差应接近零");
    for (i = 0; i < 2 * 3; ++i) {
        NL_CHECK(fabs(result.reactions[i]) < 1.0e-8,
                 "桁架自由热膨胀反力应接近零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_truss_temp_zero.inp", zero_delta, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3]) < 1.0e-12 &&
                 fabs(result.element_stress[0]) < 1.0e-9 &&
                 result.max_free_residual < 1.0e-8,
             "桁架零温差应保持零位移、零应力和自由方程平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_truss_temp_constrained.inp", constrained_chain,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3]) < 1.0e-12,
             "两端约束桁架中间节点位移应为零");
    NL_CHECK(fabs(result.element_stress[0] + 1000.0 * thermal) < 1.0e-6 &&
                 fabs(result.element_stress[6] + 1000.0 * thermal) <
                     1.0e-6,
             "两端约束桁架轴向热应力应等于 -E*alpha*ΔT");
    NL_CHECK(fabs(result.reactions[0] - 1000.0 * thermal) < 1.0e-6 &&
                 fabs(result.reactions[6] + 1000.0 * thermal) < 1.0e-6 &&
                 fabs(result.reactions[3]) < 1.0e-8,
             "两端约束桁架端部反力和平衡应正确");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expected_dep = sqrt(1.0 + 2.0 * thermal_dep) - 1.0;
    status = run_nl_case("nl_truss_temp_dep_free.inp", temp_dependent_free,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - expected_dep) < 1.0e-10 &&
                 fabs(result.element_stress[0]) < 1.0e-8,
             "桁架温度相关平均温度自由热膨胀应按 secant 热应变解析");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_truss_temp_dep_constrained.inp",
                         temp_dependent_constrained, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_stress[0] + 200.0 * thermal_dep) < 1.0e-6 &&
                 fabs(result.element_stress[6] + 200.0 * thermal_dep) <
                     1.0e-6,
             "桁架温度相关约束热应力应使用 E(100) 与 secant 膨胀系数");
    NL_CHECK(fabs(result.reactions[0] - 200.0 * thermal_dep) < 1.0e-6,
             "桁架温度相关约束热反力应等于 E*A*alpha_eff*ΔT");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 B31/B32/B31R/B32R 非线性温度载荷自由膨胀、轴向热应力和 B32 权重。
 */
void test_nlgeom_nonsolid_temperature_beams(void)
{
    static const char *const types[4] = {"B31", "B32", "B31R", "B32R"};
    static const char *const weighted_b32 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n400.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.5e-5,100.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "1.,1.\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n3,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\n1,100.\n2,0.\n3,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal = 1.0e-5 * 100.0;
    double thermal_dep = 2.0e-5 * 100.0;
    int t;
    int status;

    for (t = 0; t < 4; ++t) {
        int is_b32 = (t == 1 || t == 3);
        double end_displacement;
        double mid_displacement = 0.0;
        double end_reaction;

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                0, 0),
                   "构造梁自由热膨胀输入失败");
        status = run_nl_case("nl_beam_temp_free.inp", text, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        end_displacement = result.displacements[(is_b32 ? 2 : 1) * 3];
        if (is_b32) {
            mid_displacement = result.displacements[1 * 3];
        }
        NL_CHECK(fabs(end_displacement - thermal) < 1.0e-9 &&
                     fabs(mid_displacement -
                          (is_b32 ? 0.5 * thermal : 0.0)) < 1.0e-9 &&
                     fabs(result.element_stress[0]) < 1.0e-7,
                 "梁类型自由热膨胀位移和应力应满足局部小应变解析");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                1, 0),
                   "构造梁约束热应力输入失败");
        status = run_nl_case("nl_beam_temp_constrained.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        end_reaction = result.reactions[(is_b32 ? 2 : 1) * 3];
        NL_CHECK(fabs(result.element_stress[0] + 1000.0 * thermal) <
                     1.0e-6 &&
                     fabs(result.reactions[0] - 0.005 * 1000.0 * thermal) <
                         1.0e-7 &&
                     fabs(end_reaction + 0.005 * 1000.0 * thermal) <
                         1.0e-7,
                 "梁约束轴向热应力与反力应等于 -E*alpha*ΔT 和 E*A*alpha*ΔT");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                0, 1),
                   "构造温度相关梁自由热膨胀输入失败");
        status = run_nl_case("nl_beam_temp_dep_free.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        if (is_b32) {
            mid_displacement = result.displacements[1 * 3];
        }
        NL_CHECK(fabs(result.displacements[(is_b32 ? 2 : 1) * 3] -
                      thermal_dep) < 1.0e-9 &&
                     fabs(mid_displacement -
                          (is_b32 ? 0.5 * thermal_dep : 0.0)) < 1.0e-9 &&
                     fabs(result.element_stress[0]) < 1.0e-7,
                 "温度相关梁自由热膨胀应按平均温度 secant 热应变解析");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                1, 1),
                   "构造温度相关梁约束热应力输入失败");
        status = run_nl_case("nl_beam_temp_dep_constrained.inp", text,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(fabs(result.element_stress[0] + 200.0 * thermal_dep) <
                     1.0e-6,
                 "温度相关梁约束热应力应使用 E(100) 与 secant 膨胀系数");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_nl_case("nl_beam_temp_b32_weighted.inp", weighted_b32,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_stress[0] + 0.4) < 1.0e-8,
             "B32 温度相关材料应按 (1,4,1)/6 加权平均温度解析");
    NL_CHECK(fabs(result.reactions[0] - 0.4) < 1.0e-8 &&
                 fabs(result.reactions[6] + 0.4) < 1.0e-8,
             "B32 加权平均温度热轴力反力应等于 E*A*alpha_eff*ΔT");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 S3/S4/S4R/S6/S8/S8R 非线性温度载荷自由膨胀、约束热应力和温度相关材料。
 */
void test_nlgeom_nonsolid_temperature_shells(void)
{
    static const char *const types[6] = {"S3", "S4", "S4R",
                                         "S6", "S8", "S8R"};
    static const char *const nodal_thickness_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*NODAL THICKNESS\nNALL,0.2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.2\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double coords[8][2];
    double thermal = 1.0e-5 * 100.0;
    double thermal_dep = 2.0e-5 * 100.0;
    double constrained_stress = -1000.0 * thermal / (1.0 - 0.3);
    double constrained_dep = -200.0 * thermal_dep / (1.0 - 0.3);
    int node_count;
    int t;
    int i;
    int ip;
    int status;

    for (t = 0; t < 6; ++t) {
        int point_count;

        node_count = shell_temperature_coordinates(types[t], coords);
        NL_REQUIRE(node_count > 0, "壳类型节点坐标无效");

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 0, 0),
                   "构造壳自由热膨胀输入失败");
        status = run_nl_case("nl_shell_temp_free.inp", text, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            NL_CHECK(fabs(result.displacements[i * 3] -
                          thermal * coords[i][0]) < 1.0e-10 &&
                         fabs(result.displacements[i * 3 + 1] -
                              thermal * coords[i][1]) < 1.0e-10 &&
                         fabs(result.displacements[i * 3 + 2]) < 1.0e-10,
                     "壳自由热膨胀位移应为均匀面内膨胀");
        }
        point_count = result.element_ip_count[0];
        for (ip = 0; ip < point_count; ++ip) {
            for (i = 0; i < 6; ++i) {
                NL_CHECK(fabs(result.element_stress[ip * 6 + i]) < 1.0e-8,
                         "壳自由热膨胀积分点应力应接近零");
            }
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 1, 0),
                   "构造壳约束热应力输入失败");
        status = run_nl_case("nl_shell_temp_constrained.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        point_count = result.element_ip_count[0];
        for (ip = 0; ip < point_count; ++ip) {
            NL_CHECK(fabs(result.element_stress[ip * 6] -
                          constrained_stress) < 1.0e-5 &&
                         fabs(result.element_stress[ip * 6 + 1] -
                              constrained_stress) < 1.0e-5 &&
                         fabs(result.element_stress[ip * 6 + 3]) < 1.0e-7 &&
                         fabs(result.element_stress[ip * 6 + 4]) < 1.0e-7 &&
                         fabs(result.element_stress[ip * 6 + 5]) < 1.0e-7,
                     "壳约束双轴热应力应等于 -E*alpha*ΔT/(1-ν)");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 0, 1),
                   "构造温度相关壳自由热膨胀输入失败");
        status = run_nl_case("nl_shell_temp_dep_free.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            NL_CHECK(fabs(result.displacements[i * 3] -
                          thermal_dep * coords[i][0]) < 1.0e-10 &&
                         fabs(result.displacements[i * 3 + 1] -
                              thermal_dep * coords[i][1]) < 1.0e-10,
                     "温度相关壳自由热膨胀应使用 secant 热应变");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 1, 1),
                   "构造温度相关壳约束热应力输入失败");
        status = run_nl_case("nl_shell_temp_dep_constrained.inp", text,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(fabs(result.element_stress[0] - constrained_dep) < 1.0e-5 &&
                     fabs(result.element_stress[1] - constrained_dep) <
                         1.0e-5,
                 "温度相关壳约束双轴热应力应使用平均温度 E 与 secant 膨胀系数");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_nl_case("nl_shell_temp_nodal_thickness.inp",
                         nodal_thickness_input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[2 * 3] - thermal) < 1.0e-10 &&
                 fabs(result.displacements[2 * 3 + 1] - thermal) < 1.0e-10 &&
                 fabs(result.element_stress[0]) < 1.0e-8,
             "壳节点厚度自由热膨胀应与等厚线性路径一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试非线性温度大变形自由膨胀精确解、*STATIC,DIRECT 增量历史和残差平衡。
 */
void test_nlgeom_nonsolid_temperature_direct(void)
{
    static const char *const truss_direct =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.25,1.,1e-6,1.0\n"
        "*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const beam_direct =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1e-6,1.0\n"
        "*TEMPERATURE\nNALL,10.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const shell_direct =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1e-6,1.0\n"
        "*TEMPERATURE\nNALL,10.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected = sqrt(1.0 + 2.0 * 1.0e-3 * 100.0) - 1.0;
    int i;
    int status;

    status = run_nl_case("nl_truss_temp_direct.inp", truss_direct, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.history_count == 4 &&
                 spec.static_direct == 1,
             "桁架温度 DIRECT 应恰好完成四个固定增量");
    for (i = 0; i < result.history_count; ++i) {
        NL_CHECK(result.history_increments[i] == i + 1 &&
                     fabs(result.history_times[i] -
                          0.25 * (double)(i + 1)) < 1.0e-12 &&
                     result.history_iterations[i] >= 1 &&
                     result.history_residuals[i] < 1.0e-8,
                 "桁架温度 DIRECT 增量历史应逐级加载到目标温度");
    }
    NL_CHECK(fabs(result.displacements[3] - expected) < 1.0e-9,
             "桁架大温差自由热膨胀应满足 lambda=sqrt(1+2*alpha*ΔT)");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-7 &&
                 fabs(result.reactions[0]) < 1.0e-7 &&
                 result.max_free_residual < 1.0e-8,
             "桁架大温差自由热膨胀应力和反力应接近零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_beam_temp_direct.inp", beam_direct, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.history_count == 2 &&
                 fabs(result.displacements[2 * 3] - 0.01) < 1.0e-9 &&
                 fabs(result.displacements[1 * 3] - 0.005) < 1.0e-9 &&
                 fabs(result.element_stress[0]) < 1.0e-7,
             "梁大温差自由热膨胀应按局部小应变精确解线性分布");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_shell_temp_direct.inp", shell_direct, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.history_count == 2 &&
                 fabs(result.displacements[3] - 0.01) < 1.0e-10 &&
                 fabs(result.displacements[6] - 0.01) < 1.0e-10 &&
                 fabs(result.displacements[7] - 0.01) < 1.0e-10 &&
                 fabs(result.displacements[10] - 0.01) < 1.0e-10 &&
                 fabs(result.element_stress[0]) < 1.0e-7,
             "壳大温差自由热膨胀应按局部小应变精确解均匀膨胀");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试温度载荷与机械/离心/分布/重力/压力组合下非线性与线性小载荷结果一致性。
 */
void test_nlgeom_nonsolid_temperature_consistency(void)
{
    static const char *const truss_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP%s\n*STATIC\n*CLOAD\n2,1,0.1\n*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const centrif_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP%s\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const beam_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP%s\n*STATIC\n*DLOAD\n1,P2,1.e-7\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const shell_gravity_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*DENSITY\n1.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*STEP%s\n*STATIC\n*DLOAD\nEALL,GRAV,1.e-4,0.,0.,-1.\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const shell_pressure_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*STEP%s\n*STATIC\n*DLOAD\n1,P,1.e-4\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    char linear[4096];
    char nonlinear[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_u;
    double linear_v;
    double linear_w;
    double linear_stress;
    int status;
    int written;

    written = snprintf(linear, sizeof(linear), truss_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造桁架线性温度输入失败");
    status = run_nl_case("nl_temp_cons_truss_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), truss_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造桁架非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_truss_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-7 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-8,
             "小载荷小温差桁架非线性位移和轴力应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), centrif_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造桁架离心线性温度输入失败");
    status = run_nl_case("nl_temp_cons_centrif_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), centrif_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造桁架离心非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_centrif_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与离心组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), beam_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造梁分布载荷线性温度输入失败");
    status = run_nl_case("nl_temp_cons_beam_lin.inp", linear, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_v = result.displacements[4];
    linear_w = result.displacements[5];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), beam_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造梁分布载荷非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_beam_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-8 &&
                 fabs(result.displacements[4] - linear_v) < 1.0e-8 &&
                 fabs(result.displacements[5] - linear_w) < 1.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与梁分布载荷组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), shell_gravity_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造壳重力线性温度输入失败");
    status = run_nl_case("nl_temp_cons_gravity_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_v = result.displacements[4];
    linear_w = result.displacements[5];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), shell_gravity_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造壳重力非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_gravity_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-8 &&
                 fabs(result.displacements[4] - linear_v) < 1.0e-8 &&
                 fabs(result.displacements[5] - linear_w) < 1.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与壳重力组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), shell_pressure_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造壳压力线性温度输入失败");
    status = run_nl_case("nl_temp_cons_pressure_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_v = result.displacements[4];
    linear_w = result.displacements[5];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), shell_pressure_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造壳压力非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_pressure_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 5.0e-8 &&
                 fabs(result.displacements[4] - linear_v) < 5.0e-8 &&
                 fabs(result.displacements[5] - linear_w) < 5.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与壳压力组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试温度相关弹性模量在非实体单元中的刚度变化（膨胀系数为零）。
 */
void test_nlgeom_nonsolid_temperature_stiffness(void)
{
    static const char *const temp_dependent =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n200.,0.3,100.\n"
        "*EXPANSION\n0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.02\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const constant_200 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n200.,0.3\n*EXPANSION\n0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.02\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const constant_1000 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.02\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double dependent_u;
    double dependent_stress;
    double reference_u;
    double constant_u;
    int status;

    status = run_nl_case("nl_temp_stiffness_dep.inp", temp_dependent, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    dependent_u = result.displacements[3];
    dependent_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_temp_stiffness_200.inp", constant_200, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    reference_u = result.displacements[3];
    NL_CHECK(fabs(dependent_u - reference_u) < 1.0e-10 &&
                 fabs(dependent_stress - result.element_stress[0]) <
                     1.0e-8,
             "温度相关 E 在目标温度处应等于常值 E(100)=200 的刚度");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_temp_stiffness_1000.inp", constant_1000, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    constant_u = result.displacements[3];
    NL_CHECK(dependent_u > 2.0 * constant_u,
             "温度加载后温度相关 E 应使桁架轴向位移显著增大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试非实体非线性温度载荷的错误边界和组合限制。
 */
void test_nlgeom_nonsolid_temperature_errors(void)
{
    static const char *const spring_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const hyperelastic_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n4,1,1\n5,1,1\n8,1,1\n"
        "2,2,2\n5,2,2\n6,2,2\n2,3,3\n3,3,3\n4,3,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const plane_input =
        "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,2\n4,1,1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const axisymmetric_input =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4R,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n1,2,2\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const tied_truss_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
        "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
        "*NSET,NSET=NSLAV\n9,10,11,12\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"
        "*ELEMENT,TYPE=T3D2,ELSET=TRUSS\n3,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=TRUSS,MATERIAL=M\n1.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    const char *inputs[5] = {spring_input, hyperelastic_input, plane_input,
                             axisymmetric_input, tied_truss_input};
    const char *tokens[5] = {"连接", "超弹性", "二维实体", "二维实体",
                             "接触"};
    const char *messages[5] = {
        "连接单元非线性温度载荷应明确报错",
        "超弹性材料非线性温度载荷应明确报错",
        "平面实体的非线性温度载荷应明确报错",
        "轴对称实体的非线性温度载荷应明确报错",
        "接触或绑定与非实体温度组合应明确报错"};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int i;
    int status;

    for (i = 0; i < 5; ++i) {
        status = run_nl_case("nl_temp_error.inp", inputs[i], &model, &spec,
                             &result, &error);
        NL_CHECK(status != CCX_OK && strstr(error.message, tokens[i]) != NULL,
                 messages[i]);
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

