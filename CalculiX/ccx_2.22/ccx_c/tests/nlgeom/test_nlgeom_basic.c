#include "test_nlgeom_common.h"

/*
 * 测试 *STEP,NLGEOM 和 *STATIC 数据行的解析与错误检查。
 */
void test_nlgeom_parser(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5,
                                "0.2,1.,1e-6,0.5", "", 0),
               "构造解析测试桁架输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser.inp", text, &model, &spec, &error);
    NL_CHECK(status == CCX_OK, "*STEP,NLGEOM 应能正常解析");
    NL_CHECK(spec.nlgeom == 1, "解析后应标记几何非线性");
    NL_CHECK(fabs(spec.static_initial_increment - 0.2) < 1.0e-12,
             "*STATIC 初始增量应被保存");
    NL_CHECK(fabs(spec.static_time_period - 1.0) < 1.0e-12,
             "*STATIC 分析步总时间应为 1");
    NL_CHECK(fabs(spec.static_min_increment - 1.0e-6) < 1.0e-18,
             "*STATIC 最小增量应被保存");
    NL_CHECK(fabs(spec.static_max_increment - 0.5) < 1.0e-12,
             "*STATIC 最大增量应被保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5, "",
                                "", 0),
               "构造默认增量输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser_default.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status == CCX_OK, "省略 *STATIC 数据行应使用默认增量");
    NL_CHECK(fabs(spec.static_initial_increment - 1.0) < 1.0e-12 &&
                 fabs(spec.static_max_increment - 1.0) < 1.0e-12,
             "默认初始和最大增量应为 1");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5, "2.0",
                                "", 0),
               "构造非法初始增量输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser_bad_increment.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "增量") != NULL,
             "初始增量超过最大增量应报错");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=E\n1,1,2\n"
             "*NSET,NSET=NALL\n1,2\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,1,3\n2,2,3\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.5\n"
             "*NODE PRINT,NSET=NALL\nU\n*END STEP\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser_two_steps.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK &&
                 strstr(error.message, "三维线弹性实体单元") != NULL,
             "几何非线性后继续第二分析步应报错");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
}

/*
 * 测试桁架大变形精确解、小载荷线性一致性及结果文件输出。
 */
void test_truss_nlgeom(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double root = 1.324717957244746;
    double linear_u;
    double nonlinear_u;
    char base[1024];
    char path[1200];
    int status;

    NL_REQUIRE(build_truss_case(
                   text, sizeof(text), 1, 0.5, "0.2,1.,1e-6,0.2",
                   "*NODE FILE\nU\n", 0),
               "构造桁架大变形输入失败");
    status = run_nl_case("nl_truss_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "桁架大变形算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - (root - 1.0)) < 1.0e-7,
             "桁架大变形端部位移应等于精确解");
    NL_CHECK(fabs(result.element_axial_force[0] - 0.5) < 1.0e-7,
             "桁架大变形轴力应等于外载荷");
    NL_CHECK(result.is_nonlinear == 1 && result.final_load_factor == 1.0,
             "应返回几何非线性和满载荷状态");
    NL_CHECK(result.increment_count >= 5 && result.iteration_count > 0,
             "最大增量 0.2 时应完成多个载荷增量");
    NL_CHECK(result.max_free_residual < 1.0e-6,
             "桁架大变形最终残差应很小");
    snprintf(base, sizeof(base), "%s/nl_truss_out", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_CHECK(status == CCX_OK, "几何非线性桁架结果文件应能写出");
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "displacements"), "DAT 应包含位移表");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, "DISP"), "FRD 应包含位移结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 0, 1.0e-6, "",
                                "", 0),
               "构造桁架线性小载荷输入失败");
    status = run_nl_case("nl_truss_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "桁架线性小载荷应求解成功");
    linear_u = result.displacements[3];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 1.0e-6, "",
                                "", 0),
               "构造桁架非线性小载荷输入失败");
    status = run_nl_case("nl_truss_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "桁架非线性小载荷应求解成功");
    nonlinear_u = result.displacements[3];
    NL_CHECK(fabs(nonlinear_u - linear_u) <=
                 1.0e-5 * fmax(1.0e-12, fabs(linear_u)),
             "桁架小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 B31 梁小载荷线性一致性和大转动平衡。
 */
void test_beam_nlgeom(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_tip;
    double nonlinear_tip;
    int status;

    NL_REQUIRE(build_beam_case(text, sizeof(text), 0, 1.0e-4),
               "构造梁线性小载荷输入失败");
    status = run_nl_case("nl_beam_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "梁线性小载荷应求解成功");
    linear_tip = result.displacements[8 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_beam_case(text, sizeof(text), 1, 1.0e-4),
               "构造梁非线性小载荷输入失败");
    status = run_nl_case("nl_beam_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "梁非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[8 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "梁小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_beam_case(text, sizeof(text), 1, 50.0),
               "构造梁大变形输入失败");
    status = run_nl_case("nl_beam_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "梁大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "梁大变形应完成满载荷求解");
    NL_CHECK(result.displacements[8 * 3 + 0] < -1.0 &&
                 result.displacements[8 * 3 + 1] > 1.0,
             "梁大变形端部应产生明显水平收缩和竖向位移");
    NL_CHECK(fabs(result.reactions[0 * 3 + 1] + 50.0) < 1.0e-3,
             "梁根部竖向反力应平衡端部载荷");
    NL_CHECK(fabs(result.reaction_moments[0 * 3 + 2] +
                  50.0 * (2.0 + result.displacements[8 * 3 + 0])) < 1.0e-3,
             "梁根部弯矩应满足大变形整体力矩平衡");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "梁大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_b32_case(text, sizeof(text), 0, 1.0e-4),
               "构造 B32 线性小载荷输入失败");
    status = run_nl_case("nl_b32_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "B32 线性小载荷应求解成功");
    linear_tip = result.displacements[8 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_b32_case(text, sizeof(text), 1, 1.0e-4),
               "构造 B32 非线性小载荷输入失败");
    status = run_nl_case("nl_b32_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "B32 非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[8 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "B32 小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 C3D8 实体小载荷线性一致性和大变形收敛平衡。
 */
void test_solid_nlgeom(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_tip;
    double nonlinear_tip;
    double reaction_sum;
    int node;
    int status;

    NL_REQUIRE(build_solid_case(text, sizeof(text), 0, 1.0e-4, "C3D8"),
               "构造实体线性小载荷输入失败");
    status = run_nl_case("nl_solid_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "实体线性小载荷应求解成功");
    linear_tip = result.displacements[19 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 1.0e-4, "C3D8"),
               "构造实体非线性小载荷输入失败");
    status = run_nl_case("nl_solid_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "实体非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[19 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "实体小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 20.0, "C3D8"),
               "构造实体大变形输入失败");
    status = run_nl_case("nl_solid_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "实体大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "实体大变形应完成满载荷求解");
    NL_CHECK(result.displacements[19 * 3 + 1] < -1.0,
             "实体大变形端部竖向位移应明显大于线性范围");
    reaction_sum = 0.0;
    for (node = 0; node < 20; ++node) {
        if (node == 0 || node == 1 || node == 2 || node == 3) {
            reaction_sum += result.reactions[node * 3 + 1];
        }
    }
    NL_CHECK(fabs(reaction_sum - 20.0) < 1.0e-3,
             "实体固定端竖向反力总和应平衡 20 的外载荷");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "实体大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 0, 1.0e-4, "C3D8R"),
               "构造 C3D8R 线性小载荷输入失败");
    status = run_nl_case("nl_solid_r_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "C3D8R 线性小载荷应求解成功");
    linear_tip = result.displacements[19 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 1.0e-4, "C3D8R"),
               "构造 C3D8R 非线性小载荷输入失败");
    status = run_nl_case("nl_solid_r_nonlinear_small.inp", text, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "C3D8R 非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[19 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "C3D8R 小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 20.0, "C3D8R"),
               "构造 C3D8R 大变形输入失败");
    status = run_nl_case("nl_solid_r_large.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "C3D8R 大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "C3D8R 大变形应完成满载荷求解");
    NL_CHECK(result.displacements[19 * 3 + 1] < -1.0,
             "C3D8R 大变形端部竖向位移应明显大于线性范围");
    reaction_sum = 0.0;
    for (node = 0; node < 20; ++node) {
        if (node == 0 || node == 1 || node == 2 || node == 3) {
            reaction_sum += result.reactions[node * 3 + 1];
        }
    }
    NL_CHECK(fabs(reaction_sum - 20.0) < 1.0e-3,
             "C3D8R 固定端竖向反力总和应平衡 20 的外载荷");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "C3D8R 大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 S4 壳小载荷线性一致性和大变形收敛平衡。
 */
void test_shell_nlgeom(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_tip;
    double nonlinear_tip;
    double reaction_sum;
    int node;
    int status;

    NL_REQUIRE(build_shell_case(text, sizeof(text), 0, 1.0e-6),
               "构造壳线性小载荷输入失败");
    status = run_nl_case("nl_shell_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "壳线性小载荷应求解成功");
    linear_tip = result.displacements[14 * 3 + 2];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_shell_case(text, sizeof(text), 1, 1.0e-6),
               "构造壳非线性小载荷输入失败");
    status = run_nl_case("nl_shell_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "壳非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[14 * 3 + 2];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "壳小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_shell_case(text, sizeof(text), 1, 0.1),
               "构造壳大变形输入失败");
    status = run_nl_case("nl_shell_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "壳大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "壳大变形应完成满载荷求解");
    NL_CHECK(result.displacements[14 * 3 + 2] > 2.0,
             "壳大变形端部法向位移应明显增大");
    reaction_sum = 0.0;
    for (node = 0; node < 3; ++node) {
        reaction_sum += result.reactions[node * 3 + 2];
    }
    NL_CHECK(fabs(reaction_sum + 0.1) < 1.0e-4,
             "壳固定边竖向反力总和应平衡 0.1 的外载荷");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "壳大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非零壳截面偏移与几何非线性、材料非线性增量静力路径的组合拒绝。
 */
void test_shell_offset_nonlinear_rejection(void)
{
    static const char *const nlgeom_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,3,0.01\n4,3,0.01\n"
        "*END STEP\n";
    static const char *const plastic_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n3,1,0.001\n4,1,0.001\n"
        "*END STEP\n";
    static const char *const nodal_offset_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25,"
        "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\nNALL,0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,3,0.01\n4,3,0.01\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_offset_nlgeom.inp", nlgeom_input, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "几何非线性与壳偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_offset_plastic.inp", plastic_input, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "材料非线性与壳偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_offset_nodal_nlgeom.inp", nodal_offset_input,
                         &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "几何非线性与壳偏移加节点厚度组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非零梁截面偏移与几何非线性和材料非线性增量静力路径的组合拒绝。
 */
void test_beam_offset_nonlinear_rejection(void)
{
    static const char *const nlgeom_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,OFFSET1=0.2\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,2,1.\n*END STEP\n";
    static const char *const plastic_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,OFFSET2=-0.3\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,2,0.5\n*END STEP\n";
    static const char *const pipe_nlgeom_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=PIPE,OFFSET1=0.2\n"
        "0.05,0.01\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,2,1.\n*END STEP\n";
    static const char *const box_plastic_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=BOX,OFFSET2=-0.1\n"
        "0.1,0.08,0.01,0.012,0.009,0.011\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,2,0.5\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_beam_offset_nlgeom.inp", nlgeom_input, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "几何非线性与梁偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_beam_offset_plastic.inp", plastic_input, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "材料非线性与梁偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_pipe_offset_nlgeom.inp", pipe_nlgeom_input,
                         &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "几何非线性与 PIPE 梁偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_box_offset_plastic.inp", box_plastic_input,
                         &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "材料非线性与 BOX 梁偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 SPRINGA 有限长度大变形和 SPRING1 在 NLGEOM 下的固定方向刚度。
 */
void test_spring_nlgeom(void)
{
    const char *springa =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*NSET,NSET=NALL\n1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,10.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    const char *spring1 =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*NSET,NSET=NALL\n1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL\n1\n10.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_springa_large.inp", springa, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "SPRINGA 大变形算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - 1.0) < 1.0e-8,
             "SPRINGA 在 F/k=1 时应产生单位伸长");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring1.inp", spring1, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "SPRING1 几何非线性算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - 0.1) < 1.0e-10,
             "SPRING1 固定方向位移应为 F/k=0.1");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试几何非线性模式下应明确拒绝的模型与载荷组合。
 */
void test_nlgeom_errors(void)
{
    const char *axisymmetric_quad =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4R,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    const char *axisymmetric_quad8 =
        "*NODE\n"
        "1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "5,1.5,0,0\n6,2,0.5,0\n7,1.5,1,0\n8,1,0.5,0\n"
        "*ELEMENT,TYPE=CAX8R,ELSET=E\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_error_cax4r.inp", axisymmetric_quad, &model,
                         &spec, &result, &error);
    NL_CHECK(status == CCX_OK && result.is_nonlinear == 1 &&
                 result.max_free_residual < 1.0e-5,
             "减缩积分 CAX4R 几何非线性应正常求解并收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_error_cax8r.inp", axisymmetric_quad8, &model,
                         &spec, &result, &error);
    NL_CHECK(status == CCX_OK && result.is_nonlinear == 1 &&
                 result.max_free_residual < 1.0e-5,
             "减缩积分 CAX8R 几何非线性应正常求解并收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5, "",
                                "", 1),
               "构造缺少膨胀系数的非线性温度输入失败");
    status = run_nl_case("nl_error_temperature.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK &&
                 strstr(error.message, "EXPANSION") != NULL,
             "非实体非线性温度载荷缺少 *EXPANSION 时应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试几何非线性静力中的非零指定位移和 *BOUNDARY,AMPLITUDE。
 */
void test_nlgeom_prescribed(void)
{
    const char *input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n3,1,1,0.1\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*END STEP\n";
    const char *amplitudes =
        "*AMPLITUDE,NAME=BA\n0.,0.,1.,0.5\n";
    char with_amplitude[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int written;

    status = run_nl_case("nl_presc.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - 0.05) < 1.0e-10 &&
                 fabs(result.displacements[6] - 0.1) < 1.0e-10,
             "非零指定位移应满足对称链式桁架位移解");
    NL_CHECK(fabs(result.reactions[0] + 53.8125) < 1.0e-6 &&
                 fabs(result.reactions[6] - 53.8125) < 1.0e-6,
             "非零指定位移应产生正确的端部反力");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "非零指定位移下自由方程应平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(with_amplitude, sizeof(with_amplitude), "%s%s",
                       amplitudes, input);
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(with_amplitude),
               "构造振幅边界输入失败");
    {
        char *boundary = strstr(with_amplitude, "*BOUNDARY");
        if (boundary != NULL) {
            memmove(boundary + strlen("*BOUNDARY") + strlen(",AMPLITUDE=BA"),
                    boundary + strlen("*BOUNDARY"),
                    strlen(boundary + strlen("*BOUNDARY")) + 1);
            memcpy(boundary, "*BOUNDARY,AMPLITUDE=BA",
                   strlen("*BOUNDARY,AMPLITUDE=BA"));
        }
    }
    status = run_nl_case("nl_presc_amp.inp", with_amplitude, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - 0.025) < 1.0e-10 &&
                 fabs(result.displacements[6] - 0.05) < 1.0e-10,
             "边界振幅应缩放非零指定位移");
    NL_CHECK(fabs(result.reactions[6] - 25.9453125) < 1.0e-6,
             "边界振幅缩放后反力应与末态位移一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
