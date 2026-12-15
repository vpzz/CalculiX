#include "test_nlgeom_common.h"

/*
 * 测试几何非线性静力温度载荷的自由热膨胀精确解和增量历史输出。
 */
void test_nlgeom_temperature_and_direct(void)
{
    char text[4096];
    char base[1024];
    char path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double alpha_temperature = 1.0e-5 * 100.0;
    double expected = sqrt(1.0 + 2.0 * alpha_temperature) - 1.0;
    int status;
    int i;

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 0, ""),
               "构造非线性热膨胀输入失败");
    status = run_nl_case("nl_thermal_free.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - expected) < 1.0e-10 &&
                 fabs(result.displacements[6] - expected) < 1.0e-10 &&
                 fabs(result.displacements[7] - expected) < 1.0e-10 &&
                 fabs(result.displacements[14] - expected) < 1.0e-10,
             "均匀热膨胀位移应等于 Green-Lagrange 热应变精确解");
    for (i = 0; i < 8; ++i) {
        NL_CHECK(fabs(result.reactions[i * 3]) < 1.0e-6 &&
                     fabs(result.reactions[i * 3 + 1]) < 1.0e-6 &&
                     fabs(result.reactions[i * 3 + 2]) < 1.0e-6,
                 "自由热膨胀反力应接近零");
    }
    for (i = 0; i < 8 * 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i]) < 1.0e-5,
                 "自由热膨胀应力应接近零");
    }
    NL_CHECK(result.history_count >= 1,
             "非线性静力应记录收敛增量历史");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 1,
                                  "0.25,1.,1e-6,1.0"),
               "构造 DIRECT 热膨胀输入失败");
    status = run_nl_case("nl_thermal_direct.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.static_direct == 1, "应解析 *STATIC,DIRECT 选项");
    NL_CHECK(result.history_count == 4, "固定增量应恰好完成四个增量");
    for (i = 0; i < result.history_count; ++i) {
        NL_CHECK(result.history_increments[i] == i + 1 &&
                     fabs(result.history_times[i] -
                          0.25 * (double)(i + 1)) < 1.0e-12 &&
                     result.history_iterations[i] >= 1 &&
                     result.history_residuals[i] < 1.0e-8,
                 "固定增量历史序号、时间和残差应正确");
    }
    snprintf(base, sizeof(base), "%s/nl_thermal_direct_out", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, "固定增量结果文件应能写出");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "2.500000E-01") &&
                 file_contains(path, "5.000000E-01") &&
                 file_contains(path, "7.500000E-01"),
             "STA 应逐增量记录时间");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "ITER") &&
                 file_contains(path, "RESID"),
             "CVG 应包含收敛摘要表头");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 1,
                                  "0.25,1.,1e-6,1.0"),
               "构造带 INC 限制的 DIRECT 输入失败");
    {
        const char *old_step = "*STEP,NLGEOM\n";
        char *step = strstr(text, old_step);
        const char *new_step = "*STEP,NLGEOM,INC=2\n";
        NL_REQUIRE(step != NULL, "应能找到 NLGEOM 步行");
        memmove(step + strlen(new_step), step + strlen(old_step),
                strlen(step + strlen(old_step)) + 1);
        memcpy(step, new_step, strlen(new_step));
    }
    status = run_nl_case("nl_direct_inc_limit.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "INC") != NULL,
             "非线性静力应遵守 *STEP,INC 增量上限");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 1,
                                  "0.25,1.,1e-6,1.0"),
               "构造带充足 INC 上限的 DIRECT 输入失败");
    {
        const char *old_step = "*STEP,NLGEOM\n";
        char *step = strstr(text, old_step);
        const char *new_step = "*STEP,NLGEOM,INC=4\n";
        NL_REQUIRE(step != NULL, "应能找到 NLGEOM 步行");
        memmove(step + strlen(new_step), step + strlen(old_step),
                strlen(step + strlen(old_step)) + 1);
        memcpy(step, new_step, strlen(new_step));
    }
    status = run_nl_case("nl_direct_inc_ok.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status == CCX_OK && result.history_count == 4,
             "增量上限等于实际增量数时应成功完成");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非线性静力温度相关热膨胀、初始温度处的弹性模量和减缩单元沙漏温度。
 */
void test_nlgeom_temperature_dependent(void)
{
    static const char *const free_thermal_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*BOUNDARY\n1,1,3\n4,1,1\n5,1,1\n8,1,1\n"
        "2,2,2\n5,2,2\n6,2,2\n2,3,3\n3,3,3\n4,3,3\n"
        "*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const variable_material =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n";
    static const char *const constant_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n500.,0.3\n";
    char text[4096];
    CcxModel model_variable;
    CcxModel model_constant;
    CcxAnalysisSpec spec_variable;
    CcxAnalysisSpec spec_constant;
    CcxStaticResult result_variable;
    CcxStaticResult result_constant;
    CcxError error;
    double thermal_strain = 2.0e-5 * 100.0;
    double expected = sqrt(1.0 + 2.0 * thermal_strain) - 1.0;
    double max_difference;
    int i;
    int status;

    status = run_nl_case("nl_temp_free_thermal.inp", free_thermal_input,
                         &model_variable, &spec_variable,
                         &result_variable, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result_variable.displacements[3] - expected) < 1.0e-10 &&
                 fabs(result_variable.displacements[6] - expected) < 1.0e-10 &&
                 fabs(result_variable.displacements[7] - expected) < 1.0e-10 &&
                 fabs(result_variable.displacements[14] - expected) <
                     1.0e-10,
             "非线性温度相关自由热膨胀位移错误");
    for (i = 0; i < 48; ++i) {
        NL_CHECK(fabs(result_variable.element_stress[i]) < 1.0e-5,
                 "非线性温度相关自由热膨胀应力应接近零");
    }
    ccx_static_result_free(&result_variable);
    ccx_analysis_spec_free(&spec_variable);
    ccx_model_free(&model_variable);

    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), variable_material,
                                     "C3D8"),
               "构造温度相关非线性拉伸输入失败");
    status = run_nl_case("nl_temp_variable_tension.inp", text,
                         &model_variable, &spec_variable,
                         &result_variable, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), constant_material,
                                     "C3D8"),
               "构造常值非线性拉伸输入失败");
    status = run_nl_case("nl_temp_constant_tension.inp", text,
                         &model_constant, &spec_constant,
                         &result_constant, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    max_difference = 0.0;
    for (i = 0; i < 8 * 3; ++i) {
        double difference = fabs(result_variable.displacements[i] -
                                 result_constant.displacements[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    NL_CHECK(max_difference < 1.0e-10,
             "非线性初始温度处弹性模量应取 E(100)=500");
    max_difference = 0.0;
    for (i = 0; i < 8 * 6; ++i) {
        double difference = fabs(result_variable.element_stress[i] -
                                 result_constant.element_stress[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    NL_CHECK(max_difference < 1.0e-8,
             "非线性初始温度处积分点应力应与常值 E(100) 一致");
    ccx_static_result_free(&result_variable);
    ccx_analysis_spec_free(&spec_variable);
    ccx_model_free(&model_variable);
    ccx_static_result_free(&result_constant);
    ccx_analysis_spec_free(&spec_constant);
    ccx_model_free(&model_constant);

    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), variable_material,
                                     "C3D8R"),
               "构造温度相关减缩非线性拉伸输入失败");
    status = run_nl_case("nl_temp_variable_tension_r.inp", text,
                         &model_variable, &spec_variable,
                         &result_variable, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), constant_material,
                                     "C3D8R"),
               "构造常值减缩非线性拉伸输入失败");
    status = run_nl_case("nl_temp_constant_tension_r.inp", text,
                         &model_constant, &spec_constant,
                         &result_constant, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    max_difference = 0.0;
    for (i = 0; i < 8 * 3; ++i) {
        double difference = fabs(result_variable.displacements[i] -
                                 result_constant.displacements[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    NL_CHECK(max_difference < 1.0e-10,
             "C3D8R 初始温度处刚度与沙漏项应取 E(100)=500");
    ccx_static_result_free(&result_variable);
    ccx_analysis_spec_free(&spec_variable);
    ccx_model_free(&model_variable);
    ccx_static_result_free(&result_constant);
    ccx_analysis_spec_free(&spec_constant);
    ccx_model_free(&model_constant);
}

/*
 * 测试几何非线性静力中的齐次多点约束消元。
 */
void test_nlgeom_mpc(void)
{
    const char *input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*EQUATION\n2\n3,1,1.,2,1,-1.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stretch;
    int status;

    status = run_nl_case("nl_mpc.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.free_dof_count == 1,
             "多点约束消元后应只剩一个自由方程");
    NL_CHECK(fabs(result.displacements[3] - result.displacements[6]) <
                 1.0e-12,
             "多点约束应保持依赖自由度位移相等");
    stretch = 1.0 + result.displacements[3];
    NL_CHECK(fabs(500.0 * (stretch * stretch * stretch - stretch) - 1.0) <
                 1.0e-8,
             "非线性桁架与多点约束组合应满足精确平衡方程");
    NL_CHECK(fabs(result.reactions[0] + 1.0) < 1.0e-8 &&
                 result.max_free_residual < 1.0e-8,
             "非线性多点约束反力应平衡外载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非线性静力中的离心死载荷：小载荷与线性静力一致、振幅缩放和收敛残差。
 */
void test_nlgeom_centrifugal(void)
{
    static const char *const linear_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const nonlinear_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DLOAD\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const amplitude_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*AMPLITUDE,NAME=A1\n0.,0.\n1.,0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DLOAD,AMPLITUDE=A1\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const half_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DLOAD\n"
        "EALL,CENTRIF,0.00005,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_displacement;
    int status;

    status = run_nl_case("centrif_linear_truss.inp", linear_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_displacement = result.displacements[3];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("centrif_nonlinear_truss.inp", nonlinear_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_displacement) <=
                 1.0e-4 * fabs(linear_displacement),
             "小载荷非线性离心桁架位移应与线性静力一致");
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count >= 2,
             "非线性离心静力应执行增量求解");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "非线性离心静力自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("centrif_amplitude_truss.inp", amplitude_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] -
                  0.5 * linear_displacement) < 1.0e-10,
             "振幅末值 0.5 的非线性离心载荷应按比例缩放");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("centrif_half_truss.inp", half_input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - 0.5 * linear_displacement) <
                 1.0e-10,
             "半幅值非线性离心载荷结果应等于振幅缩放结果");
    NL_CHECK(fabs(linear_displacement -
                  2.0 * 1.0e-4 * 8.0 / (3.0 * 1000.0)) < 1.0e-12,
             "旋转桁架端部小载荷位移解析值错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查几何非线性静力中的 *DSLOAD 表面压力：小载荷一致性、死载荷缩放和振幅。
 */
void test_nlgeom_dsload_pressure(void)
{
    static const char *const linear_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DSLOAD\nTOP,P,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const nonlinear_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DSLOAD\nTOP,P,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const amplitude_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*AMPLITUDE,NAME=A1\n0.,0.\n1.,0.5\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DSLOAD,AMPLITUDE=A1\n"
        "TOP,P,0.01\n*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_displacement;
    double reaction_sum;
    int i;
    int status;

    status = run_nl_case("dsload_linear_cube.inp", linear_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_displacement = result.displacements[4 * 3 + 2];
    NL_CHECK(fabs(linear_displacement + 0.00001) < 1.0e-12,
             "线性静力 DSLOAD 压力顶面位移应为 -0.00001");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("dsload_nonlinear_cube.inp", nonlinear_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[4 * 3 + 2] -
                  linear_displacement) <=
                 1.0e-4 * fabs(linear_displacement),
             "小载荷 DSLOAD 压力非线性位移应与线性一致");
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count >= 2 &&
                 result.max_free_residual < 1.0e-8,
             "DSLOAD 压力非线性静力应正常增量收敛");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    NL_CHECK(fabs(reaction_sum - 0.01) < 1.0e-9,
             "非线性 DSLOAD 压力总反力应平衡表面载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("dsload_amplitude_cube.inp", amplitude_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[4 * 3 + 2] -
                  0.5 * linear_displacement) <=
                 1.0e-4 * fabs(0.5 * linear_displacement),
             "DSLOAD 压力振幅末值 0.5 应按比例缩放");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非线性静力步中初始温度和 *TEMPERATURE 覆盖的节点温度 DAT 输出。
 */
void test_nlgeom_temperature_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=TOP\n5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1e-4\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\nX0,1,1\n1,2,3\n4,3,3\n5,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n"
        "*TEMPERATURE\nTOP,100.\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=TOP\nNT\n"
        "*NODE FILE\nNT\n*END STEP\n";
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_temp_nt.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1,
             "温度节点输出算例应来自非线性静力分析");
    snprintf(base, sizeof(base), "%s/nl_temp_nt", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "temperatures for set TOP and time"),
             "非线性 DAT 应包含节点温度块标题");
    NL_CHECK(file_contains(path, "         5  1.000000E+02") &&
                 file_contains(path, "         6  1.000000E+02") &&
                 file_contains(path, "         7  1.000000E+02") &&
                 file_contains(path, "         8  1.000000E+02"),
             "非线性节点温度应输出集合覆盖后的 100");
    NL_CHECK(!file_contains(path, "         1  2.000000E+01"),
             "NSET 过滤外的节点 1 不应写入温度块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -5  NDTEMP      1    1    0    0"),
             "非线性 FRD 应包含官方命名 NDTEMP 温度块头");
    NL_CHECK(file_contains(path, " -1         5 1.00000E+02") &&
                 file_contains(path, " -1         8 1.00000E+02"),
             "非线性 NDTEMP 应输出目标温度 100");
    NL_CHECK(file_contains(path, " -1         1 2.00000E+01"),
             "非线性 NDTEMP 未覆盖节点应输出初始温度 20");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查几何非线性静力步中节点转角 DAT/FRD 输出。
 */
void test_nlgeom_rotation_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n"
        "*CLOAD\n2,1,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,ROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_beam_rot.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 &&
                 fabs(result.rotations[1 * 3 + 1]) > 1.0e-6,
             "非线性梁结果应保存非零节点转角");
    snprintf(base, sizeof(base), "%s/nl_beam_rot", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "rotations (rotx,roty,rotz) for set NALL"),
             "非线性 DAT 应包含节点转角块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  ROT         4    1"),
             "非线性 FRD 应包含节点转角块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

