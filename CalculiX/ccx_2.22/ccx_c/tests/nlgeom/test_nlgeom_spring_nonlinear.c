#include "test_nlgeom_common.h"

/*
 * 测试非线性弹簧曲线直接求值产生的 SPRINGA 内力和切线。
 * 覆盖几何非线性轴向力与横向几何切线、曲线断点/端点外推和压缩侧，
 * 并用中心差分核对切线。
 */
void test_spring_nonlinear_internal(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxNlElementCache cache;
    CcxError error;
    double u_local[12];
    double f_local[12];
    double k_local[144];
    double f_plus[12];
    double f_minus[12];
    double expected_force;
    double expected_tangent;
    double eps = 1.0e-6;
    int dof_count = 12;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_spring_nl_internal.inp", input, &model,
                           &spec, &error);
    NL_REQUIRE(status == CCX_OK, "非线性弹簧内部测试输入应解析成功");
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, "应建立非线性弹簧单元缓存");
    memset(u_local, 0, sizeof(u_local));
    u_local[6] = 0.5;
    status = nl_connection_internal(&cache, u_local, f_local, k_local,
                                    &error);
    NL_REQUIRE(status == CCX_OK, "SPRINGA 非线性弹簧内力计算应成功");
    NL_CHECK(fabs(f_local[0] + 5.0) < 1.0e-12 &&
                 fabs(f_local[6] - 5.0) < 1.0e-12,
             "SPRINGA 第一段轴力应等值反向");
    NL_CHECK(fabs(k_local[0 * dof_count + 0] - 10.0) < 1.0e-12 &&
                 fabs(k_local[1 * dof_count + 1] - 5.0 / 1.5) < 1.0e-12 &&
                 fabs(k_local[6 * dof_count + 6] - 10.0) < 1.0e-12 &&
                 fabs(k_local[0 * dof_count + 6] + 10.0) < 1.0e-12,
             "SPRINGA 第一段切线应包含曲线斜率与几何横向项");
    memset(u_local, 0, sizeof(u_local));
    u_local[6] = 1.5;
    status = nl_connection_internal(&cache, u_local, f_local, k_local,
                                    &error);
    NL_REQUIRE(status == CCX_OK, "SPRINGA 第二段内力计算应成功");
    expected_force = 10.0 + (90.0 / 19.0) * 0.5;
    expected_tangent = 90.0 / 19.0;
    NL_CHECK(fabs(f_local[0] + expected_force) < 1.0e-12 &&
                 fabs(f_local[6] - expected_force) < 1.0e-12,
             "SPRINGA 第二段轴力应来自曲线插值");
    NL_CHECK(fabs(k_local[0 * dof_count + 0] - expected_tangent) <
                 1.0e-12 &&
                 fabs(k_local[1 * dof_count + 1] -
                      expected_force / 2.5) < 1.0e-12,
             "SPRINGA 第二段切线纵向和横向分量应正确");
    u_local[6] = 1.5 + eps;
    status = nl_connection_internal(&cache, u_local, f_plus, NULL, &error);
    NL_REQUIRE(status == CCX_OK, "SPRINGA 正向扰动内力计算应成功");
    u_local[6] = 1.5 - eps;
    status = nl_connection_internal(&cache, u_local, f_minus, NULL, &error);
    NL_REQUIRE(status == CCX_OK, "SPRINGA 负向扰动内力计算应成功");
    NL_CHECK(fabs((f_plus[6] - f_minus[6]) / (2.0 * eps) -
                  expected_tangent) < 1.0e-6,
             "SPRINGA 纵向切线应与内力中心差分一致");
    u_local[7] = eps;
    u_local[6] = 1.5;
    status = nl_connection_internal(&cache, u_local, f_plus, NULL, &error);
    u_local[7] = -eps;
    status = nl_connection_internal(&cache, u_local, f_minus, NULL, &error);
    NL_CHECK(status == CCX_OK &&
                 fabs((f_plus[7] - f_minus[7]) / (2.0 * eps) -
                      expected_force / 2.5) < 1.0e-6,
             "SPRINGA 横向几何切线应与内力中心差分一致");
    memset(u_local, 0, sizeof(u_local));
    u_local[6] = -0.2;
    status = nl_connection_internal(&cache, u_local, f_local, k_local,
                                    &error);
    NL_CHECK(status == CCX_OK && fabs(f_local[0]) < 1.0e-14 &&
                 fabs(f_local[6]) < 1.0e-14 &&
                 fabs(k_local[0]) < 1.0e-14 &&
                 fabs(k_local[1 * dof_count + 1]) < 1.0e-14,
             "压缩侧低于首点时取首点常力且切线为零");
    memset(u_local, 0, sizeof(u_local));
    u_local[6] = 24.0;
    status = nl_connection_internal(&cache, u_local, f_local, k_local,
                                    &error);
    NL_CHECK(status == CCX_OK && fabs(f_local[0] + 100.0) < 1.0e-12 &&
                 fabs(f_local[6] - 100.0) < 1.0e-12 &&
                 fabs(k_local[0 * dof_count + 0]) < 1.0e-14 &&
                 fabs(k_local[1 * dof_count + 1] - 100.0 / 25.0) <
                     1.0e-12,
             "末点以上保持末点常力且横向几何切线保留");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 SPRINGA 非线性曲线的几何非线性静力求解。
 * 覆盖官方 spring2 曲线解析位移与反力、压缩侧、端点满载和超载无平衡错误。
 */
void test_spring_nonlinear_springa_solve(void)
{
    static const char *const compression_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "-10.,-2.\n0.,0.\n20.,2.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,-5.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const endpoint_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,100.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
             "*BOUNDARY\n1,1,3\n2,2,3\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n"
             "0.,0.\n10.,1.\n100.,20.\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,11.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*NODE FILE\nU\n*END STEP\n");
    status = run_nl_case("nl_spring_nl_official.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "非线性 SPRINGA 官方曲线算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - (1.0 + 19.0 / 90.0)) <
                 1.0e-8,
             "非线性 SPRINGA 位移应为曲线反算的 1+19/90");
    NL_CHECK(fabs(result.reactions[0] + 11.0) < 1.0e-7 &&
                 fabs(result.reactions[3]) < 1.0e-7,
             "非线性 SPRINGA 固定端反力应为 -11 且自由端反力为零");
    NL_CHECK(result.max_free_residual < 1.0e-8 &&
                 result.is_nonlinear == 1 &&
                 result.final_load_factor == 1.0,
             "非线性 SPRINGA 应满足平衡并标记非线性结果");
    NL_CHECK(result.element_ip_count[0] == 0 &&
                 fabs(result.element_axial_force[0]) < 1.0e-14,
             "弹簧单元不应进入实体/梁壳积分点和轴力结果数组");
    {
        char base[1024];
        char path[1200];

        snprintf(base, sizeof(base), "%s/nl_spring_nl_out", g_nl_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        NL_CHECK(status == CCX_OK, "非线性弹簧静力结果应能写出输出文件");
        snprintf(path, sizeof(path), "%s.dat", base);
        NL_CHECK(file_contains(path, "displacements"),
                 "非线性弹簧 DAT 应包含位移表");
        snprintf(path, sizeof(path), "%s.frd", base);
        NL_CHECK(file_contains(path, "DISP"),
                 "非线性弹簧 FRD 应包含位移块");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring_nl_compression.inp", compression_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "压缩侧非线性弹簧算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] + 1.0) < 1.0e-8,
             "压缩侧负位移区间位移应为 -1");
    NL_CHECK(fabs(result.reactions[0] - 5.0) < 1.0e-7,
             "压缩侧固定端反力应为 5");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring_nl_endpoint.inp", endpoint_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "加载到曲线末点力 100 应求解成功");
    NL_CHECK(fabs(result.displacements[3] - 20.0) < 1.0e-7,
             "载荷等于末点力时应得到末点位移 20");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
             "*BOUNDARY\n1,1,3\n2,2,3\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n"
             "0.,0.\n10.,1.\n100.,20.\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,150.\n*END STEP\n");
    status = run_nl_case("nl_spring_nl_overload.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK,
             "超过曲线最大力且切线为零时应明确报错而非静默求解");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 SPRING1/SPRING2 非线性弹簧按指定自由度求解的解析结果。
 * 覆盖 SPRING1 非第一自由度和 SPRING2 不同节点指定自由度及符号约定。
 */
void test_spring_nonlinear_fixed_direction(void)
{
    static const char *const spring1_dof1 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*BOUNDARY\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n1\n"
        "0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,11.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const spring1_dof2 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*BOUNDARY\n2,1,1\n2,3,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n2\n"
        "0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,2,5.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const spring2_dofs =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,1,1\n2,3,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n1,2\n"
        "0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,2,-11.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_spring_nl_s1d1.inp", spring1_dof1, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "SPRING1 自由度 1 非线性算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - (1.0 + 19.0 / 90.0)) <
                 1.0e-8,
             "SPRING1 自由度 1 位移应为 1+19/90");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring_nl_s1d2.inp", spring1_dof2, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "SPRING1 自由度 2 非线性算例应求解成功");
    NL_CHECK(fabs(result.displacements[4] - 0.5) < 1.0e-8 &&
                 fabs(result.displacements[3]) < 1.0e-14,
             "SPRING1 指定第 2 自由度应只在该方向产生位移 F/k=0.5");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring_nl_s2.inp", spring2_dofs, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "SPRING2 指定自由度非线性算例应求解成功");
    NL_CHECK(fabs(result.displacements[4] + (1.0 + 19.0 / 90.0)) <
                 1.0e-8,
             "SPRING2 第一节点固定且第二节点加载时位移符号应为负");
    NL_CHECK(fabs(result.displacements[3]) < 1.0e-14 &&
                 fabs(result.displacements[5]) < 1.0e-14,
             "SPRING2 非指定自由度位移应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试非线性弹簧与线性弹簧、桁架和实体单元共同装配。
 * 包含串联线性弹簧解析解、桁架并联解析解、实体与线性弹簧等效比较，
 * 以及带塑性定义实体的材料非线性路径与线弹性结果一致比较。
 */
void test_spring_nonlinear_mixed(void)
{
    static const char *const series_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n3,2.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ENL\n1,1,2\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ELIN\n2,2,3\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*SPRING,ELSET=ENL,NONLINEAR\n0.,0.\n10.,1.\n100.,20.\n"
        "*SPRING,ELSET=ELIN\n10.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,1,11.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const truss_parallel =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ET\n1,1,2\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n10.,0.3\n"
        "*SOLID SECTION,ELSET=ET,MATERIAL=M\n1.\n"
        "*SPRING,ELSET=ES,NONLINEAR\n1\n0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,30.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const solid_linear =
        "*NODE,NSET=NALL\n"
        "1,0.,0.,0.\n2,1.,0.,0.\n3,1.,1.,0.\n4,0.,1.,0.\n"
        "5,0.,0.,1.\n6,1.,0.,1.\n7,1.,1.,1.\n8,0.,1.,1.\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,8\n"
        "*NSET,NSET=FIX\n1,2,3,4,5,6,7\n"
        "*BOUNDARY\nFIX,1,3\n8,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SPRING,ELSET=ES\n1\n10.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n8,1,0.001\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_displacement;
    double material_displacement;
    int status;
    int first;

    status = run_nl_case("nl_spring_nl_series.inp", series_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "非线性弹簧与线性弹簧串联算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - (1.0 + 19.0 / 90.0)) <
                 1.0e-8 &&
                 fabs(result.displacements[6] -
                      (2.1 + 19.0 / 90.0)) <
                     1.0e-8,
             "串联时应满足非线性弹簧力等于线性弹簧 k*delta=11");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring_nl_truss.inp", truss_parallel, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "非线性弹簧与桁架并联算例应求解成功");
    NL_CHECK(result.displacements[3] > 0.0 &&
                 result.displacements[3] < 1.0 &&
                 fabs(5.0 * result.displacements[3] *
                          (result.displacements[3] *
                               result.displacements[3] +
                           3.0 * result.displacements[3] + 4.0) -
                      30.0) < 1.0e-6,
             "桁架与非线性弹簧并联位移应满足大变形桁架与曲线平衡方程");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring_nl_solid_linear.inp", solid_linear,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "实体与线性弹簧参考算例应求解成功");
    linear_displacement = result.displacements[21];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    NL_CHECK(linear_displacement > 0.0 && linear_displacement < 1.0,
             "实体与线性弹簧参考位移应位于曲线第一段内");

    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n"
             "1,0.,0.,0.\n2,1.,0.,0.\n3,1.,1.,0.\n4,0.,1.,0.\n"
             "5,0.,0.,1.\n6,1.,0.,1.\n7,1.,1.,1.\n8,0.,1.,1.\n"
             "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,8\n"
             "*NSET,NSET=FIX\n1,2,3,4,5,6,7\n"
             "*BOUNDARY\nFIX,1,3\n8,2,3\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*SPRING,ELSET=ES,NONLINEAR\n1\n0.,0.\n10.,1.\n100.,20.\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n8,1,0.001\n*END STEP\n");
    status = run_nl_case("nl_spring_nl_solid.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "实体与非线性弹簧算例应求解成功");
    NL_CHECK(fabs(result.displacements[21] - linear_displacement) <
                 1.0e-9,
             "曲线第一段内实体与非线性弹簧结果应等同线性弹簧");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n"
             "1,0.,0.,0.\n2,1.,0.,0.\n3,1.,1.,0.\n4,0.,1.,0.\n"
             "5,0.,0.,1.\n6,1.,0.,1.\n7,1.,1.,1.\n8,0.,1.,1.\n"
             "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,8\n"
             "*NSET,NSET=FIX\n1,2,3,4,5,6,7\n"
             "*BOUNDARY\nFIX,1,3\n8,2,3\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*PLASTIC\n1.0e9,0.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*SPRING,ELSET=ES,NONLINEAR\n1\n0.,0.\n10.,1.\n100.,20.\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n8,1,0.001\n*END STEP\n");
    status = run_nl_case("nl_spring_nl_material.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "材料非线性路径中的非线性弹簧应求解成功");
    material_displacement = result.displacements[21];
    NL_CHECK(fabs(material_displacement - linear_displacement) < 1.0e-8 &&
                 result.is_material_nonlinear == 1,
             "高屈服塑性定义下材料非线性路径小载荷结果应等同线弹性");
    first = result.increment_count;
    NL_CHECK(first >= 1 && result.max_free_residual < 1.0e-8,
             "材料非线性路径中的非线性弹簧应满足平衡残差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试非线性弹簧的非线性静力增量控制与载荷振幅。
 * 覆盖 *STATIC,DIRECT 固定多增量、*STEP,INC 上限、载荷振幅转折点分段、
 * 强硬化曲线的 Newton 线搜索以及方程数求解收敛。
 */
void test_spring_nonlinear_increments(void)
{
    static const char *const direct_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM,INC=4\n*STATIC,DIRECT\n0.25,1.,1.e-6,1.\n"
        "*CLOAD\n2,1,11.\n*END STEP\n";
    static const char *const inc_error_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM,INC=3\n*STATIC,DIRECT\n0.25,1.,1.e-6,1.\n"
        "*CLOAD\n2,1,11.\n*END STEP\n";
    static const char *const amplitude_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*AMPLITUDE,NAME=A1\n0.,0.,0.25,0.5,0.5,1.,1.,0.75\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM\n*STATIC\n0.4,1.,1.e-6,1.\n"
        "*CLOAD,AMPLITUDE=A1\n2,1,22.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const stiffening_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "0.,0.\n1.,1.\n101.,2.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,50.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_spring_nl_direct.inp", direct_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "*STATIC,DIRECT 非线性弹簧多增量应成功");
    NL_CHECK(result.increment_count == 4 && result.history_count == 4 &&
                 fabs(result.history_times[0] - 0.25) < 1.0e-12 &&
                 fabs(result.history_times[1] - 0.5) < 1.0e-12 &&
                 fabs(result.history_times[2] - 0.75) < 1.0e-12 &&
                 fabs(result.history_times[3] - 1.0) < 1.0e-12,
             "固定增量应恰好完成四个 0.25 时间增量");
    NL_CHECK(fabs(result.displacements[3] - (1.0 + 19.0 / 90.0)) <
                 1.0e-8 &&
                 result.max_free_residual < 1.0e-8,
             "多增量最终位移和残差应与单增量解析解一致");
    NL_CHECK(result.iteration_count >= 4,
             "每个固定增量应至少完成一次迭代");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring_nl_inc_error.inp", inc_error_input,
                         &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "上限") != NULL,
             "*STEP,INC 达到上限未完成时应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring_nl_amplitude.inp", amplitude_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "带振幅的非线性弹簧算例应求解成功");
    NL_CHECK(result.increment_count >= 3 && result.history_count >= 3 &&
                 fabs(result.history_times[0] - 0.25) < 1.0e-12 &&
                 fabs(result.history_times[1] - 0.5) < 1.0e-12 &&
                 fabs(result.history_times[result.history_count - 1] - 1.0) <
                     1.0e-12,
             "振幅转折点应限制增量目标时间");
    NL_CHECK(fabs(result.displacements[3] -
                  (1.0 + (0.75 * 22.0 - 10.0) * 19.0 / 90.0)) < 1.0e-8 &&
                 result.max_free_residual < 1.0e-8,
             "振幅终值 0.75 对应位移应满足曲线反算力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring_nl_stiffening.inp", stiffening_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "强硬化曲线应通过线搜索求解成功");
    NL_CHECK(fabs(result.displacements[3] - 1.49) < 1.0e-8 &&
                 result.max_free_residual < 1.0e-8 &&
                 result.iteration_count >= 2,
             "强硬化曲线位移应为 1+(50-1)/100=1.49 且需多次迭代");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
