#include "test_material_common.h"

/*
 * 测试 *PLASTIC、*HYPERELASTIC、*AMPLITUDE 的解析与输入错误。
 */
void test_material_parser(void)
{
    static const char *const j2_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=ISOTROPIC\n200.,0.\n300.,0.1\n";
    static const char *const elastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1,TIME=STEP TIME\n0.,0.,0.4,1.\n0.7,0.,1.,1.\n";
    char text[8192];
    char material[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material, amplitude,
                                "", "0.05,1.,1e-6,0.05", ",AMPLITUDE=A1",
                                260.0),
                "构造塑性解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_valid.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "合法的塑性、振幅和载荷输入应解析成功");
    MAT_CHECK(model.materials[0].plastic_defined == 1 &&
                  model.materials[0].plastic_point_count == 2 &&
                  fabs(model.materials[0].plastic_points[0].yield_stress -
                       200.0) < 1.0e-12 &&
                  fabs(model.materials[0].plastic_points[1].plastic_strain -
                       0.1) < 1.0e-12,
              "*PLASTIC 数据点应正确保存");
    MAT_CHECK(model.amplitude_count == 1 &&
                  model.amplitudes[0].point_count == 4,
              "*AMPLITUDE 数据点应正确保存");
    MAT_CHECK(model.load_count == 4 &&
                  model.loads[0].amplitude_index == 0,
              "*CLOAD,AMPLITUDE 应关联振幅曲线");
    MAT_CHECK(fabs(ccx_model_amplitude_value(&model, 0, 0.2) - 0.5) < 1.0e-12 &&
                  fabs(ccx_model_amplitude_value(&model, 0, 0.55) - 0.5) <
                      1.0e-12 &&
                  fabs(ccx_model_amplitude_value(&model, 0, 0.85) - 0.5) <
                      1.0e-12 &&
                  fabs(ccx_model_amplitude_value(&model, 0, 2.0) - 1.0) <
                      1.0e-12,
              "振幅曲线应在数据点间线性插值并保持端点值");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n"
                                "*HYPERELASTIC,MODEL=NEO HOOKE\n"
                                "50.,0.001\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造超弹性解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_hyper.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "Neo-Hooke 超弹性输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_defined == 1 &&
                  model.materials[0].elastic_defined == 0 &&
                  fabs(model.materials[0].hyperelastic_c10 - 50.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d1 - 0.001) < 1.0e-15,
              "Neo-Hooke 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n"
                                "*HYPERELASTIC,MOONEY-RIVLIN\n"
                                "30.,20.,0.002\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 Mooney-Rivlin 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_mooney.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "Mooney-Rivlin 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 2 &&
                  fabs(model.materials[0].hyperelastic_c10 - 30.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_c01 - 20.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d1 - 0.002) < 1.0e-15,
              "Mooney-Rivlin 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,YEOH\n"
                                "50.,10.,5.,0.001,0.002,0.003\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 Yeoh 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_yeoh.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "Yeoh 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 3 &&
                  fabs(model.materials[0].hyperelastic_c20 - 10.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_c30 - 5.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d3 - 0.003) < 1.0e-15,
              "Yeoh 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,ARRUDA-BOYCE\n"
                                "100.,1000.,0.001\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 Arruda-Boyce 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_arruda.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "Arruda-Boyce 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 4 &&
                  fabs(model.materials[0].hyperelastic_mu - 100.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_lambda_m - 1000.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d1 - 0.001) < 1.0e-15,
              "Arruda-Boyce 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,POLYNOMIAL,N=1\n"
                                "30.,20.,0.001\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造一阶多项式超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_poly1.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "一阶 POLYNOMIAL 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 2,
              "一阶 POLYNOMIAL 应等价于 Mooney-Rivlin");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,POLYNOMIAL,N=2\n"
                                "30.,20.,1.,1.,1.,0.001,0.002\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造二阶多项式超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_poly2.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "二阶 POLYNOMIAL 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 6 &&
                  model.materials[0].hyperelastic_order == 2 &&
                  fabs(model.materials[0].hyperelastic_poly_c[0] - 30.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_poly_c[1] - 20.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_poly_c[2] - 1.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_poly_c[3] - 1.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_poly_c[4] - 1.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d[0] - 0.001) <
                      1.0e-15 &&
                  fabs(model.materials[0].hyperelastic_d[1] - 0.002) <
                      1.0e-15,
              "二阶 POLYNOMIAL 系数和 D 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=1\n"
                                "3.4,2.1,0.001\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造一阶 Ogden 超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_ogden1.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "一阶 OGDEN 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 5 &&
                  model.materials[0].hyperelastic_order == 1 &&
                  fabs(model.materials[0].hyperelastic_ogden_mu[0] - 3.4) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_ogden_alpha[0] - 2.1) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d[0] - 0.001) <
                      1.0e-15,
              "一阶 OGDEN 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=2\n"
                                "3.4,2.1,0.5,3.0,0.001,0.002\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造二阶 Ogden 超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_ogden2.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "二阶 OGDEN 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 5 &&
                  model.materials[0].hyperelastic_order == 2 &&
                  fabs(model.materials[0].hyperelastic_ogden_mu[1] - 0.5) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_ogden_alpha[1] - 3.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d[1] - 0.002) <
                      1.0e-15,
              "二阶 OGDEN 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=3\n"
                                "3.4,2.1,0.5,3.0,0.2,4.0,0.001,0.002\n"
                                "0.003\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造三阶 Ogden 超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_ogden3.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "三阶 OGDEN 两行数据应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 5 &&
                  model.materials[0].hyperelastic_order == 3 &&
                  fabs(model.materials[0].hyperelastic_ogden_mu[2] - 0.2) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_ogden_alpha[2] - 4.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d[2] - 0.003) <
                      1.0e-15,
              "三阶 OGDEN 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n"
                                "*HYPERELASTIC,REDUCED POLYNOMIAL,N=2\n"
                                "30.,1.,0.001,0.002\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造二阶减缩多项式输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_reduced2.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "二阶 REDUCED POLYNOMIAL 应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 7 &&
                  model.materials[0].hyperelastic_order == 2 &&
                  fabs(model.materials[0].hyperelastic_poly_c[0] - 30.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_poly_c[2] - 1.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d[1] - 0.002) <
                      1.0e-15,
              "二阶 REDUCED POLYNOMIAL 系数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(
                    text, sizeof(text), j2_material,
                    "*AMPLITUDE,NAME=AT,TIME=TOTAL TIME\n0.,0.,1.,1.\n",
                    "", "0.05,1.,1e-6,0.05", ",AMPLITUDE=AT", 260.0),
                "构造 TOTAL TIME 振幅输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_amp_total.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "TIME=TOTAL TIME 振幅应解析成功");
    MAT_CHECK(model.amplitude_count == 1 &&
                  model.amplitudes[0].point_count == 2 &&
                  model.loads[0].amplitude_index == 0,
              "TOTAL TIME 振幅应正确保存并关联载荷");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.\n300.,0.1\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
             "*BOUNDARY\n1,1,1\n4,1,1\n5,1,1\n8,1,1\n"
             "1,2,3\n4,3,3\n5,2,2\n"
             "*STEP\n*STATIC\n0.05,1.,1e-6,0.05\n"
             "*DLOAD,AMPLITUDE=A1\n1,P2,10.\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_dload_amp.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "*DLOAD,AMPLITUDE 应解析成功");
    MAT_CHECK(model.dload_count == 1 &&
                  model.dloads[0].amplitude_index == 0,
              "*DLOAD 应正确关联振幅曲线");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*PLASTIC\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造无弹性塑性输入失败");
    expect_parse_error("mat_err_plastic_no_elastic.inp", text, "*ELASTIC",
                       "缺少 *ELASTIC 的 *PLASTIC 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=USER\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造 USER 硬化输入失败");
    expect_parse_error("mat_err_user_hardening.inp", text, "不支持",
                       "未支持的 USER 塑性硬化应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n"
             "150.,0.,-10.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造温度顺序错误的塑性输入失败");
    expect_parse_error("mat_err_plastic_temp.inp", text, "温度",
                       "温度相关塑性数据温度非递增应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.01\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造非零初始塑性应变输入失败");
    expect_parse_error("mat_err_plastic_first_strain.inp", text, "第一个",
                       "塑性曲线首点应变非零应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.\n300.,0.05\n310.,0.05\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造非递增塑性应变输入失败");
    expect_parse_error("mat_err_plastic_order.inp", text, "递增",
                       "塑性应变非严格递增应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=1\n3.4,2.1,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造零 D1 Ogden 超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_ogden_zero_d.inp", text, &model,
                            &spec, &error);
    MAT_REQUIRE(status == CCX_OK, "零 D1 的 Ogden 模型应按默认值解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 5 &&
                  fabs(model.materials[0].hyperelastic_d[0] -
                       (0.1 / 3.4)) < 1.0e-12,
              "零 D1 的 Ogden 模型应替换为默认体积系数 0.1/um");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=1\n3.4,2.1,-0.1\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造负 D1 Ogden 超弹性输入失败");
    expect_parse_error("mat_err_ogden_d.inp", text, "Ogden",
                       "负 D1 的 Ogden 模型应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造零 D1 超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_neohooke_zero_d.inp", text, &model,
                            &spec, &error);
    MAT_REQUIRE(status == CCX_OK, "零 D1 的 Neo-Hooke 模型应按默认值解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 1 &&
                  fabs(model.materials[0].hyperelastic_d1 -
                       (0.1 / 100.0)) < 1.0e-12,
              "零 D1 的 Neo-Hooke 模型应替换为默认体积系数 0.1/(2*C10)");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,-0.1\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造负 D1 超弹性输入失败");
    expect_parse_error("mat_err_bad_d1.inp", text, "D1",
                       "负 D1 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*HYPERELASTIC,NEO HOOKE\n50.,0.001\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造混合弹性超弹性输入失败");
    expect_parse_error("mat_err_elastic_hyper.inp", text, "HYPERELASTIC",
                       "同一材料混合 *ELASTIC 与 *HYPERELASTIC 应报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001,300.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造温度超弹性输入失败");
    expect_parse_error("mat_err_hyper_temp.inp", text, "温度",
                       "温度相关超弹性数据应明确报错");

    MAT_REQUIRE(build_cube_case(text, sizeof(text), elastic_material,
                                "*AMPLITUDE,NAME=A1\n0.,0.,0.,1.\n", "",
                                "0.05,1.,1e-6,0.05", ",AMPLITUDE=A1", 260.0),
                "构造非递增振幅输入失败");
    expect_parse_error("mat_err_amp_order.inp", text, "递增",
                       "振幅时间非严格递增应明确报错");

    MAT_REQUIRE(build_cube_case(text, sizeof(text), elastic_material, "",
                                "", "0.05,1.,1e-6,0.05", ",AMPLITUDE=A1",
                                260.0),
                "构造未知振幅引用输入失败");
    expect_parse_error("mat_err_amp_missing.inp", text, "振幅",
                       "引用未定义振幅应明确报错");

    /* 将振幅加到纯弹性模型后运行线性静力。 */
    MAT_REQUIRE(build_cube_case(text, sizeof(text), elastic_material,
                                amplitude, "", "0.05,1.,1e-6,0.05",
                                ",AMPLITUDE=A1", 260.0),
                "构造纯弹性振幅输入失败");
    status = run_mat_case("mat_err_amp_elastic.inp", text, &model, &spec,
                          &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "AMPLITUDE") != NULL,
              "线弹性静力遇到 *AMPLITUDE 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                                "50.,0.001\n",
                                "", "", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造未启用 NLGEOM 的超弹性输入失败");
    status = run_mat_case("mat_err_hyper_no_nlgeom.inp", text, &model, &spec,
                          &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "NLGEOM") != NULL,
              "*HYPERELASTIC 未启用 NLGEOM 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
             "%s"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,1,3\n2,2,3\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n",
             j2_material);
    status = run_mat_case("mat_err_plastic_truss.inp", text, &model, &spec,
                          &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "三维实体") != NULL,
              "塑性材料用于桁架应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
             "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n"
             "%s"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,1,2\n4,1,1\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n",
             j2_material);
    status = run_mat_case("mat_err_plastic_plane.inp", text, &model, &spec,
                          &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "二维实体") != NULL,
              "材料非线性用于二维实体应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

}

/*
 * 测试 *HYPERFOAM 的解析正例、参数保存及错误边界。
 * 覆盖 N 缺省/1/2/3、N=3 两行数据、温度依赖和字段数错误、N 选项错误、
 * 重复定义、与 *ELASTIC、*HYPERELASTIC、*PLASTIC、*CREEP 组合、位置错误、
 * 缺少 *MATERIAL、α=0、ν 越界以及初始剪切/体积模量非正等情形。
 */
void test_hyperfoam_parser_and_combinations(void)
{
    static const char *const foam1_material =
        "*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2\n";
    static const char *const foam2_material =
        "*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
        "0.164861,8.88413,2.302e-5,-4.81798,0.,0.\n";
    static const char *const foam3_material =
        "*MATERIAL,NAME=M\n*HYPERFOAM,N=3\n"
        "0.5,2.0,-0.1,1.0,0.05,4.0,0.1,0.2\n0.0\n";
    static const char *const step_position_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,1\n4,1,1\n5,1,1\n8,1,1\n1,2,3\n4,3,3\n5,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n*HYPERFOAM\n0.5,2.0,0.2\n*END STEP\n";
    static const char *const no_material_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*HYPERFOAM\n0.5,2.0,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,1\n4,1,1\n5,1,1\n8,1,1\n1,2,3\n4,3,3\n5,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    static const char *const parser_errors[][3] = {
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0\n",
         "需要", "N=1 缺少 ν1 字段应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2,300.\n",
         "温度", "N=1 温度字段应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n0.5,2.0,0.1\n1.0,0.1,0.1\n",
         "需要", "N=2 分行数据应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n0.5,2.0,0.1,1.0,0.1,0.1,300.\n",
         "温度", "N=2 温度字段应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=3\n"
         "0.5,2.0,-0.1,1.0,0.05,4.0,0.1\n0.0\n",
         "第一行", "N=3 第一行字段不足应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=3\n"
         "0.5,2.0,-0.1,1.0,0.05,4.0,0.1,0.2\n0.0,300.\n",
         "温度", "N=3 第二行温度字段应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=3\n"
         "0.5,2.0,-0.1,1.0,0.05,4.0,0.1,0.2\n",
         "不完整", "N=3 缺少第二行应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=0\n0.5,2.0,0.2\n",
         "N", "N=0 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=4\n0.5,2.0,0.2\n",
         "N", "N=4 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=1.5\n0.5,2.0,0.2\n",
         "N", "非整数 N 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,TYPE=ISO\n0.5,2.0,0.2\n",
         "不支持", "未知选项应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=1,N=2\n0.5,2.0,0.2\n",
         "重复", "重复 N 选项应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2\n"
         "*HYPERFOAM\n0.5,2.0,0.2\n",
         "重复", "重复 *HYPERFOAM 应报错"},
        {"*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
         "*HYPERFOAM\n0.5,2.0,0.2\n",
         "同时定义", "*ELASTIC 后定义 *HYPERFOAM 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
         "*HYPERFOAM\n0.5,2.0,0.2\n",
         "同时定义", "*HYPERELASTIC 后定义 *HYPERFOAM 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2\n"
         "*HYPERELASTIC,NEO HOOKE\n50.,0.001\n",
         "同时定义", "*HYPERFOAM 后定义 *HYPERELASTIC 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2\n"
         "*PLASTIC\n200.,0.\n",
         "同时定义", "*HYPERFOAM 与 *PLASTIC 组合应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2\n*CREEP\n1.,1.,0.\n",
         "同时定义", "*HYPERFOAM 与 *CREEP 组合应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,0.,0.2\n",
         "α", "α=0 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.5\n",
         "ν", "ν=0.5 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,-1.0\n",
         "ν", "ν=-1 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
         "-0.5,2.0,0.1,1.0,0.0,0.0\n",
         "初始剪切模量", "初始剪切模量非正应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
         "10.,2.0,-9.,2.0,-0.9,0.4\n",
         "初始体积模量", "初始体积模量非正应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\nNAN,2.0,0.2\n",
         "有限数", "非有限参数应报错"}};
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    size_t index;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), foam1_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 *HYPERFOAM N=1 默认输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_hyperfoam_n1.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].hyperfoam_defined == 1 &&
                  model.materials[0].hyperelastic_defined == 1 &&
                  model.materials[0].hyperelastic_model == 8 &&
                  model.materials[0].elastic_defined == 0,
              "N 缺省时 *HYPERFOAM 应按 N=1 保存并标记超弹性材料");
    MAT_CHECK(model.materials[0].hyperfoam_order == 1 &&
                  fabs(model.materials[0].hyperfoam_mu[0] - 0.5) < 1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_alpha[0] - 2.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_nu[0] - 0.2) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_beta[0] - 1.0 / 3.0) <
                      1.0e-12,
              "N=1 的 μ1、α1、ν1 和 β1 应正确保存");
    MAT_CHECK(fabs(model.materials[0].hyperfoam_mu[1]) < 1.0e-15 &&
                  fabs(model.materials[0].hyperfoam_mu[2]) < 1.0e-15,
              "未使用的高阶泡沫参数应清零");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), foam2_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 *HYPERFOAM N=2 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_hyperfoam_n2.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].hyperfoam_order == 2 &&
                  fabs(model.materials[0].hyperfoam_mu[0] - 0.164861) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_alpha[0] - 8.88413) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_mu[1] - 2.302e-5) <
                      1.0e-16 &&
                  fabs(model.materials[0].hyperfoam_alpha[1] + 4.81798) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_nu[0]) < 1.0e-15 &&
                  fabs(model.materials[0].hyperfoam_nu[1]) < 1.0e-15 &&
                  fabs(model.materials[0].hyperfoam_beta[0]) < 1.0e-15,
              "N=2 的 μ/α/ν 顺序和 β=0 应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), foam3_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 *HYPERFOAM N=3 两行输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_hyperfoam_n3.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].hyperfoam_order == 3 &&
                  fabs(model.materials[0].hyperfoam_mu[0] - 0.5) < 1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_alpha[0] - 2.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_mu[1] + 0.1) < 1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_alpha[1] - 1.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_mu[2] - 0.05) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_alpha[2] - 4.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_nu[0] - 0.1) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_nu[1] - 0.2) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_nu[2]) < 1.0e-15 &&
                  fabs(model.materials[0].hyperfoam_beta[2]) < 1.0e-15,
              "N=3 两行数据的 μ/α/ν 和 β 应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    for (index = 0; index < sizeof(parser_errors) /
                                sizeof(parser_errors[0]);
         ++index) {
        MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                    parser_errors[index][0], "", ",NLGEOM",
                                    "0.1,1.,1e-6,0.1", "", 20.0),
                    "构造 *HYPERFOAM 错误输入失败");
        expect_parse_error("mat_err_hyperfoam.inp", text,
                           parser_errors[index][1],
                           parser_errors[index][2]);
    }

    expect_parse_error("mat_err_hyperfoam_step.inp", step_position_input,
                       "STEP", "步内出现 *HYPERFOAM 应报错");
    expect_parse_error("mat_err_hyperfoam_no_material.inp",
                       no_material_input, "材料",
                       "缺少 *MATERIAL 的 *HYPERFOAM 应报错");
}

/*
 * 测试随动和混合硬化关键字解析、合法曲线保存及错误输入拒绝。
 */
void test_hardening_parser_extensions(void)
{
    static const char *const kinematic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=KINEMATIC\n200.,0.\n300.,0.1\n";
    static const char *const combined_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
        "*CYCLIC HARDENING\n200.,0.\n300.,0.1\n";
    char text[8192];
    char material[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), kinematic_material, "",
                                "", "0.05,1.,1e-6,0.05", "", 260.0),
                "构造随动硬化输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_kinematic_parse.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "随动硬化输入应解析成功");
    MAT_CHECK(model.materials[0].plastic_hardening ==
                  CCX_PLASTIC_HARDENING_KINEMATIC &&
                  model.materials[0].plastic_point_count == 2 &&
                  model.materials[0].cyclic_point_count == 0,
              "随动硬化类型和曲线数据应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), combined_material, "",
                                "", "0.05,1.,1e-6,0.05", "", 260.0),
                "构造混合硬化输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_combined_parse.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "混合硬化输入应解析成功");
    MAT_CHECK(model.materials[0].plastic_hardening ==
                  CCX_PLASTIC_HARDENING_COMBINED &&
                  model.materials[0].plastic_point_count == 2 &&
                  model.materials[0].cyclic_point_count == 2 &&
                  fabs(model.materials[0].cyclic_points[1].yield_stress -
                       300.0) < 1.0e-12 &&
                  fabs(model.materials[0].cyclic_points[1].plastic_strain -
                       0.1) < 1.0e-12,
              "混合硬化的随动和各向同性曲线应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=JOHNSON COOK\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造 Johnson-Cook 硬化输入失败");
    expect_parse_error("mat_err_johnson_cook.inp", text, "JOHNSON COOK",
                       "Johnson-Cook 字段不足应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造缺少循环曲线的混合硬化输入失败");
    expect_parse_error("mat_err_combined_no_cyclic.inp", text,
                       "CYCLIC HARDENING",
                       "混合硬化缺少 *CYCLIC HARDENING 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=ISOTROPIC\n200.,0.\n"
             "*CYCLIC HARDENING\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造各向同性硬化附循环曲线输入失败");
    expect_parse_error("mat_err_cyclic_iso.inp", text, "CYCLIC HARDENING",
                       "*CYCLIC HARDENING 用于各向同性硬化应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
             "*CYCLIC HARDENING\n200.,0.,0.\n300.,0.1,0.\n"
             "200.,0.,-10.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造温度顺序错误的循环曲线输入失败");
    expect_parse_error("mat_err_cyclic_temp.inp", text, "温度",
                       "温度相关 *CYCLIC HARDENING 温度非递增应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
             "*CYCLIC HARDENING\n200.,0.\n"
             "*CYCLIC HARDENING\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造重复循环曲线输入失败");
    expect_parse_error("mat_err_cyclic_dup.inp", text, "重复",
                       "重复 *CYCLIC HARDENING 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=4\n"
             "1.,2.,1.,2.,1.,2.,0.001,0.002,0.003\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造四阶 Ogden 输入失败");
    expect_parse_error("mat_err_ogden_n4.inp", text, "N 必须",
                       "超过三阶的 Ogden 模型应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=1\n"
             "3.0,0.,0.001\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造零指数 Ogden 输入失败");
    expect_parse_error("mat_err_ogden_alpha.inp", text, "α",
                       "Ogden 零指数应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,POLYNOMIAL,N=2\n"
             "30.,20.,1.,1.,1.,0.001,0.002,300.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造温度相关多项式输入失败");
    expect_parse_error("mat_err_poly_temp.inp", text, "温度",
                       "温度相关二阶多项式数据应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,POLYNOMIAL,N=2\n"
             "30.,20.,1.,1.,1.,0.001\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造数据不足的二阶多项式输入失败");
    expect_parse_error("mat_err_poly_short.inp", text, "数据",
                       "二阶多项式数据不足应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n"
             "*HYPERELASTIC,REDUCED POLYNOMIAL,N=2\n"
             "30.,1.,0.001,-0.002\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造负 D2 减缩多项式输入失败");
    expect_parse_error("mat_err_reduced_d2.inp", text, "D_2",
                       "非正减缩多项式 D2 应明确报错");
}

/*
 * 测试 *CREEP 关键字解析、Norton 参数保存和错误输入边界。
 */
void test_creep_parser_and_errors(void)
{
    static const char *const creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,2.,0.\n";
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    char text[8192];
    char material[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), creep_material, amplitude,
                                "", "0.05,1.,0.05,0.05", ",AMPLITUDE=A1",
                                10.0),
                "构造蠕变解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_creep.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "Norton 蠕变输入应解析成功");
    MAT_CHECK(model.materials[0].creep_defined == 1 &&
                  fabs(model.materials[0].creep_a - 1.0e-3) < 1.0e-15 &&
                  fabs(model.materials[0].creep_n - 2.0) < 1.0e-15 &&
                  fabs(model.materials[0].creep_m) < 1.0e-15,
              "蠕变参数 A、n、m 应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP,LAW=NORTON\n1e-3,2.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造省略 m 的蠕变输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_creep_default.inp", text, &model,
                            &spec, &error);
    MAT_REQUIRE(status == CCX_OK, "省略 m 的蠕变输入应解析成功");
    MAT_CHECK(model.materials[0].creep_defined == 1 &&
                  fabs(model.materials[0].creep_m) < 1.0e-15,
              "省略 m 时应默认为 0");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP,LAW=USER\n1e-3,1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造 LAW=USER 蠕变输入失败");
    expect_parse_error("mat_err_creep_law.inp", text, "NORTON",
                       "未支持的蠕变 LAW 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*CREEP\n1e-3,1.\n*ELASTIC\n1000.,0.3\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造无弹性蠕变输入失败");
    expect_parse_error("mat_err_creep_no_elastic.inp", text, "*ELASTIC",
                       "缺少 *ELASTIC 的 *CREEP 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*PLASTIC\n200.,0.\n"
             "*CREEP\n1e-3,1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造塑性加蠕变输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_creep_plastic.inp", text, &model, &spec,
                            &error);
    MAT_CHECK(status == CCX_OK && model.materials[0].plastic_defined &&
                  model.materials[0].creep_defined,
              "*CREEP 与 *PLASTIC 组合应允许解析并同时保存两种定义");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
             "*CREEP\n1e-3,1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造超弹性加蠕变输入失败");
    expect_parse_error("mat_err_creep_hyper.inp", text, "HYPERELASTIC",
                       "*CREEP 与 *HYPERELASTIC 组合应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.,0.,100.\n2e-3,1.,0.,50.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造温度顺序错误的蠕变输入失败");
    expect_parse_error("mat_err_creep_temp.inp", text, "温度",
                       "温度相关蠕变数据温度非递增应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n0.,1.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造非正 A 蠕变输入失败");
    expect_parse_error("mat_err_creep_a.inp", text, "A",
                       "非正蠕变系数 A 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造非正 n 蠕变输入失败");
    expect_parse_error("mat_err_creep_n.inp", text, "n",
                       "非正蠕变指数 n 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.,-1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造负 m 蠕变输入失败");
    expect_parse_error("mat_err_creep_m.inp", text, "m",
                       "负时间指数 m 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.\n2e-3,1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造多行蠕变输入失败");
    expect_parse_error("mat_err_creep_lines.inp", text, "温度",
                       "多行无温度蠕变数据应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造缺少数据蠕变输入失败");
    expect_parse_error("mat_err_creep_missing.inp", text, "数据",
                       "缺少数据行的 *CREEP 应明确报错");
}
