#include "test_material_common.h"

/*
 * 测试温度相关 *PLASTIC、*CYCLIC HARDENING 和 *CREEP 的解析、插值与错误边界。
 */
void test_temperature_dependent_curve_parser(void)
{
    static const char *const plastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n"
        "100.,0.,100.\n200.,0.05,100.\n300.,0.2,100.\n";
    static const char *const combined_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=COMBINED\n200.,0.,0.\n300.,0.1,0.\n"
        "100.,0.,100.\n200.,0.1,100.\n"
        "*CYCLIC HARDENING\n200.,0.,0.\n300.,0.1,0.\n"
        "100.,0.,100.\n200.,0.1,100.\n";
    static const char *const creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*CREEP\n1e-4,2.,0.,0.\n3e-4,4.,1.,100.\n";
    static const char *const creep_single_temperature =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*CREEP\n1e-3,2.,0.,100.\n";
    char text[8192];
    char material[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxMaterial resolved;
    CcxError error;
    double yield;
    double slope;
    double a;
    double n;
    double m;
    double expected_100;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), plastic_material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造温度相关塑性解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_temp_plastic_parse.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].plastic_temperature_dependent == 1 &&
                  model.materials[0].plastic_point_count == 5 &&
                  fabs(model.materials[0].plastic_points[2].temperature -
                       100.0) < 1.0e-12 &&
                  fabs(model.materials[0].plastic_points[3].plastic_strain -
                       0.05) < 1.0e-12,
              "温度相关 *PLASTIC 应保存分段温度和应变数据");
    status = ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(resolved.temperature_resolved == 1 &&
                  fabs(resolved.resolved_temperature - 50.0) < 1.0e-12,
              "材料温度解析副本应记录解析温度和标志");
    status = ccx_material_yield_stress(&resolved, 0.025, &yield, &slope,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(yield - 187.5) < 1.0e-9 &&
                  fabs(slope - 1500.0) < 1.0e-9,
              "50 度时屈服应力和斜率应在两温度段间线性插值");
    expected_100 = 200.0 + (100.0 / 0.15) * 0.05;
    status = ccx_material_yield_stress(&resolved, 0.1, &yield, &slope,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(yield - 0.5 * (300.0 + expected_100)) < 1.0e-9 &&
                  fabs(slope - 0.5 * (1000.0 + 100.0 / 0.15)) < 1.0e-9,
              "温度段应变点不同时应分别插值后再按温度线性插值");
    status = ccx_material_resolve_temperature(&model.materials[0], -10.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_material_yield_stress(&resolved, 0.025, &yield, &slope,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(yield - 225.0) < 1.0e-9 &&
                  fabs(slope - 1000.0) < 1.0e-9,
              "低于最低温度时应取最低温度曲线");
    status = ccx_material_resolve_temperature(&model.materials[0], 200.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_material_yield_stress(&resolved, 0.025, &yield, &slope,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(yield - 150.0) < 1.0e-9 &&
                  fabs(slope - 2000.0) < 1.0e-9,
              "高于最高温度时应取最高温度曲线");
    ccx_error_init(&error);
    status = ccx_material_yield_stress(&model.materials[0], 0.0, &yield,
                                       &slope, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "解析") != NULL,
              "未按温度解析的温度相关塑性材料求值应明确报错");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), combined_material, "",
                                "", "0.05,1.,0.05,0.05", "", 10.0),
                "构造温度相关混合硬化解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_temp_combined_parse.inp", text, &model,
                            &spec, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].plastic_temperature_dependent == 1 &&
                  model.materials[0].cyclic_temperature_dependent == 1 &&
                  model.materials[0].plastic_point_count == 4 &&
                  model.materials[0].cyclic_point_count == 4 &&
                  fabs(model.materials[0].cyclic_points[2].temperature -
                       100.0) < 1.0e-12,
              "温度相关 *CYCLIC HARDENING 应保存分段温度数据");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), creep_material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造温度相关蠕变解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_temp_creep_parse.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].creep_temperature_dependent == 1 &&
                  model.materials[0].creep_point_count == 2 &&
                  fabs(model.materials[0].creep_a - 1.0e-4) < 1.0e-15 &&
                  fabs(model.materials[0].creep_points[1].m - 1.0) <
                      1.0e-15,
              "温度相关 *CREEP 应保存多行参数和温度");
    status = ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(resolved.creep_a - 2.0e-4) < 1.0e-15 &&
                  fabs(resolved.creep_n - 3.0) < 1.0e-12 &&
                  fabs(resolved.creep_m - 0.5) < 1.0e-12,
              "蠕变参数副本应对 A、n、m 分别按温度线性插值");
    status = ccx_material_creep_properties(&model.materials[0], -5.0, &a,
                                           &n, &m, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(a - 1.0e-4) < 1.0e-15 && fabs(n - 2.0) < 1.0e-12 &&
                  fabs(m) < 1.0e-15,
              "低于最低温度时应取首个蠕变温度点");
    status = ccx_material_creep_properties(&model.materials[0], 200.0, &a,
                                           &n, &m, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(a - 3.0e-4) < 1.0e-15 && fabs(n - 4.0) < 1.0e-12 &&
                  fabs(m - 1.0) < 1.0e-12,
              "高于最高温度时应取末个蠕变温度点");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                creep_single_temperature, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造单温度点蠕变解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_temp_creep_one.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].creep_temperature_dependent == 1 &&
                  model.materials[0].creep_point_count == 1,
              "带温度列的单行 *CREEP 应作为单点温度数据保存");
    status = ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(resolved.creep_a - 1.0e-3) < 1.0e-15 &&
                  fabs(resolved.creep_n - 2.0) < 1.0e-12 &&
                  fabs(resolved.creep_m) < 1.0e-15,
              "单点温度蠕变数据在任意温度下应保持该点参数");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.,0.\n300.,0.1\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造混用塑性温度列输入失败");
    expect_parse_error("mat_err_plastic_mix.inp", text, "混用",
                       "*PLASTIC 常值和温度相关行混用应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n150.,0.05,100.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造温度段首点应变非零输入失败");
    expect_parse_error("mat_err_plastic_temp_first.inp", text, "第一个",
                       "每个温度段首点应变非零应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.,0.,1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造四字段塑性输入失败");
    expect_parse_error("mat_err_plastic_fields.inp", text, "温度",
                       "*PLASTIC 超过三字段应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
             "*CYCLIC HARDENING\n200.,0.,0.\n300.,0.1\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造混用循环温度列输入失败");
    expect_parse_error("mat_err_cyclic_mix.inp", text, "混用",
                       "*CYCLIC HARDENING 常值和温度相关行混用应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
             "*CYCLIC HARDENING\n200.,0.,100.\n300.,0.1,50.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造温度递减循环输入失败");
    expect_parse_error("mat_err_cyclic_order.inp", text, "递增",
                       "温度相关 *CYCLIC HARDENING 温度递减应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.,0.\n2e-3,1.,0.,100.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造混用蠕变温度列输入失败");
    expect_parse_error("mat_err_creep_mix.inp", text, "混用",
                       "*CREEP 带温度和无温度行混用应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.,0.,0.\n0.,1.,0.,100.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造第二温度点非正 A 输入失败");
    expect_parse_error("mat_err_creep_second_a.inp", text, "A",
                       "温度相关 *CREEP 任一点 A 非正应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.,0.,0.\n2e-3,1.,0.,100.\n3e-3,1.,0.,50.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造温度乱序蠕变输入失败");
    expect_parse_error("mat_err_creep_order.inp", text, "递增",
                       "温度相关 *CREEP 温度乱序应明确报错");
}

/*
 * 测试温度相关塑性、循环硬化和蠕变材料点在单轴状态下的更新结果。
 */
void test_temperature_dependent_material_points(void)
{
    CcxModel model;
    CcxMaterial resolved;
    CcxMaterialHistory history;
    CcxMaterialPointResult result;
    CcxError error;
    double strain[6];
    const double young = 200000.0;
    const double poisson = 0.3;
    const double ep = 0.005;
    double sigma;
    double lateral;
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK,
                "应能创建温度相关塑性材料");
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, young, poisson, &error) ==
                    CCX_OK,
                "应能定义塑性材料弹性常数");
    MAT_REQUIRE(ccx_model_set_plastic_hardening(
                    &model, 0, CCX_PLASTIC_HARDENING_ISOTROPIC, &error) ==
                    CCX_OK,
                "应能设置各向同性硬化");
    MAT_REQUIRE(ccx_model_add_plastic_point_temperature(
                    &model, 0, 200.0, 0.0, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 300.0, 0.1, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 100.0, 0.0, 100.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 200.0, 0.1, 100.0, 1, &error) == CCX_OK,
                "应能加入两温度段塑性硬化数据");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    sigma = 150.0 + 1000.0 * ep;
    memset(strain, 0, sizeof(strain));
    strain[0] = sigma / young + ep;
    lateral = -poisson * sigma / young - 0.5 * ep;
    strain[1] = lateral;
    strain[2] = lateral;
    ccx_material_history_init(&history);
    status = ccx_material_solid_update_step(&resolved, strain, &history, 0.0,
                                            0.0, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-6 &&
                  fabs(result.stress[1]) < 1.0e-6 &&
                  fabs(result.stress[2]) < 1.0e-6,
              "50 度时各向同性塑性单轴应力应等于插值屈服应力");
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep) <
                      1.0e-8 &&
                  fabs(result.history.plastic_strain[0] - ep) < 1.0e-8 &&
                  fabs(result.history.plastic_strain[1] + 0.5 * ep) <
                      1.0e-8,
              "50 度时塑性应变历史应满足单轴不可压缩解析值");
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            MAT_CHECK(fabs(result.tangent[i * 6 + j] -
                           result.tangent[j * 6 + i]) <
                          1.0e-6 *
                              fmax(1.0, fabs(result.tangent[i * 6 + j])),
                      "温度相关塑性切线应对称");
        }
    }
    ccx_error_init(&error);
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &history, 0.0, 0.0, &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "解析") != NULL,
              "未解析温度的材料点塑性更新应明确报错");
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&model, 0, young, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_set_plastic_hardening(
                        &model, 0, CCX_PLASTIC_HARDENING_COMBINED, &error) ==
                        CCX_OK,
                "应能创建温度相关混合硬化材料");
    MAT_REQUIRE(ccx_model_add_plastic_point_temperature(
                    &model, 0, 200.0, 0.0, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 300.0, 0.1, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 100.0, 0.0, 100.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 200.0, 0.1, 100.0, 1, &error) == CCX_OK &&
                    ccx_model_add_cyclic_point_temperature(
                        &model, 0, 200.0, 0.0, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_cyclic_point_temperature(
                        &model, 0, 300.0, 0.1, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_cyclic_point_temperature(
                        &model, 0, 100.0, 0.0, 100.0, 1, &error) == CCX_OK &&
                    ccx_model_add_cyclic_point_temperature(
                        &model, 0, 200.0, 0.1, 100.0, 1, &error) == CCX_OK,
                "应能加入温度相关随动和循环硬化数据");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    sigma = 150.0 + 2000.0 * ep;
    memset(strain, 0, sizeof(strain));
    strain[0] = sigma / young + ep;
    lateral = -poisson * sigma / young - 0.5 * ep;
    strain[1] = lateral;
    strain[2] = lateral;
    ccx_material_history_init(&history);
    status = ccx_material_solid_update_step(&resolved, strain, &history, 0.0,
                                            0.0, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-6 &&
                  fabs(result.stress[1]) < 1.0e-6,
              "50 度时混合硬化单轴应力应等于插值循环与随动曲线之和");
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep) <
                      1.0e-8 &&
                  fabs(result.history.back_stress[0] - 1000.0 * ep * 2.0 /
                                                           3.0) <
                      1.0e-5 &&
                  fabs(result.history.back_stress[1] +
                           1000.0 * ep / 3.0) < 1.0e-5,
              "温度相关混合硬化背应力应符合两段曲线插值结果");
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&model, 0, 1000.0, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_add_creep_point(&model, 0, 1.0e-4, 2.0, 0.0,
                                              0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_creep_point(&model, 0, 3.0e-4, 4.0, 1.0,
                                              100.0, 1, &error) == CCX_OK,
                "应能创建温度相关蠕变材料");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    memset(strain, 0, sizeof(strain));
    sigma = 10.0;
    strain[0] = sigma / 1000.0 + 0.02;
    strain[1] = -poisson * sigma / 1000.0 - 0.01;
    strain[2] = strain[1];
    ccx_material_history_init(&history);
    status = ccx_material_solid_update_step(&resolved, strain, &history, 0.1,
                                            1.0, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[0] - 10.0) < 1.0e-8 &&
                  fabs(result.stress[1]) < 1.0e-8 &&
                  fabs(result.history.equivalent_creep_strain - 0.02) <
                      1.0e-9 &&
                  fabs(result.history.creep_strain[0] - 0.02) < 1.0e-9 &&
                  fabs(result.history.creep_strain[1] + 0.01) < 1.0e-9,
              "50 度插值蠕变参数应给出解析蠕变应变增量");
    ccx_error_init(&error);
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &history, 0.1, 1.0, &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "解析") != NULL,
              "未解析温度的温度相关蠕变材料更新应明确报错");
    ccx_model_free(&model);
}

/*
 * 测试温度相关塑性、蠕变和温度载荷路径的单轴立方体整体解。
 */
void test_temperature_dependent_cubes(void)
{
    static const char *const plastic_temperature_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const plastic_ramp_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*EXPANSION\n0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const creep_temperature_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*CREEP\n1e-3,1.,0.,0.\n3e-3,1.,0.,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    int status;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                plastic_temperature_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造初始温度塑性立方体输入失败");
    status = run_mat_case("mat_temp_plastic_cube.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.displacements[3] - 0.1613) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.08039) < 1.0e-6,
              "初始温度 100 时塑性立方体位移应符合 100 度屈服曲线解析解");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 260.0) < 1.0e-4 &&
                  fabs(result.element_stress[0] - 260.0) < 1.0e-4 &&
                  fabs(result.element_equivalent_plastic_strain[0] - 0.16) <
                      1.0e-6,
              "初始温度 100 时塑性立方体反力、应力和等效塑性应变应正确");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), plastic_ramp_material,
                                "", "", "0.5,1.,0.5,0.5", "", 260.0) &&
                    insert_cube_step_block(text, sizeof(text),
                                           "*TEMPERATURE\nNALL,100.\n") &&
                    switch_cube_static_direct(text, sizeof(text)),
                "构造温度加载塑性立方体输入失败");
    status = run_mat_case("mat_temp_plastic_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.displacements[3] - 0.1613) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.08039) < 1.0e-6 &&
                  fabs(result.element_stress[0] - 260.0) < 1.0e-4,
              "非线性温度加载到 100 度时塑性立方体应与 100 度曲线解析解一致");
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] - 0.16) <
                  1.0e-6,
              "温度加载路径的等效塑性应变应与 100 度屈服曲线一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                creep_temperature_material, amplitude, "",
                                "0.05,1.,0.05,0.05", ",AMPLITUDE=A1",
                                10.0) &&
                    switch_cube_static_direct(text, sizeof(text)),
                "构造温度相关蠕变立方体输入失败");
    status = run_mat_case("mat_temp_creep_cube.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.displacements[3] - 0.04) < 1.0e-7 &&
                  fabs(result.displacements[7] + 0.018) < 1.0e-7,
              "初始温度 100 时蠕变立方体位移应符合插值 A 参数解析解");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 10.0) < 1.0e-5 &&
                  fabs(result.element_stress[0] - 10.0) < 1.0e-5 &&
                  fabs(result.element_strain[0] - 0.04) < 1.0e-7,
              "初始温度 100 时蠕变立方体反力、应力和总应变应符合解析值");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 Norton 蠕变材料点在常应力单轴状态下的应力、蠕变应变和切线。
 */
void test_creep_material_point(void)
{
    CcxModel model;
    CcxModel second_model;
    CcxError error;
    const CcxMaterial *material;
    CcxMaterialHistory history;
    CcxMaterialHistory zero_history;
    CcxMaterialPointResult result;
    double strain[6];
    const double sigma = 10.0;
    const double young = 1000.0;
    const double poisson = 0.3;
    const double a = 1.0e-4;
    const double n = 2.0;
    const double dt = 0.1;
    const double lateral_elastic = -poisson * sigma / young;
    double lambda;
    double time;
    double scale;
    int step;
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK,
                "应能创建蠕变材料");
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, young, poisson, &error) ==
                    CCX_OK,
                "应能定义蠕变材料弹性常数");
    MAT_REQUIRE(ccx_model_set_creep(&model, 0, a, n, 0.0, &error) == CCX_OK,
                "应能定义 Norton 蠕变参数");
    material = &model.materials[0];
    MAT_CHECK(material->creep_defined == 1 &&
                  fabs(material->creep_n - n) < 1.0e-15,
              "材料应保存蠕变参数");
    ccx_material_history_init(&history);
    for (step = 1; step <= 10; ++step) {
        time = (double)step * dt;
        lambda = a * pow(sigma, n) * time;
        memset(strain, 0, sizeof(strain));
        strain[0] = sigma / young + lambda;
        strain[1] = lateral_elastic - 0.5 * lambda;
        strain[2] = strain[1];
        status = ccx_material_solid_update_step(
            material, strain, &history, dt, time, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-8 * sigma,
                  "m=0 常应力蠕变更新应保持轴向应力");
        for (i = 1; i < 6; ++i) {
            MAT_CHECK(fabs(result.stress[i]) < 1.0e-8,
                      "m=0 常应力蠕变更新横向和剪切应力应为零");
        }
        MAT_CHECK(fabs(result.history.creep_strain[0] - lambda) < 1.0e-10 &&
                      fabs(result.history.creep_strain[1] + 0.5 * lambda) <
                          1.0e-10 &&
                      fabs(result.history.creep_strain[2] + 0.5 * lambda) <
                          1.0e-10 &&
                      fabs(result.history.equivalent_creep_strain - lambda) <
                          1.0e-10,
                  "m=0 蠕变应变应为偏量且等效蠕变应变符合 A*sigma^n*t");
        MAT_CHECK(result.plastic == 1, "发生蠕变的材料点应标记非弹性流动");
        history = result.history;
    }
    MAT_CHECK(fabs(history.equivalent_creep_strain - 0.01) < 1.0e-10,
              "总时间 1 的等效蠕变应变应为 0.01");
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(isfinite(result.tangent[i * 6 + j]),
                      "蠕变材料切线应为有限数");
        }
        for (j = i + 1; j < 6; ++j) {
            scale = fmax(1.0, fabs(result.tangent[i * 6 + j]));
            MAT_CHECK(fabs(result.tangent[i * 6 + j] -
                           result.tangent[j * 6 + i]) <= 1.0e-10 * scale,
                      "蠕变材料切线应对称");
        }
    }
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&second_model);
    MAT_REQUIRE(ccx_model_add_material(&second_model, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&second_model, 0, young, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_set_creep(&second_model, 0, a, n, 1.0,
                                        &error) == CCX_OK,
                "应能创建 m=1 蠕变材料");
    material = &second_model.materials[0];
    ccx_material_history_init(&history);
    lambda = 0.0;
    for (step = 1; step <= 10; ++step) {
        time = (double)step * dt;
        lambda += a * pow(sigma, n) * pow(time, 1.0) * dt;
        memset(strain, 0, sizeof(strain));
        strain[0] = sigma / young + lambda;
        strain[1] = lateral_elastic - 0.5 * lambda;
        strain[2] = strain[1];
        status = ccx_material_solid_update_step(
            material, strain, &history, dt, time, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-8 * sigma &&
                      fabs(result.history.equivalent_creep_strain - lambda) <
                          1.0e-10,
                  "m=1 向后欧拉时间硬化蠕变应变应符合递推式");
        history = result.history;
    }
    MAT_CHECK(fabs(history.equivalent_creep_strain - 0.0055) < 1.0e-10,
              "m=1 固定步长总等效蠕变应变应为 0.0055");
    ccx_material_history_init(&zero_history);
    memset(strain, 0, sizeof(strain));
    strain[0] = sigma / young;
    strain[1] = lateral_elastic;
    strain[2] = lateral_elastic;
    status = ccx_material_solid_update_step(
        material, strain, &zero_history, 0.0, 1.0, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.stress[0] - sigma) < 1.0e-8 &&
                  fabs(result.history.equivalent_creep_strain) < 1.0e-15,
              "零时间增量时蠕变材料应只产生弹性响应");
    ccx_model_free(&second_model);
}

/*
 * 测试单轴立方体在 Norton 蠕变下的整体位移、反力和积分点应力。
 */
void test_creep_cube(void)
{
    static const char *const linear_creep =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.,0.\n";
    static const char *const nonlinear_creep =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-4,2.,1.\n";
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    static const char *const truss_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.0\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n0.5,1.\n*CLOAD\n2,1,1.\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    int status;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), linear_creep, amplitude,
                                "", "0.05,1.,0.05,0.05", ",AMPLITUDE=A1",
                                10.0) &&
                    switch_cube_static_direct(text, sizeof(text)),
                "构造线性蠕变立方体输入失败");
    status = run_mat_case("mat_creep_cube.inp", text, &model, &spec, &result,
                          &error);
    MAT_REQUIRE(status == CCX_OK, "线性蠕变立方体应求解成功");
    MAT_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1 &&
                  result.increment_count == 20,
              "蠕变立方体应走材料非线性增量路径并完成 20 个固定增量");
    MAT_CHECK(fabs(result.displacements[3] - 0.02) < 1.0e-7 &&
                  fabs(result.displacements[7] + 0.008) < 1.0e-7,
              "线性蠕变立方体轴向和横向位移应符合 A*sigma*t 解析解");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 10.0) < 1.0e-5,
              "线性蠕变立方体反力应与外载荷平衡");
    MAT_CHECK(fabs(result.element_stress[0] - 10.0) < 1.0e-5 &&
                  fabs(result.element_strain[0] - 0.02) < 1.0e-7,
              "线性蠕变立方体积分点应力和总应变应符合解析值");
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0]) < 1.0e-12 &&
                  fabs(result.element_plastic_strain[0]) < 1.0e-12,
              "蠕变不应写入塑性应变输出数组");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), nonlinear_creep,
                                amplitude, "", "0.05,1.,0.05,0.05",
                                ",AMPLITUDE=A1", 10.0) &&
                    switch_cube_static_direct(text, sizeof(text)),
                "构造非线性蠕变立方体输入失败");
    status = run_mat_case("mat_creep_cube_nl.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "非线性蠕变立方体应求解成功");
    MAT_CHECK(fabs(result.displacements[3] - 0.01525) < 1.0e-7 &&
                  fabs(result.displacements[7] + 0.005625) < 1.0e-7,
              "n=2、m=1 蠕变立方体位移应符合向后欧拉时间硬化解析值");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 10.0) < 1.0e-5 &&
                  fabs(result.element_stress[0] - 10.0) < 1.0e-5,
              "非线性蠕变立方体反力和应力应保持平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_mat_case("mat_creep_truss.inp", truss_input, &model,
                            &spec, &error);
    MAT_REQUIRE(status == CCX_OK, "桁架蠕变输入应解析成功");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "三维实体") != NULL,
              "蠕变材料用于非三维实体应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

