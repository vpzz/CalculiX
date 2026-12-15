#include "test_material_common.h"

/*
 * 测试 J2 硬化曲线插值、单轴加载-卸载-再加载和一致切线。
 */
void test_material_point_j2(void)
{
    CcxModel model;
    CcxModel perfect_model;
    CcxError error;
    const CcxMaterial *material;
    const CcxMaterial *perfect;
    CcxMaterialHistory history;
    CcxMaterialHistory zero_history;
    CcxMaterialPointResult result;
    CcxMaterialPointResult plus;
    CcxMaterialPointResult minus;
    double strain[6];
    double perturbed[6];
    double yield;
    double slope;
    double ep1;
    double ep2;
    double ep3;
    double sigma1;
    double sigma2;
    double sigma3;
    double elastic_stress;
    double h;
    double derivative;
    double tolerance;
    int i;
    int j;
    int status;
    double shear_strain[6] = {0.02, -0.005, -0.005, 0.015, 0.003, -0.002};
    CcxMaterialPointResult shear_result;

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK,
                "应能创建塑性材料");
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, 200000.0, 0.3, &error) ==
                    CCX_OK,
                "应能定义塑性材料弹性常数");
    MAT_REQUIRE(ccx_model_add_plastic_point(&model, 0, 200.0, 0.0, &error) ==
                    CCX_OK,
                "应能定义塑性曲线首点");
    MAT_REQUIRE(ccx_model_add_plastic_point(&model, 0, 300.0, 0.1, &error) ==
                    CCX_OK,
                "应能定义塑性曲线第二点");
    material = &model.materials[0];
    MAT_CHECK(material->plastic_defined == 1 &&
                  material->plastic_point_count == 2,
              "塑性材料应保存硬化曲线");
    MAT_REQUIRE(ccx_material_yield_stress(material, 0.05, &yield, &slope,
                                         &error) == CCX_OK,
                "硬化曲线插值应成功");
    MAT_CHECK(fabs(yield - 250.0) < 1.0e-10 &&
                  fabs(slope - 1000.0) < 1.0e-10,
              "硬化曲线中点插值应为 250，斜率应为 1000");
    MAT_REQUIRE(ccx_material_yield_stress(material, 0.2, &yield, &slope,
                                         &error) == CCX_OK,
                "硬化曲线外推应成功");
    MAT_CHECK(fabs(yield - 400.0) < 1.0e-10 &&
                  fabs(slope - 1000.0) < 1.0e-10,
              "超过末点后应按最后一段斜率线性外推");
    ccx_error_init(&error);
    ccx_model_init(&perfect_model);
    MAT_REQUIRE(ccx_model_add_material(&perfect_model, "P", &error) == CCX_OK &&
                    ccx_model_set_elastic(&perfect_model, 0, 100000.0, 0.3,
                                          &error) == CCX_OK &&
                    ccx_model_add_plastic_point(&perfect_model, 0, 150.0, 0.0,
                                                &error) == CCX_OK,
                "应能建立单点理想塑性材料");
    perfect = &perfect_model.materials[0];
    MAT_REQUIRE(ccx_material_yield_stress(perfect, 50.0, &yield, &slope,
                                          &error) == CCX_OK,
                "单点理想塑性曲线应可查询");
    MAT_CHECK(fabs(yield - 150.0) < 1.0e-12 && slope == 0.0,
              "单点硬化曲线应给出常屈服应力和零硬化斜率");

    MAT_REQUIRE(uniaxial_plastic_state(material, 0.04, 200000.0, &ep1,
                                       &sigma1),
                "应能求轴向应变 0.04 对应的塑性状态");
    MAT_CHECK(fabs(ep1 - (0.04 - 0.001) / 1.005) < 1.0e-12 &&
                  fabs(sigma1 - (200.0 + 1000.0 * ep1)) < 1.0e-9,
              "轴向应变 0.04 的解析塑性应变和应力应正确");
    ccx_material_history_init(&zero_history);
    fill_uniaxial_strain(0.04, ep1, sigma1, 200000.0, 0.3, strain);
    status = ccx_material_solid_update(material, strain, &zero_history,
                                       &result, &error);
    MAT_REQUIRE(status == CCX_OK, "首次塑性加载更新应成功");
    MAT_CHECK(result.plastic == 1 &&
                  fabs(result.stress[0] - sigma1) < 1.0e-8 &&
                  fabs(result.stress[1]) < 1.0e-7 &&
                  fabs(result.stress[2]) < 1.0e-7,
              "首次加载应得到单轴屈服应力和零横向应力");
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep1) < 1.0e-10 &&
                  fabs(result.history.plastic_strain[0] - ep1) < 1.0e-10 &&
                  fabs(result.history.plastic_strain[1] + 0.5 * ep1) < 1.0e-10 &&
                  fabs(result.history.plastic_strain[2] + 0.5 * ep1) < 1.0e-10,
              "首次加载的等效塑性应变和不可压缩塑性应变应正确");
    history = result.history;

    MAT_REQUIRE(uniaxial_plastic_state(material, 0.06, 200000.0, &ep2,
                                       &sigma2),
                "应能求轴向应变 0.06 对应的塑性状态");
    fill_uniaxial_strain(0.06, ep2, sigma2, 200000.0, 0.3, strain);
    status = ccx_material_solid_update(material, strain, &history, &result,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, "继续塑性加载更新应成功");
    MAT_CHECK(result.plastic == 1 && ep2 > ep1 &&
                  fabs(result.stress[0] - sigma2) < 1.0e-8 &&
                  fabs(result.history.equivalent_plastic_strain - ep2) < 1.0e-10,
              "继续加载应增加塑性应变并保持单轴屈服");
    history = result.history;

    elastic_stress = 200000.0 * 0.0005;
    fill_uniaxial_strain(ep2 + 0.0005, ep2, elastic_stress, 200000.0, 0.3,
                         strain);
    status = ccx_material_solid_update(material, strain, &history, &result,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, "塑性后弹性卸载更新应成功");
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.stress[0] - elastic_stress) < 1.0e-8 &&
                  fabs(result.stress[1]) < 1.0e-7 &&
                  fabs(result.history.equivalent_plastic_strain - ep2) < 1.0e-12,
              "弹性卸载应保持塑性历史并得到线弹性应力");
    MAT_CHECK(memcmp(result.history.plastic_strain,
                     history.plastic_strain,
                     sizeof(result.history.plastic_strain)) == 0,
              "弹性卸载不应改变塑性应变张量");

    fill_uniaxial_strain(ep2, ep2, 0.0, 200000.0, 0.3, strain);
    status = ccx_material_solid_update(material, strain, &history, &result,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, "卸载到零应力更新应成功");
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.stress[0]) < 1.0e-8 &&
                  fabs(result.history.equivalent_plastic_strain - ep2) < 1.0e-12,
              "卸载到零应力后应力和塑性应变应满足解析关系");
    MAT_CHECK(fabs(strain[0] - ep2) < 1.0e-14 &&
                  fabs(strain[1] + 0.5 * ep2) < 1.0e-14,
              "零应力状态应保留轴向塑性伸长和横向塑性收缩");

    fill_uniaxial_strain(0.059, ep2, 200000.0 * (0.059 - ep2), 200000.0, 0.3,
                         strain);
    status = ccx_material_solid_update(material, strain, &history, &result,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, "再加载弹性段更新应成功");
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.stress[0] - 200000.0 * (0.059 - ep2)) < 1.0e-8 &&
                  fabs(result.history.equivalent_plastic_strain - ep2) < 1.0e-12,
              "再加载未超过历史峰值时应保持弹性并恢复应力");

    MAT_REQUIRE(uniaxial_plastic_state(material, 0.07, 200000.0, &ep3,
                                       &sigma3),
                "应能求再加载超过峰值后的塑性状态");
    fill_uniaxial_strain(0.07, ep3, sigma3, 200000.0, 0.3, strain);
    status = ccx_material_solid_update(material, strain, &history, &result,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, "再加载塑性段更新应成功");
    MAT_CHECK(result.plastic == 1 && ep3 > ep2 &&
                  fabs(result.stress[0] - sigma3) < 1.0e-8 &&
                  fabs(result.history.equivalent_plastic_strain - ep3) < 1.0e-10,
              "再加载超过峰值后应重新屈服并增加塑性应变");

    status = ccx_material_solid_update(material, shear_strain, &zero_history,
                                       &shear_result, &error);
    MAT_REQUIRE(status == CCX_OK, "非比例塑性状态更新应成功");
    MAT_REQUIRE(shear_result.plastic == 1, "所选非比例应变应进入塑性");
    h = 1.0e-7;
    for (j = 0; j < 6; ++j) {
        memcpy(perturbed, shear_strain, sizeof(perturbed));
        perturbed[j] += h;
        status = ccx_material_solid_update(material, perturbed, &zero_history,
                                           &plus, &error);
        MAT_REQUIRE(status == CCX_OK, "切线正向扰动更新应成功");
        memcpy(perturbed, shear_strain, sizeof(perturbed));
        perturbed[j] -= h;
        status = ccx_material_solid_update(material, perturbed, &zero_history,
                                           &minus, &error);
        MAT_REQUIRE(status == CCX_OK, "切线反向扰动更新应成功");
        for (i = 0; i < 6; ++i) {
            derivative = (plus.stress[i] - minus.stress[i]) / (2.0 * h);
            tolerance = 1.0e-5 *
                            fmax(1.0, fabs(shear_result.tangent[i * 6 + j])) +
                        1.0e-6;
            MAT_CHECK(fabs(derivative - shear_result.tangent[i * 6 + j]) <
                          tolerance,
                      "J2 一致切线应与应力中心差分一致");
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            MAT_CHECK(fabs(shear_result.tangent[i * 6 + j] -
                           shear_result.tangent[j * 6 + i]) <
                          1.0e-6 *
                              fmax(1.0, fabs(shear_result.tangent[i * 6 + j])),
                      "J2 一致切线应对称");
        }
    }
    ccx_model_free(&perfect_model);
    ccx_model_free(&model);
}

/*
 * 测试 Neo-Hooke 超弹性小应变切线极限、应力对称性和有限变形计算。
 */
void test_material_point_neo_hooke(void)
{
    CcxModel model;
    CcxError error;
    const CcxMaterial *material;
    double deformation[3][3] = {{1.0, 0.0, 0.0},
                                {0.0, 1.0, 0.0},
                                {0.0, 0.0, 1.0}};
    double stress[6];
    double tangent[36];
    double shear = 100.0;
    double bulk = 2000.0;
    double lambda = bulk - (2.0 / 3.0) * shear;
    double expected;
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "H", &error) == CCX_OK,
                "应能创建超弹性材料");
    MAT_REQUIRE(ccx_model_set_hyperelastic_neo_hooke(&model, 0, 50.0, 0.001,
                                                     &error) == CCX_OK,
                "应能定义 Neo-Hooke 参数");
    material = &model.materials[0];
    MAT_CHECK(material->hyperelastic_defined == 1 &&
                  material->elastic_defined == 0 &&
                  material->hyperelastic_model == 1,
              "Neo-Hooke 材料标志应正确");
    status = ccx_neo_hooke_stress_tangent(material, deformation, stress,
                                          tangent, &error);
    MAT_REQUIRE(status == CCX_OK, "单位变形下 Neo-Hooke 更新应成功");
    for (i = 0; i < 6; ++i) {
        MAT_CHECK(fabs(stress[i]) < 1.0e-10,
                  "单位变形下 Neo-Hooke 应力应为零");
    }
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            if (i < 3 && j < 3) {
                expected = (i == j) ? lambda + 2.0 * shear : lambda;
            } else if (i >= 3 && j >= 3) {
                expected = (i == j) ? shear : 0.0;
            } else {
                expected = 0.0;
            }
            MAT_CHECK(fabs(tangent[i * 6 + j] - expected) <
                          1.0e-5 * fmax(1.0, fabs(expected)),
                      "单位变形下 Neo-Hooke 切线应等于小应变各向同性弹性矩阵");
        }
    }
    deformation[0][0] = 1.05;
    deformation[1][1] = 0.98;
    deformation[2][2] = 1.01;
    deformation[0][1] = 0.01;
    status = ccx_neo_hooke_stress_tangent(material, deformation, stress,
                                          tangent, &error);
    MAT_REQUIRE(status == CCX_OK, "有限变形下 Neo-Hooke 更新应成功");
    for (i = 0; i < 6; ++i) {
        MAT_CHECK(isfinite(stress[i]), "有限变形 Neo-Hooke 应力应为有限数");
    }
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            MAT_CHECK(fabs(tangent[i * 6 + j] - tangent[j * 6 + i]) <
                          1.0e-6 * fmax(1.0, fabs(tangent[i * 6 + j])),
                      "Neo-Hooke 材料切线应对称");
        }
    }
    ccx_model_free(&model);
}

/*
 * 测试 Mooney-Rivlin、Yeoh 和 Arruda-Boyce 材料在单位变形处的线弹性切线和
 * 有限变形应力计算。
 */
void test_material_point_hyperelastic_models(void)
{
    struct HyperCase {
        int model;
        double parameters[6];
        int count;
        const char *name;
    };
    static const struct HyperCase cases[] = {
        {1, {50.0, 0.001, 0.0, 0.0, 0.0, 0.0}, 2, "Neo-Hooke"},
        {2, {30.0, 20.0, 0.001, 0.0, 0.0, 0.0}, 3, "Mooney-Rivlin"},
        {3, {50.0, 10.0, 5.0, 0.001, 0.002, 0.003}, 6, "Yeoh"},
        {4, {100.0, 1000.0, 0.001, 0.0, 0.0, 0.0}, 3, "Arruda-Boyce"}
    };
    CcxModel model;
    CcxError error;
    const CcxMaterial *material;
    double deformation[3][3] = {{1.0, 0.0, 0.0},
                                {0.0, 1.0, 0.0},
                                {0.0, 0.0, 1.0}};
    double shear = 100.0;
    double bulk = 2000.0;
    double lambda = bulk - (2.0 / 3.0) * shear;
    double stress[6];
    double tangent[36];
    double expected;
    size_t c;
    int i;
    int j;
    int status;

    for (c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c) {
        ccx_error_init(&error);
        ccx_model_init(&model);
        MAT_REQUIRE(ccx_model_add_material(&model, "H", &error) == CCX_OK,
                    "应能创建超弹性材料");
        status = ccx_model_set_hyperelastic(&model, 0, cases[c].model,
                                            cases[c].parameters,
                                            cases[c].count, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        material = &model.materials[0];
        status = ccx_neo_hooke_stress_tangent(material, deformation, stress,
                                              tangent, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 6; ++i) {
            MAT_CHECK(fabs(stress[i]) < 1.0e-10,
                      "单位变形下超弹性应力应为零");
        }
        for (i = 0; i < 6; ++i) {
            for (j = 0; j < 6; ++j) {
                if (i < 3 && j < 3) {
                    expected = (i == j) ? lambda + 2.0 * shear : lambda;
                } else if (i >= 3 && j >= 3) {
                    expected = (i == j) ? shear : 0.0;
                } else {
                    expected = 0.0;
                }
                MAT_CHECK(fabs(tangent[i * 6 + j] - expected) <
                              5.0e-5 * fmax(1.0, fabs(expected)),
                          "单位变形切线应等于初始线弹性矩阵");
            }
        }
        deformation[0][0] = 1.05;
        deformation[1][1] = 0.98;
        deformation[2][2] = 1.01;
        deformation[0][1] = 0.01;
        deformation[1][0] = 0.01;
        status = ccx_neo_hooke_stress_tangent(material, deformation, stress,
                                              tangent, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 6; ++i) {
            MAT_CHECK(isfinite(stress[i]),
                      "有限变形超弹性应力应为有限数");
        }
        for (i = 0; i < 6; ++i) {
            for (j = i + 1; j < 6; ++j) {
                MAT_CHECK(fabs(tangent[i * 6 + j] - tangent[j * 6 + i]) <
                              1.0e-6 *
                                  fmax(1.0, fabs(tangent[i * 6 + j])),
                          "超弹性材料切线应对称");
            }
        }
        deformation[0][0] = 1.0;
        deformation[1][1] = 1.0;
        deformation[2][2] = 1.0;
        deformation[0][1] = 0.0;
        deformation[1][0] = 0.0;
        ccx_model_free(&model);
    }
}

/*
 * 测试 J2 随动和混合硬化材料点的单轴循环加载解析解、背应力和切线。
 * 随动硬化使用 R=200、H=1000；混合硬化使用随动斜率 2000 和各向同性
 * 斜率 1000；两者均与分段解析状态逐步比较。
 */
void test_material_point_kinematic_combined(void)
{
    static const double kinematic_stresses[] = {
        0.0, 100.0, 190.0, 210.0, 260.0, 250.0, 200.0,
        -100.0, -160.0, -260.0, 0.0};
    static const double combined_stresses[] = {
        0.0, 100.0, 190.0, 210.0, 260.0, 250.0, 0.0,
        -100.0, -170.0, -190.0, -220.0, -260.0, 0.0};
    CcxModel model;
    CcxError error;
    const CcxMaterial *material;
    CcxMaterialHistory history;
    CcxMaterialHistory zero_history;
    CcxMaterialPointResult result;
    double strain[6];
    double p = 0.0;
    double ep = 0.0;
    double back = 0.0;
    double radius;
    double relative;
    double increment;
    double h;
    double perturbed[6];
    CcxMaterialPointResult plus_result;
    CcxMaterialPointResult minus_result;
    double derivative;
    int combined;
    int case_index;
    size_t index;
    size_t count;
    int i;
    int j;
    int status;

    for (case_index = 0; case_index < 2; ++case_index) {
        const double *stresses;

        combined = case_index;
        if (combined) {
            stresses = combined_stresses;
            count = sizeof(combined_stresses) /
                    sizeof(combined_stresses[0]);
        } else {
            stresses = kinematic_stresses;
            count = sizeof(kinematic_stresses) /
                    sizeof(kinematic_stresses[0]);
        }
        ccx_error_init(&error);
        MAT_REQUIRE(build_hardening_material(&model, combined, &error) ==
                        CCX_OK,
                    "构造随动或混合硬化材料失败");
        material = &model.materials[0];
        MAT_CHECK(material->plastic_hardening ==
                      (combined ? CCX_PLASTIC_HARDENING_COMBINED
                                : CCX_PLASTIC_HARDENING_KINEMATIC),
                  "材料应保存正确的硬化类型标志");
        ccx_material_history_init(&zero_history);
        history = zero_history;
        p = 0.0;
        ep = 0.0;
        back = 0.0;
        for (index = 0; index < count; ++index) {
            double sigma = stresses[index];
            double expected_ep = ep;
            double expected_p = p;
            double expected_back = back;
            int expected_plastic = 0;

            if (combined) {
                radius = 200.0 + 1000.0 * ep;
                relative = sigma - back;
                if (fabs(relative) > radius + 1.0e-12) {
                    if (relative > 0.0) {
                        increment = (sigma - back - radius) / 3000.0;
                        p += increment;
                        ep += increment;
                        back += 2000.0 * increment;
                    } else {
                        increment = (sigma - back + radius) / 3000.0;
                        p += increment;
                        ep -= increment;
                        back += 2000.0 * increment;
                    }
                    expected_plastic = 1;
                }
            } else {
                radius = 200.0;
                relative = sigma - back;
                if (fabs(relative) > radius + 1.0e-12) {
                    if (relative > 0.0) {
                        increment = (sigma - back - radius) / 1000.0;
                        p += increment;
                        ep += increment;
                        back += 1000.0 * increment;
                    } else {
                        increment = (sigma - back + radius) / 1000.0;
                        p += increment;
                        ep -= increment;
                        back += 1000.0 * increment;
                    }
                    expected_plastic = 1;
                }
            }
            expected_ep = ep;
            expected_p = p;
            expected_back = back;
            memset(strain, 0, sizeof(strain));
            strain[0] = sigma / 200000.0 + p;
            strain[1] = -0.3 * sigma / 200000.0 - 0.5 * p;
            strain[2] = strain[1];
            status = ccx_material_solid_update(material, strain, &history,
                                               &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            MAT_CHECK(result.plastic == expected_plastic,
                      "随动/混合硬化的塑性标志应与解析状态一致");
            MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-7 &&
                          fabs(result.stress[1]) < 1.0e-6 &&
                          fabs(result.stress[2]) < 1.0e-6,
                      "随动/混合硬化的单轴应力应与解析解一致");
            MAT_CHECK(fabs(result.history.plastic_strain[0] - expected_p) <
                          1.0e-8 &&
                          fabs(result.history.plastic_strain[1] +
                               0.5 * expected_p) < 1.0e-8 &&
                          fabs(result.history.equivalent_plastic_strain -
                               expected_ep) < 1.0e-8,
                      "随动/混合硬化的塑性应变和累积塑性应变应与解析解一致");
            MAT_CHECK(fabs(result.history.back_stress[0] -
                           (2.0 / 3.0) * expected_back) < 1.0e-6 &&
                          fabs(result.history.back_stress[1] +
                               (1.0 / 3.0) * expected_back) < 1.0e-6 &&
                          fabs(result.history.back_stress[2] +
                               (1.0 / 3.0) * expected_back) < 1.0e-6,
                      "随动/混合硬化的背应力张量应与解析轴向背应力一致");
            if (expected_plastic) {
                for (i = 0; i < 6; ++i) {
                    for (j = i + 1; j < 6; ++j) {
                        MAT_CHECK(fabs(result.tangent[i * 6 + j] -
                                       result.tangent[j * 6 + i]) <
                                      1.0e-4 *
                                          fmax(1.0,
                                               fabs(result.tangent[i * 6 + j])),
                                  "随动/混合硬化切线应对称");
                    }
                }
            }
            if (expected_plastic && index == 4) {
                h = 1.0e-6;
                for (j = 0; j < 6; ++j) {
                    memcpy(perturbed, strain, sizeof(perturbed));
                    perturbed[j] += h;
                    status = ccx_material_solid_update(
                        material, perturbed, &history, &plus_result,
                        &error);
                    MAT_REQUIRE(status == CCX_OK, error.message);
                    memcpy(perturbed, strain, sizeof(perturbed));
                    perturbed[j] -= h;
                    status = ccx_material_solid_update(
                        material, perturbed, &history, &minus_result,
                        &error);
                    MAT_REQUIRE(status == CCX_OK, error.message);
                    for (i = 0; i < 6; ++i) {
                        derivative =
                            (plus_result.stress[i] -
                             minus_result.stress[i]) /
                            (2.0 * h);
                        MAT_CHECK(fabs(derivative -
                                       result.tangent[i * 6 + j]) <
                                      1.0e-3 *
                                          fmax(1.0,
                                               fabs(result.tangent[i * 6 + j])),
                                  "随动/混合硬化切线应与应力中心差分一致");
                    }
                }
            }
            history = result.history;
        }
        ccx_model_free(&model);
    }
}

/*
 * 测试小应变 J2 塑性立方体的单调加载、卸载和再加载以及结果文件输出。
 */
void test_plastic_cube_cycle(void)
{
    static const char *const j2_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    static const char *const unload_amplitude =
        "*AMPLITUDE,NAME=A2\n0.,0.,0.4,1.\n0.7,0.,1.,0.\n";
    static const char *const cycle_amplitude =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.\n0.7,0.,1.,1.\n";
    char text[8192];
    char base[1024];
    char path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected_ep = 0.06;
    double reaction_sum;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int status;
    int ip;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造单调塑性立方体输入失败");
    status = run_mat_case("mat_plastic_monotonic.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "单调塑性立方体应求解成功");
    check_plastic_cube_peak(&result);
    MAT_CHECK(result.increment_count >= 10 &&
                  result.iteration_count > 0 &&
                  result.max_free_residual < 1.0e-6,
              "单调塑性求解应完成多个增量并满足残差要求");
    snprintf(base, sizeof(base), "%s/mat_plastic_out", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_CHECK(status == CCX_OK, "材料非线性结果文件应能写出");
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "displacements"),
              "材料非线性 DAT 应包含位移表");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, "DISP"),
              "材料非线性 FRD 应包含位移结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material,
                                unload_amplitude, "",
                                "0.05,1.,1e-6,0.05", ",AMPLITUDE=A2", 260.0),
                "构造卸载塑性立方体输入失败");
    status = run_mat_case("mat_plastic_unload.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "塑性立方体卸载应求解成功");
    MAT_CHECK(fabs(result.displacements[3] - 0.06) < 1.0e-7 &&
                  fabs(result.displacements[7] + 0.03) < 1.0e-7,
              "卸载到零载荷后应保留轴向 0.06 和横向 -0.03 的残余变形");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum) < 1.0e-5,
              "卸载后固定面反力总和应为零");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(fabs(result.element_stress[ip * 6]) < 1.0e-5 &&
                      fabs(result.element_equivalent_plastic_strain[ip] -
                           expected_ep) < 1.0e-7,
                  "卸载后应力应接近零且塑性应变保持峰值");
    }
    MAT_CHECK(result.increment_count >= 14 &&
                  result.max_free_residual < 1.0e-6,
              "振幅转折点不应被跳过且卸载解应满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material,
                                cycle_amplitude, "",
                                "0.05,1.,1e-6,0.05", ",AMPLITUDE=A1", 260.0),
                "构造加载-卸载-再加载塑性输入失败");
    status = run_mat_case("mat_plastic_cycle.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "塑性立方体加载-卸载-再加载应求解成功");
    check_plastic_cube_peak(&result);
    MAT_CHECK(result.increment_count >= 14 &&
                  result.max_free_residual < 1.0e-6,
              "循环载荷求解应经过全部振幅转折点并满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试启用 NLGEOM 时总拉格朗日 J2 塑性立方体的收敛和结果。
 */
void test_plastic_cube_nlgeom(void)
{
    static const char *const j2_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int status;
    int ip;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material, "", ",NLGEOM",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造大变形塑性立方体输入失败");
    status = run_mat_case("mat_plastic_cube_nlgeom.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "大变形塑性立方体应求解成功");
    MAT_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "大变形塑性结果应标记非线性并满足残差要求");
    MAT_CHECK(fabs(result.displacements[3] - 0.04814002) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.02470652) < 1.0e-6,
              "大变形塑性位移应与试算基线一致");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 260.0) < 1.0e-5,
              "大变形塑性固定面反力总和应平衡 260 的拉力");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(result.element_stress[ip * 6] > 260.0 &&
                      fabs(result.element_stress[ip * 6 + 1]) < 1.0e-5 &&
                      result.element_equivalent_plastic_strain[ip] > 0.04,
                  "大变形塑性积分点应给出正塑性应变和单轴 Cauchy 应力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 Neo-Hooke 超弹性立方体的小变形线弹性极限和有限变形结果。
 */
void test_hyperelastic_cube(void)
{
    static const char *const hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double shear = 100.0;
    double bulk = 2000.0;
    double young = 9.0 * bulk * shear / (3.0 * bulk + shear);
    double poisson = (3.0 * bulk - 2.0 * shear) /
                     (2.0 * (3.0 * bulk + shear));
    double small_load = 0.001;
    double reaction_sum;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int status;
    int ip;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), hyper_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", small_load),
                "构造小载荷超弹性立方体输入失败");
    status = run_mat_case("mat_hyper_small.inp", text, &model, &spec, &result,
                          &error);
    MAT_REQUIRE(status == CCX_OK, "小载荷 Neo-Hooke 立方体应求解成功");
    MAT_CHECK(fabs(result.displacements[3] - small_load / young) <=
                  1.0e-5 * (small_load / young),
              "小载荷 Neo-Hooke 轴向位移应与等效线弹性一致");
    MAT_CHECK(fabs(result.displacements[7] + poisson * small_load / young) <=
                  1.0e-5 * (poisson * small_load / young),
              "小载荷 Neo-Hooke 横向位移应与等效线弹性泊松收缩一致");
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  fabs(result.element_equivalent_plastic_strain[0]) < 1.0e-14,
              "超弹性结果应标记材料非线性且无塑性应变");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), hyper_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造有限变形超弹性立方体输入失败");
    status = run_mat_case("mat_hyper_large.inp", text, &model, &spec, &result,
                          &error);
    MAT_REQUIRE(status == CCX_OK, "有限变形 Neo-Hooke 立方体应求解成功");
    MAT_CHECK(fabs(result.displacements[3] - 0.07266893) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.03274844) < 1.0e-6,
              "有限变形 Neo-Hooke 位移应与试算基线一致");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 20.0) < 1.0e-5 &&
                  result.max_free_residual < 1.0e-6,
              "有限变形超弹性反力应平衡外载荷并满足残差要求");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(fabs(result.element_stress[ip * 6] - 21.37721) < 1.0e-4 &&
                      fabs(result.element_stress[ip * 6 + 1]) < 1.0e-5,
                  "有限变形超弹性积分点 Cauchy 应力应与试算基线一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const char *const other_materials[] = {
            "*MATERIAL,NAME=M\n*HYPERELASTIC,MOONEY-RIVLIN\n"
            "30.,20.,0.001\n",
            "*MATERIAL,NAME=M\n*HYPERELASTIC,YEOH\n"
            "50.,10.,5.,0.001,0.002,0.003\n",
            "*MATERIAL,NAME=M\n*HYPERELASTIC,ARRUDA-BOYCE\n"
            "100.,1000.,0.001\n",
            "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=1\n"
            "100.,2.,0.001\n",
            "*MATERIAL,NAME=M\n*HYPERELASTIC,POLYNOMIAL,N=2\n"
            "30.,20.,0.,0.,0.,0.001,0.002\n",
            "*MATERIAL,NAME=M\n"
            "*HYPERELASTIC,REDUCED POLYNOMIAL,N=2\n"
            "50.,0.,0.001,0.002\n",
            "*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
            "60.,2.,40.,2.,0.47540983606557374,0.47540983606557374\n"
        };
        size_t m;

        for (m = 0; m < sizeof(other_materials) /
                            sizeof(other_materials[0]); ++m) {
            MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                        other_materials[m], "",
                                        ",NLGEOM", "0.1,1.,1e-6,0.1", "",
                                        small_load),
                        "构造扩展超弹性小载荷输入失败");
            status = run_mat_case("mat_hyper_other_small.inp", text, &model,
                                  &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK,
                        "扩展超弹性小载荷立方体应求解成功");
            MAT_CHECK(fabs(result.displacements[3] - small_load / young) <=
                          2.0e-5 * (small_load / young),
                      "扩展超弹性小载荷位移应与等效线弹性一致");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 测试随动和混合硬化立方体的整体非线性静力求解与结果。
 */
void test_plastic_cube_hardening(void)
{
    static const char *const kinematic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=KINEMATIC\n200.,0.\n300.,0.1\n";
    static const char *const combined_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
        "*CYCLIC HARDENING\n200.,0.\n300.,0.1\n";
    static const char *const reverse_amplitude =
        "*AMPLITUDE,NAME=AK\n0.,0.,0.4,1.,0.6,0.,0.8,-1.,1.,-1.\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int status;
    int ip;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), kinematic_material,
                                reverse_amplitude, "",
                                "0.05,1.,1e-6,0.05", ",AMPLITUDE=AK", 260.0),
                "构造随动硬化循环立方体输入失败");
    status = run_mat_case("mat_kinematic_cube.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  fabs(result.displacements[3] + 0.0613) < 1.0e-6 &&
                  fabs(result.displacements[7] - 0.03039) < 1.0e-6,
              "随动硬化反向加载后的位移应符合解析解");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum - 260.0) < 1.0e-4 &&
                  result.max_free_residual < 1.0e-6,
              "随动硬化反向加载反力应平衡 -260 载荷并满足残差");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(fabs(result.element_stress[ip * 6] + 260.0) < 1.0e-4 &&
                      fabs(result.element_equivalent_plastic_strain[ip] -
                           0.18) < 1.0e-5 &&
                      fabs(result.element_plastic_strain[ip * 6] + 0.06) <
                          1.0e-5,
                  "随动硬化积分点应给出反向应力和累积塑性应变 0.18");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), combined_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造混合硬化单调立方体输入失败");
    status = run_mat_case("mat_combined_cube.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  fabs(result.displacements[3] - 0.0213) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.01039) < 1.0e-6,
              "混合硬化单调加载位移应符合解析解");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(fabs(result.element_stress[ip * 6] - 260.0) < 1.0e-4 &&
                      fabs(result.element_equivalent_plastic_strain[ip] -
                           0.02) < 1.0e-5,
                  "混合硬化积分点应给出应力 260 和塑性应变 0.02");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 *EL PRINT 的 PEEQ 输出请求及 .dat 等效塑性应变块。
 */
void test_peeq_print(void)
{
    static const char *const j2_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    static const char *const old_block =
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    static const char *const new_block =
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n*END STEP\n";
    char text[8192];
    char base[1024];
    char path[1200];
    char *position;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造 PEEQ 输出输入失败");
    position = strstr(text, old_block);
    MAT_REQUIRE(position != NULL, "应能找到原 EL PRINT 块");
    memmove(position + strlen(new_block),
            position + strlen(old_block),
            strlen(position + strlen(old_block)) + 1);
    memcpy(position, new_block, strlen(new_block));
    status = run_mat_case("mat_peeq_print.inp", text, &model, &spec, &result,
                          &error);
    MAT_REQUIRE(status == CCX_OK, "PEEQ 打印算例应求解成功");
    MAT_CHECK(spec.el_print_peeq == 1, "应解析 *EL PRINT 的 PEEQ 请求");
    snprintf(base, sizeof(base), "%s/mat_peeq_out", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, "PEEQ 结果文件应能写出");
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "equivalent plastic strain"),
              "DAT 应包含等效塑性应变块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *EL FILE,PEEQ 的 FRD 标量块：塑性立方体节点值与结果数组一致，
 * 线性弹性立方体输出零。
 */
void test_peeq_file_output(void)
{
    static const char *const plastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    static const char *const elastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";
    static const char *const old_tail =
        "*NODE PRINT,NSET=NALL\nU,RF\n*NODE FILE\nU\n"
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    static const char *const plastic_tail =
        "*NODE PRINT,NSET=NALL\nU,RF\n*NODE FILE\nU\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n*EL FILE\nS,E,PEEQ\n*END STEP\n";
    static const char *const linear_tail =
        "*NODE PRINT,NSET=NALL\nU,RF\n*NODE FILE\nU\n"
        "*EL FILE\nPEEQ\n*END STEP\n";
    char text[8192];
    char base[1024];
    char path[1100];
    char *position;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double values[8];
    size_t i;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), plastic_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造塑性 PEEQ 文件输出输入失败");
    position = strstr(text, old_tail);
    MAT_REQUIRE(position != NULL, "应能找到塑性立方体输出块");
    snprintf(position, sizeof(text) - (size_t)(position - text), "%s",
             plastic_tail);
    status = run_mat_case("mat_peeq_file_plastic.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_REQUIRE(result.nodal_equivalent_plastic_strain != NULL,
                "非线性结果应包含节点等效塑性应变数组");
    for (i = 0; i < (size_t)model.node_count; ++i) {
        MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[i] - 0.06) <
                      1.0e-6,
                  "塑性立方体节点等效塑性应变应为 0.06");
    }
    for (i = 0; i < (size_t)result.element_ip_offset[model.element_count];
         ++i) {
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[i] - 0.06) <
                      1.0e-6,
                  "塑性立方体积分点等效塑性应变应为 0.06");
    }
    snprintf(base, sizeof(base), "%s/mat_peeq_file_plastic", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  PE          1    1") &&
                  file_contains(path, " -5  PE          1    1    0    0"),
              "FRD 应包含官方命名的 PE 标量块定义");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, values),
                "FRD 应包含 PE 节点数据块");
    for (i = 0; i < (size_t)model.node_count; ++i) {
        MAT_CHECK(fabs(values[i] - result.nodal_equivalent_plastic_strain[i]) <
                      1.0e-5,
                  "FRD PE 节点值应与结果数组一致");
        MAT_CHECK(values[i] > 0.05, "塑性 FRD PE 节点值应非零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), elastic_material, "", "",
                                "0.5,1.,1e-6,0.5", "", 100.0),
                "构造线性 PEEQ 文件输出输入失败");
    position = strstr(text, old_tail);
    MAT_REQUIRE(position != NULL, "应能找到线性立方体输出块");
    snprintf(position, sizeof(text) - (size_t)(position - text), "%s",
             linear_tail);
    status = run_mat_case("mat_peeq_file_linear.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(base, sizeof(base), "%s/mat_peeq_file_linear", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, values),
                "线性 FRD 应包含 PE 零值块");
    for (i = 0; i < (size_t)model.node_count; ++i) {
        MAT_CHECK(fabs(values[i]) < 1.0e-12,
                  "线性弹性 FRD PE 节点值应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 C3D8R 单轴立方体在 J2 塑性和 Neo-Hooke 超弹性下的解。
 * 均匀单轴变形不激发沙漏模态，结果应与 C3D8 解析基线一致，同时验证
 * 减缩积分单积分点历史、沙漏刚度分支和超弹性剪切模量回退路径。
 */
void test_reduced_material_cube(void)
{
    static const char *const j2_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    static const char *const hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int status;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0) &&
                    switch_cube_to_c3d8r(text, sizeof(text)),
                "构造 C3D8R 塑性立方体输入失败");
    status = run_mat_case("mat_plastic_cube_r.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "C3D8R 塑性立方体应求解成功");
    MAT_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1,
              "C3D8R 塑性立方体应标记材料非线性");
    MAT_CHECK(fabs(result.displacements[3] - 0.0613) < 1.0e-8 &&
                  fabs(result.displacements[7] + 0.03039) < 1.0e-8,
              "C3D8R 塑性立方体位移应与解析基线一致");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 260.0) < 1.0e-5,
              "C3D8R 塑性立方体反力应平衡外载荷");
    MAT_CHECK(result.element_ip_count[0] == 1 &&
                  fabs(result.element_stress[0] - 260.0) < 1.0e-5 &&
                  fabs(result.element_stress[1]) < 1.0e-5 &&
                  fabs(result.element_equivalent_plastic_strain[0] - 0.06) <
                      1.0e-7,
              "C3D8R 塑性立方体单积分点应力与塑性应变错误");
    MAT_CHECK(fabs(result.element_plastic_strain[1] + 0.03) < 1.0e-7 &&
                  fabs(result.element_plastic_strain[2] + 0.03) < 1.0e-7,
              "C3D8R 塑性立方体单积分点横向塑性应变错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), hyper_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0) &&
                    switch_cube_to_c3d8r(text, sizeof(text)),
                "构造 C3D8R 超弹性立方体输入失败");
    status = run_mat_case("mat_hyper_cube_r.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "C3D8R 超弹性立方体应求解成功");
    MAT_CHECK(fabs(result.displacements[3] - 0.07266893) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.03274844) < 1.0e-6,
              "C3D8R 超弹性立方体位移应与基线一致");
    MAT_CHECK(result.element_ip_count[0] == 1 &&
                  fabs(result.element_stress[0] - 21.37721) < 1.0e-4 &&
                  fabs(result.element_stress[1]) < 1.0e-5,
              "C3D8R 超弹性单积分点 Cauchy 应力错误");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 20.0) < 1.0e-5 &&
                  result.max_free_residual < 1.0e-6,
              "C3D8R 超弹性反力应与外载荷平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

