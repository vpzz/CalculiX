#include "test_material_common.h"

/*
 * 测试全部平面应力完全积分实体 CPS3/CPS4/CPS6/CPS8 的 J2 塑性正例。
 * 覆盖各向同性、随动、混合硬化和循环硬化材料在单轴应力条带下的应力、
 * 应变、塑性应变、等效塑性应变、面外应力和面外应变解析值。
 */
void test_plane_stress_element_types(void)
{
    static const char *const types[4] = {"CPS3", "CPS4", "CPS6", "CPS8"};
    const double young = 200000.0;
    const double poisson = 0.3;
    const double yield0 = 200.0;
    const double slope = 1000.0;
    const double axial = 0.01;
    const double ep_iso = (young * axial - yield0) / (young + slope);
    const double sigma_iso = yield0 + slope * ep_iso;
    const double lat_iso = -poisson * sigma_iso / young - 0.5 * ep_iso;
    const double ep_comb = (young * axial - yield0) / (young + 3.0 * slope);
    const double sigma_comb = yield0 + 3.0 * slope * ep_comb;
    const double lat_comb = -poisson * sigma_comb / young - 0.5 * ep_comb;
    const char *material_blocks[2];
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double ep;
    double sigma;
    double lateral;
    size_t base;
    int status;
    int i;
    int e;
    int ip;
    int m;

    material_blocks[0] = material_2d_j2_kinematic;
    material_blocks[1] = material_2d_j2_combined;
    for (i = 0; i < 4; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                       material_2d_j2_isotropic, ""),
                    "构造 CPS 各向同性塑性类型算例失败");
        snprintf(name, sizeof(name), "mat_cps_type_%s.inp", types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "平面应力塑性算例应标记材料非线性且残差满足要求");
        for (e = 0; e < model.element_count; ++e) {
            int offset = (int)result.element_ip_offset[e];
            int count = result.element_ip_count[e];
            MAT_CHECK(count > 0, "平面应力单元应记录积分点结果");
            for (ip = 0; ip < count; ++ip) {
                base = ((size_t)offset + (size_t)ip) * 6;
                MAT_CHECK(fabs(result.element_stress[base] - sigma_iso) <=
                              1.0e-5 * sigma_iso,
                          "平面应力 σxx 应等于单轴解析应力");
                MAT_CHECK(fabs(result.element_stress[base + 1]) < 1.0e-6 &&
                              fabs(result.element_stress[base + 2]) < 1.0e-6,
                          "平面应力 σyy 和 σzz 应等于零");
                MAT_CHECK(fabs(result.element_stress[base + 3]) < 1.0e-8 &&
                              fabs(result.element_stress[base + 4]) < 1.0e-8 &&
                              fabs(result.element_stress[base + 5]) < 1.0e-8,
                          "平面应力剪应力分量应等于零");
                MAT_CHECK(fabs(result.element_strain[base] - axial) < 1.0e-10,
                          "平面应力 εxx 应符合指定位移");
                MAT_CHECK(fabs(result.element_strain[base + 1] - lat_iso) <
                              1.0e-7 &&
                              fabs(result.element_strain[base + 2] - lat_iso) <
                                  1.0e-7,
                          "平面应力横向和面外总应变应等于解析值");
                MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                   (size_t)offset + (size_t)ip] - ep_iso) <
                              1.0e-7,
                          "平面应力 PEEQ 应等于单轴解析值");
                MAT_CHECK(fabs(result.element_plastic_strain[base] - ep_iso) <
                              1.0e-6 &&
                              fabs(result.element_plastic_strain[base + 1] +
                                   0.5 * ep_iso) < 1.0e-6 &&
                              fabs(result.element_plastic_strain[base + 2] +
                                   0.5 * ep_iso) < 1.0e-6,
                          "平面应力塑性应变应满足不可压缩单轴解析值");
                MAT_CHECK(fabs(result.element_plastic_strain[base + 3]) <
                              1.0e-8 &&
                              fabs(result.element_plastic_strain[base + 4]) <
                                  1.0e-8 &&
                              fabs(result.element_plastic_strain[base + 5]) <
                                  1.0e-8,
                          "平面应力塑性剪应变应等于零");
            }
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    for (m = 0; m < 2; ++m) {
        ep = (m == 0) ? ep_iso : ep_comb;
        sigma = (m == 0) ? sigma_iso : sigma_comb;
        lateral = (m == 0) ? lat_iso : lat_comb;
        for (i = 0; i < 4; ++i) {
            MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                           material_blocks[m], ""),
                        "构造 CPS 随动/混合塑性类型算例失败");
            snprintf(name, sizeof(name), "mat_cps_hard_%s_%d.inp", types[i],
                     m);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            MAT_CHECK(result.is_material_nonlinear == 1 &&
                          result.max_free_residual < 1.0e-6,
                      "平面应力随动/混合塑性应满足残差");
            for (e = 0; e < model.element_count; ++e) {
                int offset = (int)result.element_ip_offset[e];
                int count = result.element_ip_count[e];
                for (ip = 0; ip < count; ++ip) {
                    base = ((size_t)offset + (size_t)ip) * 6;
                    MAT_CHECK(fabs(result.element_stress[base] - sigma) <=
                                  1.0e-5 * sigma,
                              "平面应力随动/混合 σxx 应等于单轴解析应力");
                    MAT_CHECK(fabs(result.element_stress[base + 1]) < 1.0e-6 &&
                                  fabs(result.element_stress[base + 2]) <
                                      1.0e-6,
                              "平面应力随动/混合 σyy 和 σzz 应等于零");
                    MAT_CHECK(fabs(result.element_strain[base + 1] - lateral) <
                                  1.0e-6 &&
                              fabs(result.element_strain[base + 2] - lateral) <
                                  1.0e-6,
                              "平面应力随动/混合横向和面外应变应等于解析值");
                    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                       (size_t)offset + (size_t)ip] - ep) <
                                  1.0e-6,
                              "平面应力随动/混合 PEEQ 应等于解析值");
                    MAT_CHECK(fabs(result.element_plastic_strain[base] - ep) <
                                  1.0e-5 &&
                              fabs(result.element_plastic_strain[base + 1] +
                                   0.5 * ep) < 1.0e-5 &&
                              fabs(result.element_plastic_strain[base + 2] +
                                   0.5 * ep) < 1.0e-5,
                              "平面应力随动/混合塑性应变应满足解析值");
                }
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 测试平面应力材料点的等双轴屈服、多轴剪切返回映射、单轴加载-卸载-
 * 再加载、随动/混合反向循环和温度相关曲线。
 * 覆盖 σzz=0、面外应变求解、平面内缩聚切线对称性及其与面内应变中心差分
 * 的一致性，并与相同应变历史的三维材料点更新对比。
 */
void test_plane_stress_material_points(void)
{
    CcxModel model;
    CcxError error;
    CcxMaterial resolved;
    CcxMaterialHistory zero;
    CcxMaterialHistory history;
    CcxMaterialPointResult result;
    CcxMaterialPointResult plus;
    CcxMaterialPointResult minus;
    CcxMaterialPointResult raw3d;
    CcxMaterialPointResult load_result;
    CcxMaterialPointResult unload_result;
    CcxMaterialPointResult reload_result;
    CcxMaterialPointResult previous;
    double in_plane[3];
    double perturbed[3];
    double strain3d[6];
    double zz;
    double lateral;
    double zz_out;
    double sigma_bi;
    double ep_bi;
    double ezz_bi;
    double sigma_load;
    double ep_load;
    double lateral_load;
    double sigma_unload;
    double lateral_unload;
    double lateral_reload;
    double ep_temp;
    double sigma_temp;
    double lateral_temp;
    double lateral_solved;
    double axial_path[3];
    double peeq_first = 0.0;
    double peeq_last = 0.0;
    double relative_mises;
    double radius;
    int index;
    int i;
    int j;
    int k;
    int step;
    int m;
    int status;

    ccx_error_init(&error);
    ccx_material_history_init(&zero);

    MAT_REQUIRE(build_plane_stress_model(&model, 0, &error),
                "构造平面应力各向同性模型失败");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    in_plane[0] = 0.01;
    in_plane[1] = 0.01;
    in_plane[2] = 0.0;
    status = ccx_material_plane_stress_update(
        &resolved, in_plane, &zero, 0.0, 0.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    sigma_bi = (0.01 + 0.5 * 200.0 / 1000.0) /
               ((1.0 - 0.3) / 200000.0 + 0.5 / 1000.0);
    ep_bi = (sigma_bi - 200.0) / 1000.0;
    ezz_bi = -2.0 * 0.3 * sigma_bi / 200000.0 - ep_bi;
    MAT_CHECK(fabs(result.stress[0] - sigma_bi) <= 1.0e-5 * sigma_bi &&
                  fabs(result.stress[1] - sigma_bi) <= 1.0e-5 * sigma_bi,
              "平面应力等双轴 σxx 和 σyy 应等于解析等效应力");
    MAT_CHECK(fabs(result.stress[2]) < 1.0e-9 &&
                  fabs(result.stress[3]) < 1.0e-9 &&
                  fabs(result.stress[4]) < 1.0e-9 &&
                  fabs(result.stress[5]) < 1.0e-9,
              "平面应力等双轴面外应力和剪应力应为零");
    MAT_CHECK(fabs(zz - ezz_bi) < 1.0e-7,
              "平面应力等双轴面外应变应等于解析值");
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep_bi) <
                  1.0e-7,
              "平面应力等双轴 PEEQ 应等于解析值");
    MAT_CHECK(fabs(result.history.plastic_strain[0] - 0.5 * ep_bi) < 1.0e-6 &&
                  fabs(result.history.plastic_strain[1] - 0.5 * ep_bi) <
                      1.0e-6 &&
                  fabs(result.history.plastic_strain[2] + ep_bi) < 1.0e-6,
              "平面应力等双轴塑性应变应满足不可压缩流动");
    MAT_CHECK(plane_stress_tangent_shape_ok(&result),
              "平面应力等双轴切线应对称且非面内条目为零");
    for (k = 0; k < 3; ++k) {
        memcpy(perturbed, in_plane, sizeof(perturbed));
        perturbed[k] += 1.0e-7;
        status = ccx_material_plane_stress_update(
            &resolved, perturbed, &zero, 0.0, 0.0, &zz, &plus, &error);
        if (status == CCX_OK) {
            perturbed[k] -= 2.0e-7;
            status = ccx_material_plane_stress_update(
                &resolved, perturbed, &zero, 0.0, 0.0, &zz, &minus, &error);
        }
        MAT_REQUIRE(status == CCX_OK, error.message);
        for (index = 0; index < 3; ++index) {
            i = (index == 0) ? 0 : (index == 1 ? 1 : 3);
            j = (k == 0) ? 0 : (k == 1 ? 1 : 3);
            MAT_CHECK(fabs((plus.stress[i] - minus.stress[i]) / 2.0e-7 -
                           result.tangent[i * 6 + j]) <=
                          2.0e-3 * fmax(1.0, fabs(result.tangent[i * 6 + j])),
                      "平面应力面内缩聚切线应与应变差分一致");
        }
    }
    ccx_model_free(&model);

    MAT_REQUIRE(build_plane_stress_model(&model, 0, &error),
                "构造平面应力多轴模型失败");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    memcpy(in_plane, (const double[3]){0.008, -0.002, 0.006},
           sizeof(in_plane));
    status = ccx_material_plane_stress_update(
        &resolved, in_plane, &zero, 0.0, 0.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[2]) < 1.0e-9 &&
                  fabs(result.stress[4]) < 1.0e-9 &&
                  fabs(result.stress[5]) < 1.0e-9 &&
                  result.history.equivalent_plastic_strain > 0.0,
              "平面应力多轴剪切应满足 σzz=0 并发生塑性流动");
    MAT_CHECK(plane_stress_tangent_shape_ok(&result),
              "平面应力多轴剪切切线应对称且非面内条目为零");
    for (k = 0; k < 3; ++k) {
        memcpy(perturbed, in_plane, sizeof(perturbed));
        perturbed[k] += 1.0e-7;
        status = ccx_material_plane_stress_update(
            &resolved, perturbed, &zero, 0.0, 0.0, &zz, &plus, &error);
        if (status == CCX_OK) {
            perturbed[k] -= 2.0e-7;
            status = ccx_material_plane_stress_update(
                &resolved, perturbed, &zero, 0.0, 0.0, &zz, &minus, &error);
        }
        MAT_REQUIRE(status == CCX_OK, error.message);
        for (index = 0; index < 3; ++index) {
            i = (index == 0) ? 0 : (index == 1 ? 1 : 3);
            j = (k == 0) ? 0 : (k == 1 ? 1 : 3);
            MAT_CHECK(fabs((plus.stress[i] - minus.stress[i]) / 2.0e-7 -
                           result.tangent[i * 6 + j]) <=
                          2.0e-3 * fmax(1.0, fabs(result.tangent[i * 6 + j])),
                      "平面应力多轴缩聚切线应与应变差分一致");
        }
    }
    ccx_model_free(&model);

    MAT_REQUIRE(build_plane_stress_model(&model, 0, &error),
                "构造平面应力单轴模型失败");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(solve_plane_stress_uniaxial(
                    &resolved, &zero, 0.02, 0.05, 0.05, &lateral, &zz_out,
                    &load_result, &error),
                error.message);
    sigma_load = 200.0 + 1000.0 * (200000.0 * 0.02 - 200.0) /
                               (200000.0 + 1000.0);
    ep_load = (sigma_load - 200.0) / 1000.0;
    lateral_load = -0.3 * sigma_load / 200000.0 - 0.5 * ep_load;
    MAT_CHECK(fabs(load_result.stress[0] - sigma_load) <=
                  1.0e-5 * sigma_load &&
                  fabs(load_result.stress[1]) < 1.0e-6 &&
                  fabs(load_result.stress[2]) < 1.0e-9,
              "平面应力单轴加载应力应满足 σxx=σy(εp)、σyy=σzz=0");
    MAT_CHECK(fabs(load_result.history.equivalent_plastic_strain - ep_load) <
                  1.0e-7,
              "平面应力单轴加载 PEEQ 应满足 ε=σ/E+εp");
    MAT_CHECK(fabs(lateral - lateral_load) < 1.0e-7 &&
                  fabs(zz_out - lateral_load) < 1.0e-7,
              "平面应力单轴横向和面外应变应满足 -νσ/E-0.5εp");
    history = load_result.history;
    MAT_REQUIRE(solve_plane_stress_uniaxial(
                    &resolved, &history, 0.019, 0.05, 0.1, &lateral, &zz_out,
                    &unload_result, &error),
                error.message);
    sigma_unload = sigma_load + 200000.0 * (0.019 - 0.02);
    lateral_unload = -0.3 * sigma_unload / 200000.0 - 0.5 * ep_load;
    MAT_CHECK(fabs(unload_result.stress[0] - sigma_unload) <=
                  1.0e-4 * sigma_load,
              "平面应力单轴卸载应力应按弹性模量线性回退");
    MAT_CHECK(fabs(unload_result.history.equivalent_plastic_strain - ep_load) <
                  1.0e-8,
              "平面应力单轴弹性卸载 PEEQ 应保持不变");
    MAT_CHECK(fabs(lateral - lateral_unload) < 1.0e-7 &&
                  fabs(zz_out - lateral_unload) < 1.0e-7,
              "平面应力单轴卸载横向应变应包含弹性恢复");
    history = unload_result.history;
    MAT_REQUIRE(solve_plane_stress_uniaxial(
                    &resolved, &history, 0.02, 0.05, 0.15, &lateral_reload,
                    &zz_out, &reload_result, &error),
                error.message);
    MAT_CHECK(fabs(reload_result.stress[0] - sigma_load) <=
                  1.0e-5 * sigma_load &&
                  fabs(lateral_reload - lateral_load) < 1.0e-7 &&
                  fabs(reload_result.history.equivalent_plastic_strain -
                       ep_load) < 1.0e-7,
              "平面应力单轴再加载应恢复加载峰值状态");
    ccx_model_free(&model);

    axial_path[0] = 0.02;
    axial_path[1] = -0.01;
    axial_path[2] = 0.02;
    for (m = 1; m <= 2; ++m) {
        MAT_REQUIRE(build_plane_stress_model(&model, m, &error),
                    "构造平面应力随动/混合循环模型失败");
        MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                      &resolved, &error) ==
                        CCX_OK,
                    error.message);
        ccx_material_history_init(&history);
        memset(&previous, 0, sizeof(previous));
        peeq_first = 0.0;
        peeq_last = 0.0;
        for (step = 0; step < 3; ++step) {
            MAT_REQUIRE(solve_plane_stress_uniaxial(
                            &resolved, &history, axial_path[step], 0.05,
                            0.05 * (double)(step + 1), &lateral, &zz_out,
                            &result, &error),
                        error.message);
            MAT_CHECK(fabs(result.stress[1]) < 1.0e-6 &&
                          fabs(result.stress[2]) < 1.0e-9 &&
                          fabs(lateral - zz_out) < 1.0e-7,
                      "平面应力随动/混合循环应满足单轴应力条件");
            memset(strain3d, 0, sizeof(strain3d));
            strain3d[0] = axial_path[step];
            strain3d[1] = lateral;
            strain3d[2] = zz_out;
            status = ccx_material_solid_update_step(
                &resolved, strain3d, &history, 0.05,
                0.05 * (double)(step + 1), &raw3d, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < 6; ++j) {
                MAT_CHECK(fabs(result.stress[j] - raw3d.stress[j]) <=
                              1.0e-5 *
                                  fmax(1.0, fabs(raw3d.stress[j])),
                          "平面应力随动/混合应力应与同应变三维更新一致");
                MAT_CHECK(fabs(result.history.plastic_strain[j] -
                               raw3d.history.plastic_strain[j]) < 1.0e-6 &&
                              fabs(result.history.back_stress[j] -
                                   raw3d.history.back_stress[j]) < 1.0e-5,
                          "平面应力随动/混合塑性应变和背应力应与三维更新一致");
            }
            MAT_CHECK(fabs(result.history.equivalent_plastic_strain -
                           raw3d.history.equivalent_plastic_strain) < 1.0e-7,
                      "平面应力随动/混合 PEEQ 应与三维更新一致");
            relative_mises = plane_stress_relative_mises(
                result.stress, result.history.back_stress);
            radius = (m == 1)
                         ? 200.0
                         : 200.0 + 1000.0 *
                                       result.history.equivalent_plastic_strain;
            MAT_CHECK(fabs(relative_mises - radius) <= 1.0e-4 * radius,
                      "平面应力随动/混合返回映射应满足屈服条件");
            MAT_CHECK(plane_stress_tangent_shape_ok(&result),
                      "平面应力随动/混合切线应对称且非面内条目为零");
            if (step == 0) {
                peeq_first = result.history.equivalent_plastic_strain;
            }
            peeq_last = result.history.equivalent_plastic_strain;
            history = result.history;
            previous = result;
        }
        MAT_CHECK(peeq_last > peeq_first,
                  "平面应力随动/混合反向再加载应增加累计塑性应变");
        MAT_CHECK(fabs(previous.stress[0] - result.stress[0]) < 1.0e-10,
                  "平面应力随动/混合末步结果应保留");
        ccx_model_free(&model);
    }

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK,
                "应能创建温度相关平面应力模型");
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, 200000.0, 0.3, &error) ==
                    CCX_OK,
                "应能定义温度相关平面应力弹性常数");
    MAT_REQUIRE(ccx_model_set_plastic_hardening(
                    &model, 0, CCX_PLASTIC_HARDENING_ISOTROPIC, &error) ==
                    CCX_OK,
                "应能设置温度相关平面应力硬化类型");
    MAT_REQUIRE(ccx_model_add_plastic_point_temperature(
                    &model, 0, 200.0, 0.0, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 300.0, 0.1, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 100.0, 0.0, 100.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 200.0, 0.1, 100.0, 1, &error) == CCX_OK,
                "应能加入温度相关塑性硬化数据");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 100.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(solve_plane_stress_uniaxial(
                    &resolved, &zero, 0.01, 0.0, 0.0, &lateral_solved,
                    &zz_out, &result, &error),
                error.message);
    ep_temp = (200000.0 * 0.01 - 100.0) / (200000.0 + 1000.0);
    sigma_temp = 100.0 + 1000.0 * ep_temp;
    lateral_temp = -0.3 * sigma_temp / 200000.0 - 0.5 * ep_temp;
    MAT_CHECK(fabs(result.stress[0] - sigma_temp) <= 1.0e-5 * sigma_temp &&
                  fabs(result.stress[1]) < 1.0e-6 &&
                  fabs(result.stress[2]) < 1.0e-9,
              "100 度平面应力单轴应力应符合温度相关曲线");
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep_temp) <
                  1.0e-7 &&
                  fabs(lateral_solved - lateral_temp) < 1.0e-7 &&
                  fabs(lateral_temp - zz_out) < 1.0e-7,
              "100 度平面应力塑性应变和面外应变应符合温度相关解析");
    ccx_model_free(&model);
}

/*
 * 测试 CPS4 两单元条带和 CPS8 单元素的平面应力加载-卸载-再加载循环、
 * 卸载残余、反力、节点外推和 DAT/FRD 输出。
 * 载荷通过振幅从零到峰值再卸载并再加载，峰值应力 260、等效塑性应变 0.06；
 * 检查 σyy=σzz=0、横向和面外应变、塑性应变分量、卸载后应力和残余变形，
 * 并与直接加载保持算例比较弹性卸载再加载后的状态一致性。
 */
void test_plane_stress_cycle_and_output(void)
{
    static const char *const amplitude_cycle =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,1.\n";
    static const char *const amplitude_unload =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,0.\n";
    static const char *const amplitude_hold =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,1.,1.\n";
    static const char *const boundary_free =
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n";
    static const char *const meshes[2] = {plane_stress_strip_mesh_2d,
                                          plane_stress_cps8_mesh_2d};
    static const char *const cloads[2] = {
        "*CLOAD,AMPLITUDE=A1\n3,1,130.\n6,1,130.\n",
        "*CLOAD,AMPLITUDE=A1\n2,1,43.3333333333333\n3,1,43.3333333333333\n"
        "6,1,173.3333333333333\n"};
    const double stress_peak = 260.0;
    const double peeq_peak = 0.06;
    const double strain_axial = 260.0 / 200000.0 + 0.06;
    const double strain_lateral = -0.3 * 260.0 / 200000.0 - 0.03;
    const double x_node3[2] = {2.0, 1.0};
    static const char *const file_block =
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n";
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double nodal_peeq[64];
    double cycle_stress[6];
    double cycle_strain[6];
    double cycle_plastic[6];
    double cycle_peeq;
    double cycle_u;
    double reaction_left;
    double residual_peeq;
    double residual_stress[6];
    double residual_strain[6];
    size_t base_index;
    int status;
    int config;
    int e;
    int ip;
    int i;
    int j;

    for (config = 0; config < 2; ++config) {
        MAT_REQUIRE(build_2d_case(text, sizeof(text), meshes[config],
                                  material_2d_j2_isotropic,
                                  plane_strip_section_2d, boundary_free,
                                  amplitude_cycle, "", "*STATIC,DIRECT",
                                  "0.05,1.,0.05,0.05", cloads[config], "",
                                  print_block_2d_default,
                                  config == 0 ? file_block : ""),
                    "构造平面应力循环塑性输入失败");
        status = run_mat_case(config == 0 ? "mat_cps4_strip_cycle.inp"
                                          : "mat_cps8_strip_cycle.inp",
                              text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "平面应力循环塑性应标记材料非线性并满足残差");
        MAT_CHECK(result.history_count > 0,
                  "平面应力循环应记录增量历史");
        for (j = 0; j < 6; ++j) {
            cycle_stress[j] = result.element_stress[j];
            cycle_strain[j] = result.element_strain[j];
            cycle_plastic[j] = result.element_plastic_strain[j];
        }
        cycle_peeq = result.element_equivalent_plastic_strain[0];
        cycle_u = result.displacements[2 * 3];
        MAT_CHECK(fabs(cycle_stress[0] - stress_peak) < 1.0e-4 &&
                      fabs(cycle_stress[1]) < 1.0e-5 &&
                      fabs(cycle_stress[2]) < 1.0e-6,
                  "平面应力循环峰值应得到 σxx=260、σyy≈0 和 σzz≈0");
        MAT_CHECK(fabs(cycle_strain[0] - strain_axial) < 1.0e-7 &&
                      fabs(cycle_strain[1] - strain_lateral) < 1.0e-7 &&
                      fabs(cycle_strain[2] - strain_lateral) < 1.0e-7,
                  "平面应力循环应变应满足单轴解析横向和面外收缩");
        MAT_CHECK(fabs(cycle_peeq - peeq_peak) < 1.0e-7,
                  "平面应力循环 PEEQ 应等于单轴解析值");
        MAT_CHECK(fabs(cycle_plastic[0] - peeq_peak) < 1.0e-6 &&
                      fabs(cycle_plastic[1] + 0.5 * peeq_peak) < 1.0e-6 &&
                      fabs(cycle_plastic[2] + 0.5 * peeq_peak) < 1.0e-6,
                  "平面应力循环塑性应变应满足不可压缩单轴解析值");
        MAT_CHECK(fabs(cycle_u - strain_axial * x_node3[config]) < 1.0e-6,
                  "平面应力循环右端位移应符合轴向应变");
        for (e = 0; e < model.element_count; ++e) {
            int offset = (int)result.element_ip_offset[e];
            int count = result.element_ip_count[e];
            for (ip = 0; ip < count; ++ip) {
                base_index = ((size_t)offset + (size_t)ip) * 6;
                MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                   (size_t)offset + (size_t)ip] -
                               peeq_peak) < 1.0e-7,
                          "平面应力循环各积分点 PEEQ 应一致");
                MAT_CHECK(fabs(result.element_stress[base_index] -
                               stress_peak) < 1.0e-4 &&
                              fabs(result.element_stress[base_index + 1]) <
                                  1.0e-5 &&
                              fabs(result.element_stress[base_index + 2]) <
                                  1.0e-6,
                          "平面应力循环各积分点应力应一致且面外为零");
                MAT_CHECK(fabs(result.element_strain[base_index + 2] -
                               strain_lateral) < 1.0e-7,
                          "平面应力循环各积分点面外总应变应一致");
            }
        }
        reaction_left = 0.0;
        if (config == 0) {
            reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
        } else {
            reaction_left = result.reactions[0 * 3] +
                            result.reactions[3 * 3] +
                            result.reactions[7 * 3];
        }
        MAT_CHECK(fabs(reaction_left + stress_peak) < 1.0e-4,
                  "平面应力循环固定端反力应平衡 260 轴向载荷");
        if (config == 0) {
            snprintf(base, sizeof(base), "%s/mat_cps_strip_cycle",
                     g_mat_workdir);
            status = ccx_output_write_results(&model, &spec, &result, base,
                                              &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            snprintf(path, sizeof(path), "%s.dat", base);
            MAT_CHECK(file_contains(path, "displacements") &&
                          file_contains(path, "stresses") &&
                          file_contains(path, "strains") &&
                          file_contains(path, "equivalent plastic strain"),
                      "平面应力塑性 DAT 应包含位移、应力、应变和 PEEQ 块");
            snprintf(path, sizeof(path), "%s.frd", base);
            MAT_CHECK(file_contains(path, " -4  DISP") &&
                          file_contains(path, " -4  STRESS") &&
                          file_contains(path, " -4  TOSTRAIN") &&
                          file_contains(path, " -4  PE"),
                      "平面应力塑性 FRD 应包含位移、应力、应变和 PEEQ 块");
            MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model,
                                                   nodal_peeq),
                        "应能读取平面应力塑性 FRD 的 PE 标量块");
            for (i = 0; i < model.node_count; ++i) {
                MAT_CHECK(fabs(nodal_peeq[i] - cycle_peeq) < 1.0e-6,
                          "平面应力 FRD 节点 PEEQ 应与积分点一致");
                MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[i] -
                               cycle_peeq) < 1.0e-6,
                          "平面应力节点平均 PEEQ 应与积分点一致");
                MAT_CHECK(fabs(result.nodal_stress[i * 6] - stress_peak) <
                              1.0e-4 * stress_peak,
                          "平面应力节点平均应力应与积分点一致");
                MAT_CHECK(fabs(result.nodal_stress[i * 6 + 2]) < 1.0e-5,
                          "平面应力节点外推 σzz 应接近零");
                MAT_CHECK(fabs(result.nodal_strain[i * 6 + 2] -
                               strain_lateral) < 1.0e-6,
                          "平面应力节点外推面外应变应与积分点一致");
            }
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        MAT_REQUIRE(build_2d_case(text, sizeof(text), meshes[config],
                                  material_2d_j2_isotropic,
                                  plane_strip_section_2d, boundary_free,
                                  amplitude_hold, "", "*STATIC,DIRECT",
                                  "0.05,1.,0.05,0.05", cloads[config], "",
                                  print_block_2d_default, ""),
                    "构造平面应力加载保持输入失败");
        status = run_mat_case(config == 0 ? "mat_cps4_strip_hold.inp"
                                          : "mat_cps8_strip_hold.inp",
                              text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                       cycle_peeq) < 1.0e-7,
                  "平面应力弹性卸载再加载后的 PEEQ 应与保持参考一致");
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(fabs(result.element_stress[j] - cycle_stress[j]) <=
                          1.0e-5 * fmax(1.0, fabs(cycle_stress[j])) &&
                          fabs(result.element_plastic_strain[j] -
                               cycle_plastic[j]) <= 1.0e-6 &&
                          fabs(result.element_strain[j] - cycle_strain[j]) <=
                              1.0e-6,
                      "平面应力弹性卸载再加载后的应力和应变应与参考一致");
        }
        MAT_CHECK(fabs(result.displacements[2 * 3] - cycle_u) < 1.0e-8,
                  "平面应力弹性卸载再加载后的位移应与参考一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        MAT_REQUIRE(build_2d_case(text, sizeof(text), meshes[config],
                                  material_2d_j2_isotropic,
                                  plane_strip_section_2d, boundary_free,
                                  amplitude_unload, "", "*STATIC,DIRECT",
                                  "0.05,1.,0.05,0.05", cloads[config], "",
                                  print_block_2d_default, ""),
                    "构造平面应力卸载塑性输入失败");
        status = run_mat_case(config == 0 ? "mat_cps4_strip_unload.inp"
                                          : "mat_cps8_strip_unload.inp",
                              text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.max_free_residual < 1.0e-6,
                  "平面应力卸载塑性应满足残差");
        for (j = 0; j < 6; ++j) {
            residual_stress[j] = result.element_stress[j];
            residual_strain[j] = result.element_strain[j];
        }
        residual_peeq = result.element_equivalent_plastic_strain[0];
        MAT_CHECK(fabs(residual_stress[0]) < 1.0e-5 &&
                      fabs(residual_stress[1]) < 1.0e-5 &&
                      fabs(residual_stress[2]) < 1.0e-6,
                  "平面应力卸载到零外载后应力应回到零");
        MAT_CHECK(fabs(residual_peeq - peeq_peak) < 1.0e-7 &&
                      fabs(residual_strain[0] - peeq_peak) < 1.0e-6 &&
                      fabs(residual_strain[1] + 0.5 * peeq_peak) < 1.0e-6 &&
                      fabs(residual_strain[2] + 0.5 * peeq_peak) < 1.0e-6,
                  "平面应力卸载后应保留塑性应变且无弹性应变");
        MAT_CHECK(fabs(result.displacements[2 * 3] -
                       peeq_peak * x_node3[config]) < 1.0e-6,
                  "平面应力卸载后应保留轴向残余位移");
        reaction_left = 0.0;
        if (config == 0) {
            reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
        } else {
            reaction_left = result.reactions[0 * 3] +
                            result.reactions[3 * 3] +
                            result.reactions[7 * 3];
        }
        MAT_CHECK(fabs(reaction_left) < 1.0e-4,
                  "平面应力卸载到零外载后固定端反力应为零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试平面应力完全积分实体的热膨胀、温度相关塑性和初始温度行为。
 * 自由热膨胀检查 σxx=σyy=σzz=0 和三个方向总应变为 αΔT；固定横向应变的
 * 温度 ramp 算例与平面应力增量历史重放比较应力、塑性应变、PEEQ 和面外
 * 应变，并检查 NT/ROT/PEEQ 的 DAT/FRD 输出和节点外推；初温 100 算例与
 * 100 度温度相关材料点比较。
 */
void test_plane_stress_temperature(void)
{
    static const char *const free_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n1.e9,0.\n2.e9,0.1\n"
        "*EXPANSION\n1.e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const initial_temperature_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const ramp_material =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n200000.,0.3,0.\n100000.,0.3,100.\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*EXPANSION\n1.e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const free_boundary = "*BOUNDARY\n1,1,2\n2,2,2\n";
    static const char *const boundary_initial =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.01\n";
    static const char *const boundary_ramp =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.02\n";
    static const char *const temperature_step = "*TEMPERATURE\nNALL,100.\n";
    static const char *const print_block =
        "*NODE PRINT,NSET=NALL\nU,RF,NT,ROT\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n";
    static const char *const file_block =
        "*NODE FILE\nU,NT,ROT\n*EL FILE\nS,E,PEEQ\n";
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult replay;
    double replay_zz;
    double strain[6];
    double nodal_peeq[64];
    int status;
    int i;
    int j;

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_stress_quad_mesh_2d,
                              free_material, plane_strip_section_2d,
                              free_boundary, "", "", "*STATIC,DIRECT",
                              "0.1,1.,0.1,0.1", "", temperature_step,
                              print_block_2d_default, ""),
                "构造平面应力自由热膨胀输入失败");
    status = run_mat_case("mat_cps_free_thermal.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "平面应力自由热膨胀应满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[0] - 0.001) < 1.0e-12 &&
                  fabs(strain[1] - 0.001) < 1.0e-12 &&
                  fabs(strain[2] - 0.001) < 1.0e-12 &&
                  fabs(strain[3]) < 1.0e-12 &&
                  fabs(strain[4]) < 1.0e-12 &&
                  fabs(strain[5]) < 1.0e-12,
              "平面应力自由热膨胀总应变应为 αΔT 且无剪切");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j]) < 1.0e-5,
                  "平面应力自由热膨胀应力应为零");
    }
    MAT_CHECK(result.element_equivalent_plastic_strain[0] < 1.0e-12,
              "平面应力自由热膨胀不应产生塑性应变");
    MAT_CHECK(fabs(result.displacements[1 * 3] - 0.001) < 1.0e-10 &&
                  fabs(result.displacements[2 * 3] - 0.001) < 1.0e-10 &&
                  fabs(result.displacements[2 * 3 + 1] - 0.001) < 1.0e-10,
              "平面应力自由热膨胀节点位移应与热应变一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_stress_strip_mesh_2d,
                              initial_temperature_material,
                              plane_strip_section_2d, boundary_initial, "",
                              "", "*STATIC,DIRECT", "0.05,1.,0.05,0.05",
                              "", "", print_block_2d_default, ""),
                "构造平面应力初始温度塑性输入失败");
    status = run_mat_case("mat_cps_temp_initial.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "平面应力初始温度塑性应满足残差");
    MAT_REQUIRE(replay_plane_stress_axial_fixed_y(
                    &model, &result, 0.005, 100.0, 0.0, &replay_zz,
                    &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "平面应力初始温度应力应与 100 度增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "平面应力初始温度塑性应变应与材料点重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7 &&
                  fabs(result.element_strain[2] - replay_zz) < 1.0e-7,
              "平面应力初始温度 PEEQ 和面外应变应与材料点重放一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_stress_strip_mesh_2d,
                              ramp_material, plane_strip_section_2d,
                              boundary_ramp, "", "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", "", temperature_step,
                              print_block, file_block),
                "构造平面应力温度 ramp 塑性输入失败");
    status = run_mat_case("mat_cps_temp_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-6,
              "平面应力温度 ramp 塑性应完成多增量并满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[0] - 0.01) < 1.0e-10 &&
                  fabs(strain[1]) < 1.0e-10,
              "平面应力温度 ramp 总应变应符合固定横向边界");
    MAT_REQUIRE(replay_plane_stress_axial_fixed_y(
                    &model, &result, 0.01, 0.0, 100.0, &replay_zz,
                    &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "平面应力温度 ramp 应力应与增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "平面应力温度 ramp 塑性应变应与增量历史重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7,
              "平面应力温度 ramp PEEQ 应与增量历史重放一致");
    MAT_CHECK(fabs(result.element_strain[2] - replay_zz) < 1.0e-7,
              "平面应力温度 ramp 面外总应变应与增量历史重放一致");
    MAT_CHECK(fabs(result.element_stress[2]) < 1.0e-6,
              "平面应力温度 ramp σzz 应为零");
    snprintf(base, sizeof(base), "%s/mat_cps_temp_ramp", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "temperatures for set NALL and time"),
              "平面应力塑性 DAT 应包含节点温度块");
    MAT_CHECK(file_contains(path, "         1  1.000000E+02"),
              "平面应力塑性 DAT 节点总温度应为 100");
    MAT_CHECK(file_contains(path, "rotations (rotx,roty,rotz)"),
              "平面应力塑性 DAT 应包含节点转角块");
    MAT_CHECK(file_contains(path, "equivalent plastic strain"),
              "平面应力塑性 DAT 应包含 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  ROT") &&
                  file_contains(path, " -4  NDTEMP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE"),
              "平面应力塑性 FRD 应包含位移、转角、温度、应力和应变块");
    MAT_CHECK(file_contains(path, " -1         1 1.00000E+02"),
              "平面应力塑性 FRD 节点温度应为 100");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取平面应力塑性 FRD 的 PE 标量块");
    for (i = 0; i < model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i] -
                       result.element_equivalent_plastic_strain[0]) <
                      1.0e-6,
                  "平面应力温度算例 FRD 节点 PEEQ 应一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6] -
                       result.element_stress[0]) <
                      1.0e-5 * fmax(1.0, fabs(result.element_stress[0])),
                  "平面应力温度算例节点应力外推应一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6 + 2]) < 1.0e-5,
                  "平面应力温度算例节点外推 σzz 应接近零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

