#include "test_material_common.h"

/*
 * 测试全部 16 种二维实体类型的常轴力 Norton 蠕变解析响应。
 * 覆盖 CPE3/CPE4/CPE4R/CPE6/CPE8、CPS3/CPS4/CPS4R/CPS6/CPS8 和
 * CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R，分别运行 m=0 线性蠕变和 n=2、m=1
 * 时间硬化蠕变；检查固定增量数、积分点数量、均匀应力/总应变解析场、节点
 * 位移、反力平衡、节点外推以及 PEEQ/塑性应变保持零。
 */
void test_2d_creep_element_types(void)
{
    static const char *const types[16] = {
        "CPE3", "CPE4", "CPE4R", "CPE6", "CPE8",
        "CPS3", "CPS4", "CPS4R", "CPS6", "CPS8",
        "CAX3", "CAX4", "CAX4R", "CAX6", "CAX8", "CAX8R"
    };
    static const char *const materials[2] = {
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.,0.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-4,2.,1.\n"
    };
    static const double creep_a[2] = {1.0e-3, 1.0e-4};
    static const double creep_n[2] = {1.0, 2.0};
    static const double creep_m[2] = {0.0, 1.0};
    static const int increments = 10;
    const double sigma = 10.0;
    const double young = 1000.0;
    const double poisson = 0.3;
    const double pi = 3.14159265358979323846;
    const double dt = 1.0 / (double)increments;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stress[6];
    double strain[6];
    double stress_error;
    double strain_error;
    double nodal_stress_error;
    double nodal_strain_error;
    double sum_x;
    double sum_y;
    double tolerance;
    int pass;
    int i;
    int status;

    for (pass = 0; pass < 2; ++pass) {
        for (i = 0; i < 16; ++i) {
            CcxElementType type;
            const CcxElementTypeInfo *info;
            int axisymmetric;
            int family;
            double total_force;
            ccx_int node;
            int zero_peeq;

            MAT_REQUIRE(ccx_element_type_from_name(types[i], &type),
                        "二维蠕变类型名应有效");
            info = ccx_element_type_info(type);
            MAT_REQUIRE(info != NULL, "二维蠕变类型信息应存在");
            axisymmetric = ccx_element_type_is_axisymmetric(type);
            if (axisymmetric) {
                family = 2;
            } else if (strncmp(types[i], "CPS", 3) == 0) {
                family = 1;
            } else {
                family = 0;
            }
            total_force = sigma * (axisymmetric ? 3.0 * pi : 1.0);
            if (type == CCX_ELEMENT_CAX4R) {
                MAT_REQUIRE(build_2d_type_creep_disp_case(
                                text, sizeof(text), types[i], materials[pass],
                                0.01, increments, 0, "",
                                print_block_2d_default, ""),
                            "构造 CAX4R 均匀位移蠕变算例失败");
            } else {
                MAT_REQUIRE(build_2d_type_creep_load_case(
                                text, sizeof(text), types[i], materials[pass],
                                total_force, increments, "",
                                print_block_2d_default, ""),
                            "构造二维蠕变类型算例失败");
            }
            snprintf(name, sizeof(name), "mat_2d_creep_%s_m%d.inp", types[i],
                     pass);
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_static_result_init(&result);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            if (type == CCX_ELEMENT_CAX4R) {
                creep_reference_strain_control(family, 0.01, young, poisson,
                                               creep_a[pass], creep_n[pass],
                                               creep_m[pass], increments, dt,
                                               stress, strain);
            } else {
                creep_reference_state(family, sigma, young, poisson,
                                      creep_a[pass], creep_n[pass],
                                      creep_m[pass], increments, dt, stress,
                                      strain);
            }
            MAT_CHECK(result.is_nonlinear == 1 &&
                          result.is_material_nonlinear == 1 &&
                          result.increment_count == increments &&
                          result.max_free_residual < 1.0e-5,
                      "二维蠕变类型算例应完成固定增量并满足残差");
            MAT_CHECK(result.element_ip_count[0] ==
                          info->integration_point_count,
                      "二维蠕变积分点数量应与单元类型一致");
            creep_ip_field_error(&result, &model, stress, strain,
                                 &stress_error, &strain_error);
            MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5, "二维蠕变积分点应力和总应变应符合解析场");
            MAT_CHECK(creep_displacement_error(&model, &result, strain) <
                          1.0e-5,
                      "二维蠕变节点位移应符合解析均匀应变场");
            creep_reaction_sums(&model, &result, &sum_x, &sum_y);
            tolerance = 1.0e-4 * fmax(1.0, fabs(total_force));
            if (type == CCX_ELEMENT_CAX4R) {
                MAT_CHECK(fabs(sum_y) < tolerance &&
                              fabs(sum_x) < tolerance,
                          "CAX4R 均匀位移蠕变约束合力应自平衡");
            } else if (axisymmetric) {
                MAT_CHECK(fabs(sum_y + total_force) < tolerance &&
                              fabs(sum_x) < tolerance,
                          "轴对称蠕变反力应平衡顶边轴力且径向合力为零");
            } else {
                MAT_CHECK(fabs(sum_x + total_force) < tolerance &&
                              fabs(sum_y) < tolerance,
                          "平面蠕变反力应平衡右边轴力且横向合力为零");
            }
            creep_nodal_field_error(&result, &model, stress, strain,
                                    &nodal_stress_error,
                                    &nodal_strain_error);
            MAT_CHECK(nodal_stress_error < 1.0e-5 && nodal_strain_error < 1.0e-5, "均匀蠕变场节点外推应力和应变应等于解析场");
            zero_peeq = 1;
            for (node = 0; node < model.node_count; ++node) {
                if (fabs(result.nodal_equivalent_plastic_strain[node]) >
                        1.0e-12 ||
                    fabs(result.element_equivalent_plastic_strain[0]) >
                        1.0e-12 ||
                    fabs(result.element_plastic_strain[0]) > 1.0e-12) {
                    zero_peeq = 0;
                }
            }
            for (node = 0; node < model.element_count; ++node) {
                if (fabs(result.element_equivalent_plastic_strain[
                             (size_t)node]) > 1.0e-12) {
                    zero_peeq = 0;
                }
            }
            MAT_CHECK(zero_peeq == 1,
                      "二维蠕变 PEEQ 和塑性应变输出应保持零");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 测试二维实体常轴力 Norton 蠕变的解析响应。
 * 覆盖平面应变 CPE4/CPE4R、平面应力 CPS4/CPS4R 和轴对称 CAX4 的单轴常载荷
 * m=0 与 n=2、m=1 蠕变；检查积分点应力/总应变、横向自由收缩、节点位移、
 * 反力平衡以及 PEEQ 保持零。CAX4R 单点减缩积分的边界一致节点力与单点内力
 * 分布不同会激发沙漏模态，统一实体类型一致性改由位移控制测试覆盖。
 */
void test_2d_creep_constant_load(void)
{
    static const char *const types[5] = {"CPE4", "CPS4", "CAX4", "CPE4R",
                                         "CPS4R"};
    static const char *const materials[2] = {
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.,0.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-4,2.,1.\n"
    };
    static const double creep_a[2] = {1.0e-3, 1.0e-4};
    static const double creep_n[2] = {1.0, 2.0};
    static const double creep_m[2] = {0.0, 1.0};
    static const int increments = 10;
    const double sigma = 10.0;
    const double young = 1000.0;
    const double poisson = 0.3;
    const double pi = 3.14159265358979323846;
    const double dt = 1.0 / (double)increments;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stress[6];
    double strain[6];
    double stress_error;
    double strain_error;
    double sum_x;
    double sum_y;
    double tolerance;
    int pass;
    int i;
    int status;

    for (pass = 0; pass < 2; ++pass) {
        for (i = 0; i < 5; ++i) {
            CcxElementType type;
            int axisymmetric;
            int family;
            double total_force;

            MAT_REQUIRE(ccx_element_type_from_name(types[i], &type),
                        "常轴力二维蠕变类型名应有效");
            axisymmetric = ccx_element_type_is_axisymmetric(type);
            if (axisymmetric) {
                family = 2;
            } else if (strncmp(types[i], "CPS", 3) == 0) {
                family = 1;
            } else {
                family = 0;
            }
            total_force = sigma * (axisymmetric ? 3.0 * pi : 1.0);
            MAT_REQUIRE(build_2d_type_creep_load_case(
                            text, sizeof(text), types[i], materials[pass],
                            total_force, increments, "",
                            print_block_2d_default, ""),
                        "构造二维常轴力蠕变算例失败");
            snprintf(name, sizeof(name), "mat_2d_creep_load_%s_m%d.inp",
                     types[i], pass);
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_static_result_init(&result);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            creep_reference_state(family, sigma, young, poisson,
                                  creep_a[pass], creep_n[pass], creep_m[pass],
                                  increments, dt, stress, strain);
            MAT_CHECK(result.is_nonlinear == 1 &&
                          result.is_material_nonlinear == 1 &&
                          result.increment_count == increments &&
                          result.max_free_residual < 1.0e-5,
                      "二维常轴力蠕变应完成固定增量并满足残差");
            creep_ip_field_error(&result, &model, stress, strain,
                                 &stress_error, &strain_error);
            MAT_CHECK(stress_error < 1.0e-5 &&
                          strain_error < 1.0e-5,
                      "二维常轴力蠕变应力和总应变应符合解析值");
            MAT_CHECK(creep_displacement_error(&model, &result, strain) <
                          1.0e-5,
                      "二维常轴力蠕变位移应符合解析总应变");
            creep_reaction_sums(&model, &result, &sum_x, &sum_y);
            tolerance = 1.0e-4 * fmax(1.0, fabs(total_force));
            if (axisymmetric) {
                MAT_CHECK(fabs(sum_y + total_force) < tolerance &&
                              fabs(sum_x) < tolerance,
                          "轴对称常轴力蠕变反力应平衡顶边轴力");
            } else {
                MAT_CHECK(fabs(sum_x + total_force) < tolerance &&
                              fabs(sum_y) < tolerance,
                          "平面常轴力蠕变反力应平衡右边轴力");
            }
            MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0]) <
                              1.0e-12 &&
                          fabs(result.element_plastic_strain[0]) < 1.0e-12,
                      "二维常轴力蠕变 PEEQ 与塑性应变应保持零");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 测试二维实体 Norton 蠕变的组合与几何非线性拒绝边界。
 * 覆盖代表性 2D 类型的蠕变与 *PLASTIC 或 *HYPERELASTIC 组合解析拒绝、蠕变模型
 * 与二维 *STEP,NLGEOM 组合拒绝以及蠕变模型与二维接触/绑定组合拒绝；同时
 * 确认三维蠕变路径仍由阶段14测试回归覆盖。
 */
void test_2d_creep_rejections(void)
{
    static const char *const types[8] = {
        "CPE4", "CPS4", "CAX4", "CPE4R",
        "CPS4R", "CAX4R", "CAX8R", "CPE8"
    };
    static const char *const creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.,0.\n";
    static const char *const creep_plastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n*CREEP\n1e-3,1.\n";
    static const char *const creep_hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*CREEP\n1e-3,1.\n";
    char text[16384];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    for (i = 0; i < 8; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                       creep_material, ",NLGEOM"),
                    "构造二维蠕变 NLGEOM 拒绝算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_reject_nlgeom_%s.inp",
                 types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_CHECK(status != CCX_OK &&
                      strstr(error.message, "二维实体") != NULL,
                  "二维蠕变几何非线性应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    for (i = 0; i < 3; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                       creep_plastic_material, ""),
                    "构造二维蠕变塑性组合拒绝算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_reject_plastic_%s.inp",
                 types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_CHECK(status == CCX_OK &&
                      model.materials[0].plastic_defined &&
                      model.materials[0].creep_defined,
                  "二维蠕变与塑性组合应允许求解");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                       creep_hyper_material, ""),
                    "构造二维蠕变超弹性组合拒绝算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_reject_hyper_%s.inp",
                 types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_CHECK(status != CCX_OK &&
                      strstr(error.message, "HYPERELASTIC") != NULL,
                  "二维蠕变与超弹性组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        static const char *const contact_types[2] = {"CPE4", "CPS4"};
        int j;

        for (i = 0; i < 2; ++i) {
            for (j = 0; j < 2; ++j) {
                MAT_REQUIRE(build_2d_contact_case_text(text, sizeof(text), j,
                                                       contact_types[i]),
                            "构造二维蠕变接触拒绝算例失败");
                MAT_REQUIRE(strstr(text, "*PLASTIC\n200.,0.\n300.,0.1\n") !=
                                NULL,
                            "接触拒绝算例应包含塑性材料");
                {
                    char *plastic = strstr(text, "*PLASTIC\n200.,0.\n300.,0.1\n");
                    const char *creep = "*CREEP\n1e-9,1.\n";
                    size_t old_length = strlen("*PLASTIC\n200.,0.\n300.,0.1\n");
                    size_t new_length = strlen(creep);
                    size_t tail = strlen(plastic + old_length) + 1;
                    MAT_REQUIRE(new_length <= old_length,
                                "蠕变替换文本应不长于塑性文本");
                    memmove(plastic + new_length, plastic + old_length,
                            tail);
                    memcpy(plastic, creep, new_length);
                }
                snprintf(name, sizeof(name),
                         "mat_2d_creep_reject_contact_%s_%d.inp",
                         contact_types[i], j);
                status = run_mat_case(name, text, &model, &spec, &result,
                                      &error);
                MAT_CHECK(status != CCX_OK &&
                              strstr(error.message, "接触或绑定") != NULL,
                          "二维蠕变与接触/绑定组合应明确报错");
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
}

/*
 * 测试二维 Norton 蠕变的材料点行为、一致切线和温度相关参数解析。
 * 覆盖平面应力单轴常应力 m=0 与 n=2、m=1 的向后欧拉递推、面外应变与
 * σzz=0、蠕变体积不可压缩、面内缩聚切线的有限性/对称性/中心差分一致性；
 * 零和负时间增量、零应变和 m>0 时分析步时间为零的退化；温度相关 A 的
 * 线性插值在平面应力更新中的生效；以及平面应变和轴对称完整六分量应变
 * 向量的切线有限性、对称性和中心差分一致性。
 */
void test_2d_creep_material_points(void)
{
    CcxModel model;
    CcxModel second;
    CcxModel thermal;
    CcxError error;
    const CcxMaterial *material;
    CcxMaterial resolved;
    CcxMaterialHistory history;
    CcxMaterialHistory old_history;
    CcxMaterialHistory zero_history;
    CcxMaterialPointResult result;
    CcxMaterialPointResult plus;
    CcxMaterialPointResult minus;
    double in_plane[3];
    double perturbed[3];
    double zz;
    double zz_perturbed;
    double strain[6];
    double perturbed_strain[6];
    double stress[6];
    double tangent[36];
    double sigma = 10.0;
    double young = 1000.0;
    double poisson = 0.3;
    double dt = 0.1;
    double time;
    double lambda;
    double step;
    double value;
    double scale;
    double expected;
    int step_index;
    int i;
    int j;
    int a;
    int b;
    int status;
    static const int map[3] = {0, 1, 3};
    static const int axisym_map[4] = {0, 1, 2, 3};

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK,
                "应能创建二维蠕变材料");
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, young, poisson, &error) ==
                    CCX_OK,
                "应能定义二维蠕变材料弹性常数");
    MAT_REQUIRE(ccx_model_set_creep(&model, 0, 1.0e-4, 2.0, 0.0, &error) ==
                    CCX_OK,
                "应能定义二维蠕变材料 Norton 参数");
    material = &model.materials[0];

    ccx_material_history_init(&history);
    lambda = 0.0;
    for (step_index = 1; step_index <= 10; ++step_index) {
        time = (double)step_index * dt;
        lambda = 1.0e-4 * sigma * sigma * time;
        old_history = history;
        in_plane[0] = sigma / young + lambda;
        in_plane[1] = -poisson * sigma / young - 0.5 * lambda;
        in_plane[2] = 0.0;
        status = ccx_material_plane_stress_update(
            material, in_plane, &old_history, dt, time, &zz, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(zz - in_plane[1]) < 1.0e-10,
                  "平面应力 m=0 蠕变机械面外应变应等于横向自由收缩");
        MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-8 * sigma &&
                      fabs(result.stress[1]) < 1.0e-8 &&
                      fabs(result.stress[2]) < 1.0e-8 &&
                      fabs(result.stress[3]) < 1.0e-8 &&
                      fabs(result.stress[4]) < 1.0e-8 &&
                      fabs(result.stress[5]) < 1.0e-8,
                  "平面应力 m=0 蠕变应力应保持单轴且 σzz=0");
        MAT_CHECK(fabs(result.history.creep_strain[0] - lambda) < 1.0e-10 &&
                      fabs(result.history.creep_strain[1] + 0.5 * lambda) <
                          1.0e-10 &&
                      fabs(result.history.creep_strain[2] + 0.5 * lambda) <
                          1.0e-10 &&
                      fabs(result.history.creep_strain[0] +
                               result.history.creep_strain[1] +
                               result.history.creep_strain[2]) < 1.0e-12 &&
                      fabs(result.history.equivalent_creep_strain - lambda) <
                          1.0e-10,
                  "平面应力 m=0 蠕变历史应符合偏量不可压缩和等效蠕变应变");
        MAT_CHECK(result.plastic == 1,
                  "平面应力发生蠕变的材料点应标记非弹性流动");
        history = result.history;
    }
    MAT_CHECK(fabs(history.equivalent_creep_strain - 0.01) < 1.0e-10,
              "平面应力 m=0 总等效蠕变应变应为 0.01");
    step = 1.0e-6 * fmax(1.0, fabs(in_plane[0]));
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            memcpy(perturbed, in_plane, sizeof(perturbed));
            perturbed[b] += step;
            status = ccx_material_plane_stress_update(
                material, perturbed, &old_history, dt, time, &zz_perturbed,
                &plus, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            memcpy(perturbed, in_plane, sizeof(perturbed));
            perturbed[b] -= step;
            status = ccx_material_plane_stress_update(
                material, perturbed, &old_history, dt, time, &zz_perturbed,
                &minus, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            expected = (plus.stress[map[a]] - minus.stress[map[a]]) /
                       (2.0 * step);
            value = result.tangent[map[a] * 6 + map[b]];
            MAT_CHECK(fabs(value - expected) <=
                          1.0e-3 * fmax(1.0, fabs(expected)),
                      "平面应力蠕变缩聚切线应与应力中心差分一致");
        }
    }
    for (a = 0; a < 6; ++a) {
        for (b = 0; b < 6; ++b) {
            MAT_CHECK(isfinite(result.tangent[a * 6 + b]),
                      "平面应力蠕变切线应为有限数");
        }
        for (b = a + 1; b < 6; ++b) {
            scale = fmax(1.0, fabs(result.tangent[a * 6 + b]));
            MAT_CHECK(fabs(result.tangent[a * 6 + b] -
                           result.tangent[b * 6 + a]) <= 1.0e-10 * scale,
                      "平面应力蠕变切线应对称");
        }
    }
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&second);
    MAT_REQUIRE(ccx_model_add_material(&second, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&second, 0, young, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_set_creep(&second, 0, 1.0e-4, 2.0, 1.0,
                                        &error) == CCX_OK,
                "应能创建 m=1 平面应力蠕变材料");
    material = &second.materials[0];
    ccx_material_history_init(&history);
    lambda = 0.0;
    for (step_index = 1; step_index <= 10; ++step_index) {
        time = (double)step_index * dt;
        lambda += 1.0e-4 * sigma * sigma * time * dt;
        in_plane[0] = sigma / young + lambda;
        in_plane[1] = -poisson * sigma / young - 0.5 * lambda;
        in_plane[2] = 0.0;
        status = ccx_material_plane_stress_update(
            material, in_plane, &history, dt, time, &zz, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(zz - in_plane[1]) < 1.0e-10 &&
                      fabs(result.stress[0] - sigma) < 1.0e-8 * sigma &&
                      fabs(result.stress[2]) < 1.0e-10 &&
                      fabs(result.history.equivalent_creep_strain - lambda) <
                          1.0e-10,
                  "平面应力 m=1 向后欧拉递推应满足解析蠕变应变");
        history = result.history;
    }
    MAT_CHECK(fabs(history.equivalent_creep_strain - 0.0055) < 1.0e-10,
              "平面应力 m=1 总等效蠕变应变应为 0.0055");

    ccx_material_history_init(&zero_history);
    in_plane[0] = sigma / young;
    in_plane[1] = -poisson * sigma / young;
    in_plane[2] = 0.0;
    status = ccx_material_plane_stress_update(
        material, in_plane, &zero_history, 0.0, 1.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(zz - in_plane[1]) < 1.0e-10 &&
                  fabs(result.stress[0] - sigma) < 1.0e-8 &&
                  result.plastic == 0 &&
                  fabs(result.history.equivalent_creep_strain) < 1.0e-15,
              "平面应力零时间增量应退化为纯弹性响应");
    status = ccx_material_plane_stress_update(
        material, in_plane, &zero_history, -0.1, 1.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.history.equivalent_creep_strain) < 1.0e-15,
              "平面应力负时间增量应退化为纯弹性响应");
    memset(in_plane, 0, sizeof(in_plane));
    status = ccx_material_plane_stress_update(
        material, in_plane, &zero_history, dt, 1.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[0]) < 1.0e-12 &&
                  fabs(result.stress[1]) < 1.0e-12 &&
                  fabs(result.stress[2]) < 1.0e-12 &&
                  result.plastic == 0,
              "平面应力零应变不应产生应力和蠕变");
    status = ccx_material_plane_stress_update(
        material, in_plane, &zero_history, dt, 0.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.history.equivalent_creep_strain) < 1.0e-15,
              "m>0 且分析步时间为零时不应发生蠕变");
    ccx_model_free(&second);

    ccx_error_init(&error);
    ccx_model_init(&thermal);
    MAT_REQUIRE(ccx_model_add_material(&thermal, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&thermal, 0, young, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_add_creep_point(&thermal, 0, 1.0e-4, 2.0, 0.0,
                                              0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_creep_point(&thermal, 0, 3.0e-4, 2.0, 0.0,
                                              100.0, 1, &error) == CCX_OK,
                "应能创建温度相关二维蠕变材料");
    status = ccx_material_resolve_temperature(&thermal.materials[0], 50.0,
                                              &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(resolved.creep_a - 2.0e-4) < 1.0e-12,
              "温度相关蠕变 A 应按温度线性插值");
    ccx_material_history_init(&zero_history);
    in_plane[0] = sigma / young + 0.02;
    in_plane[1] = -poisson * sigma / young - 0.01;
    in_plane[2] = 0.0;
    status = ccx_material_plane_stress_update(
        &resolved, in_plane, &zero_history, 1.0, 1.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(zz - in_plane[1]) < 1.0e-10 &&
                  fabs(result.stress[0] - sigma) < 1.0e-8 * sigma &&
                  fabs(result.history.equivalent_creep_strain - 0.02) <
                      1.0e-10,
              "平面应力温度相关蠕变应按插值 A 产生解析蠕变应变");
    ccx_model_free(&thermal);

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&model, 0, young, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_set_creep(&model, 0, 1.0e-4, 2.0, 1.0,
                                        &error) == CCX_OK,
                "应能创建二维蠕变切线测试材料");
    material = &model.materials[0];
    memset(strain, 0, sizeof(strain));
    strain[0] = 0.01;
    strain[1] = -0.002;
    strain[3] = 0.004;
    ccx_material_history_init(&zero_history);
    status = ccx_material_solid_update_step(material, strain, &zero_history,
                                            dt, 0.5, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.history.creep_strain[0] +
                       result.history.creep_strain[1] +
                       result.history.creep_strain[2]) < 1.0e-12 &&
                  result.history.equivalent_creep_strain > 0.0,
              "平面应变蠕变应变应体积不可压缩且等效蠕变应变为正");
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(isfinite(result.tangent[i * 6 + j]),
                      "平面应变蠕变切线应为有限数");
        }
        for (j = i + 1; j < 6; ++j) {
            scale = fmax(1.0, fabs(result.tangent[i * 6 + j]));
            MAT_CHECK(fabs(result.tangent[i * 6 + j] -
                           result.tangent[j * 6 + i]) <= 1.0e-10 * scale,
                      "平面应变蠕变切线应对称");
        }
    }
    step = 1.0e-6;
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            memcpy(perturbed_strain, strain, sizeof(perturbed_strain));
            perturbed_strain[map[b]] += step;
            status = ccx_material_solid_update_step(
                material, perturbed_strain, &zero_history, dt, 0.5, &plus,
                &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            memcpy(perturbed_strain, strain, sizeof(perturbed_strain));
            perturbed_strain[map[b]] -= step;
            status = ccx_material_solid_update_step(
                material, perturbed_strain, &zero_history, dt, 0.5, &minus,
                &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            expected = (plus.stress[map[a]] - minus.stress[map[a]]) /
                       (2.0 * step);
            MAT_CHECK(fabs(result.tangent[map[a] * 6 + map[b]] - expected) <=
                          1.0e-3 * fmax(1.0, fabs(expected)),
                      "平面应变蠕变切线应与应力中心差分一致");
        }
    }
    memset(strain, 0, sizeof(strain));
    strain[0] = 0.003;
    strain[1] = 0.01;
    strain[2] = 0.004;
    strain[3] = 0.002;
    status = ccx_material_solid_update_step(material, strain, &zero_history,
                                            dt, 0.5, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.history.creep_strain[0] +
                       result.history.creep_strain[1] +
                       result.history.creep_strain[2]) < 1.0e-12,
              "轴对称蠕变应变应体积不可压缩");
    for (a = 0; a < 4; ++a) {
        for (b = 0; b < 4; ++b) {
            memcpy(perturbed_strain, strain, sizeof(perturbed_strain));
            perturbed_strain[axisym_map[b]] += step;
            status = ccx_material_solid_update_step(
                material, perturbed_strain, &zero_history, dt, 0.5, &plus,
                &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            memcpy(perturbed_strain, strain, sizeof(perturbed_strain));
            perturbed_strain[axisym_map[b]] -= step;
            status = ccx_material_solid_update_step(
                material, perturbed_strain, &zero_history, dt, 0.5, &minus,
                &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            expected = (plus.stress[axisym_map[a]] -
                        minus.stress[axisym_map[a]]) /
                       (2.0 * step);
            MAT_CHECK(fabs(result.tangent[axisym_map[a] * 6 +
                                           axisym_map[b]] -
                           expected) <=
                          1.0e-3 * fmax(1.0, fabs(expected)),
                      "轴对称蠕变切线应与应力中心差分一致");
        }
    }
    memset(stress, 0, sizeof(stress));
    memset(tangent, 0, sizeof(tangent));
    ccx_model_free(&model);
}
