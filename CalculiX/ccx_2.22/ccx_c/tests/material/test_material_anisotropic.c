#include "test_material_common.h"

/*
 * 检查各向异性/正交各向异性线弹性材料矩阵、各向同性退化、矩阵校验和组合拒绝。
 */
void test_anisotropic_elastic_materials(void)
{
    static const double aniso_iso_constants[21] = {
        1200.0, 400.0, 1200.0, 400.0, 400.0, 1200.0,
        0.0, 0.0, 0.0, 400.0, 0.0, 0.0, 0.0, 0.0, 400.0,
        0.0, 0.0, 0.0, 0.0, 0.0, 400.0
    };
    static const double ortho_iso_constants[9] = {
        1200.0, 400.0, 1200.0, 400.0, 400.0, 1200.0,
        400.0, 400.0, 400.0
    };
    double bad_constants[21];
    double anisotropic[36];
    double orthotropic[36];
    double isotropic[36];
    double matrix[36];
    double strain[6];
    double young = 0.0;
    double poisson = 0.0;
    CcxModel model;
    CcxModel isotropic_model;
    CcxModel ortho_model;
    CcxModel bad_model;
    CcxModel expansion_model;
    CcxMaterial resolved;
    CcxError error;
    CcxError check_error;
    int status;
    int i;
    double max_diff;

    /* 各向异性 21 常数设置为各向同性等价矩阵时与既有 E、nu 路径一致。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "ANISO", &error) == CCX_OK,
                error.message);
    status = ccx_model_set_elastic_anisotropic(
        &model, 0, aniso_iso_constants, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(ccx_material_is_anisotropic_elastic(&model.materials[0]) == 1,
              "各向异性材料应被判定为各向异性弹性");
    ccx_model_init(&isotropic_model);
    MAT_REQUIRE(ccx_model_add_material(&isotropic_model, "ISO", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&isotropic_model, 0, 1000.0, 0.25,
                                      &error) == CCX_OK,
                error.message);
    status = ccx_elastic_solid_matrix(&model.materials[0], 3, 0, anisotropic,
                                      &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_elastic_solid_matrix(&isotropic_model.materials[0], 3, 0,
                                      isotropic, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_model_free(&isotropic_model);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(anisotropic[i] - isotropic[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-10,
              "各向异性各向同性退化矩阵应与 E、nu 矩阵一致");

    /* 正交各向异性 9 常数退化到相同各向同性矩阵。 */
    ccx_error_init(&error);
    ccx_model_init(&ortho_model);
    MAT_REQUIRE(ccx_model_add_material(&ortho_model, "ORTHO", &error) ==
                    CCX_OK,
                error.message);
    status = ccx_model_set_elastic_orthotropic(
        &ortho_model, 0, ortho_iso_constants, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(ortho_model.materials[0].elastic_type ==
                      CCX_ELASTIC_ORTHOTROPIC &&
                  ortho_model.materials[0].young == 0.0 &&
                  ortho_model.materials[0].poisson == 0.0,
              "正交各向异性材料应保存类型并清零各向同性参数");
    status = ccx_elastic_solid_matrix(&ortho_model.materials[0], 3, 0,
                                      orthotropic, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(orthotropic[i] - isotropic[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-10,
              "正交各向异性各向同性退化矩阵应与 E、nu 矩阵一致");
    MAT_CHECK(fabs(orthotropic[3]) < 1.0e-12 &&
                  fabs(orthotropic[5]) < 1.0e-12,
              "正交各向异性不应含正应力-剪应力耦合项");
    ccx_model_free(&ortho_model);

    /* 二维平面应变返回完整矩阵，平面应力按 σzz=0 缩聚面内 3x3 刚度。 */
    status = ccx_elastic_solid_matrix(&model.materials[0], 2, 1, matrix,
                                      &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(matrix[i] - anisotropic[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff == 0.0,
              "各向异性平面应变应直接使用完整 6x6 矩阵");
    status = ccx_elastic_solid_matrix(&model.materials[0], 2, 0, matrix,
                                      &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    {
        static const int in_plane[3] = {0, 1, 3};
        double expected[36];
        double d22 = anisotropic[2 * 6 + 2];
        int a;
        int b;

        memset(expected, 0, sizeof(expected));
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                expected[in_plane[a] * 6 + in_plane[b]] =
                    anisotropic[in_plane[a] * 6 + in_plane[b]] -
                    anisotropic[in_plane[a] * 6 + 2] *
                        anisotropic[2 * 6 + in_plane[b]] / d22;
            }
        }
        max_diff = 0.0;
        for (i = 0; i < 36; ++i) {
            double diff = fabs(matrix[i] - expected[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
        }
        MAT_CHECK(max_diff < 1.0e-10,
                  "各向异性平面应力缩聚矩阵应与解析公式一致");
    }
    ccx_error_init(&error);
    status = ccx_material_elastic_properties(&model.materials[0], 0.0, &young,
                                             &poisson, &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "各向同性参数接口") != NULL,
              "各向异性材料不应通过各向同性参数接口查询");

    /* 矩阵校验：对称、正定和有限性。 */
    memcpy(matrix, isotropic, sizeof(matrix));
    status = ccx_elastic_matrix_validate(matrix, &error);
    MAT_CHECK(status == CCX_OK, "各向同性 3D 矩阵应为对称正定");
    memcpy(matrix, isotropic, sizeof(matrix));
    matrix[1] += 1.0;
    ccx_error_init(&check_error);
    status = ccx_elastic_matrix_validate(matrix, &check_error);
    MAT_CHECK(status != CCX_OK && strstr(check_error.message, "对称") != NULL,
              "非对称刚度矩阵应被拒绝");
    memset(matrix, 0, sizeof(matrix));
    matrix[0] = 1.0;
    matrix[7] = 1.0;
    matrix[1] = 2.0;
    matrix[6] = 2.0;
    ccx_error_init(&check_error);
    status = ccx_elastic_matrix_validate(matrix, &check_error);
    MAT_CHECK(status != CCX_OK && strstr(check_error.message, "正定") != NULL,
              "非正定刚度矩阵应被拒绝");
    memcpy(matrix, isotropic, sizeof(matrix));
    matrix[0] = INFINITY;
    ccx_error_init(&check_error);
    status = ccx_elastic_matrix_validate(matrix, &check_error);
    MAT_CHECK(status != CCX_OK && strstr(check_error.message, "有限数") != NULL,
              "含非有限数的刚度矩阵应被拒绝");

    /* 模型设置接口拒绝非正定常数、重复定义和组合冲突。 */
    memset(bad_constants, 0, sizeof(bad_constants));
    bad_constants[0] = 1.0;
    bad_constants[1] = 2.0;
    bad_constants[2] = 1.0;
    bad_constants[5] = 1.0;
    bad_constants[9] = 1.0;
    bad_constants[14] = 1.0;
    bad_constants[20] = 1.0;
    ccx_error_init(&error);
    ccx_model_init(&bad_model);
    MAT_REQUIRE(ccx_model_add_material(&bad_model, "BAD", &error) ==
                    CCX_OK,
                error.message);
    status = ccx_model_set_elastic_anisotropic(&bad_model, 0,
                                               bad_constants, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "正定") != NULL,
              "模型设置接口应拒绝非正定各向异性常数");
    ccx_model_free(&bad_model);
    ccx_error_init(&error);
    status = ccx_model_set_elastic_anisotropic(
        &model, 0, aniso_iso_constants, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "重复定义") != NULL,
              "各向异性弹性常数重复定义应被拒绝");
    ccx_error_init(&error);
    status = ccx_model_set_plastic_hardening(&model, 0, 0, &error);
    MAT_CHECK(status == CCX_OK &&
                  model.materials[0].plastic_hardening ==
                      CCX_PLASTIC_HARDENING_ISOTROPIC,
              "三维各向异性线弹性材料应接受 *PLASTIC 硬化类型设置");
    ccx_error_init(&error);
    status = ccx_model_add_plastic_point_temperature(
        &model, 0, 300.0, 0.0, 0.0, 0, &error);
    MAT_CHECK(status == CCX_OK &&
                  model.materials[0].plastic_point_count == 1,
              "三维各向异性线弹性材料应接受塑性数据点");
    ccx_error_init(&error);
    status = ccx_model_add_creep_point(&model, 0, 1.0, 2.0, 0.0, 0.0, 0,
                                       &error);
    MAT_CHECK(status == CCX_OK && model.materials[0].creep_defined == 1 &&
                  model.materials[0].creep_point_count == 1,
              "各向异性线弹性应接受 *CREEP 参数");
    ccx_error_init(&error);
    status = ccx_model_set_expansion(&model, 0, 1.0e-5, 0.0, &error);
    MAT_CHECK(status == CCX_OK && model.materials[0].expansion_defined == 1 &&
                  fabs(model.materials[0].expansion - 1.0e-5) < 1.0e-16,
              "各向异性线弹性实体应接受 *EXPANSION");
    ccx_error_init(&error);
    status = ccx_model_add_expansion_point(&model, 0, 1.0e-5, 20.0, 0.0,
                                           &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "混合") != NULL,
              "常值 *EXPANSION 后不应接受温度相关数据点");

    /* 先定义 *EXPANSION 再定义各向异性弹性也应允许。 */
    ccx_error_init(&error);
    ccx_model_init(&expansion_model);
    MAT_REQUIRE(ccx_model_add_material(&expansion_model, "EXP", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_expansion(&expansion_model, 0, 1.0e-5, 0.0,
                                        &error) == CCX_OK,
                error.message);
    status = ccx_model_set_elastic_anisotropic(
        &expansion_model, 0, aniso_iso_constants, &error);
    MAT_CHECK(status == CCX_OK &&
                  expansion_model.materials[0].elastic_type ==
                      CCX_ELASTIC_ANISOTROPIC &&
                  fabs(expansion_model.materials[0].expansion - 1.0e-5) <
                      1.0e-16,
              "已定义 *EXPANSION 时应接受各向异性弹性");
    ccx_model_free(&expansion_model);

    /* 密度仍允许；温度解析副本保留各向异性矩阵。 */
    status = ccx_model_set_density(&model, 0, 2.0, &error);
    MAT_CHECK(status == CCX_OK, "各向异性材料应允许定义密度");
    status = ccx_material_resolve_temperature(&model.materials[0], 25.0,
                                              &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(resolved.elastic_matrix[i] -
                           model.materials[0].elastic_matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(resolved.elastic_type == CCX_ELASTIC_ANISOTROPIC &&
                  max_diff == 0.0,
              "材料温度解析副本应保留各向异性类型和矩阵");

    /* 各向异性弹性与常值 *EXPANSION 组合产生各向同性热应变。 */
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain(&model.materials[0], 1.0, strain,
                                        &error);
    MAT_CHECK(status == CCX_OK &&
                  fabs(strain[0] - 1.0e-5) < 1.0e-16 &&
                  fabs(strain[1] - 1.0e-5) < 1.0e-16 &&
                  fabs(strain[2] - 1.0e-5) < 1.0e-16 &&
                  fabs(strain[3]) < 1.0e-18 && fabs(strain[4]) < 1.0e-18 &&
                  fabs(strain[5]) < 1.0e-18,
              "各向异性线弹性常热膨胀应变应等于各向同性膨胀系数乘温差");
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain(&model.materials[0], 0.0, strain,
                                        &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(strain[0]) + fabs(strain[1]) + fabs(strain[2]) +
                      fabs(strain[3]) + fabs(strain[4]) + fabs(strain[5]) ==
                  0.0,
              "零温差下各向异性热应变应为零");
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain_temperature(
        &model.materials[0], 25.0, 20.0, strain, &error);
    MAT_CHECK(status == CCX_OK &&
                  fabs(strain[0] - 5.0e-5) < 1.0e-15 &&
                  fabs(strain[1] - 5.0e-5) < 1.0e-15 &&
                  fabs(strain[2] - 5.0e-5) < 1.0e-15,
              "各向异性线弹性温度热应变应按温差计算");
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain_temperature(
        &model.materials[0], 20.0, 20.0, strain, &error);
    MAT_CHECK(status == CCX_OK,
              "各向异性线弹性同温度热应变查询应返回零");

    ccx_model_free(&model);
}

/*
 * 检查圆柱材料方向的材料级行为：温度相关正交各向异性矩阵在圆柱轴点处
 * 的旋转与温度线性插值可交换，且方向旋转结果为对称正定矩阵。
 */
void test_cylindrical_orientation_materials(void)
{
    static const double constants_low[9] = {
        1000.0, 200.0, 2000.0, 100.0, 150.0, 3000.0, 400.0, 500.0, 600.0
    };
    static const double constants_high[9] = {
        2000.0, 400.0, 4000.0, 200.0, 300.0, 6000.0, 800.0, 1000.0, 1200.0
    };
    static const double angle = 0.52359877559829887308;
    CcxModel model;
    CcxMaterial material;
    CcxMaterial low_resolved;
    CcxMaterial high_resolved;
    CcxError error;
    double axes[9];
    double midpoint[36];
    double low[36];
    double high[36];
    double rotated_mid[36];
    double rotated_low[36];
    double rotated_high[36];
    double average_rotated[36];
    double c;
    double s;
    double max_diff = 0.0;
    int i;
    int j;
    int status;

    c = cos(angle);
    s = sin(angle);
    axes[0] = c;
    axes[1] = -s;
    axes[2] = 0.0;
    axes[3] = s;
    axes[4] = c;
    axes[5] = 0.0;
    axes[6] = 0.0;
    axes[7] = 0.0;
    axes[8] = 1.0;
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "CYL", &error) == CCX_OK,
                error.message);
    status = ccx_model_add_elastic_orthotropic_point(
        &model, 0, constants_low, 100.0, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_model_add_elastic_orthotropic_point(
        &model, 0, constants_high, 300.0, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    material = model.materials[0];
    status = ccx_material_elastic_matrix_temperature(&material, 200.0,
                                                     midpoint, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_material_resolve_temperature(&material, 100.0,
                                              &low_resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_material_resolve_temperature(&material, 300.0,
                                              &high_resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    memcpy(low, low_resolved.elastic_matrix, sizeof(low));
    memcpy(high, high_resolved.elastic_matrix, sizeof(high));
    status = ccx_elastic_matrix_rotate(midpoint, axes, rotated_mid, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_elastic_matrix_rotate(low, axes, rotated_low, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_elastic_matrix_rotate(high, axes, rotated_high, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 36; ++i) {
        average_rotated[i] = 0.5 * (rotated_low[i] + rotated_high[i]);
        if (fabs(rotated_mid[i] - average_rotated[i]) > max_diff) {
            max_diff = fabs(rotated_mid[i] - average_rotated[i]);
        }
    }
    MAT_CHECK(max_diff < 1.0e-8,
              "圆柱方向旋转应与温度线性插值可交换");
    for (i = 0; i < 6; ++i) {
        MAT_CHECK(rotated_mid[i * 6 + i] > 0.0,
                  "圆柱方向旋转后的材料矩阵对角元应为正");
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(fabs(rotated_mid[i * 6 + j] -
                           rotated_mid[j * 6 + i]) < 1.0e-9,
                      "圆柱方向旋转后的材料矩阵应保持对称");
        }
    }
    ccx_model_free(&model);
}

/*
 * 检查各向异性/正交各向异性材料方向旋转、各向同性不变性、90 度方向
 * 性质交换以及温度数据点的分量插值、端点截断和解析副本。
 */
void test_anisotropic_temperature_and_orientation(void)
{
    static const double arbitrary_axes[9] = {
        1.0 / 3.0, 2.0 / 3.0, -2.0 / 3.0,
        2.0 / 3.0, 1.0 / 3.0, 2.0 / 3.0,
        2.0 / 3.0, -2.0 / 3.0, -1.0 / 3.0
    };
    static const double swap_xy_axes[9] = {
        0.0, -1.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, 1.0
    };
    static const double ortho_constants1[9] = {
        1000.0, 300.0, 2000.0, 200.0, 250.0, 3000.0,
        400.0, 500.0, 600.0
    };
    static const double ortho_constants2[9] = {
        2000.0, 600.0, 4000.0, 400.0, 500.0, 6000.0,
        800.0, 1000.0, 1200.0
    };
    static const double aniso_constants[21] = {
        300000.0, 110000.0, 320000.0, 130000.0, 140000.0, 350000.0,
        160000.0, 170000.0, 180000.0, 390000.0, 200000.0, 210000.0,
        220000.0, 230000.0, 440000.0, 250000.0, 260000.0, 270000.0,
        280000.0, 290000.0, 500000.0
    };
    double isotropic[36];
    double rotated[36];
    double restored[36];
    double original[36];
    double transposed[9];
    double matrix[36];
    double midpoint[36];
    double expected_swap[36];
    double bad_constants[9];
    double bad_matrix[36];
    CcxModel model;
    CcxModel iso_model;
    CcxMaterial resolved;
    CcxMaterial isolated;
    CcxError error;
    int status;
    int i;
    int j;
    double max_diff;

    /* 各向同性矩阵在任意正交旋转下保持不变。 */
    ccx_error_init(&error);
    ccx_model_init(&iso_model);
    MAT_REQUIRE(ccx_model_add_material(&iso_model, "ISO", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&iso_model, 0, 1000.0, 0.25, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_elastic_solid_matrix(&iso_model.materials[0], 3, 0,
                                         isotropic, &error) == CCX_OK,
                error.message);
    status = ccx_elastic_matrix_rotate(isotropic, arbitrary_axes, rotated,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(rotated[i] - isotropic[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9, "各向同性矩阵旋转后应保持不变");
    ccx_model_free(&iso_model);

    /* 正交各向异性绕 z 轴旋转 90 度后 x、y 材料性质交换。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "ORTHO", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_orthotropic(
                    &model, 0, ortho_constants1, &error) == CCX_OK,
                error.message);
    status = ccx_elastic_matrix_rotate(model.materials[0].elastic_matrix,
                                       swap_xy_axes, rotated, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    memset(expected_swap, 0, sizeof(expected_swap));
    expected_swap[0] = 2000.0;
    expected_swap[1] = 300.0;
    expected_swap[2] = 250.0;
    expected_swap[6] = 300.0;
    expected_swap[7] = 1000.0;
    expected_swap[8] = 200.0;
    expected_swap[12] = 250.0;
    expected_swap[13] = 200.0;
    expected_swap[14] = 3000.0;
    expected_swap[21] = 400.0;
    expected_swap[28] = 600.0;
    expected_swap[35] = 500.0;
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(rotated[i] - expected_swap[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9,
              "90 度旋转应交换正交各向异性 x、y 性质与 xz、yz 剪切刚度");
    status = ccx_elastic_matrix_validate(rotated, &error);
    MAT_CHECK(status == CCX_OK && fabs(rotated[3]) < 1.0e-12,
              "旋转后正交各向异性矩阵应保持对称正定且无正应力-剪应力耦合");
    ccx_model_free(&model);

    /* 一般各向异性矩阵旋转后反向旋转应还原，并保持对称正定。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "ANISO", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_anisotropic(
                    &model, 0, aniso_constants, &error) == CCX_OK,
                error.message);
    memcpy(original, model.materials[0].elastic_matrix, sizeof(original));
    status = ccx_elastic_matrix_rotate(original, arbitrary_axes, rotated,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            transposed[i * 3 + j] = arbitrary_axes[j * 3 + i];
        }
    }
    status = ccx_elastic_matrix_rotate(rotated, transposed, restored, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(restored[i] - original[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-7,
              "各向异性矩阵先旋转再转置旋转应还原局部矩阵");
    status = ccx_elastic_matrix_validate(rotated, &error);
    MAT_CHECK(status == CCX_OK, "旋转后各向异性矩阵应保持对称正定");
    ccx_model_free(&model);
    {
        double invalid[9];
        memcpy(invalid, arbitrary_axes, sizeof(invalid));
        invalid[0] = NAN;
        ccx_error_init(&error);
        status = ccx_elastic_matrix_rotate(isotropic, invalid, rotated,
                                           &error);
        MAT_CHECK(status != CCX_OK &&
                      strstr(error.message, "有限数") != NULL,
                  "方向余弦含非有限数应被拒绝");
    }

    /* 温度相关正交各向异性数据点、插值、端点截断和解析副本。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "TEMP", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_elastic_orthotropic_point(
                    &model, 0, ortho_constants1, 100.0, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_elastic_orthotropic_point(
                    &model, 0, ortho_constants2, 300.0, &error) == CCX_OK,
                error.message);
    MAT_CHECK(model.materials[0].elastic_temperature_dependent == 1 &&
                  model.materials[0].elastic_matrix_point_count == 2 &&
                  model.materials[0].elastic_type ==
                      CCX_ELASTIC_ORTHOTROPIC,
              "温度相关正交各向异性数据点应正确保存");
    status = ccx_material_elastic_matrix_temperature(
        &model.materials[0], 50.0, matrix, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(matrix[i] -
                           model.materials[0].elastic_matrix_points[0]
                               .matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-12, "低于首温度应取首温度点矩阵");
    status = ccx_material_elastic_matrix_temperature(
        &model.materials[0], 400.0, matrix, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(matrix[i] -
                           model.materials[0].elastic_matrix_points[1]
                               .matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-12, "高于末温度应取末温度点矩阵");
    status = ccx_material_elastic_matrix_temperature(
        &model.materials[0], 200.0, midpoint, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double expected =
            0.5 * (model.materials[0].elastic_matrix_points[0].matrix[i] +
                   model.materials[0].elastic_matrix_points[1].matrix[i]);
        double diff = fabs(midpoint[i] - expected);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-12,
              "中间温度矩阵应按分量线性插值");
    status = ccx_elastic_solid_matrix_temperature(
        &model.materials[0], 200.0, 3, 0, matrix, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(matrix[i] - midpoint[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-12,
              "温度相关各向异性实体矩阵查询应与矩阵插值一致");
    status = ccx_material_resolve_temperature(&model.materials[0], 200.0,
                                              &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(resolved.elastic_matrix[i] - midpoint[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-12 &&
                  resolved.elastic_type == CCX_ELASTIC_ORTHOTROPIC &&
                  resolved.young == 0.0 && resolved.poisson == 0.0,
              "材料温度解析副本应更新插值矩阵并保留各向异性类型");
    ccx_error_init(&error);
    status = ccx_material_elastic_matrix_temperature(
        &model.materials[0], NAN, matrix, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "温度") != NULL,
              "温度相关矩阵查询应拒绝非有限温度");

    /* 温度点错误边界：非递增温度、非正定矩阵、不同类型混用。 */
    ccx_error_init(&error);
    status = ccx_model_add_elastic_orthotropic_point(
        &model, 0, ortho_constants1, 300.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "严格递增") != NULL,
              "温度数据点温度必须严格递增");
    ccx_error_init(&error);
    status = ccx_model_add_elastic_anisotropic_point(
        &model, 0, aniso_constants, 400.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "不同类型") != NULL,
              "同一材料不能混用不同温度相关弹性类型");
    memset(bad_constants, 0, sizeof(bad_constants));
    bad_constants[0] = 1000.0;
    bad_constants[1] = 2000.0;
    bad_constants[2] = 1000.0;
    bad_constants[5] = 1000.0;
    bad_constants[6] = 400.0;
    bad_constants[7] = 400.0;
    bad_constants[8] = 400.0;
    ccx_error_init(&error);
    ccx_model_init(&iso_model);
    MAT_REQUIRE(ccx_model_add_material(&iso_model, "BAD", &error) == CCX_OK,
                error.message);
    status = ccx_model_add_elastic_orthotropic_point(
        &iso_model, 0, bad_constants, 100.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "正定") != NULL,
              "温度点矩阵非正定应被拒绝");
    ccx_model_free(&iso_model);

    /* 温度相关数据缺失时查询应明确报错。 */
    isolated = model.materials[0];
    isolated.elastic_matrix_points = NULL;
    isolated.elastic_matrix_point_count = 0;
    isolated.elastic_matrix_point_capacity = 0;
    isolated.elastic_temperature_dependent = 1;
    ccx_error_init(&error);
    status = ccx_material_elastic_matrix_temperature(
        &isolated, 200.0, bad_matrix, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "缺失") != NULL,
              "温度相关矩阵数据点缺失应明确报错");
    ccx_model_free(&model);
}

/*
 * 检查工程常数各向异性线弹性：柔度求逆得到的刚度矩阵与等价正交各向异性
 * 常数一致、各向同性退化与 E/nu 路径一致、方向旋转、温度点插值与端点
 * 截断、材料解析副本、二维/各向同性接口拒绝以及 E/G/泊松比/组合错误边界。
 */
void test_engineering_constants_materials(void)
{
    static const double engineering[9] = {
        1000.0, 2000.0, 3000.0, 0.2, 0.1, 0.15, 400.0, 500.0, 600.0
    };
    static const double equivalent_ortho[9] = {
        1152.6990754548165, 530.8678795108858, 2314.345362362064,
        465.2549955263943, 679.9880703847302, 3292.5738144944826,
        400.0, 500.0, 600.0
    };
    static const double engineering_iso[9] = {
        1000.0, 1000.0, 1000.0, 0.3, 0.3, 0.3,
        384.61538461538464, 384.61538461538464, 384.61538461538464
    };
    static const double engineering_high[9] = {
        2000.0, 4000.0, 6000.0, 0.2, 0.1, 0.15, 800.0, 1000.0, 1200.0
    };
    static const double swap_xy_axes[9] = {
        0.0, -1.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, 1.0
    };
    double matrix[36];
    double iso_matrix[36];
    double rotated[36];
    double rotated_ortho[36];
    double midpoint[36];
    double strain[6];
    double bad_constants[9];
    double young = 0.0;
    double poisson = 0.0;
    CcxModel model;
    CcxModel ortho_model;
    CcxModel iso_model;
    CcxMaterial resolved;
    CcxError error;
    int status;
    int i;
    double max_diff;

    /* 工程常数应与由柔度矩阵求逆得到的正交各向异性刚度矩阵一致。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "ENG", &error) == CCX_OK,
                error.message);
    status = ccx_model_set_elastic_engineering(&model, 0, engineering,
                                               &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
                  model.materials[0].elastic_defined == 1 &&
                  model.materials[0].young == 0.0 &&
                  model.materials[0].poisson == 0.0,
              "工程常数材料应保存 ENGINEERING 类型并清零各向同性参数");
    MAT_CHECK(ccx_material_is_anisotropic_elastic(&model.materials[0]) == 1,
              "工程常数材料应被判定为各向异性弹性");
    ccx_model_init(&ortho_model);
    MAT_REQUIRE(ccx_model_add_material(&ortho_model, "ORTHO", &error) ==
                    CCX_OK,
                error.message);
    status = ccx_model_set_elastic_orthotropic(&ortho_model, 0,
                                               equivalent_ortho, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(model.materials[0].elastic_matrix[i] -
                           ortho_model.materials[0].elastic_matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9,
              "工程常数转换矩阵应与等价正交各向异性常数矩阵一致");
    MAT_CHECK(fabs(model.materials[0].elastic_matrix[0] -
                   1152.6990754548165) < 1.0e-9 &&
                  fabs(model.materials[0].elastic_matrix[35] - 600.0) <
                      1.0e-12,
              "工程常数刚度项应与柔度求逆公式一致");
    ccx_model_free(&ortho_model);

    /* 各向同性等效工程常数应与既有 E、nu 矩阵一致。 */
    ccx_error_init(&error);
    ccx_model_init(&iso_model);
    MAT_REQUIRE(ccx_model_add_material(&iso_model, "ISO", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&iso_model, 0, 1000.0, 0.3, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_elastic_solid_matrix(&iso_model.materials[0], 3, 0,
                                         iso_matrix, &error) == CCX_OK,
                error.message);
    ccx_model_free(&iso_model);
    ccx_error_init(&error);
    ccx_model_init(&iso_model);
    MAT_REQUIRE(ccx_model_add_material(&iso_model, "ENGISO", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_engineering(
                    &iso_model, 0, engineering_iso, &error) == CCX_OK,
                error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(iso_model.materials[0].elastic_matrix[i] -
                           iso_matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9,
              "各向同性等效工程常数矩阵应与 E、nu 矩阵一致");
    ccx_model_free(&iso_model);

    /* 三维实体矩阵查询、二维平面应力缩聚与等向参数接口拒绝。 */
    status = ccx_elastic_solid_matrix(&model.materials[0], 3, 0, matrix,
                                      &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(matrix[i] - model.materials[0].elastic_matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff == 0.0,
              "工程常数材料三维实体矩阵应直接使用转换后的刚度矩阵");
    status = ccx_elastic_solid_matrix(&model.materials[0], 2, 0, matrix,
                                      &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    {
        static const int in_plane[3] = {0, 1, 3};
        double full[36];
        double expected[36];
        double d22;
        int a;
        int b;

        memcpy(full, model.materials[0].elastic_matrix, sizeof(full));
        d22 = full[2 * 6 + 2];
        memset(expected, 0, sizeof(expected));
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                expected[in_plane[a] * 6 + in_plane[b]] =
                    full[in_plane[a] * 6 + in_plane[b]] -
                    full[in_plane[a] * 6 + 2] *
                        full[2 * 6 + in_plane[b]] / d22;
            }
        }
        max_diff = 0.0;
        for (i = 0; i < 36; ++i) {
            double diff = fabs(matrix[i] - expected[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
        }
        MAT_CHECK(max_diff < 1.0e-9,
                  "工程常数材料平面应力缩聚矩阵应与解析公式一致");
    }
    ccx_error_init(&error);
    status = ccx_material_elastic_properties(&model.materials[0], 0.0,
                                             &young, &poisson, &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "各向同性参数接口") != NULL,
              "工程常数材料不应通过各向同性参数接口查询");

    /* 方向旋转：工程常数与等价正交各向异性旋转结果一致。 */
    ccx_error_init(&error);
    ccx_model_init(&ortho_model);
    MAT_REQUIRE(ccx_model_add_material(&ortho_model, "ORTHO", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_orthotropic(
                    &ortho_model, 0, equivalent_ortho, &error) == CCX_OK,
                error.message);
    status = ccx_elastic_matrix_rotate(model.materials[0].elastic_matrix,
                                       swap_xy_axes, rotated, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_elastic_matrix_rotate(
        ortho_model.materials[0].elastic_matrix, swap_xy_axes,
        rotated_ortho, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(rotated[i] - rotated_ortho[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9,
              "工程常数矩阵方向旋转结果应与等价正交各向异性一致");
    MAT_CHECK(fabs(rotated[0] - 2314.345362362064) < 1.0e-8 &&
                  fabs(rotated[7] - 1152.6990754548165) < 1.0e-8,
              "绕 z 轴 90 度旋转应交换工程常数 x、y 刚度");
    ccx_model_free(&ortho_model);

    /* 温度相关工程常数点：插值、端点截断、解析副本和类型混用拒绝。 */
    ccx_error_init(&error);
    ccx_model_init(&ortho_model);
    MAT_REQUIRE(ccx_model_add_material(&ortho_model, "TEMP", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_elastic_engineering_point(
                    &ortho_model, 0, engineering, 100.0, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_elastic_engineering_point(
                    &ortho_model, 0, engineering_high, 300.0, &error) ==
                    CCX_OK,
                error.message);
    MAT_CHECK(ortho_model.materials[0].elastic_type ==
                      CCX_ELASTIC_ENGINEERING &&
                  ortho_model.materials[0].elastic_temperature_dependent == 1 &&
                  ortho_model.materials[0].elastic_matrix_point_count == 2,
              "温度相关工程常数点应保存类型与两个温度点");
    status = ccx_material_elastic_matrix_temperature(
        &ortho_model.materials[0], 200.0, midpoint, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double expected =
            0.5 * (ortho_model.materials[0].elastic_matrix_points[0].matrix[i] +
                   ortho_model.materials[0].elastic_matrix_points[1].matrix[i]);
        double diff = fabs(midpoint[i] - expected);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9, "工程常数中间温度矩阵应按分量线性插值");
    status = ccx_material_elastic_matrix_temperature(
        &ortho_model.materials[0], 50.0, matrix, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(matrix[0] - 1152.6990754548165) < 1.0e-9,
              "工程常数低于首温度应取首温度点矩阵");
    status = ccx_material_elastic_matrix_temperature(
        &ortho_model.materials[0], 500.0, matrix, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(matrix[0] - 2.0 * 1152.6990754548165) < 1.0e-8,
              "工程常数高于末温度应取末温度点矩阵");
    status = ccx_material_resolve_temperature(&ortho_model.materials[0],
                                              200.0, &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(resolved.elastic_matrix[i] - midpoint[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9 &&
                  resolved.elastic_type == CCX_ELASTIC_ENGINEERING &&
                  resolved.young == 0.0 && resolved.poisson == 0.0,
              "工程常数温度解析副本应更新插值矩阵并保留 ENGINEERING 类型");
    ccx_error_init(&error);
    status = ccx_model_add_elastic_engineering_point(
        &ortho_model, 0, engineering, 200.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "严格递增") != NULL,
              "工程常数温度数据点温度必须严格递增");
    ccx_error_init(&error);
    status = ccx_model_add_elastic_orthotropic_point(
        &ortho_model, 0, equivalent_ortho, 400.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "不同类型") != NULL,
              "工程常数与正交各向异性温度数据不能混用");
    ccx_model_free(&ortho_model);

    /* 常值接口错误边界：E/G 非正、非有限、泊松比正定失败、重复和组合。 */
    memset(bad_constants, 0, sizeof(bad_constants));
    memcpy(bad_constants, engineering, sizeof(bad_constants));
    bad_constants[0] = 0.0;
    ccx_error_init(&error);
    status = ccx_model_set_elastic_engineering(&model, 0, bad_constants,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "大于 0") != NULL,
              "工程常数接口应拒绝非正 E");
    memcpy(bad_constants, engineering, sizeof(bad_constants));
    bad_constants[7] = -1.0;
    ccx_error_init(&error);
    status = ccx_model_set_elastic_engineering(&model, 0, bad_constants,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "大于 0") != NULL,
              "工程常数接口应拒绝非正 G");
    memcpy(bad_constants, engineering, sizeof(bad_constants));
    bad_constants[3] = 1.5;
    ccx_error_init(&error);
    status = ccx_model_set_elastic_engineering(&model, 0, bad_constants,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "正定") != NULL,
              "工程常数接口应拒绝破坏柔度矩阵正定性的泊松比");
    memcpy(bad_constants, engineering, sizeof(bad_constants));
    bad_constants[4] = NAN;
    ccx_error_init(&error);
    status = ccx_model_set_elastic_engineering(&model, 0, bad_constants,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "有限数") != NULL,
              "工程常数接口应拒绝非有限常数");
    ccx_error_init(&error);
    status = ccx_model_set_elastic_engineering(&model, 0, engineering,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "重复定义") != NULL,
              "工程常数弹性重复定义应被拒绝");
    ccx_error_init(&error);
    status = ccx_model_set_plastic_hardening(&model, 0, 0, &error);
    MAT_CHECK(status == CCX_OK &&
                  model.materials[0].plastic_hardening ==
                      CCX_PLASTIC_HARDENING_ISOTROPIC,
              "三维工程常数线弹性材料应接受 *PLASTIC 硬化类型设置");
    ccx_error_init(&error);
    status = ccx_model_add_creep_point(&model, 0, 1.0, 2.0, 0.0, 0.0, 0,
                                       &error);
    MAT_CHECK(status == CCX_OK && model.materials[0].creep_defined == 1 &&
                  model.materials[0].creep_point_count == 1,
              "工程常数线弹性应接受 *CREEP 参数");
    ccx_error_init(&error);
    status = ccx_model_set_expansion(&model, 0, 1.0e-5, 0.0, &error);
    MAT_CHECK(status == CCX_OK && model.materials[0].expansion_defined == 1,
              "工程常数线弹性实体应接受 *EXPANSION");
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain(&model.materials[0], 1.0, strain,
                                        &error);
    MAT_CHECK(status == CCX_OK &&
                  fabs(strain[0] - 1.0e-5) < 1.0e-16 &&
                  fabs(strain[1] - 1.0e-5) < 1.0e-16 &&
                  fabs(strain[2] - 1.0e-5) < 1.0e-16,
              "工程常数线弹性热应变应返回各向同性膨胀系数乘温差");
    ccx_model_free(&model);
}
