#include "test_material_common.h"

/*
 * 填充一组一般各向异性 21 个弹性常数并整体缩放。
 * constants：输出 21 个常数，顺序与 *ELASTIC,TYPE=ANISOTROPIC 一致；
 * scale：所有常数的统一比例因子。矩阵对角占优且正定，用于检验二维
 * 平面应变完整矩阵、平面应力缩聚及方向耦合项。返回值：无。
 */
static void fill_general_aniso_constants(double constants[21], double scale)
{
    static const double base[21] = {
        1000.0, 200.0, 1100.0, 100.0, 150.0, 1200.0,
        50.0, -30.0, 20.0, 400.0, 10.0, 15.0, -5.0, 25.0,
        500.0, 5.0, -10.0, 8.0, -12.0, 18.0, 600.0
    };
    int i;

    for (i = 0; i < 21; ++i) {
        constants[i] = base[i] * scale;
    }
}

/*
 * 求 6x6 完整刚度矩阵按 σzz=0 缩聚后的面内 3x3 期望矩阵。
 * full：完整 6x6 行主序矩阵（xx、yy、zz、xy、xz、yz）；expected：输出
 * 36 个 double 的期望矩阵，仅在 xx、yy、xy 索引处非零。返回值：无；
 * D_22 非正时输出全零由调用方保证矩阵正定。
 */
static void expected_plane_stress_matrix(const double full[36],
                                         double expected[36])
{
    static const int in_plane[3] = {0, 1, 3};
    double d22 = full[2 * 6 + 2];
    int a;
    int b;

    memset(expected, 0, 36 * sizeof(*expected));
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            expected[in_plane[a] * 6 + in_plane[b]] =
                full[in_plane[a] * 6 + in_plane[b]] -
                full[in_plane[a] * 6 + 2] *
                    full[2 * 6 + in_plane[b]] / d22;
        }
    }
}

/*
 * 比较两个 6x6 矩阵全部分量的最大绝对差。
 * left、right：待比较的两个 36 分量行主序矩阵。
 * 返回值：最大绝对差。
 */
static double matrix_max_difference(const double left[36],
                                    const double right[36])
{
    double maximum = 0.0;
    int i;

    for (i = 0; i < 36; ++i) {
        double difference = fabs(left[i] - right[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    return maximum;
}

/*
 * 检查一般各向异性材料的二维平面应变/平面应力矩阵、面外应变关系以及
 * 与三维同构应变路径的应力一致性。
 */
void test_2d_anisotropic_matrices(void)
{
    double constants[21];
    double plane_strain[36];
    double plane_stress[36];
    double expected[36];
    double full[36];
    double strain3[6] = {0.001, -0.0004, 0.0, 0.002, 0.0, 0.0};
    double in_plane[3] = {0.001, -0.0004, 0.002};
    double stress3[6];
    double stress2[6];
    double ezz = 0.0;
    double max_diff;
    CcxModel model;
    CcxMaterial iso;
    CcxMaterial *material;
    CcxError error;
    int a;
    int b;
    int i;
    int status;

    fill_general_aniso_constants(constants, 1.0);
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "ANISO", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_anisotropic(&model, 0, constants,
                                                  &error) == CCX_OK,
                error.message);
    material = &model.materials[0];
    memcpy(full, material->elastic_matrix, sizeof(full));

    /* 平面应变使用完整 6x6 矩阵。 */
    status = ccx_elastic_solid_matrix(material, 2, 1, plane_strain, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = matrix_max_difference(plane_strain, full);
    MAT_CHECK(max_diff == 0.0, "各向异性平面应变应返回完整矩阵");

    /* 平面应力按 σzz=0 缩聚面内 3x3 并清零其余行列。 */
    status = ccx_elastic_solid_matrix(material, 2, 0, plane_stress, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected_plane_stress_matrix(full, expected);
    max_diff = matrix_max_difference(plane_stress, expected);
    MAT_CHECK(max_diff < 1.0e-10,
              "各向异性平面应力缩聚矩阵应与解析公式一致");
    MAT_CHECK(plane_stress[2 * 6 + 2] == 0.0 &&
                  plane_stress[4 * 6 + 4] == 0.0 &&
                  plane_stress[5 * 6 + 5] == 0.0 &&
                  plane_stress[4 * 6 + 0] == 0.0 &&
                  plane_stress[5 * 6 + 1] == 0.0,
              "平面应力缩聚矩阵仅在面内分量处非零");
    for (a = 0; a < 6; ++a) {
        for (b = 0; b < 6; ++b) {
            MAT_CHECK(fabs(plane_stress[a * 6 + b] -
                           plane_stress[b * 6 + a]) <= 1.0e-10 &&
                          (!isfinite(plane_stress[a * 6 + b]) ? 0 : 1),
                      "平面应力缩聚矩阵应对称有限");
        }
    }
    {
        double vector[6] = {0.01, -0.005, 0.0, 0.002, 0.0, 0.0};
        MAT_CHECK(matrix_quadratic_form(plane_stress, vector, 6) > 0.0,
                  "平面应力缩聚矩阵应正定");
    }

    /* 面外应变满足完整矩阵 σzz=0，并与三维同构应变路径应力一致。 */
    status = ccx_material_plane_stress_ezz(material, 0.0, in_plane, &ezz,
                                           &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    strain3[2] = ezz;
    {
        double numerator = full[2 * 6 + 0] * in_plane[0] +
                           full[2 * 6 + 1] * in_plane[1] +
                           full[2 * 6 + 3] * in_plane[2];
        MAT_CHECK(fabs(ezz + numerator / full[2 * 6 + 2]) < 1.0e-14,
                  "平面应力面外应变应等于 -(D20εxx+D21εyy+D23γxy)/D22");
    }
    memset(stress3, 0, sizeof(stress3));
    memset(stress2, 0, sizeof(stress2));
    for (i = 0; i < 6; ++i) {
        for (a = 0; a < 6; ++a) {
            stress3[i] += full[i * 6 + a] * strain3[a];
        }
        for (a = 0; a < 6; ++a) {
            stress2[i] += plane_stress[i * 6 + a] * strain3[a];
        }
    }
    MAT_CHECK(fabs(stress3[2]) <= 1.0e-10,
              "平面应力条件下完整矩阵 σzz 应为零");
    max_diff = 0.0;
    for (i = 0; i < 4; ++i) {
        double difference = fabs(stress3[i] - stress2[i]);
        if (difference > max_diff) {
            max_diff = difference;
        }
    }
    MAT_CHECK(max_diff <= 1.0e-9,
              "平面应力缩聚应力应与三维同构应变路径一致");

    /* 无效维数与非各向异性材料接口拒绝。 */
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix(material, 1, 0, plane_stress, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "维数无效") != NULL,
              "各向异性材料矩阵应拒绝无效维数");
    memset(&iso, 0, sizeof(iso));
    snprintf(iso.name, sizeof(iso.name), "ISO");
    iso.young = 1000.0;
    iso.poisson = 0.25;
    iso.elastic_defined = 1;
    ccx_error_init(&error);
    status = ccx_material_plane_stress_ezz(&iso, 0.0, in_plane, &ezz,
                                           &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "各向异性") != NULL,
              "面外应变接口应拒绝各向同性材料");
    ccx_error_init(&error);
    status = ccx_material_plane_stress_ezz(NULL, 0.0, in_plane, &ezz,
                                           &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "为空") != NULL,
              "面外应变接口应拒绝空材料");
    ccx_model_free(&model);
}

/*
 * 检查正交各向异性与工程常数二维缩聚解析值、各向同性退化一致性。
 */
void test_2d_orthotropic_engineering_matrices(void)
{
    static const double ortho_constants[9] = {
        1000.0, 200.0, 1100.0, 100.0, 150.0, 1200.0,
        400.0, 500.0, 600.0
    };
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
    double plane_stress[36];
    double plane_strain[36];
    double full[36];
    double iso_plane_stress[36];
    double iso_plane_strain[36];
    double aniso_iso_constants[21];
    double iso3d[36];
    double max_diff;
    CcxModel ortho_model;
    CcxModel engineering_model;
    CcxModel equivalent_model;
    CcxModel iso_model;
    CcxModel aniso_iso_model;
    CcxModel engineering_iso_model;
    CcxMaterial *material;
    CcxMaterial iso03;
    CcxError error;
    double d22;
    int i;
    int status;

    /* 正交各向异性解析缩聚：D_xxzz=100, D_yyzz=150, D_zzzz=1200。 */
    ccx_error_init(&error);
    ccx_model_init(&ortho_model);
    MAT_REQUIRE(ccx_model_add_material(&ortho_model, "ORTHO", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_orthotropic(&ortho_model, 0,
                                                  ortho_constants,
                                                  &error) == CCX_OK,
                error.message);
    material = &ortho_model.materials[0];
    memcpy(full, material->elastic_matrix, sizeof(full));
    status = ccx_elastic_solid_matrix(material, 2, 1, plane_strain, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = matrix_max_difference(plane_strain, full);
    MAT_CHECK(max_diff == 0.0, "正交各向异性平面应变应使用完整矩阵");
    status = ccx_elastic_solid_matrix(material, 2, 0, plane_stress, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    d22 = 1200.0;
    MAT_CHECK(fabs(plane_stress[0] - (1000.0 - 100.0 * 100.0 / d22)) <
                  1.0e-12 &&
                  fabs(plane_stress[1] - (200.0 - 100.0 * 150.0 / d22)) <
                      1.0e-12 &&
                  fabs(plane_stress[7] - (1100.0 - 150.0 * 150.0 / d22)) <
                      1.0e-12 &&
                  fabs(plane_stress[21] - 400.0) < 1.0e-12 &&
                  fabs(plane_stress[2 * 6 + 2]) < 1.0e-12,
              "正交各向异性平面应力缩聚解析值错误");
    ccx_model_free(&ortho_model);

    /* 工程常数与等价正交各向异性的二维平面应力矩阵一致。 */
    ccx_model_init(&engineering_model);
    ccx_model_init(&equivalent_model);
    MAT_REQUIRE(ccx_model_add_material(&engineering_model, "ENG", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_engineering(
                    &engineering_model, 0, engineering, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_material(&equivalent_model, "EQ", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_orthotropic(
                    &equivalent_model, 0, equivalent_ortho, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_elastic_solid_matrix(&engineering_model.materials[0], 2,
                                         0, plane_stress, &error) == CCX_OK,
                error.message);
    {
        double condensed[36];
        expected_plane_stress_matrix(
            equivalent_model.materials[0].elastic_matrix, condensed);
        max_diff = matrix_max_difference(plane_stress, condensed);
        MAT_CHECK(max_diff < 1.0e-9,
                  "工程常数平面应力缩聚应与等价正交各向异性一致");
    }
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix(&engineering_model.materials[0], 2, 0,
                                      plane_stress, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_model_free(&engineering_model);
    ccx_model_free(&equivalent_model);

    /* 各向同性退化：E、nu 矩阵与三种各向异性表示在二维路径一致。 */
    ccx_model_init(&iso_model);
    MAT_REQUIRE(ccx_model_add_material(&iso_model, "ISO", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&iso_model, 0, 1000.0, 0.25, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_elastic_solid_matrix(&iso_model.materials[0], 3, 0,
                                         iso3d, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_elastic_solid_matrix(&iso_model.materials[0], 2, 0,
                                         iso_plane_stress, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_elastic_solid_matrix(&iso_model.materials[0], 2, 1,
                                         iso_plane_strain, &error) == CCX_OK,
                error.message);
    aniso_iso_constants[0] = iso3d[0];
    aniso_iso_constants[1] = iso3d[1];
    aniso_iso_constants[2] = iso3d[7];
    aniso_iso_constants[3] = iso3d[2];
    aniso_iso_constants[4] = iso3d[8];
    aniso_iso_constants[5] = iso3d[14];
    aniso_iso_constants[6] = iso3d[3];
    aniso_iso_constants[7] = iso3d[9];
    aniso_iso_constants[8] = iso3d[15];
    aniso_iso_constants[9] = iso3d[21];
    aniso_iso_constants[10] = iso3d[4];
    aniso_iso_constants[11] = iso3d[10];
    aniso_iso_constants[12] = iso3d[16];
    aniso_iso_constants[13] = iso3d[22];
    aniso_iso_constants[14] = iso3d[28];
    aniso_iso_constants[15] = iso3d[5];
    aniso_iso_constants[16] = iso3d[11];
    aniso_iso_constants[17] = iso3d[17];
    aniso_iso_constants[18] = iso3d[23];
    aniso_iso_constants[19] = iso3d[29];
    aniso_iso_constants[20] = iso3d[35];
    ccx_model_init(&aniso_iso_model);
    MAT_REQUIRE(ccx_model_add_material(&aniso_iso_model, "AISO", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_anisotropic(
                    &aniso_iso_model, 0, aniso_iso_constants, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_elastic_solid_matrix(&aniso_iso_model.materials[0], 2, 0,
                                         plane_stress, &error) == CCX_OK,
                error.message);
    MAT_CHECK(matrix_max_difference(plane_stress, iso_plane_stress) <
                  1.0e-9,
              "各向异性各向同性退化平面应力矩阵应与 E、nu 一致");
    MAT_REQUIRE(ccx_elastic_solid_matrix(&aniso_iso_model.materials[0], 2, 1,
                                         plane_strain, &error) == CCX_OK,
                error.message);
    MAT_CHECK(matrix_max_difference(plane_strain, iso_plane_strain) <
                  1.0e-9,
              "各向异性各向同性退化平面应变矩阵应与 E、nu 一致");
    ccx_model_free(&aniso_iso_model);

    /* 工程常数各向同性退化在二维平面应力路径一致。 */
    ccx_model_init(&engineering_iso_model);
    MAT_REQUIRE(ccx_model_add_material(&engineering_iso_model, "EISO",
                                       &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_engineering(
                    &engineering_iso_model, 0, engineering_iso, &error) ==
                    CCX_OK,
                error.message);
    memset(&iso03, 0, sizeof(iso03));
    snprintf(iso03.name, sizeof(iso03.name), "ISO03");
    iso03.young = 1000.0;
    iso03.poisson = 0.3;
    iso03.elastic_defined = 1;
    MAT_REQUIRE(ccx_elastic_solid_matrix(&iso03, 2, 0, iso_plane_stress,
                                         &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_elastic_solid_matrix(&engineering_iso_model.materials[0],
                                         2, 0, plane_stress, &error) ==
                    CCX_OK,
                error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double difference = fabs(plane_stress[i] -
                                 iso_plane_stress[i]);
        if (difference > max_diff) {
            max_diff = difference;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9,
              "工程常数各向同性退化二维平面应力矩阵应与 E、nu 一致");
    ccx_error_init(&error);
    status = ccx_material_plane_stress_ezz(
        &engineering_iso_model.materials[0], 0.0,
        (const double[3]){0.001, -0.0004, 0.002}, full, &error);
    MAT_CHECK(status == CCX_OK,
              "工程常数材料平面应力面外应变查询应可用");
    ccx_model_free(&engineering_iso_model);
    ccx_model_free(&iso_model);
}

/*
 * 检查温度相关各向异性材料的二维插值矩阵、平面应力缩聚和面外应变，
 * 以及非有限温度等错误边界。
 */
void test_2d_anisotropic_temperature(void)
{
    double constants_low[21];
    double constants_high[21];
    double full_low[36];
    double full_mid[36];
    double plane_stress[36];
    double plane_strain[36];
    double expected[36];
    double in_plane[3] = {0.001, -0.0004, 0.002};
    double ezz = 0.0;
    double expected_ezz;
    double max_diff;
    CcxModel model;
    CcxMaterial *material;
    CcxError error;
    int i;
    int status;

    fill_general_aniso_constants(constants_low, 1.0);
    fill_general_aniso_constants(constants_high, 2.0);
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "TEMP", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_elastic_anisotropic_point(
                    &model, 0, constants_low, 100.0, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_elastic_anisotropic_point(
                    &model, 0, constants_high, 300.0, &error) == CCX_OK,
                error.message);
    material = &model.materials[0];
    MAT_CHECK(material->elastic_type == CCX_ELASTIC_ANISOTROPIC &&
                  material->elastic_temperature_dependent == 1 &&
                  material->elastic_matrix_point_count == 2,
              "温度相关各向异性材料应保存两个温度点");

    status = ccx_elastic_solid_matrix_temperature(material, 200.0, 2, 1,
                                                  plane_strain, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    memcpy(full_low, material->elastic_matrix_points[0].matrix,
           sizeof(full_low));
    memset(full_mid, 0, sizeof(full_mid));
    for (i = 0; i < 36; ++i) {
        full_mid[i] = 1.5 * full_low[i];
    }
    max_diff = matrix_max_difference(plane_strain, full_mid);
    MAT_CHECK(max_diff < 1.0e-9,
              "二维平面应变温度矩阵应按完整矩阵插值");
    status = ccx_elastic_solid_matrix_temperature(material, 200.0, 2, 0,
                                                  plane_stress, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected_plane_stress_matrix(full_mid, expected);
    max_diff = matrix_max_difference(plane_stress, expected);
    MAT_CHECK(max_diff < 1.0e-9,
              "二维平面应力温度缩聚矩阵应与插值完整矩阵缩聚一致");
    status = ccx_material_plane_stress_ezz(material, 200.0, in_plane, &ezz,
                                           &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected_ezz = -(full_mid[2 * 6 + 0] * in_plane[0] +
                     full_mid[2 * 6 + 1] * in_plane[1] +
                     full_mid[2 * 6 + 3] * in_plane[2]) /
                   full_mid[2 * 6 + 2];
    MAT_CHECK(fabs(ezz - expected_ezz) < 1.0e-12,
              "二维平面应力温度面外应变应使用插值完整矩阵");
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix_temperature(material, NAN, 2, 0,
                                                  plane_stress, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "温度") != NULL,
              "二维各向异性温度查询应拒绝非有限温度");
    ccx_model_free(&model);
}
