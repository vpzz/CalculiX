#include "test_material_common.h"

/*
 * 各向异性热膨胀材料级测试：六分量系数温度插值与端点、secant 热应变、
 * ZERO 参考温度、热应变旋转与刚度旋转一致性、解析副本兼容和错误边界。
 */

/*
 * 构造一个只含单个材料对象的模型并添加名称 M 的材料。
 * model：输出模型；error：错误对象。返回值：成功返回 CCX_OK。
 */
static int build_single_material_model(CcxModel *model, CcxError *error)
{
    ccx_model_init(model);
    return ccx_model_add_material(model, "M", error);
}

/*
 * 比较两个六分量数组的最大绝对差。
 * left、right：六分量数组。返回值：最大绝对差。
 */
static double vector6_difference(const double left[6], const double right[6])
{
    double maximum = 0.0;
    int i;

    for (i = 0; i < 6; ++i) {
        double difference = fabs(left[i] - right[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    return maximum;
}

/*
 * 用独立张量公式把局部应力 Voigt 向量旋转到整体坐标（剪应力不乘 2）。
 * local：局部六分量应力 [xx,yy,zz,xy,xz,yz]；axes：行主序 3x3 方向余弦；
 * global：输出整体应力分量。返回值：无。
 */
static void rotate_stress_vector(const double local[6], const double axes[9],
                                 double global[6])
{
    double tensor[3][3];
    double rotated[3][3];
    int i;
    int j;
    int a;
    int b;

    tensor[0][0] = local[0];
    tensor[1][1] = local[1];
    tensor[2][2] = local[2];
    tensor[0][1] = tensor[1][0] = local[3];
    tensor[0][2] = tensor[2][0] = local[4];
    tensor[1][2] = tensor[2][1] = local[5];
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            rotated[i][j] = 0.0;
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) {
                    rotated[i][j] += axes[i * 3 + a] * axes[j * 3 + b] *
                                     tensor[a][b];
                }
            }
        }
    }
    global[0] = rotated[0][0];
    global[1] = rotated[1][1];
    global[2] = rotated[2][2];
    global[3] = rotated[0][1];
    global[4] = rotated[0][2];
    global[5] = rotated[1][2];
}

/*
 * 检查常值与温度相关六分量膨胀系数、插值、端点、secant 计算和解析副本。
 */
void test_anisotropic_expansion_material_vectors(void)
{
    CcxModel model;
    CcxMaterial resolved;
    CcxMaterial manual;
    CcxError error;
    CcxExpansionPoint manual_points[2] = {
        {0.0, 1.0e-5, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}},
        {100.0, 2.0e-5, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}}
    };
    double ortho[6] = {1.0e-5, 2.0e-5, 3.0e-5, 9.0e-6, 8.0e-6, 7.0e-6};
    double ortho_low[6] = {1.0e-5, 2.0e-5, 3.0e-5, 0.0, 0.0, 0.0};
    double ortho_high[6] = {2.0e-5, 4.0e-5, 6.0e-5, 0.0, 0.0, 0.0};
    double aniso_low[6] = {1.0e-5, 2.0e-5, 3.0e-5, 4.0e-6, 5.0e-6, 6.0e-6};
    double aniso_high[6] = {2.0e-5, 4.0e-5, 6.0e-5, 8.0e-6, 1.0e-5, 1.2e-5};
    double expected[6];
    double coefficients[6];
    double strain[6];
    double expansion;
    int status;

    /* 常值 ORTHO 向量设置、规范化和各查询接口。 */
    ccx_error_init(&error);
    MAT_REQUIRE(build_single_material_model(&model, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, 1000.0, 0.3, &error) ==
                    CCX_OK,
                error.message);
    status = ccx_model_set_expansion_vector(
        &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho, 20.0, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].expansion_type ==
                      CCX_EXPANSION_ORTHOTROPIC &&
                  fabs(model.materials[0].expansion_zero - 20.0) < 1.0e-12 &&
                  fabs(model.materials[0].expansion_vector[0] - 1.0e-5) <
                      1.0e-16 &&
                  fabs(model.materials[0].expansion_vector[2] - 3.0e-5) <
                      1.0e-16 &&
                  model.materials[0].expansion_vector[3] == 0.0 &&
                  model.materials[0].expansion_vector[5] == 0.0 &&
                  fabs(model.materials[0].expansion - 1.0e-5) < 1.0e-16,
              "常值 ORTHO 向量应保存并清零高阶分量");
    status = ccx_material_expansion_coefficients(&model.materials[0], 0.0,
                                                 coefficients, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = 1.0e-5; expected[1] = 2.0e-5; expected[2] = 3.0e-5;
    expected[3] = 0.0; expected[4] = 0.0; expected[5] = 0.0;
    MAT_CHECK(vector6_difference(coefficients, expected) < 1.0e-18,
              "常值 ORTHO 系数向量应返回三个正分量和零剪分量");
    status = ccx_material_expansion_coefficient(&model.materials[0], 55.0,
                                                &expansion, &error);
    MAT_CHECK(status == CCX_OK && fabs(expansion - 1.0e-5) < 1.0e-16,
              "兼容标量膨胀系数接口应返回第一分量");
    MAT_CHECK(ccx_material_expansion_is_isotropic(&model.materials[0]) == 0 &&
                  ccx_material_expansion_has_out_of_plane_shear(
                      &model.materials[0]) == 0,
              "ORTHO 膨胀应标记为非各向同性且无面外剪系数");
    status = ccx_elastic_thermal_strain(&model.materials[0], 10.0, strain,
                                        &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = 1.0e-4; expected[1] = 2.0e-4; expected[2] = 3.0e-4;
    expected[3] = 0.0; expected[4] = 0.0; expected[5] = 0.0;
    MAT_CHECK(vector6_difference(strain, expected) < 1.0e-18,
              "常值 ORTHO 热应变应为各分量系数乘温差");
    status = ccx_elastic_thermal_strain_temperature(
        &model.materials[0], 70.0, 30.0, strain, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = 4.0e-4; expected[1] = 8.0e-4; expected[2] = 1.2e-3;
    expected[3] = 0.0; expected[4] = 0.0; expected[5] = 0.0;
    MAT_CHECK(vector6_difference(strain, expected) < 1.0e-17,
              "常值 ORTHO 温度热应变应与 ZERO 无关并按温差缩放");
    ccx_model_free(&model);

    /* 温度相关 ORTHO：各分量独立分段线性插值与端点截断。 */
    ccx_error_init(&error);
    MAT_REQUIRE(build_single_material_model(&model, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, 1000.0, 0.3, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_expansion_point_vector(
                    &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho_low, 0.0,
                    10.0, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_expansion_point_vector(
                    &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho_high, 100.0,
                    10.0, &error) == CCX_OK,
                error.message);
    MAT_CHECK(model.materials[0].expansion_point_count == 2 &&
                  model.materials[0].expansion_temperature_dependent == 1,
              "温度相关 ORTHO 应保存两个数据点");
    status = ccx_material_expansion_coefficients(&model.materials[0], 50.0,
                                                 coefficients, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = 1.5e-5; expected[1] = 3.0e-5; expected[2] = 4.5e-5;
    expected[3] = 0.0; expected[4] = 0.0; expected[5] = 0.0;
    MAT_CHECK(vector6_difference(coefficients, expected) < 1.0e-18,
              "温度相关 ORTHO 中间温度应按分量线性插值");
    status = ccx_material_expansion_coefficients(&model.materials[0], -50.0,
                                                 coefficients, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(vector6_difference(coefficients, ortho_low) < 1.0e-18,
              "温度相关 ORTHO 低于首点应取首点系数");
    status = ccx_material_expansion_coefficients(&model.materials[0], 500.0,
                                                 coefficients, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(vector6_difference(coefficients, ortho_high) < 1.0e-18,
              "温度相关 ORTHO 高于末点应取末点系数");
    status = ccx_elastic_thermal_strain_temperature(
        &model.materials[0], 50.0, 20.0, strain, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = 1.5e-5 * 40.0 - 1.2e-5 * 10.0;
    expected[1] = 3.0e-5 * 40.0 - 2.4e-5 * 10.0;
    expected[2] = 4.5e-5 * 40.0 - 3.6e-5 * 10.0;
    expected[3] = 0.0; expected[4] = 0.0; expected[5] = 0.0;
    MAT_CHECK(vector6_difference(strain, expected) < 1.0e-16,
              "温度相关 ORTHO secant 热应变应按各分量和 ZERO 计算");
    status = ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                              &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(resolved.expansion_vector[0] - 1.5e-5) < 1.0e-18 &&
                  fabs(resolved.expansion_vector[1] - 3.0e-5) < 1.0e-18 &&
                  fabs(resolved.expansion - 1.5e-5) < 1.0e-18 &&
                  resolved.expansion_type == CCX_EXPANSION_ORTHOTROPIC &&
                  resolved.temperature_resolved == 1,
              "材料温度解析副本应更新六分量膨胀向量和兼容标量");
    ccx_model_free(&model);

    /* 温度相关 ANISO 六分量（含工程剪应变系数）。 */
    ccx_error_init(&error);
    MAT_REQUIRE(build_single_material_model(&model, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, 1000.0, 0.3, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_expansion_point_vector(
                    &model, 0, CCX_EXPANSION_ANISOTROPIC, aniso_low, 20.0,
                    20.0, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_expansion_point_vector(
                    &model, 0, CCX_EXPANSION_ANISOTROPIC, aniso_high, 120.0,
                    20.0, &error) == CCX_OK,
                error.message);
    MAT_CHECK(ccx_material_expansion_is_isotropic(&model.materials[0]) == 0 &&
                  ccx_material_expansion_has_out_of_plane_shear(
                      &model.materials[0]) == 1,
              "ANISO 含面外剪系数时面外剪检查应返回 1");
    status = ccx_material_expansion_coefficients(&model.materials[0], 70.0,
                                                 coefficients, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = 1.5e-5; expected[1] = 3.0e-5; expected[2] = 4.5e-5;
    expected[3] = 6.0e-6; expected[4] = 7.5e-6; expected[5] = 9.0e-6;
    MAT_CHECK(vector6_difference(coefficients, expected) < 1.0e-18,
              "温度相关 ANISO 六个分量应各自独立插值");
    status = ccx_elastic_thermal_strain_temperature(
        &model.materials[0], 70.0, 20.0, strain, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = 1.5e-5 * 50.0; expected[1] = 3.0e-5 * 50.0;
    expected[2] = 4.5e-5 * 50.0; expected[3] = 6.0e-6 * 50.0;
    expected[4] = 7.5e-6 * 50.0; expected[5] = 9.0e-6 * 50.0;
    MAT_CHECK(vector6_difference(strain, expected) < 1.0e-16,
              "温度相关 ANISO secant 热应变应包含全部六个分量");
    status = ccx_material_resolve_temperature(&model.materials[0], 70.0,
                                              &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(resolved.expansion_vector[5] - 9.0e-6) < 1.0e-18 &&
                  fabs(resolved.expansion - 1.5e-5) < 1.0e-18,
              "ANISO 温度解析副本应保存插值后的全部系数");
    ccx_model_free(&model);

    /* 旧结构手动初始化的 ISO 材料继续表示各向同性。 */
    memset(&manual, 0, sizeof(manual));
    snprintf(manual.name, sizeof(manual.name), "ISO_MANUAL");
    manual.elastic_defined = 1;
    manual.young = 1000.0;
    manual.poisson = 0.3;
    manual.expansion_defined = 1;
    manual.expansion = 2.0e-5;
    manual.expansion_zero = 10.0;
    status = ccx_material_expansion_coefficients(&manual, 5.0,
                                                 coefficients, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = 2.0e-5; expected[1] = 2.0e-5; expected[2] = 2.0e-5;
    expected[3] = 0.0; expected[4] = 0.0; expected[5] = 0.0;
    MAT_CHECK(vector6_difference(coefficients, expected) < 1.0e-18 &&
                  ccx_material_expansion_is_isotropic(&manual) == 1,
              "手动手工 ISO 材料应仍按各向同性膨胀处理");
    manual.expansion_temperature_dependent = 1;
    manual.expansion_points = manual_points;
    manual.expansion_point_count = 2;
    manual.expansion = 1.0e-5;
    status = ccx_material_expansion_coefficients(&manual, 50.0,
                                                 coefficients, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = 1.5e-5; expected[1] = 1.5e-5; expected[2] = 1.5e-5;
    expected[3] = 0.0; expected[4] = 0.0; expected[5] = 0.0;
    MAT_CHECK(vector6_difference(coefficients, expected) < 1.0e-18,
              "旧式温度点结构应使用 expansion 字段插值各向同性系数");
    status = ccx_elastic_thermal_strain_temperature(
        &manual, 60.0, 40.0, strain, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(strain[0] - 3.8e-4) < 1.0e-17 &&
                  fabs(strain[3]) < 1.0e-18,
              "旧式 ISO 温度热应变应与既有 secant 行为一致");
}

/*
 * 检查六分量热应变旋转在 90/45 度和任意正交基下与独立张量公式及刚度
 * 旋转一致，以及输入错误边界。
 */
void test_thermal_strain_rotation_material(void)
{
    static const double pi = 3.14159265358979323846;
    CcxModel model;
    CcxError error;
    double local[6] = {1.0e-5, 2.0e-5, 3.0e-5, 4.0e-6, 5.0e-6, 6.0e-6};
    double global[6];
    double expected[6];
    double axes90[9] = {0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    double axes45[9];
    double axes_arbitrary[9];
    double axis[3];
    double angle;
    double c;
    double s;
    double local_stiffness[36];
    double global_stiffness[36];
    double global_thermal[6];
    double local_stress[6];
    double rotated_local_stress[6];
    double global_thermal_stress[6];
    double ortho_constants[9] = {1000.0, 300.0, 2000.0, 200.0, 250.0, 3000.0,
                                 400.0, 500.0, 600.0};
    double normal_local[6] = {1.0e-5, 2.0e-5, 3.0e-5, 0.0, 0.0, 0.0};
    double isotropic[6] = {2.0e-5, 2.0e-5, 2.0e-5, 0.0, 0.0, 0.0};
    double sum;
    int i;
    int j;
    int status;

    /* 90 度绕 z 轴旋转：局部 x/y 分量交换，剪分量按张量变换。 */
    status = ccx_elastic_thermal_strain_rotate(local, axes90, global, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = local[1];
    expected[1] = local[0];
    expected[2] = local[2];
    expected[3] = -local[3];
    expected[4] = -local[5];
    expected[5] = local[4];
    MAT_CHECK(vector6_difference(global, expected) < 1.0e-18,
              "90 度热应变旋转分量错误");

    /* 45 度绕 z 轴旋转纯正应变。 */
    c = cos(0.25 * pi);
    s = sin(0.25 * pi);
    axes45[0] = c; axes45[1] = -s; axes45[2] = 0.0;
    axes45[3] = s; axes45[4] = c; axes45[5] = 0.0;
    axes45[6] = 0.0; axes45[7] = 0.0; axes45[8] = 1.0;
    status = ccx_elastic_thermal_strain_rotate(normal_local, axes45, global,
                                               &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expected[0] = 1.5e-5;
    expected[1] = 1.5e-5;
    expected[2] = 3.0e-5;
    expected[3] = -1.0e-5;
    expected[4] = 0.0;
    expected[5] = 0.0;
    MAT_CHECK(vector6_difference(global, expected) < 1.0e-18,
              "45 度热应变旋转正分量和工程剪分量错误");

    /* 各向同性热应变在任意正交基下不变。 */
    for (i = 0; i < 9; ++i) {
        axes_arbitrary[i] = axes45[i];
    }
    status = ccx_elastic_thermal_strain_rotate(isotropic, axes_arbitrary,
                                               global, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(vector6_difference(global, isotropic) < 1.0e-18,
              "各向同性热应变旋转后应保持不变");

    /* 任意轴正交基与独立张量公式一致。 */
    axis[0] = 1.0;
    axis[1] = 2.0;
    axis[2] = 3.0;
    {
        double norm = sqrt(14.0);
        double u = axis[0] / norm;
        double v = axis[1] / norm;
        double w = axis[2] / norm;
        angle = 0.7;
        c = cos(angle);
        s = sin(angle);
        /* 以单位轴 (u,v,w) 的罗德里格斯旋转构造正交轴列。 */
        {
            double vectors[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
            int col;
            double dot;
            double cross[3];
            for (col = 0; col < 3; ++col) {
                dot = u * vectors[col][0] + v * vectors[col][1] +
                      w * vectors[col][2];
                cross[0] = v * vectors[col][2] - w * vectors[col][1];
                cross[1] = w * vectors[col][0] - u * vectors[col][2];
                cross[2] = u * vectors[col][1] - v * vectors[col][0];
                for (i = 0; i < 3; ++i) {
                    axes_arbitrary[i * 3 + col] =
                        c * vectors[col][i] + (1.0 - c) * dot *
                        ((i == 0) ? u : ((i == 1) ? v : w)) +
                        s * cross[i];
                }
            }
        }
    }
    status = ccx_elastic_thermal_strain_rotate(local, axes_arbitrary, global,
                                               &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    {
        double tensor[3][3];
        double rotated[3][3];
        tensor[0][0] = local[0];
        tensor[1][1] = local[1];
        tensor[2][2] = local[2];
        tensor[0][1] = tensor[1][0] = 0.5 * local[3];
        tensor[0][2] = tensor[2][0] = 0.5 * local[4];
        tensor[1][2] = tensor[2][1] = 0.5 * local[5];
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                sum = 0.0;
                {
                    int a;
                    int b;
                    for (a = 0; a < 3; ++a) {
                        for (b = 0; b < 3; ++b) {
                            sum += axes_arbitrary[i * 3 + a] *
                                   axes_arbitrary[j * 3 + b] *
                                   tensor[a][b];
                        }
                    }
                }
                rotated[i][j] = sum;
            }
        }
        expected[0] = rotated[0][0];
        expected[1] = rotated[1][1];
        expected[2] = rotated[2][2];
        expected[3] = 2.0 * rotated[0][1];
        expected[4] = 2.0 * rotated[0][2];
        expected[5] = 2.0 * rotated[1][2];
    }
    MAT_CHECK(vector6_difference(global, expected) < 1.0e-18,
              "任意正交基热应变旋转应与独立张量公式一致");

    /* 与刚度旋转一致性：D_g * eps_g = rotate(D_l * eps_l)。 */
    ccx_error_init(&error);
    MAT_REQUIRE(build_single_material_model(&model, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_orthotropic(
                    &model, 0, ortho_constants, &error) == CCX_OK,
                error.message);
    status = ccx_material_elastic_matrix_temperature(
        &model.materials[0], 0.0, local_stiffness, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_elastic_matrix_rotate(local_stiffness, axes_arbitrary,
                                       global_stiffness, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_elastic_thermal_strain_rotate(local, axes_arbitrary,
                                               global_thermal, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6; ++i) {
        local_stress[i] = 0.0;
        global_thermal_stress[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            local_stress[i] += local_stiffness[i * 6 + j] * local[j];
            global_thermal_stress[i] +=
                global_stiffness[i * 6 + j] * global_thermal[j];
        }
    }
    rotate_stress_vector(local_stress, axes_arbitrary, rotated_local_stress);
    MAT_CHECK(vector6_difference(global_thermal_stress,
                                 rotated_local_stress) < 1.0e-12,
              "旋转后热应变与旋转刚度乘积应与局部应力旋转一致");
    ccx_model_free(&model);

    /* 错误边界，每次调用前重置错误对象以避免覆盖保护。 */
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain_rotate(NULL, axes90, global, &error);
    MAT_CHECK(status != CCX_OK, "热应变旋转空输入应报错");
    ccx_error_init(&error);
    local[0] = NAN;
    status = ccx_elastic_thermal_strain_rotate(local, axes90, global,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "有限数") != NULL,
              "热应变旋转非有限输入应报错");
    local[0] = 1.0e-5;
    ccx_error_init(&error);
    axes45[4] = NAN;
    status = ccx_elastic_thermal_strain_rotate(local, axes45, global,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "有限数") != NULL,
              "热应变旋转方向余弦非有限应报错");
    axes45[4] = c;
}

/*
 * 检查热膨胀向量设置、数据点顺序、ZERO 一致性、类型混用和材料组合错误。
 */
void test_anisotropic_expansion_material_errors(void)
{
    CcxModel model;
    CcxError error;
    double ortho[6] = {1.0e-5, 2.0e-5, 3.0e-5, 0.0, 0.0, 0.0};
    double aniso[6] = {1.0e-5, 2.0e-5, 3.0e-5, 0.0, 0.0, 0.0};
    double coefficients[6];
    double strain[6];
    double bad[6] = {1.0e-5, NAN, 3.0e-5, 0.0, 0.0, 0.0};
    int status;

    ccx_error_init(&error);
    MAT_REQUIRE(build_single_material_model(&model, &error) == CCX_OK,
                error.message);
    ccx_error_init(&error);
    status = ccx_model_set_expansion_vector(&model, 0, 7, ortho, 0.0,
                                            &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "类型") != NULL,
              "无效热膨胀类型应报错");
    ccx_error_init(&error);
    status = ccx_model_set_expansion_vector(&model, 0,
                                            CCX_EXPANSION_ORTHOTROPIC, bad,
                                            0.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "有限数") != NULL,
              "非有限膨胀系数应报错");
    ccx_error_init(&error);
    status = ccx_model_set_expansion_vector(&model, 0,
                                            CCX_EXPANSION_ORTHOTROPIC, ortho,
                                            NAN, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "有限数") != NULL,
              "非有限 ZERO 应报错");
    ccx_error_init(&error);
    status = ccx_model_add_expansion_point_vector(
        &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho, 0.0, 0.0, &error);
    MAT_CHECK(status == CCX_OK &&
                  fabs(model.materials[0].expansion - 1.0e-5) < 1.0e-16,
              "首个温度相关 ORTHO 点应设置材料常值回退字段");
    ccx_error_init(&error);
    status = ccx_model_add_expansion_point_vector(
        &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho, 100.0, 10.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "ZERO") != NULL,
              "数据点 ZERO 参考温度不一致应报错");
    ccx_error_init(&error);
    status = ccx_model_add_expansion_point_vector(
        &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho, 0.0, 0.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "递增") != NULL,
              "数据点温度非严格递增应报错");
    ccx_error_init(&error);
    status = ccx_model_add_expansion_point_vector(
        &model, 0, CCX_EXPANSION_ANISOTROPIC, aniso, 100.0, 0.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "不同类型") != NULL,
              "温度数据点混用不同类型应报错");
    ccx_error_init(&error);
    status = ccx_model_add_expansion_point_vector(
        &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho, 100.0, 0.0, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    status = ccx_model_set_expansion_vector(
        &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho, 0.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "重复定义") != NULL,
              "已有温度相关膨胀后再设常值应报重复定义");
    ccx_error_init(&error);
    status = ccx_material_expansion_coefficients(&model.materials[0], NAN,
                                                 coefficients, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "温度") != NULL,
              "非有限温度查询应报错");
    ccx_model_free(&model);

    /* 常值/温度混用、类型混用与 ZERO 一致性。 */
    ccx_error_init(&error);
    MAT_REQUIRE(build_single_material_model(&model, &error) == CCX_OK,
                error.message);
    ccx_error_init(&error);
    status = ccx_model_set_expansion_vector(
        &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho, 5.0, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    status = ccx_model_add_expansion_point_vector(
        &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho, 100.0, 5.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "混合") != NULL,
              "常值膨胀后添加温度点应报混合错误");
    ccx_error_init(&error);
    status = ccx_model_set_expansion_vector(
        &model, 0, CCX_EXPANSION_ISOTROPIC, ortho, 0.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "重复定义") != NULL,
              "重复设置常值膨胀应报错");
    ccx_model_free(&model);

    /* 材料缺少膨胀与非有限参数查询错误。 */
    ccx_error_init(&error);
    MAT_REQUIRE(build_single_material_model(&model, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, 1000.0, 0.3, &error) ==
                    CCX_OK,
                error.message);
    ccx_error_init(&error);
    status = ccx_material_expansion_coefficients(&model.materials[0], 0.0,
                                                 coefficients, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "缺少") != NULL,
              "未定义 *EXPANSION 查询应报错");
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain(&model.materials[0], 1.0, strain,
                                        &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "EXPANSION") != NULL,
              "未定义 *EXPANSION 的非零温差热应变应报错");
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain(&model.materials[0], 0.0, strain,
                                        &error);
    MAT_CHECK(status == CCX_OK, "未定义 *EXPANSION 的零温差应返回零应变");
    ccx_model_free(&model);

    /* ORTHO/ANISO 膨胀与非弹性材料和超弹性组合双向拒绝。 */
    ccx_error_init(&error);
    MAT_REQUIRE(build_single_material_model(&model, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, 1000.0, 0.3, &error) ==
                    CCX_OK,
                error.message);
    ccx_error_init(&error);
    status = ccx_model_add_plastic_point_temperature(
        &model, 0, 200.0, 0.0, 0.0, 0, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    status = ccx_model_set_expansion_vector(
        &model, 0, CCX_EXPANSION_ORTHOTROPIC, ortho, 0.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "不支持") != NULL,
              "已定义塑性时设置各向异性膨胀应拒绝");
    ccx_model_free(&model);

    ccx_error_init(&error);
    MAT_REQUIRE(build_single_material_model(&model, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, 1000.0, 0.3, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_expansion_vector(
                    &model, 0, CCX_EXPANSION_ANISOTROPIC, aniso, 0.0,
                    &error) == CCX_OK,
                error.message);
    ccx_error_init(&error);
    status = ccx_model_add_plastic_point_temperature(
        &model, 0, 200.0, 0.0, 0.0, 0, &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "各向异性热膨胀") != NULL,
              "各向异性膨胀材料不应接受 *PLASTIC 数据点");
    ccx_error_init(&error);
    status = ccx_model_add_creep_point(&model, 0, 1.0, 2.0, 0.0, 0.0, 0,
                                       &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "各向异性热膨胀") != NULL,
              "各向异性膨胀材料不应接受 *CREEP");
    ccx_error_init(&error);
    status = ccx_model_set_hyperelastic_neo_hooke(&model, 0, 0.5, 0.01,
                                                  &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "各向异性热膨胀") != NULL,
              "各向异性膨胀材料不应接受 *HYPERELASTIC");
    ccx_error_init(&error);
    status = ccx_model_set_hyperfoam(&model, 0, 1, (double[3]){1.0, 0, 0},
                                     (double[3]){1.0, 0, 0},
                                     (double[3]){0.2, 0, 0}, &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "各向异性热膨胀") != NULL,
              "各向异性膨胀材料不应接受 *HYPERFOAM");
    ccx_model_free(&model);
}
