#include "test_solids_common.h"

/* 本测试覆盖的全部二维实体单元类型（完全积分与减缩积分）。 */
static const CcxElementType aniso_2d_types[16] = {
    CCX_ELEMENT_CPE3, CCX_ELEMENT_CPE4, CCX_ELEMENT_CPE4R,
    CCX_ELEMENT_CPE6, CCX_ELEMENT_CPE8, CCX_ELEMENT_CPS3,
    CCX_ELEMENT_CPS4, CCX_ELEMENT_CPS4R, CCX_ELEMENT_CPS6,
    CCX_ELEMENT_CPS8, CCX_ELEMENT_CAX3, CCX_ELEMENT_CAX4,
    CCX_ELEMENT_CAX4R, CCX_ELEMENT_CAX6, CCX_ELEMENT_CAX8,
    CCX_ELEMENT_CAX8R
};

/*
 * 填充一般各向异性 21 个弹性常数（含正应力-剪应力耦合）并统一缩放。
 * constants：输出 21 个常数，顺序与 *ELASTIC,TYPE=ANISOTROPIC 一致；
 * scale：统一缩放因子。矩阵对角占优且正定。返回值：无。
 */
static void fill_general_2d_constants(double constants[21], double scale)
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
 * 填充无正应力-剪应力耦合且横向各向同性的各向异性 21 常数。
 * constants：输出 21 个常数；scale：统一缩放因子。法向块
 * [[1000,200,300],[200,1200,200],[300,200,1000]]、剪切对角
 * [400,500,600]，满足 σrr=σθθ 的轴对称均匀单轴解条件，用于解析静力算例。
 * 返回值：无。
 */
static void fill_normal_2d_constants(double constants[21], double scale)
{
    static const double base[21] = {
        1000.0, 200.0, 1200.0, 300.0, 200.0, 1000.0,
        0.0, 0.0, 0.0, 400.0, 0.0, 0.0, 0.0, 0.0,
        500.0, 0.0, 0.0, 0.0, 0.0, 0.0, 600.0
    };
    int i;

    for (i = 0; i < 21; ++i) {
        constants[i] = base[i] * scale;
    }
}

/*
 * 填充与各向同性材料矩阵等价的一般各向异性 21 常数。
 * constants：输出 21 个常数；young、poisson：各向同性弹性模量和泊松比；
 * scale：统一缩放因子。返回值：无。
 */
static void fill_isotropic_2d_constants(double constants[21], double young,
                                        double poisson, double scale)
{
    double lambda = young * poisson /
                    ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    double shear = young / (2.0 * (1.0 + poisson));
    double matrix[36];
    int i;

    memset(matrix, 0, sizeof(matrix));
    matrix[0] = lambda + 2.0 * shear;
    matrix[7] = lambda + 2.0 * shear;
    matrix[14] = lambda + 2.0 * shear;
    matrix[1] = lambda;
    matrix[6] = lambda;
    matrix[2] = lambda;
    matrix[12] = lambda;
    matrix[8] = lambda;
    matrix[13] = lambda;
    matrix[21] = shear;
    matrix[28] = shear;
    matrix[35] = shear;
    constants[0] = matrix[0];
    constants[1] = matrix[1];
    constants[2] = matrix[7];
    constants[3] = matrix[2];
    constants[4] = matrix[8];
    constants[5] = matrix[14];
    constants[6] = matrix[3];
    constants[7] = matrix[9];
    constants[8] = matrix[15];
    constants[9] = matrix[21];
    constants[10] = matrix[4];
    constants[11] = matrix[10];
    constants[12] = matrix[16];
    constants[13] = matrix[22];
    constants[14] = matrix[28];
    constants[15] = matrix[5];
    constants[16] = matrix[11];
    constants[17] = matrix[17];
    constants[18] = matrix[23];
    constants[19] = matrix[29];
    constants[20] = matrix[35];
    for (i = 0; i < 21; ++i) {
        constants[i] *= scale;
    }
}

/*
 * 构造指定二维实体类型的标准几何（平面单元单位正方形/三角形，轴对称单元
 * 半径 1 到 2 的单位正方形/三角形）。
 * type：二维实体类型；geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int create_2d_aniso_geometry(CcxElementType type,
                                    CcxSolidGeometry *geometry,
                                    CcxError *error)
{
    if (ccx_element_type_is_axisymmetric(type)) {
        return create_axisym_geometry(type, 1.0, 1.0, geometry);
    }
    (void)error;
    return create_unit_geometry(type, 1.0, geometry);
}

/*
 * 计算两个方阵对应元素的最大绝对差。
 * left、right：n*n 行主序矩阵；n：阶数。返回值：最大绝对差。
 */
static double aniso_matrix_difference(const double *left, const double *right,
                                      int n)
{
    double maximum = 0.0;
    int i;

    for (i = 0; i < n * n; ++i) {
        double difference = fabs(left[i] - right[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    return maximum;
}

/*
 * 检查全部二维实体类型的各向异性刚度对称性、正定能量、刚体平移、
 * 各向同性退化以及单点减缩单元的沙漏等效剪切刚度。
 */
void test_2d_anisotropic_types_and_stiffness(void)
{
    double general_constants[21];
    double iso_constants[21];
    CcxMaterial aniso;
    CcxMaterial iso;
    CcxMaterial iso_aniso;
    CcxMaterial iso_ref;
    CcxError error;
    int t;
    int i;
    int j;
    int status;

    fill_general_2d_constants(general_constants, 1.0);
    fill_isotropic_2d_constants(iso_constants, 1000.0, 0.3, 1.0);
    memset(&aniso, 0, sizeof(aniso));
    snprintf(aniso.name, sizeof(aniso.name), "ANISO2D");
    aniso.elastic_defined = 1;
    aniso.elastic_type = CCX_ELASTIC_ANISOTROPIC;
    {
        CcxModel model;
        CcxError local_error;

        ccx_error_init(&local_error);
        ccx_model_init(&model);
        SOLID_REQUIRE(ccx_model_add_material(&model, "ANISO2D",
                                             &local_error) == CCX_OK,
                      local_error.message);
        SOLID_REQUIRE(ccx_model_set_elastic_anisotropic(
                          &model, 0, general_constants, &local_error) ==
                          CCX_OK,
                      local_error.message);
        aniso = model.materials[0];
        ccx_model_free(&model);
    }
    memset(&iso, 0, sizeof(iso));
    snprintf(iso.name, sizeof(iso.name), "ISO2D");
    iso.young = 1000.0;
    iso.poisson = 0.3;
    iso.elastic_defined = 1;
    memset(&iso_aniso, 0, sizeof(iso_aniso));
    snprintf(iso_aniso.name, sizeof(iso_aniso.name), "ISOANISO");
    iso_aniso.elastic_defined = 1;
    iso_aniso.elastic_type = CCX_ELASTIC_ANISOTROPIC;
    {
        CcxModel model;
        CcxError local_error;

        ccx_error_init(&local_error);
        ccx_model_init(&model);
        SOLID_REQUIRE(ccx_model_add_material(&model, "ISOANISO",
                                             &local_error) == CCX_OK,
                      local_error.message);
        SOLID_REQUIRE(ccx_model_set_elastic_anisotropic(
                          &model, 0, iso_constants, &local_error) == CCX_OK,
                      local_error.message);
        iso_aniso = model.materials[0];
        ccx_model_free(&model);
    }

    for (t = 0; t < 16; ++t) {
        CcxElementType type = aniso_2d_types[t];
        CcxSolidGeometry geometry;
        int dof_count;
        int axisym;
        double *k_aniso;
        double *k_iso;
        double *k_iso_aniso;
        double *displacement;
        double max_value = 0.0;
        int component;
        double symmetry_diff;
        double degeneration_diff;
        double rigid_max = 0.0;
        double energy = 0.0;
        int node;
    
        status = create_2d_aniso_geometry(type, &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, "构造二维各向异性几何失败");
        dof_count = geometry.node_count * geometry.dof_per_node;
        axisym = ccx_element_type_is_axisymmetric(type);
        k_aniso = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                   sizeof(*k_aniso));
        k_iso = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_iso));
        k_iso_aniso = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                       sizeof(*k_iso_aniso));
        displacement = (double *)calloc((size_t)dof_count,
                                        sizeof(*displacement));
        SOLID_REQUIRE(k_aniso != NULL && k_iso != NULL &&
                          k_iso_aniso != NULL && displacement != NULL,
                      "分配二维各向异性刚度数组失败");
        status = ccx_solid_stiffness(&geometry, &aniso, k_aniso, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &iso, k_iso, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &iso_aniso, k_iso_aniso,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        symmetry_diff = 0.0;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double difference =
                    fabs(k_aniso[i * dof_count + j] -
                         k_aniso[j * dof_count + i]);
                if (difference > symmetry_diff) {
                    symmetry_diff = difference;
                }
                if (fabs(k_aniso[i * dof_count + j]) > max_value) {
                    max_value = fabs(k_aniso[i * dof_count + j]);
                }
            }
        }
        SOLID_CHECK(symmetry_diff <= 1.0e-9 * (1.0 + max_value),
                    "二维各向异性刚度矩阵应对称");
        degeneration_diff = aniso_matrix_difference(
            k_iso, k_iso_aniso, dof_count);
        SOLID_CHECK(degeneration_diff <= 1.0e-9 * (1.0 + max_value),
                    "各向异性各向同性退化二维刚度应与 E、nu 一致");

        /* 刚体平移：平面单元 x、y 平移，轴对称单元轴向平移。 */
        for (component = 0; component < geometry.dof_per_node; ++component) {
            if (axisym && component == 0) {
                continue;
            }
            memset(displacement, 0,
                   (size_t)dof_count * sizeof(*displacement));
            for (node = 0; node < geometry.node_count; ++node) {
                displacement[node * geometry.dof_per_node + component] = 1.0;
            }
            for (i = 0; i < dof_count; ++i) {
                double residual = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    residual += k_aniso[i * dof_count + j] *
                                displacement[j];
                }
                if (fabs(residual) > rigid_max) {
                    rigid_max = fabs(residual);
                }
            }
        }
        SOLID_CHECK(rigid_max <= 1.0e-9 * (1.0 + max_value),
                    "二维各向异性刚度对刚体平移应无节点力");

        /* 非刚体位移场应有正应变能。 */
        memset(displacement, 0, (size_t)dof_count * sizeof(*displacement));
        for (node = 0; node < geometry.node_count; ++node) {
            double x = geometry.node_coordinates[node][0];
            double y = geometry.node_coordinates[node][1];
            displacement[node * geometry.dof_per_node] = x;
            displacement[node * geometry.dof_per_node + 1] = y;
        }
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                energy += displacement[i] * k_aniso[i * dof_count + j] *
                          displacement[j];
            }
        }
        SOLID_CHECK(energy > 0.0 && isfinite(energy),
                    "二维各向异性刚度对非刚体位移应产生正应变能");

        /* 单点减缩单元：沙漏剪切模量取二维有效矩阵面内剪切刚度 D33。 */
        if (type == CCX_ELEMENT_CPE4R || type == CCX_ELEMENT_CPS4R ||
            type == CCX_ELEMENT_CAX4R) {
            double d_eff[36];
            double shear_eff;
            double *h_aniso = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(double));
            double *h_ref = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(double));

            SOLID_REQUIRE(h_aniso != NULL && h_ref != NULL,
                          "分配二维各向异性沙漏数组失败");
            if (axisym) {
                status = ccx_elastic_solid_matrix(&aniso, 3, 0, d_eff,
                                                  &error);
            } else {
                status = ccx_elastic_solid_matrix(
                    &aniso, 2, type == CCX_ELEMENT_CPE4R ? 1 : 0, d_eff,
                    &error);
            }
            SOLID_REQUIRE(status == CCX_OK, error.message);
            shear_eff = d_eff[21];
            memset(&iso_ref, 0, sizeof(iso_ref));
            snprintf(iso_ref.name, sizeof(iso_ref.name), "ISOHG");
            iso_ref.young = 2.0 * shear_eff * 1.25;
            iso_ref.poisson = 0.25;
            iso_ref.elastic_defined = 1;
            status = ccx_solid_hourglass_stiffness(&geometry, &aniso,
                                                   h_aniso, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_hourglass_stiffness(&geometry, &iso_ref,
                                                   h_ref, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            SOLID_CHECK(aniso_matrix_difference(h_aniso, h_ref, dof_count) <=
                            1.0e-9 * (1.0 + max_value),
                        "二维各向异性沙漏刚度应按有效面内剪切刚度缩放");
            free(h_aniso);
            free(h_ref);
        }
        free(k_aniso);
        free(k_iso);
        free(k_iso_aniso);
        free(displacement);
    }
}

/*
 * 检查全部二维实体类型在一般各向异性矩阵下的常应变积分点应变/应力：
 * CPE 完整矩阵与 σzz 输出、CPS 平面应力缩聚与 εzz/σzz=0、CAX 环向与
 * σrr/σzz/σθθ/σrz 全部参与，并核对轴对称环向应变 N/r 装配。
 */
void test_2d_anisotropic_integration_results(void)
{
    static const double expected_strain_plane[6] = {
        0.001, -0.0004, 0.0, 0.002, 0.0, 0.0
    };
    double constants[21];
    CcxModel model;
    CcxMaterial material;
    CcxError error;
    int t;
    int i;
    int j;
    int status;

    fill_general_2d_constants(constants, 1.0);
    ccx_error_init(&error);
    ccx_model_init(&model);
    SOLID_REQUIRE(ccx_model_add_material(&model, "ANISO2D", &error) == CCX_OK,
                  error.message);
    SOLID_REQUIRE(ccx_model_set_elastic_anisotropic(&model, 0, constants,
                                                    &error) == CCX_OK,
                  error.message);
    material = model.materials[0];

    for (t = 0; t < 16; ++t) {
        CcxElementType type = aniso_2d_types[t];
        CcxSolidGeometry geometry;
        CcxSolidPointResult points[27];
        const CcxQuadratureRule *rule;
        double d_matrix[36];
        double full_matrix[36];
        double *displacement;
        double expected[6];
        double expected_ezz = 0.0;
        int dof_count;
        int point_count = 0;
        int plane_strain;
        int axisym;
        double max_value = 0.0;
        int point;
        int node;

        status = create_2d_aniso_geometry(type, &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, "构造二维各向异性几何失败");
        dof_count = geometry.node_count * geometry.dof_per_node;
        axisym = ccx_element_type_is_axisymmetric(type);
        plane_strain = solid_test_is_plane_strain(type);
        displacement = (double *)calloc((size_t)dof_count, sizeof(double));
        SOLID_REQUIRE(displacement != NULL, "分配二维各向异性结果位移失败");
        for (node = 0; node < geometry.node_count; ++node) {
            double x = geometry.node_coordinates[node][0];
            double y = geometry.node_coordinates[node][1];
            if (axisym) {
                displacement[node * 2] = 0.0008 * x + 0.5 * 0.002 * y;
                displacement[node * 2 + 1] = -0.0003 * y + 0.5 * 0.002 * x;
            } else {
                displacement[node * 2] =
                    0.001 * x + 0.5 * 0.002 * y;
                displacement[node * 2 + 1] =
                    -0.0004 * y + 0.5 * 0.002 * x;
            }
        }
        status = ccx_solid_integration_results(
            &geometry, &material, displacement, NULL, points, 27,
            &point_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rule = ccx_solid_quadrature(type);
        SOLID_REQUIRE(rule != NULL && point_count == rule->point_count,
                      "二维各向异性积分点结果数量错误");
        status = ccx_elastic_solid_matrix(&material, 2, plane_strain,
                                          d_matrix, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_elastic_solid_matrix(&material, 3, 0, full_matrix,
                                          &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        if (!axisym && !plane_strain) {
            expected_ezz = -(full_matrix[2 * 6 + 0] * 0.001 +
                             full_matrix[2 * 6 + 1] * (-0.0004) +
                             full_matrix[2 * 6 + 3] * 0.002) /
                           full_matrix[2 * 6 + 2];
        }
        for (point = 0; point < point_count; ++point) {
            CcxSolidShape shape;
            double radius = 0.0;
            double radial_displacement = 0.0;
            double strain_effective[6];
            double stress_expected[6];

            status = ccx_solid_shape_evaluate(
                &geometry, &rule->points[point], &shape, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            if (axisym) {
                for (node = 0; node < geometry.node_count; ++node) {
                    radius += shape.shape[node] *
                              geometry.node_coordinates[node][0];
                    radial_displacement +=
                        shape.shape[node] * displacement[node * 2];
                }
                for (j = 0; j < 6; ++j) {
                    expected[j] = 0.0;
                }
                expected[0] = 0.0008;
                expected[1] = -0.0003;
                expected[2] = radial_displacement / radius;
                expected[3] = 0.002;
            } else {
                for (j = 0; j < 6; ++j) {
                    expected[j] = expected_strain_plane[j];
                }
                if (!plane_strain) {
                    expected[2] = expected_ezz;
                }
            }
            for (j = 0; j < 6; ++j) {
                SOLID_CHECK(fabs(points[point].strain[j] - expected[j]) <=
                                1.0e-10,
                            "二维各向异性常应变场应变结果错误");
            }
            memset(strain_effective, 0, sizeof(strain_effective));
            for (j = 0; j < 6; ++j) {
                strain_effective[j] = points[point].strain[j];
            }
            if (axisym) {
                for (i = 0; i < 6; ++i) {
                    stress_expected[i] = 0.0;
                    for (j = 0; j < 6; ++j) {
                        stress_expected[i] +=
                            full_matrix[i * 6 + j] * strain_effective[j];
                    }
                }
            } else if (plane_strain) {
                for (i = 0; i < 6; ++i) {
                    stress_expected[i] = 0.0;
                    for (j = 0; j < 6; ++j) {
                        stress_expected[i] +=
                            d_matrix[i * 6 + j] * strain_effective[j];
                    }
                }
            } else {
                for (i = 0; i < 6; ++i) {
                    stress_expected[i] = 0.0;
                    for (j = 0; j < 6; ++j) {
                        stress_expected[i] +=
                            d_matrix[i * 6 + j] * strain_effective[j];
                    }
                }
                stress_expected[2] = 0.0;
            }
            for (i = 0; i < 6; ++i) {
                if (fabs(stress_expected[i]) > max_value) {
                    max_value = fabs(stress_expected[i]);
                }
            }
            for (i = 0; i < 6; ++i) {
                SOLID_CHECK(fabs(points[point].stress[i] -
                                 stress_expected[i]) <=
                                1.0e-8 * (1.0 + max_value),
                            "二维各向异性常应变场应力结果错误");
            }
        }
        free(displacement);
    }
    ccx_model_free(&model);
}

/*
 * 向缓冲区追加 21 个各向异性常数（逗号分隔），可选温度列。
 * buffer、size：输出文本缓冲区及容量；used：当前写入位置；constants：21 个
 * 常数；temperature：可选的温度数据点；with_temperature：非零时追加温度列。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int append_21_constants(char *buffer, size_t size, size_t *used,
                               const double constants[21], double temperature,
                               int with_temperature)
{
    int length;
    int i;

    for (i = 0; i < 21; ++i) {
        length = snprintf(buffer + *used, size - *used, "%s%.17g",
                          i == 0 ? "" : ",", constants[i]);
        if (length < 0 || (size_t)length >= size - *used) {
            return 0;
        }
        *used += (size_t)length;
    }
    if (with_temperature) {
        length = snprintf(buffer + *used, size - *used, ",%.17g",
                          temperature);
        if (length < 0 || (size_t)length >= size - *used) {
            return 0;
        }
        *used += (size_t)length;
    }
    length = snprintf(buffer + *used, size - *used, "\n");
    if (length < 0 || (size_t)length >= size - *used) {
        return 0;
    }
    *used += (size_t)length;
    return 1;
}

/*
 * 构造常值各向异性材料定义块。
 * buffer、size：输出缓冲区及容量；constants：21 个常数。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_aniso_material_block(char *buffer, size_t size,
                                      const double constants[21])
{
    size_t used = 0;
    int length;

    length = snprintf(buffer, size,
                      "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n");
    if (length < 0 || (size_t)length >= size) {
        return 0;
    }
    used = (size_t)length;
    return append_21_constants(buffer, size, &used, constants, 0.0, 0);
}

/*
 * 构造两个温度点的各向异性材料定义块（低温、高温各一行含温度列）。
 * buffer、size：输出缓冲区及容量；low、high：100 和 300 温度点的 21 常数。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_aniso_temperature_material_block(char *buffer, size_t size,
                                                  const double low[21],
                                                  const double high[21])
{
    size_t used = 0;
    int length;

    length = snprintf(buffer, size,
                      "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n");
    if (length < 0 || (size_t)length >= size) {
        return 0;
    }
    used = (size_t)length;
    if (!append_21_constants(buffer, size, &used, low, 100.0, 1)) {
        return 0;
    }
    return append_21_constants(buffer, size, &used, high, 300.0, 1);
}

/*
 * 构造指定二维实体类型的网格、单元和节点集文本。
 * type：二维实体类型；buffer、size：输出缓冲区及容量。
 * 平面单元生成单位正方形（三角形类型为两个三角形）及 LEFT/BOT/RIGHT 节点集；
 * 轴对称单元生成 r=1..2、z=0..1 的同一网格及 BOT/TOP 节点集。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 */
static int build_2d_aniso_mesh(CcxElementType type, char *buffer, size_t size)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(type);
    const char *nodes;
    const char *elements;
    const char *sets;
    int axisym;
    int length;

    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 2) {
        return 0;
    }
    axisym = ccx_element_type_is_axisymmetric(type);
    if (info->family == CCX_SHAPE_TRI3 ||
        info->family == CCX_SHAPE_QUAD4) {
        nodes = axisym
                    ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                    : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n";
        elements = (info->family == CCX_SHAPE_TRI3)
                       ? "1,1,2,3\n2,1,3,4\n"
                       : "1,1,2,3,4\n";
        sets = axisym
                   ? "*NSET,NSET=BOT\n1,2\n*NSET,NSET=TOP\n3,4\n"
                   : "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
                     "*NSET,NSET=RIGHT\n2,3\n";
    } else if (info->family == CCX_SHAPE_TRI6 ||
               info->family == CCX_SHAPE_QUAD8) {
        if (info->family == CCX_SHAPE_TRI6) {
            nodes = axisym
                        ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                          "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n"
                          "9,1.5,0.5\n"
                        : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
                          "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n"
                          "9,0.5,0.5\n";
            elements = "1,1,2,3,5,6,9\n2,1,3,4,9,7,8\n";
        } else {
            nodes = axisym
                        ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                          "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n"
                        : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
                          "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n";
            elements = "1,1,2,3,4,5,6,7,8\n";
        }
        sets = axisym
                   ? "*NSET,NSET=BOT\n1,2,5\n*NSET,NSET=TOP\n3,4,7\n"
                   : "*NSET,NSET=LEFT\n1,4,8\n*NSET,NSET=BOT\n1,2,5\n"
                     "*NSET,NSET=RIGHT\n2,3,6\n";
    } else {
        return 0;
    }
    length = snprintf(buffer, size,
                      "*NODE,NSET=NALL\n%s"
                      "*ELEMENT,TYPE=%s,ELSET=EALL\n%s%s",
                      nodes, info->name, elements, sets);
    if (length < 0 || (size_t)length >= size) {
        return 0;
    }
    return 1;
}

/*
 * 构造指定二维实体类型的位移控制静力输入文本。
 * type：二维实体类型；material_block：材料定义文本；initial_block：可选的
 * *INITIAL CONDITIONS 文本（无则为空串）；step_extra：*STATIC 之后、*END STEP
 * 之前的附加行；buffer、size：输出缓冲区及容量。
 * 平面单元左端固定 x、底边固定 y、右端指定 x 位移 0.01；轴对称单元底边固定
 * 轴向、顶边指定轴向位移 0.01、径向自由。返回值：成功返回 1，失败返回 0。
 */
static int build_2d_aniso_static_input(CcxElementType type,
                                       const char *material_block,
                                       const char *initial_block,
                                       const char *step_extra, char *buffer,
                                       size_t size)
{
    char mesh[2048];
    const char *boundary;
    int axisym;
    int length;

    if (!build_2d_aniso_mesh(type, mesh, sizeof(mesh))) {
        return 0;
    }
    axisym = ccx_element_type_is_axisymmetric(type);
    boundary = axisym
                   ? "BOT,2,2\nTOP,2,2,0.01\n"
                   : "LEFT,1,1\nBOT,2,2\nRIGHT,1,1,0.01\n";
    length = snprintf(buffer, size,
                      "%s%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
                      "*BOUNDARY\n%s*STEP\n*STATIC\n%s*END STEP\n",
                      mesh, initial_block, material_block, boundary,
                      step_extra != NULL ? step_extra : "");
    if (length < 0 || (size_t)length >= size) {
        return 0;
    }
    return 1;
}

/*
 * 解析并运行二维实体静力测试输入。
 * name：临时输入文件名；text：输入文本；model、spec、result：输出对象；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回解析或求解错误码。
 */
static int run_2d_aniso_static(const char *name, const char *text,
                               CcxModel *model, CcxAnalysisSpec *spec,
                               CcxStaticResult *result, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_solid_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/*
 * 运行并验证一种二维实体类型的位移控制单轴静力解析算例。
 * type：二维实体类型；case_name：输入文件名；material_block：材料定义文本；
 * initial_block：可选初始条件文本；initial_temperature：节点初始温度。
 * 对平面单元核对 x 向单轴应变 0.01、自由横向收缩、应力/应变与左端反力；
 * 对轴对称单元核对轴向应变 0.01、径向自由收缩、应力/应变、底端轴向反力
 * 和径向合力。返回值：无，检查项计入 SOLID_CHECK。
 */
static void check_2d_aniso_uniaxial(CcxElementType type,
                                    const char *case_name,
                                    const char *material_block,
                                    const char *initial_block,
                                    double initial_temperature)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double d2[36];
    double full[36];
    double strain_expected[6];
    double stress_expected[6];
    double eps_axial = 0.01;
    double eps_lateral;
    double sigma_axial = 0.0;
    double temperature;
    int plane_strain;
    int axisym;
    int status;
    int i;
    int j;
    int e;

    SOLID_REQUIRE(build_2d_aniso_static_input(
                      type, material_block, initial_block, "", text,
                      sizeof(text)),
                  "构造二维各向异性静力输入失败");
    status = run_2d_aniso_static(case_name, text, &model, &spec, &result,
                                 &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    axisym = ccx_element_type_is_axisymmetric(type);
    plane_strain = solid_test_is_plane_strain(type);
    temperature = model.materials[0].elastic_temperature_dependent
                      ? initial_temperature
                      : 0.0;
    status = ccx_elastic_solid_matrix_temperature(
        &model.materials[0], temperature, 3, 0, full, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    memset(strain_expected, 0, sizeof(strain_expected));
    memset(stress_expected, 0, sizeof(stress_expected));
    if (axisym) {
        status = ccx_elastic_solid_matrix_temperature(
            &model.materials[0], temperature, 3, 0, d2, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        eps_lateral = -full[0 * 6 + 1] * eps_axial /
                      (full[0 * 6 + 0] + full[0 * 6 + 2]);
        strain_expected[0] = eps_lateral;
        strain_expected[1] = eps_axial;
        strain_expected[2] = eps_lateral;
        for (i = 0; i < 6; ++i) {
            for (j = 0; j < 6; ++j) {
                stress_expected[i] += d2[i * 6 + j] * strain_expected[j];
            }
        }
        for (i = 0; i < model.node_count; ++i) {
            double radius = model.nodes[i].xyz[0];
            double axial = model.nodes[i].xyz[1];
            SOLID_CHECK(fabs(result.displacements[i * 3] -
                             eps_lateral * radius) <=
                            1.0e-7 * (1.0 + fabs(eps_lateral * radius)),
                        "轴对称各向异性单轴径向位移应与解析解一致");
            SOLID_CHECK(fabs(result.displacements[i * 3 + 1] -
                             eps_axial * axial) <=
                            1.0e-7 * (1.0 + fabs(eps_axial * axial)),
                        "轴对称各向异性单轴轴向位移应与解析解一致");
        }
    } else {
        double exx = 0.01;
        double ey;
        double sxx;
        double ezz = 0.0;

        status = ccx_elastic_solid_matrix_temperature(
            &model.materials[0], temperature, 2, plane_strain, d2, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        ey = -d2[1] / d2[7] * exx;
        sxx = d2[0] * exx + d2[1] * ey;
        eps_lateral = ey;
        sigma_axial = sxx;
        strain_expected[0] = exx;
        strain_expected[1] = ey;
        if (!plane_strain) {
            ezz = -(full[2 * 6 + 0] * exx + full[2 * 6 + 1] * ey) /
                  full[2 * 6 + 2];
            strain_expected[2] = ezz;
            for (i = 0; i < 6; ++i) {
                for (j = 0; j < 6; ++j) {
                    stress_expected[i] += d2[i * 6 + j] * strain_expected[j];
                }
            }
            stress_expected[2] = 0.0;
        } else {
            for (i = 0; i < 6; ++i) {
                for (j = 0; j < 6; ++j) {
                    stress_expected[i] += d2[i * 6 + j] * strain_expected[j];
                }
            }
        }
        for (i = 0; i < model.node_count; ++i) {
            double x = model.nodes[i].xyz[0];
            double y = model.nodes[i].xyz[1];
            SOLID_CHECK(fabs(result.displacements[i * 3] - exx * x) <=
                            1.0e-7 * (1.0 + fabs(exx * x)),
                        "平面各向异性单轴 x 位移应与解析解一致");
            SOLID_CHECK(fabs(result.displacements[i * 3 + 1] - ey * y) <=
                            1.0e-7 * (1.0 + fabs(ey * y)),
                        "平面各向异性单轴横向位移应与解析解一致");
        }
    }

    for (e = 0; e < model.element_count; ++e) {
        int offset = (int)result.element_ip_offset[e];
        int count = result.element_ip_count[e];
        int ip;

        for (ip = 0; ip < count; ++ip) {
            size_t base = ((size_t)offset + (size_t)ip) * 6;
            for (j = 0; j < 6; ++j) {
                SOLID_CHECK(fabs(result.element_strain[base + (size_t)j] -
                                 strain_expected[j]) <= 1.0e-9,
                            "二维各向异性单轴应变结果错误");
                SOLID_CHECK(fabs(result.element_stress[base + (size_t)j] -
                                 stress_expected[j]) <=
                                1.0e-7 *
                                    (1.0 + fabs(stress_expected[j])),
                            "二维各向异性单轴应力结果错误");
            }
        }
    }

    {
        double reaction = 0.0;
        double expected;
        double radial_reaction = 0.0;

        if (axisym) {
            double volume = 3.0 * solid_test_pi;
            for (i = 0; i < model.node_count; ++i) {
                if (fabs(model.nodes[i].xyz[1]) < 1.0e-12) {
                    reaction += result.reactions[i * 3 + 1];
                }
                radial_reaction += result.reactions[i * 3];
            }
            expected = -stress_expected[1] * volume;
            SOLID_CHECK(fabs(reaction - expected) <=
                            1.0e-6 * (1.0 + fabs(expected)),
                        "轴对称各向异性单轴底端轴向反力应与解析值一致");
            SOLID_CHECK(fabs(radial_reaction) <=
                            1.0e-6 * (1.0 + fabs(stress_expected[1])),
                        "轴对称各向异性单轴径向反力合力应为零");
        } else {
            double height = 0.0;
            for (i = 0; i < model.node_count; ++i) {
                if (model.nodes[i].xyz[1] > height) {
                    height = model.nodes[i].xyz[1];
                }
                if (fabs(model.nodes[i].xyz[0]) < 1.0e-12) {
                    reaction += result.reactions[i * 3];
                }
            }
            expected = -sigma_axial * height * 1.0;
            SOLID_CHECK(fabs(reaction - expected) <=
                            1.0e-6 * (1.0 + fabs(expected)),
                        "平面各向异性单轴左端反力应与解析值一致");
        }
    }
    SOLID_CHECK(result.max_free_residual <= 1.0e-7,
                "二维各向异性单轴静力自由残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查全部二维实体类型在常值各向异性材料下的位移控制单轴静力解析，
 * 以及温度相关各向异性材料在初始温度 200 处的插值求值路径。
 */
void test_2d_anisotropic_static_types(void)
{
    double normal_constants[21];
    double iso_low[21];
    double iso_high[21];
    char material[4096];
    char temp_material[8192];
    char name[128];
    int t;

    fill_normal_2d_constants(normal_constants, 1.0);
    SOLID_REQUIRE(build_aniso_material_block(material, sizeof(material),
                                             normal_constants),
                  "构造常值各向异性材料块失败");
    for (t = 0; t < 16; ++t) {
        snprintf(name, sizeof(name), "aniso2d_static_%s.inp",
                 ccx_element_type_info(aniso_2d_types[t])->name);
        check_2d_aniso_uniaxial(aniso_2d_types[t], name, material, "", 0.0);
    }

    fill_isotropic_2d_constants(iso_low, 1000.0, 0.3, 1.0);
    fill_isotropic_2d_constants(iso_high, 1000.0, 0.3, 2.0);
    SOLID_REQUIRE(build_aniso_temperature_material_block(
                      temp_material, sizeof(temp_material), iso_low,
                      iso_high),
                  "构造温度相关各向异性材料块失败");
    for (t = 0; t < 16; ++t) {
        snprintf(name, sizeof(name), "aniso2d_temp_%s.inp",
                 ccx_element_type_info(aniso_2d_types[t])->name);
        check_2d_aniso_uniaxial(
            aniso_2d_types[t], name, temp_material,
            "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,200.\n", 200.0);
    }
}

/*
 * 构造用于二维各向异性重力/离心静力比较的输入文本。
 * type：二维实体类型；material_block：含密度定义的材料块；buffer、size：
 * 输出缓冲区及容量。平面单元约束左端 x 和底边 y 并施加 y 向重力及绕 z 轴
 * 离心载荷；轴对称单元约束底边轴向并施加轴向重力和绕 y 轴离心载荷。
 * 返回值：成功返回 1，失败返回 0。
 */
static int build_2d_aniso_load_input(CcxElementType type,
                                     const char *material_block,
                                     char *buffer, size_t size)
{
    char mesh[2048];
    const char *boundary;
    const char *loads;
    int axisym;
    int length;

    if (!build_2d_aniso_mesh(type, mesh, sizeof(mesh))) {
        return 0;
    }
    axisym = ccx_element_type_is_axisymmetric(type);
    boundary = axisym ? "BOT,2,2\n" : "LEFT,1,1\nBOT,2,2\n";
    loads = axisym
                ? "EALL,GRAV,9.81,0,-1,0\n"
                  "EALL,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n"
                : "EALL,GRAV,9.81,0,-1,0\n"
                  "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n";
    length = snprintf(buffer, size,
                      "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
                      "*BOUNDARY\n%s*STEP\n*STATIC\n*DLOAD\n%s*END STEP\n",
                      mesh, material_block, boundary, loads);
    if (length < 0 || (size_t)length >= size) {
        return 0;
    }
    return 1;
}

/*
 * 检查全部二维类型的各向异性一致质量总质量，以及平面/轴对称四边形（含
 * 减缩单元）在 GRAV 与 CENTRIF 载荷下与各向同性退化材料结果一致。
 */
void test_2d_anisotropic_mass_and_loads(void)
{
    static const CcxElementType load_types[6] = {
        CCX_ELEMENT_CPE4, CCX_ELEMENT_CPS4, CCX_ELEMENT_CPE4R,
        CCX_ELEMENT_CPS4R, CCX_ELEMENT_CAX4, CCX_ELEMENT_CAX4R
    };
    double general_constants[21];
    double iso_constants[21];
    CcxMaterial aniso;
    CcxError error;
    char material_iso[4096];
    char material_aniso[4096];
    char material_iso_aniso[4096];
    int t;
    int i;
    int j;
    int status;
    size_t used;
    int length;

    fill_general_2d_constants(general_constants, 1.0);
    fill_isotropic_2d_constants(iso_constants, 1000.0, 0.3, 1.0);
    memset(&aniso, 0, sizeof(aniso));
    {
        CcxModel model;

        ccx_error_init(&error);
        ccx_model_init(&model);
        SOLID_REQUIRE(ccx_model_add_material(&model, "ANISO2D", &error) ==
                          CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_set_elastic_anisotropic(
                          &model, 0, general_constants, &error) == CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_set_density(&model, 0, 2.0, &error) ==
                          CCX_OK,
                      error.message);
        aniso = model.materials[0];
        ccx_model_free(&model);
    }
    for (t = 0; t < 16; ++t) {
        CcxElementType type = aniso_2d_types[t];
        CcxSolidGeometry geometry;
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        int dof_count;
        double *mass;
        double total = 0.0;
        double volume;
        int axisym;
        int family;

        status = create_2d_aniso_geometry(type, &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, "构造二维质量测试几何失败");
        dof_count = geometry.node_count * geometry.dof_per_node;
        axisym = ccx_element_type_is_axisymmetric(type);
        mass = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                sizeof(*mass));
        SOLID_REQUIRE(mass != NULL, "分配二维质量矩阵失败");
        status = ccx_solid_mass(&geometry, &aniso, mass, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < geometry.node_count; ++i) {
            for (j = 0; j < geometry.node_count; ++j) {
                total += mass[(size_t)(i * geometry.dof_per_node) *
                                  (size_t)dof_count +
                              (size_t)(j * geometry.dof_per_node)];
            }
        }
        family = (info->family == CCX_SHAPE_TRI3 ||
                  info->family == CCX_SHAPE_TRI6)
                     ? 0
                     : 1;
        if (axisym) {
            volume = family == 0 ? 4.0 * solid_test_pi / 3.0
                                 : 3.0 * solid_test_pi;
        } else {
            volume = family == 0 ? 0.5 : 1.0;
        }
        SOLID_CHECK(fabs(total - 2.0 * volume) <=
                        1.0e-10 * (1.0 + fabs(total)),
                    "二维各向异性一致质量总质量应为密度乘体积");
        free(mass);
    }

    /* 构造三个含密度材料块：各向同性、一般各向异性和各向同性退化。 */
    length = snprintf(material_iso, sizeof(material_iso),
                      "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                      "*DENSITY\n2.\n");
    length = snprintf(material_aniso, sizeof(material_aniso),
                      "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n");
    used = (size_t)length;
    SOLID_REQUIRE(append_21_constants(material_aniso, sizeof(material_aniso),
                                      &used, general_constants, 0.0, 0),
                  "构造各向异性含密度材料块失败");
    length += snprintf(material_aniso + used,
                       sizeof(material_aniso) - used,
                       "*DENSITY\n2.\n");
    length = snprintf(material_iso_aniso, sizeof(material_iso_aniso),
                      "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n");
    used = (size_t)length;
    SOLID_REQUIRE(append_21_constants(material_iso_aniso,
                                      sizeof(material_iso_aniso), &used,
                                      iso_constants, 0.0, 0),
                  "构造各向同性退化含密度材料块失败");
    length += snprintf(material_iso_aniso + used,
                       sizeof(material_iso_aniso) - used,
                       "*DENSITY\n2.\n");
    (void)length;
    for (t = 0; t < 6; ++t) {
        char text_iso[8192];
        char text_aniso[8192];
        CcxModel model_iso;
        CcxModel model_aniso;
        CcxAnalysisSpec spec_iso;
        CcxAnalysisSpec spec_aniso;
        CcxStaticResult result_iso;
        CcxStaticResult result_aniso;
        double max_diff = 0.0;
        double max_value = 0.0;

        SOLID_REQUIRE(build_2d_aniso_load_input(load_types[t],
                                                material_iso, text_iso,
                                                sizeof(text_iso)),
                      "构造各向同性载荷输入失败");
        SOLID_REQUIRE(build_2d_aniso_load_input(load_types[t],
                                                material_iso_aniso,
                                                text_aniso,
                                                sizeof(text_aniso)),
                      "构造各向异性载荷输入失败");
        status = run_2d_aniso_static("aniso2d_load_iso.inp", text_iso,
                                     &model_iso, &spec_iso, &result_iso,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = run_2d_aniso_static("aniso2d_load_aniso.inp", text_aniso,
                                     &model_aniso, &spec_aniso,
                                     &result_aniso, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < model_iso.node_count * 3; ++i) {
            double difference =
                fabs(result_aniso.displacements[i] -
                     result_iso.displacements[i]);
            if (difference > max_diff) {
                max_diff = difference;
            }
            if (fabs(result_iso.displacements[i]) > max_value) {
                max_value = fabs(result_iso.displacements[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-8 * (1.0 + max_value),
                    "二维各向异性退化 GRAV/CENTRIF 位移应与各向同性一致");
        max_diff = 0.0;
        max_value = 0.0;
        for (i = 0; i < model_iso.node_count * 3; ++i) {
            double difference =
                fabs(result_aniso.reactions[i] - result_iso.reactions[i]);
            if (difference > max_diff) {
                max_diff = difference;
            }
            if (fabs(result_iso.reactions[i]) > max_value) {
                max_value = fabs(result_iso.reactions[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-8 * (1.0 + max_value),
                    "二维各向异性退化 GRAV/CENTRIF 反力应与各向同性一致");
        ccx_static_result_free(&result_iso);
        ccx_static_result_free(&result_aniso);
        ccx_analysis_spec_free(&spec_iso);
        ccx_analysis_spec_free(&spec_aniso);
        ccx_model_free(&model_iso);
        ccx_model_free(&model_aniso);
    }
}

/*
 * 检查二维各向异性线弹性与材料方向旋转的几何级拒绝，以及与 NLGEOM、
 * 温度载荷组合在分析/输入入口的明确拒绝。
 */
void test_2d_anisotropic_rejections(void)
{
    static const double identity_axes[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0,
                                            0.0, 0.0, 1.0};
    double normal_constants[21];
    double general_constants[21];
    CcxMaterial aniso;
    CcxSolidGeometry geometry;
    CcxError error;
    char mesh[2048];
    char material[4096];
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    double stiffness[256];
    double displacement[16];
    CcxSolidPointResult points[27];
    int point_count = 0;
    int length;
    int status;

    fill_normal_2d_constants(normal_constants, 1.0);
    fill_general_2d_constants(general_constants, 1.0);
    memset(&aniso, 0, sizeof(aniso));
    {
        CcxModel model_for_material;

        ccx_error_init(&error);
        ccx_model_init(&model_for_material);
        SOLID_REQUIRE(ccx_model_add_material(&model_for_material, "ANISO2D",
                                             &error) == CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_set_elastic_anisotropic(
                          &model_for_material, 0, general_constants,
                          &error) == CCX_OK,
                      error.message);
        aniso = model_for_material.materials[0];
        ccx_model_free(&model_for_material);
    }

    /* 二维几何接受面内矩形/圆柱方向；面外倾斜或非兼容圆柱轴明确报错。 */
    status = create_2d_aniso_geometry(CCX_ELEMENT_CPE4, &geometry, &error);
    SOLID_REQUIRE(status == CCX_OK, "构造二维方向几何失败");
    status = ccx_solid_geometry_set_orientation(&geometry, identity_axes,
                                                &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_stiffness(&geometry, &aniso, stiffness, &error);
    SOLID_CHECK(status == CCX_OK,
                "二维各向异性实体应接受面内材料方向");
    ccx_error_init(&error);
    status = create_2d_aniso_geometry(CCX_ELEMENT_CPS4, &geometry, &error);
    SOLID_REQUIRE(status == CCX_OK, "构造平面应力方向几何失败");
    {
        const double origin[3] = {0.0, 0.0, 0.0};
        const double axis[3] = {0.0, 0.0, 1.0};

        status = ccx_solid_geometry_set_cylindrical_orientation(
            &geometry, origin, axis, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
    }
    status = ccx_solid_stiffness(&geometry, &aniso, stiffness, &error);
    SOLID_CHECK(status == CCX_OK,
                "平面应力实体应接受沿整体 z 轴的圆柱材料方向");
    ccx_error_init(&error);
    memset(displacement, 0, sizeof(displacement));
    status = ccx_solid_integration_results(
        &geometry, &aniso, displacement, NULL, points, 27, &point_count,
        &error);
    SOLID_CHECK(status == CCX_OK,
                "二维各向异性结果路径应接受兼容材料方向");
    {
        static const double tilted_axes[9] = {
            1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.1, 0.995
        };
        const double axis_x[3] = {1.0, 0.0, 0.0};
        const double origin[3] = {0.0, 0.0, 0.0};

        ccx_error_init(&error);
        SOLID_REQUIRE(create_2d_aniso_geometry(CCX_ELEMENT_CPE4, &geometry,
                                               &error) == CCX_OK,
                      "构造面外倾斜拒绝几何失败");
        SOLID_CHECK(ccx_solid_geometry_set_orientation(
                        &geometry, tilted_axes, &error) != CCX_OK &&
                        strstr(error.message, "局部 3 轴") != NULL,
                    "二维平面方向局部 3 轴偏离整体 z 应明确报错");
        ccx_error_init(&error);
        SOLID_REQUIRE(create_2d_aniso_geometry(CCX_ELEMENT_CPS4, &geometry,
                                               &error) == CCX_OK,
                      "构造圆柱轴拒绝几何失败");
        SOLID_CHECK(ccx_solid_geometry_set_cylindrical_orientation(
                        &geometry, origin, axis_x, &error) != CCX_OK &&
                        strstr(error.message, "平行整体 z 轴") != NULL,
                    "平面实体圆柱方向轴不平行 z 应明确报错");
    }

    /* 构造二维 CPE4 输入并检查 NLGEOM 与温度载荷拒绝。 */
    SOLID_REQUIRE(build_2d_aniso_mesh(CCX_ELEMENT_CPE4, mesh, sizeof(mesh)),
                  "构造 CPE4 网格失败");
    SOLID_REQUIRE(build_aniso_material_block(material, sizeof(material),
                                             normal_constants),
                  "构造 CPE4 材料块失败");
    length = snprintf(text, sizeof(text),
                      "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
                      "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
                      "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                      mesh, material);
    SOLID_REQUIRE(length > 0 && (size_t)length < sizeof(text),
                  "构造二维 NLGEOM 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso2d_nlgeom.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "非线性") != NULL,
                "二维各向异性与 NLGEOM 组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    length = snprintf(text, sizeof(text),
                      "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
                      "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
                      "*STEP\n*STATIC\n*TEMPERATURE\nNALL,50.\n*END STEP\n",
                      mesh, material);
    SOLID_REQUIRE(length > 0 && (size_t)length < sizeof(text),
                  "构造二维温度载荷输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso2d_temperature_missing_exp.inp", text,
                              &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "EXPANSION") != NULL,
                "二维各向异性缺少 *EXPANSION 时应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
