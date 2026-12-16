#include "test_solids_common.h"

/*
 * 测试用圆柱方向正交基：按旧程序规则由轴点、轴向和空间点计算局部 1/2/3 轴。
 * origin：轴线上一点；axis：轴向（函数内归一化，长度须为正）；point：空间点；
 * axes：输出行主序 3x3 方向余弦，第 j 列为局部轴 j 的单位向量。
 * 局部 1 轴为点到轴的垂直投影方向，局部 3 轴为轴向，局部 2 轴由 e3 叉乘 e1
 * 得到；投影长度小于 1e-10 时按旧程序选取与轴向垂直的任意单位向量。
 */
static void cylindrical_test_axes(const double origin[3],
                                  const double axis[3], const double point[3],
                                  double axes[9])
{
    double e1[3];
    double e2[3];
    double e3[3];
    double offset[3];
    double dot;
    double length;
    int j;

    length = sqrt(axis[0] * axis[0] + axis[1] * axis[1] +
                  axis[2] * axis[2]);
    for (j = 0; j < 3; ++j) {
        e3[j] = axis[j] / length;
        offset[j] = point[j] - origin[j];
    }
    dot = offset[0] * e3[0] + offset[1] * e3[1] + offset[2] * e3[2];
    for (j = 0; j < 3; ++j) {
        e1[j] = offset[j] - dot * e3[j];
    }
    length = sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
    if (length < 1.0e-10) {
        if (fabs(e3[0]) > 1.0e-10) {
            e1[0] = -e3[1] / e3[0];
            e1[1] = 1.0;
            e1[2] = 0.0;
        } else if (fabs(e3[1]) > 1.0e-10) {
            e1[0] = 0.0;
            e1[1] = -e3[2] / e3[1];
            e1[2] = 1.0;
        } else {
            e1[0] = 1.0;
            e1[1] = 0.0;
            e1[2] = -e3[0] / e3[2];
        }
        length = sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
    }
    for (j = 0; j < 3; ++j) {
        e1[j] /= length;
    }
    e2[0] = e3[1] * e1[2] - e1[1] * e3[2];
    e2[1] = e3[2] * e1[0] - e1[2] * e3[0];
    e2[2] = e3[0] * e1[1] - e1[0] * e3[1];
    for (j = 0; j < 3; ++j) {
        axes[j * 3 + 0] = e1[j];
        axes[j * 3 + 1] = e2[j];
        axes[j * 3 + 2] = e3[j];
    }
}

/*
 * 把局部坐标系应力张量按方向余弦旋转到整体坐标。
 * axes：行主序 3x3 方向余弦，第 j 列为局部轴 j；local_stress：局部应力
 * Voigt 分量 xx、yy、zz、xy、xz、yz；global_stress：输出整体应力 Voigt 分量。
 * 应力按二阶张量 A*sigma_local*A^T 旋转，剪应力分量不乘 2。
 */
static void cylindrical_test_global_stress(
    const double axes[9], const double local_stress[6],
    double global_stress[6])
{
    double local[3][3];
    double global[3][3];
    int i;
    int j;
    int a;
    int b;

    local[0][0] = local_stress[0];
    local[1][1] = local_stress[1];
    local[2][2] = local_stress[2];
    local[0][1] = local[1][0] = local_stress[3];
    local[0][2] = local[2][0] = local_stress[4];
    local[1][2] = local[2][1] = local_stress[5];
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            double value = 0.0;
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) {
                    value += axes[i * 3 + a] * axes[j * 3 + b] *
                             local[a][b];
                }
            }
            global[i][j] = value;
        }
    }
    global_stress[0] = global[0][0];
    global_stress[1] = global[1][1];
    global_stress[2] = global[2][2];
    global_stress[3] = global[0][1];
    global_stress[4] = global[0][2];
    global_stress[5] = global[1][2];
}

/*
 * 按形函数插值积分点整体坐标。
 * geometry：实体几何；shape：形状函数；point：输出整体坐标。
 */
static void cylindrical_test_point_coordinates(
    const CcxSolidGeometry *geometry, const CcxSolidShape *shape,
    double point[3])
{
    int i;

    point[0] = 0.0;
    point[1] = 0.0;
    point[2] = 0.0;
    for (i = 0; i < geometry->node_count; ++i) {
        point[0] += shape->shape[i] * geometry->node_coordinates[i][0];
        point[1] += shape->shape[i] * geometry->node_coordinates[i][1];
        point[2] += shape->shape[i] * geometry->node_coordinates[i][2];
    }
}

/*
 * 形成三维实体单元积分点应变-位移矩阵。
 * geometry：三维实体几何；shape：形状函数；b_matrix：输出 6x60 矩阵。
 */
static void cylindrical_test_b_matrix(const CcxSolidGeometry *geometry,
                                      const CcxSolidShape *shape,
                                      double b_matrix[6][CCX_MAX_ELEMENT_DOFS])
{
    int node;
    int col;

    memset(b_matrix, 0, 6 * CCX_MAX_ELEMENT_DOFS * sizeof(**b_matrix));
    for (node = 0; node < geometry->node_count; ++node) {
        col = node * 3;
        b_matrix[0][col] = shape->derivative_global[node][0];
        b_matrix[1][col + 1] = shape->derivative_global[node][1];
        b_matrix[2][col + 2] = shape->derivative_global[node][2];
        b_matrix[3][col] = shape->derivative_global[node][1];
        b_matrix[3][col + 1] = shape->derivative_global[node][0];
        b_matrix[4][col] = shape->derivative_global[node][2];
        b_matrix[4][col + 2] = shape->derivative_global[node][0];
        b_matrix[5][col + 1] = shape->derivative_global[node][2];
        b_matrix[5][col + 2] = shape->derivative_global[node][1];
    }
}

/*
 * 用独立的逐积分点圆柱方向旋转与直接装配计算三维实体参考刚度。
 * geometry：三维实体几何；material：常值正交各向异性材料；origin、axis：
 * 圆柱轴定义；stiffness：输出 dof*dof 扁平刚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码；不包含减缩积分沙漏项。
 */
static int cylindrical_test_stiffness_reference(
    const CcxSolidGeometry *geometry, const CcxMaterial *material,
    const double origin[3], const double axis[3], double *stiffness,
    CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double b_matrix[6][CCX_MAX_ELEMENT_DOFS];
    double axes[9];
    double d_matrix[36];
    double point[3];
    double weight;
    int dof_count;
    int point_index;
    int i;
    int j;
    int k;
    int status;

    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "参考刚度缺少积分规则");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(stiffness, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*stiffness));
    for (point_index = 0; point_index < rule->point_count; ++point_index) {
        status = ccx_solid_shape_evaluate(geometry,
                                          &rule->points[point_index], &shape,
                                          error);
        if (status != CCX_OK) {
            return status;
        }
        cylindrical_test_point_coordinates(geometry, &shape, point);
        cylindrical_test_axes(origin, axis, point, axes);
        status = ccx_elastic_matrix_rotate(material->elastic_matrix, axes,
                                           d_matrix, error);
        if (status != CCX_OK) {
            return status;
        }
        cylindrical_test_b_matrix(geometry, &shape, b_matrix);
        weight = rule->points[point_index].weight * shape.jacobian_det;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = 0.0;
                for (k = 0; k < 6; ++k) {
                    int l;
                    for (l = 0; l < 6; ++l) {
                        value += b_matrix[k][i] * d_matrix[k * 6 + l] *
                                 b_matrix[l][j];
                    }
                }
                stiffness[(size_t)i * (size_t)dof_count + (size_t)j] +=
                    value * weight;
            }
        }
    }
    return CCX_OK;
}

/*
 * 检查圆柱方向轴定义、空间点局部轴、轴上/近轴回退和方向设置错误边界。
 */
void test_cylindrical_orientation_axes(void)
{
    static const double z_origin[3] = {0.0, 0.0, 0.0};
    static const double z_axis[3] = {0.0, 0.0, 1.0};
    static const double x_axis[3] = {1.0, 0.0, 0.0};
    static const double y_axis[3] = {0.0, 1.0, 0.0};
    static const double shifted_origin[3] = {1.0, 0.0, 0.0};
    static const double points[4][3] = {
        {2.0, 0.0, 1.0}, {0.0, 3.0, -1.0}, {1.0, 2.0, 0.0},
        {3.0, 2.0, 5.0}
    };
    CcxSolidGeometry base;
    CcxSolidGeometry geometry;
    CcxError error;
    double axes[9];
    double expected[9];
    double origin[3];
    double axis[3];
    double point[3];
    int i;
    int status;

    ccx_error_init(&error);
    SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_C3D8, 1.0, &base) ==
                      CCX_OK,
                  "初始化圆柱方向测试几何失败");
    geometry = base;
    status = ccx_solid_geometry_set_cylindrical_orientation(
        &geometry, z_origin, z_axis, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);

    /* 轴线沿 z 时不同空间点的径向/环向/轴向基。 */
    for (i = 0; i < 3; ++i) {
        status = ccx_solid_orientation_axes_at(&geometry, points[i], axes,
                                               &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        cylindrical_test_axes(z_origin, z_axis, points[i], expected);
        {
            int j;
            double max_diff = 0.0;
            for (j = 0; j < 9; ++j) {
                double diff = fabs(axes[j] - expected[j]);
                if (diff > max_diff) {
                    max_diff = diff;
                }
            }
            SOLID_CHECK(max_diff < 1.0e-12,
                        "圆柱方向局部轴应为径向、环向和轴向");
        }
    }

    /* 轴上点按旧程序取任意垂直向量：z 轴取整体 x 方向。 */
    point[0] = 0.0;
    point[1] = 0.0;
    point[2] = 5.0;
    status = ccx_solid_orientation_axes_at(&geometry, point, axes, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(axes[0] - 1.0) < 1.0e-12 &&
                    fabs(axes[4] - 1.0) < 1.0e-12 &&
                    fabs(axes[8] - 1.0) < 1.0e-12,
                "z 轴轴上点局部基应退化为整体 x/y/z");

    /* 近轴点投影长度小于 1e-10 时同样回退。 */
    point[0] = 1.0e-11;
    point[1] = 0.0;
    point[2] = 2.0;
    status = ccx_solid_orientation_axes_at(&geometry, point, axes, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(axes[0] - 1.0) < 1.0e-12 &&
                    fabs(axes[4] - 1.0) < 1.0e-12 &&
                    fabs(axes[8] - 1.0) < 1.0e-12,
                "近轴点应按旧程序回退到任意垂直基");

    /* 非原点轴和一般方向。 */
    geometry = base;
    status = ccx_solid_geometry_set_cylindrical_orientation(
        &geometry, shifted_origin, z_axis, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status =
        ccx_solid_orientation_axes_at(&geometry, points[3], axes, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    cylindrical_test_axes(shifted_origin, z_axis, points[3], expected);
    for (i = 0; i < 9; ++i) {
        SOLID_CHECK(fabs(axes[i] - expected[i]) < 1.0e-12,
                    "非原点圆柱轴的局部方向错误");
    }

    /* x 轴轴上回退取 y、x 叉乘 y 得 z；近轴非轴上点径向随偏移变化。 */
    geometry = base;
    status = ccx_solid_geometry_set_cylindrical_orientation(
        &geometry, z_origin, x_axis, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    point[0] = 0.5;
    point[1] = 0.0;
    point[2] = 0.0;
    status = ccx_solid_orientation_axes_at(&geometry, point, axes, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(axes[2] - 1.0) < 1.0e-12 &&
                    fabs(axes[3] - 1.0) < 1.0e-12 &&
                    fabs(axes[7] - 1.0) < 1.0e-12,
                "x 轴轴上点应取局部 1 轴为 y、局部 2 轴为 z");
    point[2] = 1.0e-6;
    status = ccx_solid_orientation_axes_at(&geometry, point, axes, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(axes[2] - 1.0) < 1.0e-10 &&
                    fabs(axes[4] + 1.0) < 1.0e-10 &&
                    fabs(axes[6] - 1.0) < 1.0e-10,
                "x 轴近轴点应取径向偏移方向作为局部 1 轴");

    /* y 轴轴上回退取 z、y 叉乘 z 得 x。 */
    geometry = base;
    status = ccx_solid_geometry_set_cylindrical_orientation(
        &geometry, z_origin, y_axis, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    point[0] = 0.0;
    point[1] = 0.5;
    point[2] = 0.0;
    status = ccx_solid_orientation_axes_at(&geometry, point, axes, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(axes[1] - 1.0) < 1.0e-12 &&
                    fabs(axes[5] - 1.0) < 1.0e-12 &&
                    fabs(axes[6] - 1.0) < 1.0e-12,
                "y 轴轴上点应取局部 1 轴为 z、局部 2 轴为 x");

    /* 方向设置错误边界。 */
    geometry = base;
    axis[0] = 0.0;
    axis[1] = 0.0;
    axis[2] = 0.0;
    status = ccx_solid_geometry_set_cylindrical_orientation(
        &geometry, z_origin, axis, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "退化") != NULL,
                "圆柱轴向长度为零应明确报错");
    ccx_error_init(&error);
    geometry = base;
    origin[0] = NAN;
    origin[1] = 0.0;
    origin[2] = 0.0;
    status = ccx_solid_geometry_set_cylindrical_orientation(
        &geometry, origin, z_axis, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "有限数") != NULL,
                "圆柱轴点非有限应明确报错");
    ccx_error_init(&error);
    geometry = base;
    status = ccx_solid_geometry_set_cylindrical_orientation(
        &geometry, z_origin, z_axis, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_geometry_set_cylindrical_orientation(
        &geometry, z_origin, z_axis, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "已经定义") != NULL,
                "重复设置圆柱方向应明确报错");
    ccx_error_init(&error);
    geometry = base;
    status = ccx_solid_geometry_set_orientation(&geometry, expected, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_geometry_set_cylindrical_orientation(
        &geometry, z_origin, z_axis, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "已经定义") != NULL,
                "矩形方向后再设置圆柱方向应明确报错");
}

/*
 * 检查圆柱材料方向对全部三维实体类型刚度的影响：完全积分类型与独立逐积分点
 * 参考刚度一致，C3D8R 与中心点等价矩形方向一致，各向同性材料结果不变，
 * 并检查轴线上单元采用旧程序回退方向。
 */
void test_cylindrical_orientation_elements(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    static const double constants[9] = {
        1000.0, 0.0, 2000.0, 0.0, 0.0, 3000.0, 400.0, 500.0, 600.0
    };
    static const double constants2[9] = {
        2000.0, 0.0, 4000.0, 0.0, 0.0, 6000.0, 800.0, 1000.0, 1200.0
    };
    static const double origin[3] = {0.0, 0.0, 0.0};
    static const double axis[3] = {0.0, 0.0, 1.0};
    CcxMaterial ortho;
    CcxMaterial iso;
    CcxError error;
    int t;
    int status;

    ccx_error_init(&error);
    status = build_orientation_probe_material(&ortho, constants, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    memset(&iso, 0, sizeof(iso));
    snprintf(iso.name, sizeof(iso.name), "ISO");
    iso.young = 1000.0;
    iso.poisson = 0.25;
    iso.elastic_defined = 1;
    iso.elastic_type = CCX_ELASTIC_ISOTROPIC;

    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        CcxSolidGeometry cylindrical;
        double *k_cyl;
        double *k_ref;
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        status = create_anisotropic_test_geometry(types[t], &geometry,
                                                  &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        cylindrical = geometry;
        status = ccx_solid_geometry_set_cylindrical_orientation(
            &cylindrical, origin, axis, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_cyl = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_cyl));
        k_ref = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_ref));
        SOLID_REQUIRE(k_cyl != NULL && k_ref != NULL,
                      "分配圆柱方向刚度数组失败");

        if (types[t] == CCX_ELEMENT_C3D8R) {
            CcxSolidGeometry rectangular;
            CcxSolidShape shape;
            const CcxQuadratureRule *rule =
                ccx_solid_quadrature(geometry.type);
            double center[3];
            double center_axes[9];

            status = ccx_solid_shape_evaluate(&geometry, &rule->points[0],
                                              &shape, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            cylindrical_test_point_coordinates(&geometry, &shape, center);
            cylindrical_test_axes(origin, axis, center, center_axes);
            rectangular = geometry;
            status = ccx_solid_geometry_set_orientation(
                &rectangular, center_axes, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_stiffness(&rectangular, &ortho, k_ref,
                                         &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_stiffness(&cylindrical, &ortho, k_cyl,
                                         &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            for (i = 0; i < dof_count * dof_count; ++i) {
                double diff = fabs(k_cyl[i] - k_ref[i]);
                if (diff > max_diff) {
                    max_diff = diff;
                }
                if (fabs(k_ref[i]) > max_value) {
                    max_value = fabs(k_ref[i]);
                }
            }
            SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                        "C3D8R 圆柱方向刚度应与中心点矩形方向一致");
        } else {
            status = cylindrical_test_stiffness_reference(
                &geometry, &ortho, origin, axis, k_ref, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_stiffness(&cylindrical, &ortho, k_cyl,
                                         &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            for (i = 0; i < dof_count * dof_count; ++i) {
                double diff = fabs(k_cyl[i] - k_ref[i]);
                if (diff > max_diff) {
                    max_diff = diff;
                }
                if (fabs(k_ref[i]) > max_value) {
                    max_value = fabs(k_ref[i]);
                }
            }
            SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                        "圆柱方向实体刚度应与逐积分点旋转参考刚度一致");
        }
        free(k_cyl);
        free(k_ref);

        /* 各向同性材料带圆柱方向与不带方向刚度一致。 */
        k_cyl = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_cyl));
        k_ref = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_ref));
        SOLID_REQUIRE(k_cyl != NULL && k_ref != NULL,
                      "分配各向同性圆柱方向刚度数组失败");
        status = ccx_solid_stiffness(&geometry, &iso, k_ref, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&cylindrical, &iso, k_cyl, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_diff = 0.0;
        max_value = 0.0;
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_cyl[i] - k_ref[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_ref[i]) > max_value) {
                max_value = fabs(k_ref[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "各向同性材料圆柱方向不应改变单元刚度");
        free(k_cyl);
        free(k_ref);
    }

    /* 温度相关正交各向异性在 200 度中点矩阵上逐积分点施加圆柱方向。 */
    {
        CcxModel temperature_model;
        CcxSolidGeometry geometry;
        CcxSolidGeometry cylindrical;
        CcxMaterial midpoint_material;
        double temperatures[CCX_MAX_ELEMENT_NODES];
        double *k_cyl;
        double *k_ref;
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        ccx_error_init(&error);
        ccx_model_init(&temperature_model);
        SOLID_REQUIRE(ccx_model_add_material(&temperature_model, "TEMP",
                                             &error) == CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_add_elastic_orthotropic_point(
                          &temperature_model, 0, constants, 100.0,
                          &error) == CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_add_elastic_orthotropic_point(
                          &temperature_model, 0, constants2, 300.0,
                          &error) == CCX_OK,
                      error.message);
        status = create_anisotropic_test_geometry(CCX_ELEMENT_C3D8,
                                                  &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        for (i = 0; i < geometry.node_count; ++i) {
            temperatures[i] = 200.0;
        }
        status = ccx_solid_geometry_set_temperature(
            &geometry, temperatures, geometry.node_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        cylindrical = geometry;
        status = ccx_solid_geometry_set_cylindrical_orientation(
            &cylindrical, origin, axis, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memset(&midpoint_material, 0, sizeof(midpoint_material));
        snprintf(midpoint_material.name, sizeof(midpoint_material.name),
                 "MID");
        midpoint_material.elastic_type = CCX_ELASTIC_ANISOTROPIC;
        midpoint_material.elastic_defined = 1;
        for (i = 0; i < 36; ++i) {
            midpoint_material.elastic_matrix[i] =
                0.5 * (temperature_model.materials[0]
                           .elastic_matrix_points[0]
                           .matrix[i] +
                       temperature_model.materials[0]
                           .elastic_matrix_points[1]
                           .matrix[i]);
        }
        k_cyl = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_cyl));
        k_ref = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_ref));
        SOLID_REQUIRE(k_cyl != NULL && k_ref != NULL,
                      "分配温度相关圆柱方向刚度数组失败");
        status = ccx_solid_stiffness(
            &cylindrical, &temperature_model.materials[0], k_cyl, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = cylindrical_test_stiffness_reference(
            &cylindrical, &midpoint_material, origin, axis, k_ref, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_cyl[i] - k_ref[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_ref[i]) > max_value) {
                max_value = fabs(k_ref[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "温度相关材料圆柱方向应与中点矩阵逐积分点旋转一致");
        free(k_cyl);
        free(k_ref);
        ccx_model_free(&temperature_model);
    }

    /* C3D8 方向随积分点变化，圆柱刚度应不同于中心点固定方向。 */
    {
        CcxSolidGeometry geometry;
        CcxSolidGeometry cylindrical;
        CcxSolidGeometry center_rect;
        CcxSolidShape shape;
        const CcxQuadratureRule *rule;
        double *k_cyl;
        double *k_center;
        double center[3];
        double center_axes[9];
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        status = create_unit_geometry(CCX_ELEMENT_C3D8, 1.0, &geometry);
        SOLID_REQUIRE(status == CCX_OK, "初始化 C3D8 圆柱方向测试几何失败");
        cylindrical = geometry;
        status = ccx_solid_geometry_set_cylindrical_orientation(
            &cylindrical, origin, axis, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rule = ccx_solid_quadrature(geometry.type);
        status = ccx_solid_shape_evaluate(&geometry, &rule->points[0],
                                          &shape, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        cylindrical_test_point_coordinates(&geometry, &shape, center);
        cylindrical_test_axes(origin, axis, center, center_axes);
        center_rect = geometry;
        status = ccx_solid_geometry_set_orientation(
            &center_rect, center_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_cyl = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_cyl));
        k_center = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                    sizeof(*k_center));
        SOLID_REQUIRE(k_cyl != NULL && k_center != NULL,
                      "分配方向变化对比刚度数组失败");
        status = ccx_solid_stiffness(&cylindrical, &ortho, k_cyl, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&center_rect, &ortho, k_center,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_cyl[i] - k_center[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_center[i]) > max_value) {
                max_value = fabs(k_center[i]);
            }
        }
        SOLID_CHECK(max_diff > 1.0e-6 * (1.0 + max_value),
                    "圆柱方向在多个积分点应产生不同于固定中心方向的结果");
        free(k_cyl);
        free(k_center);
    }

    /* 轴线上 C3D8R 单元：中心点位于轴上，回退方向应与矩形整体轴方向一致。 */
    {
        static const double axis_cube[8][3] = {
            {-0.5, -0.5, 0.0}, {0.5, -0.5, 0.0},
            {0.5, 0.5, 0.0},   {-0.5, 0.5, 0.0},
            {-0.5, -0.5, 1.0}, {0.5, -0.5, 1.0},
            {0.5, 0.5, 1.0},   {-0.5, 0.5, 1.0}
        };
        CcxSolidGeometry geometry;
        CcxSolidGeometry cylindrical;
        double *k_cyl;
        double *k_rect;
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        status = ccx_solid_geometry_init(
            CCX_ELEMENT_C3D8R, (const double (*)[3])axis_cube, 8, 1.0,
            &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        cylindrical = geometry;
        status = ccx_solid_geometry_set_cylindrical_orientation(
            &cylindrical, origin, axis, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_cyl = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_cyl));
        k_rect = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                  sizeof(*k_rect));
        SOLID_REQUIRE(k_cyl != NULL && k_rect != NULL,
                      "分配轴上单元刚度数组失败");
        status = ccx_solid_stiffness(&cylindrical, &ortho, k_cyl, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &ortho, k_rect, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_cyl[i] - k_rect[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_rect[i]) > max_value) {
                max_value = fabs(k_rect[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "轴线上单元应按旧程序回退为 x/y/z 方向");
        free(k_cyl);
        free(k_rect);
    }

    /* 工程常数与等价正交各向异性材料在圆柱方向下刚度一致。 */
    {
        static const double engineering[9] = {
            1000.0, 2000.0, 3000.0, 0.2, 0.1, 0.15, 400.0, 500.0, 600.0
        };
        static const double equivalent_ortho[9] = {
            1152.6990754548165, 530.8678795108858, 2314.345362362064,
            465.2549955263943, 679.9880703847302, 3292.5738144944826,
            400.0, 500.0, 600.0
        };
        CcxMaterial engineering_material;
        CcxMaterial ortho_material;
        CcxSolidGeometry geometry;
        CcxSolidGeometry cylindrical;
        double *k_engineering;
        double *k_ortho;
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        status = build_engineering_probe_material(&engineering_material,
                                                  engineering, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = build_orientation_probe_material(&ortho_material,
                                                  equivalent_ortho, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = create_unit_geometry(CCX_ELEMENT_C3D8, 1.0, &geometry);
        SOLID_REQUIRE(status == CCX_OK, "初始化工程常数圆柱方向几何失败");
        cylindrical = geometry;
        status = ccx_solid_geometry_set_cylindrical_orientation(
            &cylindrical, origin, axis, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_engineering = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_engineering));
        k_ortho = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                   sizeof(*k_ortho));
        SOLID_REQUIRE(k_engineering != NULL && k_ortho != NULL,
                      "分配工程常数圆柱方向刚度数组失败");
        status = ccx_solid_stiffness(&cylindrical, &engineering_material,
                                     k_engineering, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&cylindrical, &ortho_material, k_ortho,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_engineering[i] - k_ortho[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_ortho[i]) > max_value) {
                max_value = fabs(k_ortho[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "工程常数圆柱方向刚度应与等价正交各向异性一致");
        free(k_engineering);
        free(k_ortho);
    }
}

/*
 * 检查圆柱方向静力输入的解析与整体结果：线性位移场下每个积分点应力按
 * 局部径向/环向/轴向旋转，积分点应变保持整体常应变；C3D8R 中心点在 x 轴
 * 上时径向对应局部 1、环向对应局部 2。
 */
void test_cylindrical_orientation_static_inputs(void)
{
    static const char *const patch_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    static const char *const patch_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,2000,0,0,3000,400,500,600\n"
        "*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n"
        "0.,0.,0.,0.,0.,1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CYL\n";
    static const char *const patch_boundary =
        "*BOUNDARY\n"
        "1,1,1,0.\n1,2,2,0.\n1,3,3,0.\n"
        "2,1,1,0.01\n2,2,2,0.\n2,3,3,0.\n"
        "3,1,1,0.01\n3,2,2,0.01\n3,3,3,0.\n"
        "4,1,1,0.\n4,2,2,0.01\n4,3,3,0.\n"
        "5,1,1,0.\n5,2,2,0.\n5,3,3,0.02\n"
        "6,1,1,0.01\n6,2,2,0.\n6,3,3,0.02\n"
        "7,1,1,0.01\n7,2,2,0.01\n7,3,3,0.02\n"
        "8,1,1,0.\n8,2,2,0.01\n8,3,3,0.02\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const double constants[9] = {
        1000.0, 0.0, 2000.0, 0.0, 0.0, 3000.0, 400.0, 500.0, 600.0
    };
    static const double origin[3] = {0.0, 0.0, 0.0};
    static const double axis[3] = {0.0, 0.0, 1.0};
    static const double prescribed[8][3] = {
        {0.0, 0.0, 0.0},   {0.01, 0.0, 0.0},
        {0.01, 0.01, 0.0}, {0.0, 0.01, 0.0},
        {0.0, 0.0, 0.02},  {0.01, 0.0, 0.02},
        {0.01, 0.01, 0.02}, {0.0, 0.01, 0.02}
    };
    static const double local_strain[6] = {0.01, 0.01, 0.02, 0.0, 0.0, 0.0};
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxSolidGeometry geometry;
    CcxMaterial probe;
    CcxError error;
    double local_stress[3];
    int point;
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    snprintf(text, sizeof(text), "%s%s%s", patch_prefix, patch_material,
             patch_boundary);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("cylindrical_patch.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(model.orientation_count == 1 &&
                      model.orientations[0].system == 2,
                  "静力输入应保存圆柱材料方向");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        for (j = 0; j < 3; ++j) {
            SOLID_CHECK(fabs(result.displacements[i * 3 + j] -
                             prescribed[i][j]) < 1.0e-12,
                        "全约束线性位移场解析位移应等于指定值");
        }
    }
    status = build_orientation_probe_material(&probe, constants, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 3; ++i) {
        double value = 0.0;
        for (j = 0; j < 6; ++j) {
            value += probe.elastic_matrix[i * 6 + j] * local_strain[j];
        }
        local_stress[i] = value;
    }
    status = create_unit_geometry(CCX_ELEMENT_C3D8, 1.0, &geometry);
    SOLID_REQUIRE(status == CCX_OK, "初始化圆柱静力测试几何失败");
    {
        const CcxQuadratureRule *rule =
            ccx_solid_quadrature(CCX_ELEMENT_C3D8);

        SOLID_REQUIRE(rule != NULL, "C3D8 应定义积分规则");
        for (point = 0; point < rule->point_count; ++point) {
            CcxSolidShape shape;
            double point_coordinates[3];
            double axes[9];
            double expected_stress[6];
            double local_stress_full[6] = {local_stress[0], local_stress[1],
                                           local_stress[2], 0.0, 0.0, 0.0};
            size_t offset = 0;

            status = ccx_solid_shape_evaluate(&geometry,
                                              &rule->points[point], &shape,
                                              &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            cylindrical_test_point_coordinates(&geometry, &shape,
                                               point_coordinates);
            cylindrical_test_axes(origin, axis, point_coordinates, axes);
            cylindrical_test_global_stress(axes, local_stress_full,
                                           expected_stress);
            (void)offset;
            for (j = 0; j < 6; ++j) {
                SOLID_CHECK(fabs(result.element_stress[point * 6 + j] -
                                 expected_stress[j]) < 1.0e-7,
                            "圆柱方向积分点应力应为局部应力经方向旋转到整体");
            }
            for (j = 0; j < 6; ++j) {
                SOLID_CHECK(fabs(result.element_strain[point * 6 + j] -
                                 local_strain[j]) < 1.0e-12,
                            "圆柱方向积分点总应变应保持整体常应变");
            }
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* C3D8R 中心在 (1,0,0.5)：径向 x、环向 y、轴向 z。 */
    {
        static const char *const centered_prefix =
            "*NODE,NSET=NALL\n"
            "1,0.5,-0.5,0\n2,1.5,-0.5,0\n3,1.5,0.5,0\n4,0.5,0.5,0\n"
            "5,0.5,-0.5,1\n6,1.5,-0.5,1\n7,1.5,0.5,1\n8,0.5,0.5,1\n"
            "*ELEMENT,TYPE=C3D8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
            "*NSET,NSET=BOT\n1,2,3,4\n";
        static const char *const centered_boundary =
            "*BOUNDARY\n"
            "1,1,1,0.005\n1,2,2,-0.005\n1,3,3,0.\n"
            "2,1,1,0.015\n2,2,2,-0.005\n2,3,3,0.\n"
            "3,1,1,0.015\n3,2,2,0.005\n3,3,3,0.\n"
            "4,1,1,0.005\n4,2,2,0.005\n4,3,3,0.\n"
            "5,1,1,0.005\n5,2,2,-0.005\n5,3,3,0.02\n"
            "6,1,1,0.015\n6,2,2,-0.005\n6,3,3,0.02\n"
            "7,1,1,0.015\n7,2,2,0.005\n7,3,3,0.02\n"
            "8,1,1,0.005\n8,2,2,0.005\n8,3,3,0.02\n"
            "*STEP\n*STATIC\n*END STEP\n";
        static const double strain[6] = {0.01, 0.01, 0.02, 0.0, 0.0, 0.0};

        snprintf(text, sizeof(text), "%s%s%s", centered_prefix,
                 patch_material, centered_boundary);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case("cylindrical_center.inp", text, &model,
                                  &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 3; ++i) {
            double value = 0.0;
            for (j = 0; j < 6; ++j) {
                value += probe.elastic_matrix[i * 6 + j] * strain[j];
            }
            SOLID_CHECK(fabs(result.element_stress[i] - value) < 1.0e-7,
                        "x 轴上中心点径向/环向/轴向应力应分别对应局部 1/2/3");
        }
        SOLID_CHECK(fabs(result.element_stress[3]) < 1.0e-8 &&
                        fabs(result.element_stress[4]) < 1.0e-8 &&
                        fabs(result.element_stress[5]) < 1.0e-8,
                    "中心点位于 x 轴时整体剪应力应为零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查圆柱方向与温度载荷组合被明确拒绝，以及 C3D8R 重力/离心静力结果与
 * 中心点等价矩形方向一致。
 */
void test_cylindrical_orientation_loads_and_rejections(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n"
        "*DENSITY\n1.\n";
    static const char *const cylindrical =
        "*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n"
        "0.,0.,0.,0.,0.,1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CYL\n"
        "*BOUNDARY\nBOT,1,3\n";
    static const char *const rectangular =
        "*ORIENTATION,NAME=OR\n"
        "1.,1.,0.,-1.,1.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,3\n";
    static const char *const load_step =
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,GRAV,9.81,0,-1,0\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*END STEP\n";
    static const char *const temperature_step =
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,50.\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    int i;
    int status;
    double max_diff = 0.0;
    double max_value = 0.0;

    /* 圆柱方向各向异性未定义 *EXPANSION 时热载荷在分析入口明确报错。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, cylindrical,
             temperature_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("cylindrical_temperature_missing_exp.inp",
                              text, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "EXPANSION") != NULL,
                "圆柱方向各向异性缺少 *EXPANSION 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 重力与离心载荷：圆柱方向与中心点等价矩形方向结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, rectangular,
             load_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("cylindrical_load_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, cylindrical,
             load_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("cylindrical_load.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        double diff = fabs(result.displacements[i] - reference.displacements[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
        if (fabs(reference.displacements[i]) > max_value) {
            max_value = fabs(reference.displacements[i]);
        }
    }
    SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                "圆柱方向重力/离心静力位移应与等价矩形方向一致");
    for (i = 0; i < model.node_count * 3; ++i) {
        double diff = fabs(result.reactions[i] - reference.reactions[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
        if (fabs(reference.reactions[i]) > max_value) {
            max_value = fabs(reference.reactions[i]);
        }
    }
    SOLID_CHECK(max_diff <= 1.0e-8 * (1.0 + max_value),
                "圆柱方向重力/离心反力应与等价矩形方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
