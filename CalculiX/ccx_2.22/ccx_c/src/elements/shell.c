/*
 * 壳单元：shell 源文件。
 */

#include "shell_internal.h"

/*
 * 返回壳单元的面内积分规则；shear 为 1 时返回抗剪用的减缩规则。
 * type：壳单元类型；shear：是否选择剪切积分规则；points：输出积分点视图；
 * count：输出积分点数量。返回值：支持的类型返回 1，否则返回 0。
 */
int shell_rule(CcxElementType type, int shear,
                      const CcxQuadraturePoint **points, int *count)
{
    switch (type) {
    case CCX_ELEMENT_S3:
        *points = shell_tri1_points;
        *count = 1;
        return 1;
    case CCX_ELEMENT_S6:
        if (shear) {
            *points = shell_tri3_points;
            *count = 3;
        } else {
            *points = shell_tri3_points;
            *count = 3;
        }
        return 1;
    case CCX_ELEMENT_S4:
    case CCX_ELEMENT_S4R:
        if (shear) {
            *points = shell_quad_center_points;
            *count = 1;
        } else {
            *points = shell_quad2_points;
            *count = 4;
        }
        return 1;
    case CCX_ELEMENT_S8:
        if (shear) {
            *points = shell_quad2_points;
            *count = 4;
        } else {
            *points = shell_quad3_points;
            *count = 9;
        }
        return 1;
    case CCX_ELEMENT_S8R:
        *points = shell_quad2_points;
        *count = 4;
        return 1;
    default:
        return 0;
    }
}

/*
 * 返回壳单元钻孔稳定项的积分规则。
 * type：壳单元类型；points：输出积分点视图；count：输出积分点数量。
 * 返回值：支持的类型返回 1，否则返回 0。
 * S6 壳的面内三点规则只能约束 6 个 θz 自由度中的 3 个组合，无法消除二次
 * 钻孔零能模式，故钻孔稳定改用六点四次精确规则使 6 节点形函数矩阵满秩；
 * 其余壳类型保持与面内膜/弯规则相同的既有钻孔积分点。
 */
int shell_drill_rule(CcxElementType type, const CcxQuadraturePoint **points,
                     int *count)
{
    if (type == CCX_ELEMENT_S6) {
        *points = shell_tri6_points;
        *count = 6;
        return 1;
    }
    return shell_rule(type, 0, points, count);
}

/*
 * 返回壳单元一致质量矩阵的积分规则。
 * type：壳单元类型；points：输出积分点视图；count：输出积分点数量。
 * 返回值：支持的类型返回 1，否则返回 0。
 * S6 壳形函数乘积为四次多项式，面内三点规则下单元质量矩阵只有 3 个独立
 * 节点形函数行而秩亏，故质量矩阵改用六点四次精确规则并保持满秩；其余
 * 壳类型沿用面内规则。
 */
int shell_mass_rule(CcxElementType type, const CcxQuadraturePoint **points,
                    int *count)
{
    if (type == CCX_ELEMENT_S6) {
        *points = shell_tri6_points;
        *count = 6;
        return 1;
    }
    return shell_rule(type, 0, points, count);
}

/*
 * 计算二维壳形状函数及其对自然坐标的导数。
 * family：TRI3、TRI6、QUAD4 或 QUAD8；node_count：节点数；
 * r、s：自然坐标；shape：输出形状函数；dshape：输出导数。
 */
static void shell_shape_values(CcxShapeFamily family, int node_count,
                               double r, double s, double *shape,
                               double dshape[][2])
{
    static const double corner_r[4] = {-1.0, 1.0, 1.0, -1.0};
    static const double corner_s[4] = {-1.0, -1.0, 1.0, 1.0};
    double l1;
    double l2;
    double l3;
    int i;

    memset(shape, 0, CCX_MAX_ELEMENT_NODES * sizeof(*shape));
    memset(dshape, 0, CCX_MAX_ELEMENT_NODES * 2 * sizeof(**dshape));
    if (family == CCX_SHAPE_TRI3) {
        shape[0] = 1.0 - r - s;
        shape[1] = r;
        shape[2] = s;
        dshape[0][0] = -1.0; dshape[0][1] = -1.0;
        dshape[1][0] = 1.0;
        dshape[2][1] = 1.0;
    } else if (family == CCX_SHAPE_QUAD4) {
        for (i = 0; i < node_count; ++i) {
            shape[i] = 0.25 * (1.0 + r * corner_r[i]) *
                       (1.0 + s * corner_s[i]);
            dshape[i][0] = 0.25 * corner_r[i] * (1.0 + s * corner_s[i]);
            dshape[i][1] = 0.25 * corner_s[i] * (1.0 + r * corner_r[i]);
        }
    } else if (family == CCX_SHAPE_TRI6) {
        l1 = 1.0 - r - s;
        l2 = r;
        l3 = s;
        shape[0] = l1 * (2.0 * l1 - 1.0);
        shape[1] = l2 * (2.0 * l2 - 1.0);
        shape[2] = l3 * (2.0 * l3 - 1.0);
        shape[3] = 4.0 * l1 * l2;
        shape[4] = 4.0 * l2 * l3;
        shape[5] = 4.0 * l3 * l1;
        dshape[0][0] = -(4.0 * l1 - 1.0);
        dshape[0][1] = -(4.0 * l1 - 1.0);
        dshape[1][0] = 4.0 * l2 - 1.0;
        dshape[2][1] = 4.0 * l3 - 1.0;
        dshape[3][0] = 4.0 * (l1 - l2);
        dshape[3][1] = -4.0 * l2;
        dshape[4][0] = 4.0 * l3;
        dshape[4][1] = 4.0 * l2;
        dshape[5][0] = -4.0 * l3;
        dshape[5][1] = 4.0 * (l1 - l3);
    } else if (family == CCX_SHAPE_QUAD8) {
        for (i = 0; i < 4; ++i) {
            shape[i] = 0.25 * (1.0 + r * corner_r[i]) *
                       (1.0 + s * corner_s[i]) *
                       (r * corner_r[i] + s * corner_s[i] - 1.0);
            dshape[i][0] = 0.25 * corner_r[i] *
                           (1.0 + s * corner_s[i]) *
                           (2.0 * r * corner_r[i] + s * corner_s[i]);
            dshape[i][1] = 0.25 * corner_s[i] *
                           (1.0 + r * corner_r[i]) *
                           (r * corner_r[i] + 2.0 * s * corner_s[i]);
        }
        shape[4] = 0.5 * (1.0 - r * r) * (1.0 - s);
        dshape[4][0] = -r * (1.0 - s);
        dshape[4][1] = -0.5 * (1.0 - r * r);
        shape[5] = 0.5 * (1.0 + r) * (1.0 - s * s);
        dshape[5][0] = 0.5 * (1.0 - s * s);
        dshape[5][1] = -s * (1.0 + r);
        shape[6] = 0.5 * (1.0 - r * r) * (1.0 + s);
        dshape[6][0] = -r * (1.0 + s);
        dshape[6][1] = 0.5 * (1.0 - r * r);
        shape[7] = 0.5 * (1.0 - r) * (1.0 - s * s);
        dshape[7][0] = -0.5 * (1.0 - s * s);
        dshape[7][1] = -s * (1.0 - r);
    }
}

/*
 * 计算壳单元自然坐标下的形状函数及其对自然坐标 (r,s) 的导数。
 * geometry：壳几何，提供单元类型和节点数；r、s：自然坐标；
 * shape：输出长度 node_count 的形状函数；dnatural：输出对 r、s 的导数。
 * 该辅助函数供壳压力随动残差与切线装配直接使用参考面内映射。
 */
void shell_shape_natural(const CcxShellGeometry *geometry, double r,
                         double s, double *shape, double dnatural[][2])
{
    shell_shape_values(geometry->info->family, geometry->node_count, r, s,
                       shape, dnatural);
}

/*
 * 按当前积分点形函数计算有效壳厚度。
 * geometry：壳几何；shape：长度为 node_count 的形状函数数组。
 * 返回值：等厚壳返回统一厚度，变厚度壳返回 Σ N_i t_i。
 */
double shell_shape_thickness(const CcxShellGeometry *geometry,
                                    const double *shape)
{
    double thickness = 0.0;
    int i;

    if (!geometry->variable_thickness) {
        return geometry->thickness;
    }
    for (i = 0; i < geometry->node_count; ++i) {
        thickness += shape[i] * geometry->node_thickness[i];
    }
    return thickness;
}

/*
 * 计算壳单元某个自然坐标点处的形状函数、整体导数和面积雅可比。
 * geometry：壳几何；r、s：自然坐标；shape：输出形状函数；dshape：输出对局部 x、y
 * 的导数；jacobian：输出局部平面雅可比行列式；error：错误对象。
 * 返回值：成功返回 CCX_OK，雅可比非正返回 CCX_ERR_MODEL。
 */
int shell_point_basis(const CcxShellGeometry *geometry, double r, double s,
                             double *shape, double dshape[][2],
                             double *jacobian, CcxError *error)
{
    double dnatural[CCX_MAX_ELEMENT_NODES][2];
    double j11 = 0.0;
    double j12 = 0.0;
    double j21 = 0.0;
    double j22 = 0.0;
    double det;
    int i;

    shell_shape_values(geometry->info->family, geometry->node_count, r, s,
                       shape, dnatural);
    for (i = 0; i < geometry->node_count; ++i) {
        j11 += dnatural[i][0] * geometry->node_xy[i][0];
        j12 += dnatural[i][0] * geometry->node_xy[i][1];
        j21 += dnatural[i][1] * geometry->node_xy[i][0];
        j22 += dnatural[i][1] * geometry->node_xy[i][1];
    }
    det = j11 * j22 - j12 * j21;
    if (!(det > 1.0e-13)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元面内雅可比行列式非正");
        return error->code;
    }
    *jacobian = det;
    for (i = 0; i < geometry->node_count; ++i) {
        dshape[i][0] = (j22 * dnatural[i][0] - j12 * dnatural[i][1]) / det;
        dshape[i][1] = (-j21 * dnatural[i][0] + j11 * dnatural[i][1]) / det;
    }
    return CCX_OK;
}

/*
 * 由壳几何、形函数和局部平面坐标计算积分点中面整体坐标。
 * geometry：壳几何；shape：长度 node_count 的形状函数；point：输出整体
 * 坐标，按 origin + ξ*axes[0] + η*axes[1] 计算（平壳中面，局部 z=0）。
 * 线性与二次壳均通过节点局部平面坐标 node_xy 的形函数插值得到面内点，
 * 供圆柱材料方向按参考构型积分点坐标求径向/环向/轴向局部基。
 */
void shell_shape_global_point(const CcxShellGeometry *geometry,
                              const double *shape, double point[3])
{
    double local_x = 0.0;
    double local_y = 0.0;
    int i;
    int k;

    for (i = 0; i < geometry->node_count; ++i) {
        local_x += shape[i] * geometry->node_xy[i][0];
        local_y += shape[i] * geometry->node_xy[i][1];
    }
    for (k = 0; k < 3; ++k) {
        point[k] = geometry->origin[k] +
                   local_x * geometry->axes[0][k] +
                   local_y * geometry->axes[1][k];
    }
}

/*
 * 查询壳单元在自然坐标 (r,s) 处的有效厚度。
 * geometry：壳几何；r、s：自然坐标；thickness：输出插值厚度；
 * error：错误对象。返回值：成功返回 CCX_OK，几何或厚度无效返回错误码。
 */
int ccx_shell_thickness_at(const CcxShellGeometry *geometry,
                           double r, double s, double *thickness,
                           CcxError *error)
{
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double jacobian = 0.0;
    double value;
    int status;

    if (geometry == NULL || thickness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳厚度查询输入为空");
        return error->code;
    }
    status = shell_point_basis(geometry, r, s, shape, dshape, &jacobian,
                               error);
    if (status != CCX_OK) {
        return status;
    }
    value = shell_shape_thickness(geometry, shape);
    if (!(value > 0.0) || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳插值厚度必须为正的有限数");
        return error->code;
    }
    *thickness = value;
    return CCX_OK;
}

/*
 * 形成壳单元钻孔稳定项的线性应变-位移行向量。
 * geometry：壳几何，提供节点数；shape：当前积分点形函数；dshape：形函数
 * 对局部平面坐标的导数；point_offset：当前积分点偏移距离 e(ξ)；offset_gradient：
 * 偏移距离面内梯度 (de/dx, de/dy)；drill_basis：输出长度 6*node_count 的行向量。
 * 无返回值，直接写入 drill_basis。钻孔度量为旋转分量 θz 与面内位移反对称
 * 转动之差：d=0.5*(∂u/∂y-∂v/∂x)+θz，并含偏移后平移-转角耦合项，使其在
 * 壳刚体转动下严格为零。
 */
void shell_drill_basis(const CcxShellGeometry *geometry, const double *shape,
                       double dshape[][2], double point_offset,
                       const double offset_gradient[2], double *drill_basis)
{
    int i;

    memset(drill_basis, 0,
           (size_t)geometry->node_count * 6 * sizeof(*drill_basis));
    for (i = 0; i < geometry->node_count; ++i) {
        drill_basis[i * 6 + 0] = 0.5 * dshape[i][1];
        drill_basis[i * 6 + 1] = -0.5 * dshape[i][0];
        drill_basis[i * 6 + 3] =
            0.5 * (point_offset * dshape[i][0] +
                   offset_gradient[0] * shape[i]);
        drill_basis[i * 6 + 4] =
            0.5 * (point_offset * dshape[i][1] +
                   offset_gradient[1] * shape[i]);
        drill_basis[i * 6 + 5] = shape[i];
    }
}

/*
 * 初始化平壳单元几何并计算局部坐标轴、节点平面坐标和截面偏移。
 * type：壳单元类型；coordinates：节点整体坐标；node_count：节点数；
 * thickness：截面名义厚度；nodal_thickness：可选的逐节点厚度数组，传 NULL
 * 表示等厚壳；offset：中面相对参考面的有符号偏移比例（厚度分数）；
 * geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 非零偏移可与逐节点厚度组合，偏移距离在积分点按 offset*t(ξ) 计算。
 */
int ccx_shell_geometry_init_nodal_offset(CcxElementType type,
                                         const double coordinates[][3],
                                         int node_count, double thickness,
                                         const double *nodal_thickness,
                                         double offset,
                                         CcxShellGeometry *geometry,
                                         CcxError *error)
{
    const CcxElementTypeInfo *info;
    double e1[3] = {0.0, 0.0, 0.0};
    double e3[3] = {0.0, 0.0, 0.0};
    double e2[3] = {0.0, 0.0, 0.0};
    double a[3];
    double b[3];
    double norm;
    double max_edge = 0.0;
    double max_offset = 0.0;
    int corner_second;
    int corner_third;
    int uniform;
    int i;
    int j;

    info = ccx_element_type_info(type);
    if (info == NULL || info->category != CCX_CATEGORY_SHELL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是支持的壳单元类型");
        return error->code;
    }
    if (node_count != info->node_count || coordinates == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳单元节点数量与类型不符");
        return error->code;
    }
    if (!(thickness > 0.0) || !isfinite(thickness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳厚度必须为正的有限数");
        return error->code;
    }
    if (!isfinite(offset)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳截面偏移必须为有限数");
        return error->code;
    }
    if (nodal_thickness != NULL) {
        for (i = 0; i < node_count; ++i) {
            if (!(nodal_thickness[i] > 0.0) ||
                !isfinite(nodal_thickness[i])) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "壳节点厚度必须为正的有限数");
                return error->code;
            }
        }
    }
    memset(geometry, 0, sizeof(*geometry));
    geometry->type = type;
    geometry->info = info;
    geometry->node_count = node_count;
    geometry->thickness = thickness;
    geometry->offset = offset;
    geometry->has_material_axes = 0;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            geometry->material_axes[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    if (nodal_thickness != NULL) {
        uniform = 1;
        for (i = 0; i < node_count; ++i) {
            geometry->node_thickness[i] = nodal_thickness[i];
            if (nodal_thickness[i] != nodal_thickness[0]) {
                uniform = 0;
            }
        }
        if (uniform) {
            geometry->thickness = nodal_thickness[0];
            geometry->variable_thickness = 0;
        } else {
            geometry->variable_thickness = 1;
        }
    } else {
        for (i = 0; i < node_count; ++i) {
            geometry->node_thickness[i] = thickness;
        }
        geometry->variable_thickness = 0;
    }
    for (i = 0; i < 3; ++i) {
        geometry->origin[i] = coordinates[0][i];
    }
    if (info->family == CCX_SHAPE_TRI3 || info->family == CCX_SHAPE_TRI6) {
        corner_second = 1;
        corner_third = 2;
    } else {
        corner_second = 1;
        corner_third = 3;
    }
    for (i = 0; i < 3; ++i) {
        a[i] = coordinates[corner_second][i] - coordinates[0][i];
        b[i] = coordinates[corner_third][i] - coordinates[0][i];
    }
    e3[0] = a[1] * b[2] - a[2] * b[1];
    e3[1] = a[2] * b[0] - a[0] * b[2];
    e3[2] = a[0] * b[1] - a[1] * b[0];
    norm = sqrt(e3[0] * e3[0] + e3[1] * e3[1] + e3[2] * e3[2]);
    if (!(norm > 1.0e-14)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元节点共线或面积为零");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        e3[i] /= norm;
        e1[i] = a[i];
    }
    norm = sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
    if (!(norm > 1.0e-14)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元第一条边长度为零");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        e1[i] /= norm;
    }
    for (i = 0; i < 3; ++i) {
        e2[i] = e3[(i + 1) % 3] * e1[(i + 2) % 3] -
                e3[(i + 2) % 3] * e1[(i + 1) % 3];
    }
    for (i = 0; i < 3; ++i) {
        geometry->axes[0][i] = e1[i];
        geometry->axes[1][i] = e2[i];
        geometry->axes[2][i] = e3[i];
    }
    for (i = 0; i < node_count; ++i) {
        double dx[3];
        double local_z = 0.0;
        for (j = 0; j < 3; ++j) {
            dx[j] = coordinates[i][j] - coordinates[0][j];
            local_z += dx[j] * e3[j];
            max_edge = fmax(max_edge,
                            sqrt(dx[0] * dx[0] + dx[1] * dx[1] +
                                 dx[2] * dx[2]));
        }
        geometry->node_xy[i][0] = dx[0] * e1[0] + dx[1] * e1[1] + dx[2] * e1[2];
        geometry->node_xy[i][1] = dx[0] * e2[0] + dx[1] * e2[1] + dx[2] * e2[2];
        max_offset = fmax(max_offset, fabs(local_z));
    }
    if (max_offset > 1.0e-4 * fmax(max_edge, 1.0e-30)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "阶段3壳单元只支持平面壳");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 初始化带逐节点厚度的零偏移平壳单元几何。
 * type：壳单元类型；coordinates：节点整体坐标；node_count：节点数；
 * thickness：截面名义厚度；nodal_thickness：逐节点厚度数组；
 * geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_shell_geometry_init_nodal(CcxElementType type,
                                  const double coordinates[][3],
                                  int node_count, double thickness,
                                  const double *nodal_thickness,
                                  CcxShellGeometry *geometry,
                                  CcxError *error)
{
    return ccx_shell_geometry_init_nodal_offset(
        type, coordinates, node_count, thickness, nodal_thickness, 0.0,
        geometry, error);
}

/*
 * 初始化等厚度零偏移平壳单元几何。
 * type：壳单元类型；coordinates：节点整体坐标；node_count：节点数；
 * thickness：壳厚度；geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_shell_geometry_init(CcxElementType type,
                            const double coordinates[][3], int node_count,
                            double thickness, CcxShellGeometry *geometry,
                            CcxError *error)
{
    return ccx_shell_geometry_init_nodal_offset(
        type, coordinates, node_count, thickness, NULL, 0.0, geometry,
        error);
}

/*
 * 初始化带偏移的等厚度平壳单元几何。
 * type：壳单元类型；coordinates：节点整体坐标；node_count：节点数；
 * thickness：壳厚度；offset：中面相对参考面的有符号偏移比例；
 * geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_shell_geometry_init_offset(CcxElementType type,
                                   const double coordinates[][3],
                                   int node_count, double thickness,
                                   double offset, CcxShellGeometry *geometry,
                                   CcxError *error)
{
    return ccx_shell_geometry_init_nodal_offset(
        type, coordinates, node_count, thickness, NULL, offset, geometry,
        error);
}

/*
 * 把壳节点整体自由度向量转换为局部自由度向量。
 * geometry：壳几何；global_values：长度 6*node_count 的整体向量；
 * local_values：输出同长度局部向量。
 */
void ccx_shell_global_to_local(const CcxShellGeometry *geometry,
                               const double *global_values, double *local_values)
{
    int node;
    int block;
    int j;
    int k;

    for (node = 0; node < geometry->node_count; ++node) {
        for (block = 0; block < 2; ++block) {
            for (j = 0; j < 3; ++j) {
                double value = 0.0;
                for (k = 0; k < 3; ++k) {
                    value += geometry->axes[j][k] *
                             global_values[node * 6 + block * 3 + k];
                }
                local_values[node * 6 + block * 3 + j] = value;
            }
        }
    }
}

/*
 * 把壳节点局部自由度向量转换为整体自由度向量。
 * geometry：壳几何；local_values：长度 6*node_count 的局部向量；
 * global_values：输出同长度整体向量。
 */
void ccx_shell_local_to_global(const CcxShellGeometry *geometry,
                                      const double *local_values,
                                      double *global_values)
{
    int node;
    int block;
    int j;
    int k;

    for (node = 0; node < geometry->node_count; ++node) {
        for (block = 0; block < 2; ++block) {
            for (j = 0; j < 3; ++j) {
                double value = 0.0;
                for (k = 0; k < 3; ++k) {
                    value += geometry->axes[k][j] *
                             local_values[node * 6 + block * 3 + k];
                }
                global_values[node * 6 + block * 3 + j] = value;
            }
        }
    }
}

/*
 * 形成壳局部坐标下的平面应力 3x3 材料矩阵。
 * geometry：壳几何，含可选的截面材料方向局部基；material：线弹性材料，
 * 允许各向同性及各向异性/正交各向异性/工程常数；point_global：积分点
 * 整体坐标（仅圆柱方向使用，矩形/无方向可为 NULL）；matrix：输出 xx、yy、
 * xy 顺序的 3x3 矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效、温度未解析或缩聚失败返回相应错误码。
 * 各向同性材料保持既有平面应力结果且不受 ORIENTATION 影响；各向异性材料
 * 无材料方向时保持阶段73按材料轴即壳局部轴的平面应力缩聚结果；有方向时
 * 取完整 6x6 材料矩阵，按该积分点材料轴到壳局部轴的旋转 Q（矩形常量或
 * 圆柱逐点径向/环向/轴向）经 ccx_elastic_matrix_rotate 旋转到壳局部坐标，
 * 再按 σzz=0 缩聚得到面内 3x3 矩阵（Voigt 面内索引 xx/yy/xy 为 0/1/3）；
 * 面内剪切-正应力耦合保留。温度相关各向异性材料必须由调用方先按单元平均
 * 温度解析成材料副本，未解析时明确报错。
 */
int shell_plane_stress_matrix(const CcxShellGeometry *geometry,
                              const CcxMaterial *material,
                              const double *point_global,
                              double matrix[3][3], CcxError *error)
{
    static const int in_plane[3] = {0, 1, 3};
    double full[36];
    int i;
    int j;
    int status;

    if (geometry == NULL || material == NULL || matrix == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳平面应力矩阵输入为空");
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material) &&
        material->elastic_temperature_dependent &&
        !material->temperature_resolved) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "温度相关各向异性壳材料需先按单元温度解析：%s",
                      material->name);
        return error->code;
    }
    if (!ccx_material_is_anisotropic_elastic(material) ||
        (!geometry->has_material_axes &&
         !geometry->material_cylindrical_defined)) {
        status = ccx_elastic_solid_matrix(material, 2, 0, full, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                matrix[i][j] = full[in_plane[i] * 6 + in_plane[j]];
            }
        }
        return CCX_OK;
    }
    {
        double rotation[9];
        double rotated[36];
        double reduced[3][3];
        double lower[3][3] = {{0.0, 0.0, 0.0},
                              {0.0, 0.0, 0.0},
                              {0.0, 0.0, 0.0}};
        double d22;
        double scale = 0.0;
        double tolerance;
        double sum;
        int a;
        int b;
        int c;

        memcpy(full, material->elastic_matrix, sizeof(full));
        status = ccx_shell_geometry_material_rotation_at(
            geometry, point_global, rotation, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_elastic_matrix_rotate(full, rotation, rotated, error);
        if (status != CCX_OK) {
            return status;
        }
        d22 = rotated[2 * 6 + 2];
        if (!(d22 > 0.0) || !isfinite(d22)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "壳旋转后平面应力缩聚需要正的有限 D_22 分量");
            return error->code;
        }
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                reduced[a][b] =
                    rotated[in_plane[a] * 6 + in_plane[b]] -
                    rotated[in_plane[a] * 6 + 2] *
                        rotated[2 * 6 + in_plane[b]] / d22;
            }
        }
        for (a = 0; a < 3; ++a) {
            for (b = a + 1; b < 3; ++b) {
                double magnitude =
                    fmax(1.0, fmax(fabs(reduced[a][b]),
                                   fabs(reduced[b][a])));

                if (fabs(reduced[a][b] - reduced[b][a]) >
                    1.0e-12 * magnitude) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "壳旋转后平面应力缩聚矩阵必须对称");
                    return error->code;
                }
            }
        }
        for (a = 0; a < 3; ++a) {
            scale = fmax(scale, fabs(reduced[a][a]));
        }
        if (!(scale > 0.0) || !isfinite(scale)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "壳旋转后平面应力缩聚矩阵对角元必须为正");
            return error->code;
        }
        tolerance = 1.0e-12 * scale;
        for (a = 0; a < 3; ++a) {
            for (b = 0; b <= a; ++b) {
                sum = reduced[a][b];
                for (c = 0; c < b; ++c) {
                    sum -= lower[a][c] * lower[b][c];
                }
                if (a == b) {
                    if (!(sum > tolerance)) {
                        ccx_error_set(
                            error, CCX_ERR_INPUT, 0,
                            "壳旋转后平面应力缩聚矩阵必须正定：第 %d 阶主元非正",
                            a + 1);
                        return error->code;
                    }
                    lower[a][a] = sqrt(sum);
                } else {
                    lower[a][b] = sum / lower[b][b];
                }
            }
        }
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                matrix[a][b] = reduced[a][b];
            }
        }
    }
    return CCX_OK;
}

/*
 * 求壳单元横向剪切与钻转稳定使用的等效剪切模量。
 * geometry：壳几何；material：已按温度解析的线弹性材料；point_global：
 * 积分点整体坐标（仅圆柱方向使用）；shear：输出等效剪切模量；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效、温度未解析或剪切刚度非正/非有限
 * 返回相应错误码。
 * 各向同性材料按 G=E/(2(1+ν)) 计算，与既有壳结果完全一致且不受材料方向
 * 影响；各向异性/正交各向异性/工程常数材料从材料 6x6 刚度矩阵取横向剪切
 * 对角元 D_xz,xz（索引 4*6+4）与 D_yz,yz（索引 5*6+5）的算术平均作为等效
 * 剪切模量；截面有材料方向（矩形常量或圆柱逐点）时先按该积分点同一旋转
 * 矩阵 Q 旋转到壳局部坐标再取对角元，无方向或各向同性极限下退化为阶段73
 * 既有公式。温度相关各向异性材料必须已由调用方解析到单元平均温度。
 */
int shell_shear_modulus(const CcxShellGeometry *geometry,
                        const CcxMaterial *material,
                               const double *point_global, double *shear,
                               CcxError *error)
{
    double value;

    if (geometry == NULL || material == NULL || shear == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳剪切模量输入为空");
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material)) {
        double dxz;
        double dyz;

        if (material->elastic_temperature_dependent &&
            !material->temperature_resolved) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "温度相关各向异性壳材料需先按单元温度解析：%s",
                          material->name);
            return error->code;
        }
        if (geometry->has_material_axes ||
            geometry->material_cylindrical_defined) {
            double rotation[9];
            double rotated[36];
            int status;

            status = ccx_shell_geometry_material_rotation_at(
                geometry, point_global, rotation, error);
            if (status != CCX_OK) {
                return status;
            }
            status = ccx_elastic_matrix_rotate(material->elastic_matrix,
                                               rotation, rotated, error);
            if (status != CCX_OK) {
                return status;
            }
            dxz = rotated[4 * 6 + 4];
            dyz = rotated[5 * 6 + 5];
        } else {
            dxz = material->elastic_matrix[4 * 6 + 4];
            dyz = material->elastic_matrix[5 * 6 + 5];
        }
        if (!(dxz > 0.0) || !(dyz > 0.0) || !isfinite(dxz) ||
            !isfinite(dyz)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "各向异性壳材料需要正的有限横向剪切刚度：%s",
                          material->name);
            return error->code;
        }
        value = 0.5 * (dxz + dyz);
    } else {
        if (!(material->young > 0.0) || !isfinite(material->young) ||
            !(material->poisson > -1.0 && material->poisson < 0.5) ||
            !isfinite(material->poisson)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "壳剪切模量需要有效的弹性模量和泊松比：%s",
                          material->name);
            return error->code;
        }
        value = material->young / (2.0 * (1.0 + material->poisson));
    }
    if (!(value > 0.0) || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "壳等效剪切模量必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    *shear = value;
    return CCX_OK;
}

/*
 * 在给定壳积分点上形成膜、弯曲和横向剪切位移-应变矩阵。
 * geometry：壳几何；r、s：自然坐标；bm：输出 3x(6n) 膜矩阵；
 * bb：输出 3x(6n) 弯曲矩阵；bs：输出 2x(6n) 剪切矩阵；jacobian：输出面内雅可比；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 膜矩阵按积分点插值厚度 t(ξ) 与偏移距离 e(ξ)=offset*t(ξ) 形成：中面
 * 面内位移为 u_m=u+e*θy、v_m=v-e*θx，因此膜应变对 e(ξ) 按乘积法则
 * 求导，包含 de/dx、de/dy 与 θ 的乘积项。弯曲、横向剪切和钻转约定保持
 * 不变；等厚常偏移时可退化为阶段23的常偏移变换，零偏移退化为阶段21。
 */
int shell_strain_matrices(const CcxShellGeometry *geometry,
                                 double r, double s,
                                 double bm[3][CCX_MAX_ELEMENT_DOFS],
                                 double bb[3][CCX_MAX_ELEMENT_DOFS],
                                 double bs[2][CCX_MAX_ELEMENT_DOFS],
                                 double *jacobian, CcxError *error)
{
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double point_thickness;
    double point_offset;
    double offset_gradient[2] = {0.0, 0.0};
    int i;
    int col;
    int status;

    status = shell_point_basis(geometry, r, s, shape, dshape, jacobian, error);
    if (status != CCX_OK) {
        return status;
    }
    point_thickness = shell_shape_thickness(geometry, shape);
    point_offset = geometry->offset * point_thickness;
    if (geometry->variable_thickness && geometry->offset != 0.0) {
        double thickness_x = 0.0;
        double thickness_y = 0.0;

        for (i = 0; i < geometry->node_count; ++i) {
            thickness_x += dshape[i][0] * geometry->node_thickness[i];
            thickness_y += dshape[i][1] * geometry->node_thickness[i];
        }
        offset_gradient[0] = geometry->offset * thickness_x;
        offset_gradient[1] = geometry->offset * thickness_y;
    }
    memset(bm, 0, 3 * CCX_MAX_ELEMENT_DOFS * sizeof(**bm));
    memset(bb, 0, 3 * CCX_MAX_ELEMENT_DOFS * sizeof(**bb));
    memset(bs, 0, 2 * CCX_MAX_ELEMENT_DOFS * sizeof(**bs));
    for (i = 0; i < geometry->node_count; ++i) {
        col = i * 6;
        bm[0][col + 0] = dshape[i][0];
        bm[0][col + 4] = point_offset * dshape[i][0] +
                         offset_gradient[0] * shape[i];
        bm[1][col + 1] = dshape[i][1];
        bm[1][col + 3] = -point_offset * dshape[i][1] -
                         offset_gradient[1] * shape[i];
        bm[2][col + 0] = dshape[i][1];
        bm[2][col + 1] = dshape[i][0];
        bm[2][col + 3] = -point_offset * dshape[i][0] -
                         offset_gradient[0] * shape[i];
        bm[2][col + 4] = point_offset * dshape[i][1] +
                         offset_gradient[1] * shape[i];
        bb[0][col + 4] = dshape[i][0];
        bb[1][col + 3] = -dshape[i][1];
        bb[2][col + 4] = dshape[i][1];
        bb[2][col + 3] = -dshape[i][0];
        bs[0][col + 2] = dshape[i][0];
        bs[0][col + 4] = shape[i];
        bs[1][col + 2] = dshape[i][1];
        bs[1][col + 3] = -shape[i];
    }
    return CCX_OK;
}

/*
 * 计算壳单元整体坐标下的线性静力刚度矩阵。
 * geometry：壳几何；material：线弹性材料；stiffness：输出 6*node_count 阶扁平矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 刚度在积分点按局部厚度 t(ξ)、偏移距离 e(ξ) 及膜/钻转矩阵的 de/dx、de/dy
 * 项直接装配，再变换到整体坐标；零偏移和常偏移分别退化为阶段21/23结果。
 * 材料方向在各积分点按该点整体坐标求取，矩形方向为常量，圆柱方向为逐点
 * 径向/环向/轴向，故膜/弯曲/钻转矩阵与横向剪切模量均逐积分点形成。
 */
int ccx_shell_stiffness(const CcxShellGeometry *geometry,
                        const CcxMaterial *material, double *stiffness,
                        CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    const CcxQuadraturePoint *drill_points = NULL;
    double dm[3][3];
    double db[3][3];
    double ds[3][3];
    double bm[3][CCX_MAX_ELEMENT_DOFS];
    double bb[3][CCX_MAX_ELEMENT_DOFS];
    double bs[2][CCX_MAX_ELEMENT_DOFS];
    double local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double transform[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double middle[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double shear_modulus = 0.0;
    double drill_basis[CCX_MAX_ELEMENT_DOFS];
    double jacobian;
    int dof_count;
    int count = 0;
    int shear_count = 0;
    int drill_count = 0;
    int status;
    int p;
    int i;
    int j;
    int k;
    int l;

    if (geometry == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元刚度输入无效");
        return error->code;
    }
    if (geometry->composite) {
        return shell_composite_stiffness(geometry, stiffness, error);
    }
    if (material == NULL || !material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元刚度输入无效");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            ds[i][j] = 0.0;
        }
    }
    dof_count = geometry->node_count * 6;
    memset(local, 0, sizeof(local));
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        double weight;
        status = shell_strain_matrices(geometry, points[p].natural[0],
                                       points[p].natural[1], bm, bb, bs,
                                       &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        weight = points[p].weight * jacobian;
        {
            double shape[CCX_MAX_ELEMENT_NODES];
            double dshape[CCX_MAX_ELEMENT_NODES][2];
            double jacobian_check = 0.0;
            double point_thickness;
            double point_global[3];
            status = shell_point_basis(geometry, points[p].natural[0],
                                       points[p].natural[1], shape, dshape,
                                       &jacobian_check, error);
            if (status != CCX_OK) {
                return status;
            }
            shell_shape_global_point(geometry, shape, point_global);
            status = shell_plane_stress_matrix(
                geometry, material, point_global, dm, error);
            if (status != CCX_OK) {
                return status;
            }
            point_thickness = shell_shape_thickness(geometry, shape);
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    db[i][j] = dm[i][j] * point_thickness *
                               point_thickness * point_thickness / 12.0;
                }
            }
            for (i = 0; i < dof_count; ++i) {
                for (j = 0; j < dof_count; ++j) {
                    double value = 0.0;
                    for (k = 0; k < 3; ++k) {
                        for (l = 0; l < 3; ++l) {
                            value += bm[k][i] * dm[k][l] * bm[l][j] *
                                     point_thickness;
                            value += bb[k][i] * db[k][l] * bb[l][j];
                        }
                    }
                    local[i * dof_count + j] += value * weight;
                }
            }
        }
    }
    if (!shell_rule(geometry->type, 1, &points, &shear_count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < shear_count; ++p) {
        double weight;
        double shape[CCX_MAX_ELEMENT_NODES];
        double dshape[CCX_MAX_ELEMENT_NODES][2];
        double jacobian_check = 0.0;
        double point_thickness;
        double point_global[3];
        status = shell_strain_matrices(geometry, points[p].natural[0],
                                       points[p].natural[1], bm, bb, bs,
                                       &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian_check, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_shape_global_point(geometry, shape, point_global);
        status = shell_shear_modulus(
            geometry, material, point_global, &shear_modulus, error);
        if (status != CCX_OK) {
            return status;
        }
        point_thickness = shell_shape_thickness(geometry, shape);
        ds[0][0] = (5.0 / 6.0) * shear_modulus * point_thickness;
        ds[1][1] = ds[0][0];
        weight = points[p].weight * jacobian;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = bs[0][i] * ds[0][0] * bs[0][j] +
                               bs[1][i] * ds[1][1] * bs[1][j];
                local[i * dof_count + j] += value * weight;
            }
        }
    }
    if (!shell_drill_rule(geometry->type, &drill_points, &drill_count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < drill_count; ++p) {
        double shape[CCX_MAX_ELEMENT_NODES];
        double dshape[CCX_MAX_ELEMENT_NODES][2];
        double offset_gradient[2] = {0.0, 0.0};
        double point_global[3];
        double point_thickness;
        double point_offset;
        double jacobian_check = 0.0;
        double weight;

        status = shell_point_basis(geometry, drill_points[p].natural[0],
                                   drill_points[p].natural[1], shape, dshape,
                                   &jacobian_check, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_shape_global_point(geometry, shape, point_global);
        status = shell_shear_modulus(
            geometry, material, point_global, &shear_modulus, error);
        if (status != CCX_OK) {
            return status;
        }
        point_thickness = shell_shape_thickness(geometry, shape);
        point_offset = geometry->offset * point_thickness;
        if (geometry->variable_thickness && geometry->offset != 0.0) {
            double thickness_x = 0.0;
            double thickness_y = 0.0;

            for (i = 0; i < geometry->node_count; ++i) {
                thickness_x +=
                    dshape[i][0] * geometry->node_thickness[i];
                thickness_y +=
                    dshape[i][1] * geometry->node_thickness[i];
            }
            offset_gradient[0] = geometry->offset * thickness_x;
            offset_gradient[1] = geometry->offset * thickness_y;
        }
        shell_drill_basis(geometry, shape, dshape, point_offset,
                          offset_gradient, drill_basis);
        weight = drill_points[p].weight * jacobian_check;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = 1.0e-3 * shear_modulus * point_thickness *
                               drill_basis[i] * drill_basis[j];
                local[i * dof_count + j] += value * weight;
            }
        }
    }
    memset(transform, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*transform));
    for (i = 0; i < geometry->node_count; ++i) {
        for (k = 0; k < 3; ++k) {
            for (j = 0; j < 3; ++j) {
                transform[(i * 6 + k) * dof_count + (i * 6 + j)] =
                    geometry->axes[k][j];
                transform[(i * 6 + 3 + k) * dof_count + (i * 6 + 3 + j)] =
                    geometry->axes[k][j];
            }
        }
    }
    memset(middle, 0, sizeof(middle));
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += local[i * dof_count + k] *
                         transform[k * dof_count + j];
            }
            middle[i * dof_count + j] = value;
        }
    }
    memset(stiffness, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*stiffness));
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += transform[k * dof_count + i] *
                         middle[k * dof_count + j];
            }
            stiffness[i * dof_count + j] = value;
        }
    }
    return CCX_OK;
}

/*
 * 把壳单元局部矩阵按局部坐标轴变换到整体坐标。
 * geometry：壳几何；dof_count：局部自由度数；local：局部矩阵；
 * global：输出同阶整体矩阵。
 */
void shell_transform_matrix(const CcxShellGeometry *geometry,
                            int dof_count, const double *local,
                            double *global)
{
    double transform[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double middle[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    int i;
    int j;
    int k;

    memset(transform, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*transform));
    for (i = 0; i < geometry->node_count; ++i) {
        for (k = 0; k < 3; ++k) {
            for (j = 0; j < 3; ++j) {
                transform[(i * 6 + k) * dof_count + (i * 6 + j)] =
                    geometry->axes[k][j];
                transform[(i * 6 + 3 + k) * dof_count + (i * 6 + 3 + j)] =
                    geometry->axes[k][j];
            }
        }
    }
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += local[i * dof_count + k] *
                         transform[k * dof_count + j];
            }
            middle[i * dof_count + j] = value;
        }
    }
    memset(global, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*global));
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += transform[k * dof_count + i] *
                         middle[k * dof_count + j];
            }
            global[i * dof_count + j] = value;
        }
    }
}

/*
 * 计算平壳单元的一致质量矩阵，包括平动质量与转动惯量。
 * geometry：壳几何；material：含密度材料；mass：输出 6*node_count 阶整体矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，输入无效返回相应错误码。
 * 积分点包含局部 t(ξ) 的平动/转动质量、偏移耦合 ρt e 与平行轴项 ρt e²，
 * 随变厚度和偏移直接积分。
 */
int ccx_shell_mass(const CcxShellGeometry *geometry,
                   const CcxMaterial *material, double *mass,
                   CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double jacobian;
        double rho_h;
        double rho_h3;
        double point_offset;
        double weight;
    int count = 0;
    int dof_count;
    int p;
    int i;
    int j;
    int component;
    int status;

    if (geometry == NULL || mass == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳质量矩阵输入为空");
        return error->code;
    }
    if (geometry->composite) {
        return shell_composite_mass(geometry, mass, error);
    }
    if (material == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳质量矩阵输入为空");
        return error->code;
    }
    if (!material->density_defined || !(material->density > 0.0) ||
        !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "质量矩阵需要材料定义正的 *DENSITY：%s",
                      material->name);
        return error->code;
    }
    if (!shell_mass_rule(geometry->type, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    dof_count = geometry->node_count * 6;
    memset(local, 0, (size_t)dof_count * (size_t)dof_count * sizeof(*local));
    for (p = 0; p < count; ++p) {
        double point_thickness;
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        point_thickness = shell_shape_thickness(geometry, shape);
        point_offset = geometry->offset * point_thickness;
        rho_h = material->density * point_thickness;
        rho_h3 = material->density * point_thickness *
                 point_thickness * point_thickness / 12.0;
        weight = points[p].weight * jacobian;
        for (i = 0; i < geometry->node_count; ++i) {
            for (j = 0; j < geometry->node_count; ++j) {
                double product = shape[i] * shape[j] * weight;
                for (component = 0; component < 3; ++component) {
                    local[(i * 6 + component) * dof_count +
                          (j * 6 + component)] += rho_h * product;
                }
                if (point_offset != 0.0) {
                    double coupling = rho_h * point_offset * product;
                    double parallel = coupling * point_offset;

                    local[(i * 6 + 0) * dof_count + (j * 6 + 4)] +=
                        coupling;
                    local[(i * 6 + 4) * dof_count + (j * 6 + 0)] +=
                        coupling;
                    local[(i * 6 + 1) * dof_count + (j * 6 + 3)] -=
                        coupling;
                    local[(i * 6 + 3) * dof_count + (j * 6 + 1)] -=
                        coupling;
                    local[(i * 6 + 3) * dof_count + (j * 6 + 3)] +=
                        parallel;
                    local[(i * 6 + 4) * dof_count + (j * 6 + 4)] +=
                        parallel;
                }
                for (component = 3; component < 6; ++component) {
                    local[(i * 6 + component) * dof_count +
                          (j * 6 + component)] += rho_h3 * product;
                }
            }
        }
    }
    shell_transform_matrix(geometry, dof_count, local, mass);
    return CCX_OK;
}

/*
 * 计算平壳单元由面内预应力产生的几何刚度矩阵。
 * geometry：壳几何；material：材料；point_stresses：按完整面内积分点顺序排列的
 * 六分量整体应力；point_count：应力点数量；stiffness：输出整体几何刚度；
 * error：错误对象。返回值：成功返回 CCX_OK，输入无效返回相应错误码。
 */
int ccx_shell_geometric_stiffness(const CcxShellGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double *point_stresses,
                                  int point_count, double *stiffness,
                                  CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double stress_global[3][3];
    double stress_local[3][3];
    double jacobian;
    double weight;
    int count = 0;
    int dof_count;
    int p;
    int i;
    int j;
    int a;
    int b;
    int status;

    if (geometry == NULL || material == NULL || point_stresses == NULL ||
        stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳几何刚度输入为空");
        return error->code;
    }
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    if (point_count != count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳应力积分点数量与单元不符");
        return error->code;
    }
    dof_count = geometry->node_count * 6;
    memset(local, 0, (size_t)dof_count * (size_t)dof_count * sizeof(*local));
    for (p = 0; p < count; ++p) {
        const double *stress = &point_stresses[(size_t)p * 6];
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        stress_global[0][0] = stress[0];
        stress_global[1][1] = stress[1];
        stress_global[2][2] = stress[2];
        stress_global[0][1] = stress[3];
        stress_global[1][0] = stress[3];
        stress_global[0][2] = stress[4];
        stress_global[2][0] = stress[4];
        stress_global[1][2] = stress[5];
        stress_global[2][1] = stress[5];
        memset(stress_local, 0, sizeof(stress_local));
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                for (i = 0; i < 3; ++i) {
                    for (j = 0; j < 3; ++j) {
                        stress_local[a][b] += geometry->axes[a][i] *
                                              stress_global[i][j] *
                                              geometry->axes[b][j];
                    }
                }
            }
        }
        weight = points[p].weight * jacobian *
                 shell_shape_thickness(geometry, shape);
        for (i = 0; i < geometry->node_count; ++i) {
            for (j = 0; j < geometry->node_count; ++j) {
                double value =
                    dshape[i][0] * (stress_local[0][0] * dshape[j][0] +
                                    stress_local[0][1] * dshape[j][1]) +
                    dshape[i][1] * (stress_local[1][0] * dshape[j][0] +
                                    stress_local[1][1] * dshape[j][1]);
                local[(i * 6 + 2) * dof_count + (j * 6 + 2)] +=
                    value * weight;
            }
        }
    }
    (void)material;
    shell_transform_matrix(geometry, dof_count, local, stiffness);
    return CCX_OK;
}

/*
 * 把局部对称六分量应力/应变转换到整体坐标。
 * axes：局部坐标轴；local：局部六分量；global：输出整体六分量；
 * is_strain：非零表示应变换算，对剪切分量取半张量分量后恢复工程剪应变。
 */
void shell_transform_result(const double axes[3][3],
                            const double local[6], double global[6],
                            int is_strain)
{
    double tensor[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    double result[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    double shear_scale = is_strain ? 0.5 : 1.0;
    int i;
    int j;
    int k;
    int l;

    tensor[0][0] = local[0];
    tensor[1][1] = local[1];
    tensor[2][2] = local[2];
    tensor[0][1] = tensor[1][0] = local[3] * shear_scale;
    tensor[0][2] = tensor[2][0] = local[4] * shear_scale;
    tensor[1][2] = tensor[2][1] = local[5] * shear_scale;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            for (k = 0; k < 3; ++k) {
                for (l = 0; l < 3; ++l) {
                    result[i][j] += axes[k][i] * axes[l][j] *
                                    tensor[k][l];
                }
            }
        }
    }
    global[0] = result[0][0];
    global[1] = result[1][1];
    global[2] = result[2][2];
    global[3] = result[0][1] / shear_scale;
    global[4] = result[0][2] / shear_scale;
    global[5] = result[1][2] / shear_scale;
}

/*
 * 计算壳单元各面内积分点的中面膜应变和膜应力，并转换到整体坐标。
 * geometry：壳几何；material：材料；local_displacement：局部节点位移；
 * points：输出积分点结果数组；point_capacity：数组容量；point_count：输出积分点数；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 膜应变由含偏移和厚度导数项的膜矩阵直接作用于参考面局部节点位移求得，
 * 因此对变厚度偏移壳仍保持中面膜应力/总膜应变定义；材料方向与热应变在
 * 每个积分点按该点整体坐标求取。
 */
int ccx_shell_integration_results(const CcxShellGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double *local_displacement,
                                  const double nodal_temperature_change[],
                                  CcxSolidPointResult *points, int point_capacity,
                                  int *point_count, CcxError *error)
{
    const CcxQuadraturePoint *rule_points = NULL;
    double dm[3][3];
    double bm[3][CCX_MAX_ELEMENT_DOFS];
    double bb[3][CCX_MAX_ELEMENT_DOFS];
    double bs[2][CCX_MAX_ELEMENT_DOFS];
    double local_strain[6];
    double local_stress[6];
    double local_mechanical[6];
    double mechanical_strain[3];
    double thermal_strain[6];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double delta_temperature;
    double jacobian;
    int rule_count = 0;
    int p;
    int i;
    int j;
    int status;

    if (geometry == NULL || local_displacement == NULL || points == NULL ||
        point_count == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳积分点结果输入为空");
        return error->code;
    }
    if (geometry->composite) {
        return shell_composite_integration_results(
            geometry, local_displacement, nodal_temperature_change, points,
            point_capacity, point_count, error);
    }
    if (!shell_rule(geometry->type, 0, &rule_points, &rule_count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    if (point_capacity < rule_count) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "壳积分点结果容量不足");
        return error->code;
    }
    for (p = 0; p < rule_count; ++p) {
        double jacobian_check = 0.0;
        double point_global[3];

        status = shell_strain_matrices(geometry,
                                       rule_points[p].natural[0],
                                       rule_points[p].natural[1],
                                       bm, bb, bs, &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        status = shell_point_basis(geometry, rule_points[p].natural[0],
                                   rule_points[p].natural[1], shape,
                                   dshape, &jacobian_check, error);
        if (status != CCX_OK) {
            return status;
        }
        (void)jacobian_check;
        shell_shape_global_point(geometry, shape, point_global);
        status = shell_plane_stress_matrix(
            geometry, material, point_global, dm, error);
        if (status != CCX_OK) {
            return status;
        }
        memset(local_strain, 0, sizeof(local_strain));
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < geometry->node_count * 6; ++j) {
                local_strain[i] += bm[i][j] * local_displacement[j];
            }
        }
        for (i = 0; i < 3; ++i) {
            mechanical_strain[i] = local_strain[i];
        }
        memset(thermal_strain, 0, sizeof(thermal_strain));
        if (nodal_temperature_change != NULL) {
            delta_temperature = 0.0;
            for (i = 0; i < geometry->node_count; ++i) {
                delta_temperature +=
                    shape[i] * nodal_temperature_change[i];
            }
            if (material->expansion_defined &&
                material->expansion_temperature_dependent &&
                !material->temperature_resolved) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "温度相关热膨胀壳材料需先按单元温度解析：%s",
                              material->name);
                return error->code;
            }
            status = shell_thermal_strain(
                geometry, material, point_global, delta_temperature,
                thermal_strain, error);
            if (status != CCX_OK) {
                return status;
            }
            for (i = 0; i < 2; ++i) {
                mechanical_strain[i] -= thermal_strain[i];
            }
            mechanical_strain[2] -= thermal_strain[3];
        }
        memset(local_stress, 0, sizeof(local_stress));
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                local_stress[i] += dm[i][j] * mechanical_strain[j];
            }
        }
        local_strain[3] = local_strain[2];
        local_strain[2] = 0.0;
        local_stress[3] = local_stress[2];
        local_stress[2] = 0.0;
        local_strain[4] = 0.0;
        local_strain[5] = 0.0;
        local_stress[4] = 0.0;
        local_stress[5] = 0.0;
        memset(local_mechanical, 0, sizeof(local_mechanical));
        local_mechanical[0] = mechanical_strain[0];
        local_mechanical[1] = mechanical_strain[1];
        local_mechanical[3] = mechanical_strain[2];
        local_mechanical[2] = -thermal_strain[2];
        local_mechanical[4] = -thermal_strain[4];
        local_mechanical[5] = -thermal_strain[5];
        memset(&points[p], 0, sizeof(points[p]));
        points[p].natural[0] = rule_points[p].natural[0];
        points[p].natural[1] = rule_points[p].natural[1];
        points[p].weight = rule_points[p].weight * jacobian;
        points[p].layer_index = -1;
        shell_transform_result(geometry->axes, local_strain, points[p].strain, 1);
        shell_transform_result(geometry->axes, local_mechanical,
                               points[p].mechanical_strain, 1);
        shell_transform_result(geometry->axes, local_stress, points[p].stress, 0);
    }
    *point_count = rule_count;
    return CCX_OK;
}
