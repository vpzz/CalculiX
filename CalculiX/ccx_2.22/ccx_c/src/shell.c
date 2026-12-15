#include "shell.h"

#include "material.h"

#include <math.h>
#include <string.h>

#define CCX_SHELL_INV_SQRT3 0.57735026918962576451
#define CCX_SHELL_GAUSS3 0.77459666924148337704
#define CCX_SHELL_W3_OUTER 0.55555555555555555556
#define CCX_SHELL_W3_CENTER 0.88888888888888888889

static const CcxQuadraturePoint shell_tri1_points[] = {
    {{1.0 / 3.0, 1.0 / 3.0, 0.0}, 0.5}
};
static const CcxQuadraturePoint shell_tri3_points[] = {
    {{1.0 / 6.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
    {{2.0 / 3.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
    {{1.0 / 6.0, 2.0 / 3.0, 0.0}, 1.0 / 6.0}
};
static const CcxQuadraturePoint shell_quad2_points[] = {
    {{-CCX_SHELL_INV_SQRT3, -CCX_SHELL_INV_SQRT3, 0.0}, 1.0},
    {{CCX_SHELL_INV_SQRT3, -CCX_SHELL_INV_SQRT3, 0.0}, 1.0},
    {{CCX_SHELL_INV_SQRT3, CCX_SHELL_INV_SQRT3, 0.0}, 1.0},
    {{-CCX_SHELL_INV_SQRT3, CCX_SHELL_INV_SQRT3, 0.0}, 1.0}
};
static const CcxQuadraturePoint shell_quad_center_points[] = {
    {{0.0, 0.0, 0.0}, 4.0}
};
static const CcxQuadraturePoint shell_quad3_points[] = {
    {{-CCX_SHELL_GAUSS3, -CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_OUTER},
    {{0.0, -CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_CENTER * CCX_SHELL_W3_OUTER},
    {{CCX_SHELL_GAUSS3, -CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_OUTER},
    {{-CCX_SHELL_GAUSS3, 0.0, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_CENTER},
    {{0.0, 0.0, 0.0},
     CCX_SHELL_W3_CENTER * CCX_SHELL_W3_CENTER},
    {{CCX_SHELL_GAUSS3, 0.0, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_CENTER},
    {{-CCX_SHELL_GAUSS3, CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_OUTER},
    {{0.0, CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_CENTER * CCX_SHELL_W3_OUTER},
    {{CCX_SHELL_GAUSS3, CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_OUTER}
};

/*
 * 返回壳单元的面内积分规则；shear 为 1 时返回抗剪用的减缩规则。
 * type：壳单元类型；shear：是否选择剪切积分规则；points：输出积分点视图；
 * count：输出积分点数量。返回值：支持的类型返回 1，否则返回 0。
 */
static int shell_rule(CcxElementType type, int shear,
                      const CcxQuadraturePoint **points, int *count)
{
    switch (type) {
    case CCX_ELEMENT_S3:
        *points = shell_tri1_points;
        *count = 1;
        return 1;
    case CCX_ELEMENT_S6:
        if (shear) {
            *points = shell_tri1_points;
            *count = 1;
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
 * 按当前积分点形函数计算有效壳厚度。
 * geometry：壳几何；shape：长度为 node_count 的形状函数数组。
 * 返回值：等厚壳返回统一厚度，变厚度壳返回 Σ N_i t_i。
 */
static double shell_shape_thickness(const CcxShellGeometry *geometry,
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
static int shell_point_basis(const CcxShellGeometry *geometry, double r, double s,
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
 * 初始化平壳单元几何并计算局部坐标轴、节点平面坐标和截面偏移。
 * type：壳单元类型；coordinates：节点整体坐标；node_count：节点数；
 * thickness：截面名义厚度；nodal_thickness：可选的逐节点厚度数组，传 NULL
 * 表示等厚壳；offset：中面相对参考面的有符号偏移比例（厚度分数）；
 * geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 非零偏移要求等厚壳，与逐节点厚度组合按未支持报错。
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
    if (nodal_thickness != NULL && offset != 0.0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "壳截面非零 OFFSET 暂不支持与节点厚度组合");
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
static void ccx_shell_local_to_global(const CcxShellGeometry *geometry,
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
 * 形成平面应力 3x3 材料矩阵。
 * material：线弹性材料；matrix：输出 xx、yy、xy 顺序的 3x3 矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int shell_plane_stress_matrix(const CcxMaterial *material,
                                     double matrix[3][3], CcxError *error)
{
    double full[36];
    int status;

    status = ccx_elastic_solid_matrix(material, 2, 0, full, error);
    if (status != CCX_OK) {
        return status;
    }
    matrix[0][0] = full[0];
    matrix[0][1] = full[1];
    matrix[0][2] = full[2];
    matrix[1][0] = full[6];
    matrix[1][1] = full[7];
    matrix[1][2] = full[8];
    matrix[2][0] = full[18];
    matrix[2][1] = full[19];
    matrix[2][2] = full[21];
    return CCX_OK;
}

/*
 * 在给定壳积分点上形成膜、弯曲和横向剪切位移-应变矩阵。
 * geometry：壳几何；r、s：自然坐标；bm：输出 3x(6n) 膜矩阵；
 * bb：输出 3x(6n) 弯曲矩阵；bs：输出 2x(6n) 剪切矩阵；jacobian：输出面内雅可比；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int shell_strain_matrices(const CcxShellGeometry *geometry,
                                 double r, double s,
                                 double bm[3][CCX_MAX_ELEMENT_DOFS],
                                 double bb[3][CCX_MAX_ELEMENT_DOFS],
                                 double bs[2][CCX_MAX_ELEMENT_DOFS],
                                 double *jacobian, CcxError *error)
{
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    int i;
    int col;
    int status;

    status = shell_point_basis(geometry, r, s, shape, dshape, jacobian, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(bm, 0, 3 * CCX_MAX_ELEMENT_DOFS * sizeof(**bm));
    memset(bb, 0, 3 * CCX_MAX_ELEMENT_DOFS * sizeof(**bb));
    memset(bs, 0, 2 * CCX_MAX_ELEMENT_DOFS * sizeof(**bs));
    for (i = 0; i < geometry->node_count; ++i) {
        col = i * 6;
        bm[0][col + 0] = dshape[i][0];
        bm[1][col + 1] = dshape[i][1];
        bm[2][col + 0] = dshape[i][1];
        bm[2][col + 1] = dshape[i][0];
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
 * 返回壳中面相对参考面的偏移距离。
 * geometry：已初始化的壳几何。
 * 返回值：offset * thickness，正号沿壳局部正法向。
 */
static double shell_mid_offset(const CcxShellGeometry *geometry)
{
    return geometry->offset * geometry->thickness;
}

/*
 * 把局部无偏移矩阵变换为参考面位移自由度下的矩阵。
 * geometry：壳几何；dof_count：自由度数；matrix：输入输出 6*node_count 阶
 * 扁平局部矩阵，函数原位写入 T^T * matrix * T。
 * 每节点映射为 u_m = u + e*thetay、v_m = v - e*thetax，其余自由度不变；
 * 参考面矩阵与中面矩阵由此变换保持等价。
 */
static void shell_apply_offset_matrix(const CcxShellGeometry *geometry,
                                      int dof_count, double *matrix)
{
    double e;
    int node;
    int row;
    int col;
    int base;

    if (geometry->offset == 0.0) {
        return;
    }
    e = shell_mid_offset(geometry);
    for (node = 0; node < geometry->node_count; ++node) {
        base = node * 6;
        for (row = 0; row < dof_count; ++row) {
            double old_x = matrix[row * dof_count + base + 3];
            double old_y = matrix[row * dof_count + base + 4];
            matrix[row * dof_count + base + 3] =
                old_x - e * matrix[row * dof_count + base + 1];
            matrix[row * dof_count + base + 4] =
                old_y + e * matrix[row * dof_count + base + 0];
        }
    }
    for (node = 0; node < geometry->node_count; ++node) {
        base = node * 6;
        for (col = 0; col < dof_count; ++col) {
            double old_rx = matrix[(base + 3) * dof_count + col];
            double old_ry = matrix[(base + 4) * dof_count + col];
            matrix[(base + 3) * dof_count + col] =
                old_rx - e * matrix[(base + 1) * dof_count + col];
            matrix[(base + 4) * dof_count + col] =
                old_ry + e * matrix[(base + 0) * dof_count + col];
        }
    }
}

/*
 * 把中面局部载荷向量变换为参考面自由度下的广义载荷。
 * geometry：壳几何；dof_count：自由度数；load：输入输出局部载荷向量，
 * 函数原位写入 T^T * load。
 * 平移载荷保持不变，转角广义力叠加偏移偏心产生的力矩。
 */
static void shell_apply_offset_load(const CcxShellGeometry *geometry,
                                    int dof_count, double *load)
{
    double e;
    int node;
    int base;

    (void)dof_count;
    if (geometry->offset == 0.0) {
        return;
    }
    e = shell_mid_offset(geometry);
    for (node = 0; node < geometry->node_count; ++node) {
        base = node * 6;
        load[base + 3] -= e * load[base + 1];
        load[base + 4] += e * load[base + 0];
    }
}

/*
 * 把局部中面广义位移由参考面自由度线性映射得到。
 * geometry：壳几何；reference：参考面局部位移；middle：输出中面局部位移。
 * 映射为 u_m = u + e*thetay、v_m = v - e*thetax，其余分量不变。
 */
static void shell_mid_displacement(const CcxShellGeometry *geometry,
                                   const double *reference, double *middle)
{
    double e;
    int node;
    int base;
    int component;

    e = shell_mid_offset(geometry);
    for (node = 0; node < geometry->node_count; ++node) {
        base = node * 6;
        for (component = 0; component < 6; ++component) {
            middle[base + component] = reference[base + component];
        }
        middle[base + 0] += e * reference[base + 4];
        middle[base + 1] -= e * reference[base + 3];
    }
}

/*
 * 计算壳单元整体坐标下的线性静力刚度矩阵。
 * geometry：壳几何；material：线弹性材料；stiffness：输出 6*node_count 阶扁平矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_shell_stiffness(const CcxShellGeometry *geometry,
                        const CcxMaterial *material, double *stiffness,
                        CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double dm[3][3];
    double db[3][3];
    double ds[3][3];
    double bm[3][CCX_MAX_ELEMENT_DOFS];
    double bb[3][CCX_MAX_ELEMENT_DOFS];
    double bs[2][CCX_MAX_ELEMENT_DOFS];
    double local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double transform[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double middle[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double shear_modulus;
    double drill_basis[CCX_MAX_ELEMENT_DOFS];
    double jacobian;
    int dof_count;
    int count = 0;
    int shear_count = 0;
    int status;
    int p;
    int i;
    int j;
    int k;
    int l;

    if (geometry == NULL || material == NULL || stiffness == NULL ||
        !material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元刚度输入无效");
        return error->code;
    }
    status = shell_plane_stress_matrix(material, dm, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            ds[i][j] = 0.0;
        }
    }
    shear_modulus = material->young / (2.0 * (1.0 + material->poisson));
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
            status = shell_point_basis(geometry, points[p].natural[0],
                                       points[p].natural[1], shape, dshape,
                                       &jacobian_check, error);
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
            memset(drill_basis, 0, sizeof(drill_basis));
            for (i = 0; i < geometry->node_count; ++i) {
                drill_basis[i * 6 + 0] = 0.5 * dshape[i][1];
                drill_basis[i * 6 + 1] = -0.5 * dshape[i][0];
                drill_basis[i * 6 + 5] = shape[i];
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
                    value += 1.0e-3 * shear_modulus * point_thickness *
                             drill_basis[i] * drill_basis[j];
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
    shell_apply_offset_matrix(geometry, dof_count, local);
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
static void shell_transform_matrix(const CcxShellGeometry *geometry,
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
    double weight;
    int count = 0;
    int dof_count;
    int p;
    int i;
    int j;
    int component;
    int status;

    if (geometry == NULL || material == NULL || mass == NULL) {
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
    if (!shell_rule(geometry->type, 0, &points, &count)) {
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
                for (component = 3; component < 6; ++component) {
                    local[(i * 6 + component) * dof_count +
                          (j * 6 + component)] += rho_h3 * product;
                }
            }
        }
    }
    shell_apply_offset_matrix(geometry, dof_count, local);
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
    shell_apply_offset_matrix(geometry, dof_count, local);
    shell_transform_matrix(geometry, dof_count, local, stiffness);
    return CCX_OK;
}

/*
 * 计算壳单元法向均布压力的等效节点力。
 * geometry：壳几何；pressure：压力，正号沿壳法向反方向；load：输出整体节点载荷；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_shell_pressure_load(const CcxShellGeometry *geometry, double pressure,
                            double *load, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double local[CCX_MAX_ELEMENT_DOFS];
    double global[CCX_MAX_ELEMENT_DOFS];
    double jacobian;
    int count = 0;
    int p;
    int i;
    int status;

    if (!isfinite(pressure)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳压力必须为有限数");
        return error->code;
    }
    memset(local, 0, sizeof(local));
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < geometry->node_count; ++i) {
            local[i * 6 + 2] += -pressure * shape[i] *
                                points[p].weight * jacobian;
        }
    }
    shell_apply_offset_load(geometry, geometry->node_count * 6, local);
    ccx_shell_local_to_global(geometry, local, global);
    for (i = 0; i < geometry->node_count * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算壳单元重力等效节点力。
 * geometry：壳几何；density：材料密度；acceleration：整体加速度向量（含幅值）；
 * load：输出整体节点载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_shell_gravity_load(const CcxShellGeometry *geometry, double density,
                           const double acceleration[3], double *load,
                           CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double local_acceleration[3] = {0.0, 0.0, 0.0};
    double local[CCX_MAX_ELEMENT_DOFS];
    double global[CCX_MAX_ELEMENT_DOFS];
    double jacobian;
    int count = 0;
    int p;
    int i;
    int k;
    int status;

    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳重力需要正的有限密度");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        local_acceleration[k] =
            geometry->axes[k][0] * acceleration[0] +
            geometry->axes[k][1] * acceleration[1] +
            geometry->axes[k][2] * acceleration[2];
    }
    memset(local, 0, sizeof(local));
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        double point_thickness;
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        point_thickness = shell_shape_thickness(geometry, shape);
        for (i = 0; i < geometry->node_count; ++i) {
            for (k = 0; k < 3; ++k) {
                local[i * 6 + k] += density * point_thickness *
                                    local_acceleration[k] * shape[i] *
                                    points[p].weight * jacobian;
            }
        }
    }
    shell_apply_offset_load(geometry, geometry->node_count * 6, local);
    ccx_shell_local_to_global(geometry, local, global);
    for (i = 0; i < geometry->node_count * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算壳单元离心体力对应的整体一致等效节点力。
 * geometry：平壳几何（含中面局部原点、局部轴和节点面内坐标）；
 * density：材料密度；omega_squared：角速度平方 ω²；center：旋转轴上参考点；
 * axis：旋转轴方向向量，函数内部归一化；load：输出整体节点载荷（累加）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，几何、密度、ω² 或轴向无效返回相应错误码。
 * 在中面上按既有重力载荷的积分点规则计算 ∫ N_i ρ h ω² r_perp dA，并把体力
 * 投影到壳局部平移自由度后变换到整体坐标；不产生转角自由度载荷。
 */
int ccx_shell_centrifugal_load(const CcxShellGeometry *geometry,
                               double density, double omega_squared,
                               const double center[3], const double axis[3],
                               double *load, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double normalized[3];
    double local[CCX_MAX_ELEMENT_DOFS];
    double global[CCX_MAX_ELEMENT_DOFS];
    double point[3];
    double relative[3];
    double projection;
    double body_force[3];
    double local_force[3];
    double norm;
    double jacobian;
    double weight;
    double local_x;
    double local_y;
    double mid_offset;
    int count = 0;
    int p;
    int i;
    int k;
    int status;

    if (geometry == NULL || center == NULL || axis == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳离心载荷输入为空");
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "壳离心载荷需要正的有限密度");
        return error->code;
    }
    if (!isfinite(omega_squared) || !(omega_squared > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "壳离心载荷的 ω² 必须为正的有限数");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        if (!isfinite(center[k]) || !isfinite(axis[k])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "壳离心载荷的轴上点和轴向分量必须为有限数");
            return error->code;
        }
    }
    norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    if (!isfinite(norm) || !(norm > CCX_CENTRIF_AXIS_NORM_TOL)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "壳离心载荷的旋转轴向量长度必须大于 1e-14");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        normalized[k] = axis[k] / norm;
    }
    memset(local, 0, sizeof(local));
    mid_offset = shell_mid_offset(geometry);
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        double point_thickness;
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        point_thickness = shell_shape_thickness(geometry, shape);
        local_x = 0.0;
        local_y = 0.0;
        for (i = 0; i < geometry->node_count; ++i) {
            local_x += shape[i] * geometry->node_xy[i][0];
            local_y += shape[i] * geometry->node_xy[i][1];
        }
        for (k = 0; k < 3; ++k) {
            point[k] = geometry->origin[k] +
                       local_x * geometry->axes[0][k] +
                       local_y * geometry->axes[1][k] +
                       mid_offset * geometry->axes[2][k];
        }
        projection = 0.0;
        for (k = 0; k < 3; ++k) {
            relative[k] = point[k] - center[k];
            projection += relative[k] * normalized[k];
        }
        for (k = 0; k < 3; ++k) {
            body_force[k] = density * point_thickness * omega_squared *
                            (relative[k] - projection * normalized[k]);
        }
        for (k = 0; k < 3; ++k) {
            local_force[k] = geometry->axes[k][0] * body_force[0] +
                             geometry->axes[k][1] * body_force[1] +
                             geometry->axes[k][2] * body_force[2];
        }
        weight = points[p].weight * jacobian;
        for (i = 0; i < geometry->node_count; ++i) {
            for (k = 0; k < 3; ++k) {
                local[i * 6 + k] += shape[i] * local_force[k] * weight;
            }
        }
    }
    shell_apply_offset_load(geometry, geometry->node_count * 6, local);
    ccx_shell_local_to_global(geometry, local, global);
    for (i = 0; i < geometry->node_count * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算壳单元由节点温度变化产生的等效膜热载荷。
 * geometry：壳几何；material：含热膨胀系数的材料；
 * nodal_temperature_change：各节点温差；load：输出整体节点载荷；
 * error：错误对象。返回值：成功返回 CCX_OK，输入或材料无效返回错误码。
 * 热应变只作用于膜分量，等效载荷为积分点膜矩阵转置乘热应力再乘厚度。
 */
int ccx_shell_thermal_load(const CcxShellGeometry *geometry,
                           const CcxMaterial *material,
                           const double nodal_temperature_change[],
                           double *load, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double dm[3][3];
    double bm[3][CCX_MAX_ELEMENT_DOFS];
    double bb[3][CCX_MAX_ELEMENT_DOFS];
    double bs[2][CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double thermal_strain[6];
    double thermal_membrane[3];
    double thermal_stress[3] = {0.0, 0.0, 0.0};
    double local[CCX_MAX_ELEMENT_DOFS];
    double global[CCX_MAX_ELEMENT_DOFS];
    double delta_temperature;
    double jacobian;
    int dof_count;
    int count = 0;
    int p;
    int i;
    int j;
    int status;

    if (geometry == NULL || material == NULL ||
        nodal_temperature_change == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳温度载荷输入为空");
        return error->code;
    }
    status = shell_plane_stress_matrix(material, dm, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    dof_count = geometry->node_count * 6;
    memset(local, 0, (size_t)dof_count * sizeof(*local));
    for (p = 0; p < count; ++p) {
        double weight;
        double jacobian_check = 0.0;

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
        (void)jacobian_check;
        delta_temperature = 0.0;
        for (i = 0; i < geometry->node_count; ++i) {
            delta_temperature += shape[i] * nodal_temperature_change[i];
        }
        status = ccx_elastic_thermal_strain(material, delta_temperature,
                                            thermal_strain, error);
        if (status != CCX_OK) {
            return status;
        }
        thermal_membrane[0] = thermal_strain[0];
        thermal_membrane[1] = thermal_strain[1];
        thermal_membrane[2] = 0.0;
        thermal_stress[0] = 0.0;
        thermal_stress[1] = 0.0;
        thermal_stress[2] = 0.0;
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                thermal_stress[i] += dm[i][j] * thermal_membrane[j];
            }
        }
        weight = points[p].weight * jacobian *
                 shell_shape_thickness(geometry, shape);
        for (j = 0; j < dof_count; ++j) {
            for (i = 0; i < 3; ++i) {
                local[j] += bm[i][j] * thermal_stress[i] * weight;
            }
        }
    }
    shell_apply_offset_load(geometry, dof_count, local);
    ccx_shell_local_to_global(geometry, local, global);
    for (i = 0; i < dof_count; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 把局部对称六分量应力/应变转换到整体坐标。
 * axes：局部坐标轴；local：局部六分量；global：输出整体六分量；
 * is_strain：非零表示应变换算，对剪切分量取半张量分量后恢复工程剪应变。
 */
static void shell_transform_result(const double axes[3][3],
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
    double mechanical_strain[3];
    double thermal_strain[6];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double delta_temperature;
    double jacobian;
    double middle_displacement[CCX_MAX_ELEMENT_DOFS];
    int rule_count = 0;
    int p;
    int i;
    int j;
    int status;

    if (!shell_rule(geometry->type, 0, &rule_points, &rule_count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    if (point_capacity < rule_count) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "壳积分点结果容量不足");
        return error->code;
    }
    shell_mid_displacement(geometry, local_displacement, middle_displacement);
    status = shell_plane_stress_matrix(material, dm, error);
    if (status != CCX_OK) {
        return status;
    }
    for (p = 0; p < rule_count; ++p) {
        status = shell_strain_matrices(geometry,
                                       rule_points[p].natural[0],
                                       rule_points[p].natural[1],
                                       bm, bb, bs, &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        memset(local_strain, 0, sizeof(local_strain));
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < geometry->node_count * 6; ++j) {
                local_strain[i] += bm[i][j] * middle_displacement[j];
            }
        }
        for (i = 0; i < 3; ++i) {
            mechanical_strain[i] = local_strain[i];
            thermal_strain[i] = 0.0;
        }
        if (nodal_temperature_change != NULL) {
            double jacobian_check = 0.0;
            status = shell_point_basis(geometry,
                                       rule_points[p].natural[0],
                                       rule_points[p].natural[1], shape,
                                       dshape, &jacobian_check, error);
            if (status != CCX_OK) {
                return status;
            }
            (void)jacobian_check;
            delta_temperature = 0.0;
            for (i = 0; i < geometry->node_count; ++i) {
                delta_temperature +=
                    shape[i] * nodal_temperature_change[i];
            }
            status = ccx_elastic_thermal_strain(material, delta_temperature,
                                                thermal_strain, error);
            if (status != CCX_OK) {
                return status;
            }
            for (i = 0; i < 2; ++i) {
                mechanical_strain[i] -= thermal_strain[i];
            }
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
        memset(&points[p], 0, sizeof(points[p]));
        points[p].natural[0] = rule_points[p].natural[0];
        points[p].natural[1] = rule_points[p].natural[1];
        points[p].weight = rule_points[p].weight * jacobian;
        shell_transform_result(geometry->axes, local_strain, points[p].strain, 1);
        shell_transform_result(geometry->axes, local_stress, points[p].stress, 0);
    }
    *point_count = rule_count;
    return CCX_OK;
}
