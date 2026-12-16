/*
 * 薄膜单元：membrane 源文件。
 * 实现三维空间中平面薄膜单元 M3D3、M3D4 和 M3D8 的几何、平面应力
 * 线弹性刚度、一致质量、重力/离心/热载荷以及线性积分点结果。
 */

#include "membrane.h"
#include "material.h"
#include <math.h>
#include <string.h>

/* 三节点三角形一点积分规则，自然坐标 (1/3,1/3)，参考面积权重 0.5。 */
static const CcxQuadraturePoint membrane_tri1_points[] = {
    {{1.0 / 3.0, 1.0 / 3.0, 0.0}, 0.5}
};

/* 四节点/八节点四边形 2x2 积分规则，权重为 1。 */
static const CcxQuadraturePoint membrane_quad2_points[] = {
    {{-0.57735026918962576451, -0.57735026918962576451, 0.0}, 1.0},
    {{0.57735026918962576451, -0.57735026918962576451, 0.0}, 1.0},
    {{0.57735026918962576451, 0.57735026918962576451, 0.0}, 1.0},
    {{-0.57735026918962576451, 0.57735026918962576451, 0.0}, 1.0}
};

/* 八节点四边形 3x3 完全积分规则，节点自然坐标与权重按张量积排列。 */
static const CcxQuadraturePoint membrane_quad3_points[] = {
    {{-0.77459666924148337704, -0.77459666924148337704, 0.0},
     0.30864197530864197531},
    {{0.0, -0.77459666924148337704, 0.0}, 0.49382716049382716049},
    {{0.77459666924148337704, -0.77459666924148337704, 0.0},
     0.30864197530864197531},
    {{-0.77459666924148337704, 0.0, 0.0}, 0.49382716049382716049},
    {{0.0, 0.0, 0.0}, 0.79012345679012345679},
    {{0.77459666924148337704, 0.0, 0.0}, 0.49382716049382716049},
    {{-0.77459666924148337704, 0.77459666924148337704, 0.0},
     0.30864197530864197531},
    {{0.0, 0.77459666924148337704, 0.0}, 0.49382716049382716049},
    {{0.77459666924148337704, 0.77459666924148337704, 0.0},
     0.30864197530864197531}
};

/*
 * 查询薄膜单元类型的积分规则。
 * type：单元类型；points：输出积分点数组指针；count：输出积分点数量。
 * 返回值：M3D3 返回 1 点、M3D4 返回 2x2、M3D8 返回 3x3；其他类型返回 0。
 */
int ccx_membrane_quadrature(CcxElementType type,
                            const CcxQuadraturePoint **points, int *count)
{
    if (points == NULL || count == NULL) {
        return 0;
    }
    switch (type) {
    case CCX_ELEMENT_M3D3:
        *points = membrane_tri1_points;
        *count = 1;
        return 1;
    case CCX_ELEMENT_M3D4:
        *points = membrane_quad2_points;
        *count = 4;
        return 1;
    case CCX_ELEMENT_M3D8:
        *points = membrane_quad3_points;
        *count = 9;
        return 1;
    default:
        return 0;
    }
}

/*
 * 计算二维薄膜形状函数及其对自然坐标的导数。
 * family：形状函数族 TRI3、QUAD4 或 QUAD8；r、s：自然坐标；
 * shape：输出长度 CCX_MAX_ELEMENT_NODES 的形状函数；dshape：输出自然坐标导数。
 */
static void membrane_shape_values(CcxShapeFamily family, double r, double s,
                                  double *shape, double dshape[][2])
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
        dshape[0][0] = -1.0;
        dshape[0][1] = -1.0;
        dshape[1][0] = 1.0;
        dshape[2][1] = 1.0;
    } else if (family == CCX_SHAPE_QUAD4) {
        for (i = 0; i < 4; ++i) {
            shape[i] = 0.25 * (1.0 + r * corner_r[i]) *
                       (1.0 + s * corner_s[i]);
            dshape[i][0] = 0.25 * corner_r[i] * (1.0 + s * corner_s[i]);
            dshape[i][1] = 0.25 * corner_s[i] * (1.0 + r * corner_r[i]);
        }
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
    (void)l1;
    (void)l2;
    (void)l3;
}

/*
 * 初始化平面薄膜单元几何，计算局部正交基、局部平面坐标并校验平面性。
 * type：薄膜单元类型；coordinates：节点整体坐标；node_count：节点数；
 * thickness：厚度，必须为正有限数；geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK；类型、节点数、厚度、面积或平面性不合法返回错误码。
 */
int ccx_membrane_geometry_init(CcxElementType type,
                               const double coordinates[][3], int node_count,
                               double thickness, CcxMembraneGeometry *geometry,
                               CcxError *error)
{
    const CcxElementTypeInfo *info;
    double a[3];
    double b[3];
    double e1[3];
    double e2[3];
    double e3[3];
    double norm;
    double max_edge = 0.0;
    double max_offset = 0.0;
    int corner_second;
    int corner_third;
    int i;
    int j;

    info = ccx_element_type_info(type);
    if (info == NULL || info->category != CCX_CATEGORY_MEMBRANE) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是支持的薄膜单元类型");
        return error->code;
    }
    if (geometry == NULL || coordinates == NULL ||
        node_count != info->node_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜单元节点数量与类型不符");
        return error->code;
    }
    if (!(thickness > 0.0) || !isfinite(thickness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜厚度必须为正的有限数");
        return error->code;
    }
    memset(geometry, 0, sizeof(*geometry));
    geometry->type = type;
    geometry->info = info;
    geometry->node_count = node_count;
    geometry->thickness = thickness;
    for (i = 0; i < 3; ++i) {
        geometry->origin[i] = coordinates[0][i];
    }
    if (info->family == CCX_SHAPE_TRI3) {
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
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜单元节点共线或面积为零");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        e3[i] /= norm;
    }
    norm = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (!(norm > 1.0e-14)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜单元第一条边长度为零");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        e1[i] = a[i] / norm;
    }
    e2[0] = e3[1] * e1[2] - e3[2] * e1[1];
    e2[1] = e3[2] * e1[0] - e3[0] * e1[2];
    e2[2] = e3[0] * e1[1] - e3[1] * e1[0];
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
        geometry->node_xy[i][0] =
            dx[0] * e1[0] + dx[1] * e1[1] + dx[2] * e1[2];
        geometry->node_xy[i][1] =
            dx[0] * e2[0] + dx[1] * e2[1] + dx[2] * e2[2];
        max_offset = fmax(max_offset, fabs(local_z));
    }
    if (max_offset > 1.0e-4 * fmax(max_edge, 1.0e-30)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "薄膜单元只支持初始平面单元");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算薄膜单元自然坐标处的形状函数、对参考平面局部坐标的导数与面积雅可比。
 * geometry：薄膜几何；r、s：自然坐标；shape：输出形状函数；dshape：输出
 * 对局部参考坐标 x、y 的导数；jacobian：输出参考面积雅可比行列式；
 * error：错误对象。返回值：成功返回 CCX_OK，雅可比非正返回错误码。
 */
int ccx_membrane_point_basis(const CcxMembraneGeometry *geometry,
                             double r, double s, double *shape,
                             double dshape[][2], double *jacobian,
                             CcxError *error)
{
    double dnatural[CCX_MAX_ELEMENT_NODES][2];
    double j11 = 0.0;
    double j12 = 0.0;
    double j21 = 0.0;
    double j22 = 0.0;
    double det;
    int i;

    if (geometry == NULL || shape == NULL || dshape == NULL ||
        jacobian == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜形函数求值输入为空");
        return error->code;
    }
    membrane_shape_values(geometry->info->family, r, s, shape, dnatural);
    for (i = 0; i < geometry->node_count; ++i) {
        j11 += dnatural[i][0] * geometry->node_xy[i][0];
        j12 += dnatural[i][0] * geometry->node_xy[i][1];
        j21 += dnatural[i][1] * geometry->node_xy[i][0];
        j22 += dnatural[i][1] * geometry->node_xy[i][1];
    }
    det = j11 * j22 - j12 * j21;
    if (!(det > 1.0e-13)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜单元参考面积雅可比非正");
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
 * 把薄膜节点整体平移向量转换为局部坐标向量。
 * geometry：薄膜几何；global_values、local_values：长度 3*node_count 的向量。
 */
void ccx_membrane_global_to_local(const CcxMembraneGeometry *geometry,
                                  const double *global_values,
                                  double *local_values)
{
    int node;
    int a;
    int j;

    for (node = 0; node < geometry->node_count; ++node) {
        for (a = 0; a < 3; ++a) {
            double value = 0.0;
            for (j = 0; j < 3; ++j) {
                value += geometry->axes[a][j] *
                         global_values[node * 3 + j];
            }
            local_values[node * 3 + a] = value;
        }
    }
}

/*
 * 把薄膜节点局部位移向量转换为整体坐标向量。
 * geometry：薄膜几何；local_values、global_values：长度 3*node_count 的向量。
 */
void ccx_membrane_local_to_global(const CcxMembraneGeometry *geometry,
                                  const double *local_values,
                                  double *global_values)
{
    int node;
    int a;
    int j;

    for (node = 0; node < geometry->node_count; ++node) {
        for (a = 0; a < 3; ++a) {
            double value = 0.0;
            for (j = 0; j < 3; ++j) {
                value += geometry->axes[j][a] *
                         local_values[node * 3 + j];
            }
            global_values[node * 3 + a] = value;
        }
    }
}

/*
 * 形成薄膜局部参考平面内的各向同性平面应力 3x3 材料矩阵。
 * material：线弹性各向同性材料，温度相关弹性需先解析到材料副本；
 * dmatrix：输出 [xx,yy,xy] 顺序的 3x3 矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料不符合薄膜要求返回错误码。
 */
int ccx_membrane_plane_stress_matrix(const CcxMaterial *material,
                                     double dmatrix[3][3], CcxError *error)
{
    double e;
    double nu;
    double factor;

    if (material == NULL || dmatrix == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜材料矩阵输入为空");
        return error->code;
    }
    if (!material->elastic_defined ||
        material->elastic_type != CCX_ELASTIC_ISOTROPIC) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "薄膜单元只支持各向同性线弹性材料：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined || material->creep_defined ||
        material->hyperelastic_defined || material->hyperfoam_defined ||
        material->johnson_cook_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "薄膜单元不支持非线性材料：%s", material->name);
        return error->code;
    }
    if (material->elastic_temperature_dependent &&
        !material->temperature_resolved) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "温度相关弹性薄膜材料需先按单元温度解析：%s",
                      material->name);
        return error->code;
    }
    e = material->young;
    nu = material->poisson;
    if (!(e > 0.0) || !isfinite(e) || !isfinite(nu) ||
        fabs(nu) >= 1.0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜材料弹性常数无效");
        return error->code;
    }
    factor = e / (1.0 - nu * nu);
    memset(dmatrix, 0, 9 * sizeof(**dmatrix));
    dmatrix[0][0] = factor;
    dmatrix[0][1] = factor * nu;
    dmatrix[1][0] = factor * nu;
    dmatrix[1][1] = factor;
    dmatrix[2][2] = 0.5 * e / (1.0 + nu);
    return CCX_OK;
}

/*
 * 把薄膜局部 3*node_count 阶矩阵变换到整体坐标。
 * geometry：薄膜几何；dof_count：局部自由度数（3*node_count）；local：局部矩阵；
 * global：输出整体矩阵。逐节点按三行局部轴方向余弦实施 T^T local T。
 */
static void membrane_transform_matrix(const CcxMembraneGeometry *geometry,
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
                transform[(size_t)(i * 3 + k) * (size_t)dof_count +
                          (size_t)(i * 3 + j)] = geometry->axes[k][j];
            }
        }
    }
    memset(middle, 0, sizeof(middle));
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += local[(size_t)i * (size_t)dof_count + (size_t)k] *
                         transform[(size_t)k * (size_t)dof_count + (size_t)j];
            }
            middle[(size_t)i * (size_t)dof_count + (size_t)j] = value;
        }
    }
    memset(global, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*global));
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += transform[(size_t)k * (size_t)dof_count + (size_t)i] *
                         middle[(size_t)k * (size_t)dof_count + (size_t)j];
            }
            global[(size_t)i * (size_t)dof_count + (size_t)j] = value;
        }
    }
}

/*
 * 把薄膜局部六分量应力或应变结果旋转到整体坐标。
 * axes：局部轴在整体坐标中的方向余弦；local：局部六分量；global：输出整体
 * 六分量；is_strain 非零表示应变（剪应变先折半为张量分量再乘回）。
 */
void ccx_membrane_transform_result(const double axes[3][3],
                                   const double local[6],
                                   double global[6], int is_strain)
{
    double tensor[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0},
                           {0.0, 0.0, 0.0}};
    double result[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0},
                           {0.0, 0.0, 0.0}};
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
 * 计算薄膜单元面内应变矩阵 B（3 行 × 3*node_count 列，局部自由度顺序）。
 * geometry：薄膜几何；shape、dshape：自然坐标处的形函数与参考平面导数；
 * bmatrix：输出 B 矩阵；error：错误对象。返回值：成功返回 CCX_OK。
 */
static int membrane_strain_matrix(const CcxMembraneGeometry *geometry,
                                  const double *shape, double dshape[][2],
                                  double bmatrix[3][CCX_MAX_ELEMENT_DOFS],
                                  CcxError *error)
{
    int i;

    memset(bmatrix, 0, 3 * (size_t)CCX_MAX_ELEMENT_DOFS * sizeof(**bmatrix));
    for (i = 0; i < geometry->node_count; ++i) {
        bmatrix[0][i * 3 + 0] = dshape[i][0];
        bmatrix[1][i * 3 + 1] = dshape[i][1];
        bmatrix[2][i * 3 + 0] = dshape[i][1];
        bmatrix[2][i * 3 + 1] = dshape[i][0];
    }
    (void)shape;
    (void)error;
    return CCX_OK;
}

/*
 * 形成薄膜单元面内线弹性刚度矩阵（整体坐标，3*node_count 阶）。
 * geometry：薄膜几何；material：各向同性线弹性材料；stiffness：输出刚度矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，材料或积分规则无效返回错误码。
 * 局部面外平移位移在纯小应变线性薄膜中没有刚度。
 */
int ccx_membrane_stiffness(const CcxMembraneGeometry *geometry,
                           const CcxMaterial *material, double *stiffness,
                           CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double dmatrix[3][3];
    double bmatrix[3][CCX_MAX_ELEMENT_DOFS];
    double local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double jacobian;
    double weight;
    int count = 0;
    int dof_count;
    int p;
    int i;
    int j;
    int k;
    int l;
    int status;

    if (geometry == NULL || material == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜刚度输入为空");
        return error->code;
    }
    if (!ccx_membrane_quadrature(geometry->type, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "薄膜单元类型不支持");
        return error->code;
    }
    status = ccx_membrane_plane_stress_matrix(material, dmatrix, error);
    if (status != CCX_OK) {
        return status;
    }
    dof_count = geometry->node_count * 3;
    memset(local, 0, (size_t)dof_count * (size_t)dof_count * sizeof(*local));
    for (p = 0; p < count; ++p) {
        status = ccx_membrane_point_basis(
            geometry, points[p].natural[0], points[p].natural[1],
            shape, dshape, &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        status = membrane_strain_matrix(geometry, shape, dshape, bmatrix,
                                        error);
        if (status != CCX_OK) {
            return status;
        }
        weight = points[p].weight * jacobian * geometry->thickness;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = 0.0;
                for (k = 0; k < 3; ++k) {
                    for (l = 0; l < 3; ++l) {
                        value += bmatrix[k][i] * dmatrix[k][l] *
                                 bmatrix[l][j];
                    }
                }
                local[(size_t)i * (size_t)dof_count + (size_t)j] +=
                    value * weight;
            }
        }
    }
    membrane_transform_matrix(geometry, dof_count, local, stiffness);
    return CCX_OK;
}

/*
 * 形成薄膜单元一致质量矩阵（整体坐标，3*node_count 阶）。
 * geometry：薄膜几何；material：含正密度材料；mass：输出质量矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，密度无效返回错误码。
 * 每个节点平移分量共享同一标量质量块 ∫ρt N_i N_j dA0。
 */
int ccx_membrane_mass(const CcxMembraneGeometry *geometry,
                      const CcxMaterial *material, double *mass,
                      CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double jacobian;
    double weight;
    int count = 0;
    int dof_count;
    int p;
    int i;
    int j;
    int a;
    int status;

    if (geometry == NULL || material == NULL || mass == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜质量输入为空");
        return error->code;
    }
    if (!(material->density > 0.0) || !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜质量需要正的有限密度");
        return error->code;
    }
    if (!ccx_membrane_quadrature(geometry->type, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "薄膜单元类型不支持");
        return error->code;
    }
    dof_count = geometry->node_count * 3;
    memset(mass, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*mass));
    for (p = 0; p < count; ++p) {
        status = ccx_membrane_point_basis(
            geometry, points[p].natural[0], points[p].natural[1],
            shape, dshape, &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        weight = points[p].weight * jacobian * geometry->thickness *
                 material->density;
        for (i = 0; i < geometry->node_count; ++i) {
            for (j = 0; j < geometry->node_count; ++j) {
                double value = shape[i] * shape[j] * weight;
                for (a = 0; a < 3; ++a) {
                    mass[(size_t)(i * 3 + a) * (size_t)dof_count +
                         (size_t)(j * 3 + a)] += value;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算薄膜单元重力等效节点力（累加到 load）。
 * geometry：薄膜几何；density：正密度；acceleration：整体加速度向量；
 * load：输出长度 3*node_count 的整体节点载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效返回错误码。
 */
int ccx_membrane_gravity_load(const CcxMembraneGeometry *geometry,
                              double density, const double acceleration[3],
                              double *load, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double jacobian;
    double weight;
    int count = 0;
    int p;
    int i;
    int a;
    int status;

    if (geometry == NULL || acceleration == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜重力载荷输入为空");
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜重力需要正的有限密度");
        return error->code;
    }
    for (a = 0; a < 3; ++a) {
        if (!isfinite(acceleration[a])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜重力加速度必须为有限数");
            return error->code;
        }
    }
    if (!ccx_membrane_quadrature(geometry->type, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "薄膜单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        status = ccx_membrane_point_basis(
            geometry, points[p].natural[0], points[p].natural[1],
            shape, dshape, &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        weight = points[p].weight * jacobian * geometry->thickness * density;
        for (i = 0; i < geometry->node_count; ++i) {
            for (a = 0; a < 3; ++a) {
                load[i * 3 + a] +=
                    shape[i] * weight * acceleration[a];
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算薄膜单元离心体力等效节点力（累加到 load）。
 * geometry：薄膜几何；density：正密度；omega_squared：角速度平方；
 * center：旋转轴参考点；axis：旋转轴方向向量（内部归一化）；load：输出
 * 长度 3*node_count 的整体节点载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效返回错误码。
 */
int ccx_membrane_centrifugal_load(const CcxMembraneGeometry *geometry,
                                  double density, double omega_squared,
                                  const double center[3], const double axis[3],
                                  double *load, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double normalized[3];
    double point[3];
    double relative[3];
    double body_force[3];
    double jacobian;
    double weight;
    double projection;
    double norm;
    double local_x;
    double local_y;
    int count = 0;
    int p;
    int i;
    int k;
    int status;

    if (geometry == NULL || center == NULL || axis == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜离心载荷输入为空");
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜离心载荷需要正的有限密度");
        return error->code;
    }
    if (!isfinite(omega_squared) || !(omega_squared > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜离心载荷 ω² 必须为正有限数");
        return error->code;
    }
    norm = 0.0;
    for (k = 0; k < 3; ++k) {
        if (!isfinite(center[k]) || !isfinite(axis[k])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜离心载荷轴参数必须为有限数");
            return error->code;
        }
        norm += axis[k] * axis[k];
    }
    norm = sqrt(norm);
    if (!(norm > 1.0e-14) || !isfinite(norm)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜离心旋转轴向量长度必须大于 1e-14");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        normalized[k] = axis[k] / norm;
    }
    if (!ccx_membrane_quadrature(geometry->type, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "薄膜单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        status = ccx_membrane_point_basis(
            geometry, points[p].natural[0], points[p].natural[1],
            shape, dshape, &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        local_x = 0.0;
        local_y = 0.0;
        for (i = 0; i < geometry->node_count; ++i) {
            local_x += shape[i] * geometry->node_xy[i][0];
            local_y += shape[i] * geometry->node_xy[i][1];
        }
        for (k = 0; k < 3; ++k) {
            point[k] = geometry->origin[k] +
                       local_x * geometry->axes[0][k] +
                       local_y * geometry->axes[1][k];
            relative[k] = point[k] - center[k];
        }
        projection = 0.0;
        for (k = 0; k < 3; ++k) {
            projection += relative[k] * normalized[k];
        }
        for (k = 0; k < 3; ++k) {
            body_force[k] = density * geometry->thickness * omega_squared *
                            (relative[k] - projection * normalized[k]);
        }
        weight = points[p].weight * jacobian;
        for (i = 0; i < geometry->node_count; ++i) {
            for (k = 0; k < 3; ++k) {
                load[i * 3 + k] += shape[i] * weight * body_force[k];
            }
        }
    }
    return CCX_OK;
}

/*
 * 由材料与节点温差求薄膜面内热应变 [ε11,ε22,γ12]。
 * material：各向同性膨胀材料；delta_temperature：温差；thermal：输出三分量；
 * error：错误对象。返回值：成功返回 CCX_OK，缺少膨胀定义或非各向同性报错。
 */
int ccx_membrane_thermal_strain(const CcxMaterial *material,
                                double delta_temperature,
                                double thermal[3], CcxError *error)
{
    double strain[6];
    int status;

    memset(thermal, 0, 3 * sizeof(*thermal));
    if (delta_temperature == 0.0) {
        return CCX_OK;
    }
    if (material == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜热应变材料为空");
        return error->code;
    }
    if (material->expansion_defined &&
        !ccx_material_expansion_is_isotropic(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "薄膜单元仅支持各向同性热膨胀：%s", material->name);
        return error->code;
    }
    if (material->expansion_defined &&
        material->expansion_temperature_dependent &&
        !material->temperature_resolved) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "温度相关热膨胀薄膜材料需先按单元温度解析：%s",
                      material->name);
        return error->code;
    }
    status = ccx_elastic_thermal_strain(material, delta_temperature, strain,
                                        error);
    if (status != CCX_OK) {
        return status;
    }
    thermal[0] = strain[0];
    thermal[1] = strain[1];
    thermal[2] = strain[3];
    return CCX_OK;
}

/*
 * 计算薄膜单元温度热膨胀等效节点力（累加到 load）。
 * geometry：薄膜几何；material：含热膨胀系数的材料副本；
 * nodal_temperature_change：各节点温差；load：输出整体节点载荷；
 * error：错误对象。返回值：成功返回 CCX_OK，材料或温差无效返回错误码。
 */
int ccx_membrane_thermal_load(const CcxMembraneGeometry *geometry,
                              const CcxMaterial *material,
                              const double nodal_temperature_change[],
                              double *load, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double dmatrix[3][3];
    double bmatrix[3][CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double thermal[3];
    double thermal_stress[3] = {0.0, 0.0, 0.0};
    double local[CCX_MAX_ELEMENT_DOFS];
    double global[CCX_MAX_ELEMENT_DOFS];
    double delta_temperature;
    double jacobian;
    double weight;
    int count = 0;
    int dof_count;
    int p;
    int i;
    int j;
    int k;
    int status;

    if (geometry == NULL || material == NULL ||
        nodal_temperature_change == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜温度载荷输入为空");
        return error->code;
    }
    if (!ccx_membrane_quadrature(geometry->type, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "薄膜单元类型不支持");
        return error->code;
    }
    status = ccx_membrane_plane_stress_matrix(material, dmatrix, error);
    if (status != CCX_OK) {
        return status;
    }
    dof_count = geometry->node_count * 3;
    memset(local, 0, (size_t)dof_count * sizeof(*local));
    for (p = 0; p < count; ++p) {
        status = ccx_membrane_point_basis(
            geometry, points[p].natural[0], points[p].natural[1],
            shape, dshape, &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        delta_temperature = 0.0;
        for (i = 0; i < geometry->node_count; ++i) {
            delta_temperature +=
                shape[i] * nodal_temperature_change[i];
        }
        status = ccx_membrane_thermal_strain(material, delta_temperature, thermal,
                                         error);
        if (status != CCX_OK) {
            return status;
        }
        status = membrane_strain_matrix(geometry, shape, dshape, bmatrix,
                                        error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < 3; ++i) {
            thermal_stress[i] = 0.0;
            for (j = 0; j < 3; ++j) {
                thermal_stress[i] += dmatrix[i][j] * thermal[j];
            }
        }
        weight = points[p].weight * jacobian * geometry->thickness;
        for (j = 0; j < dof_count; ++j) {
            for (i = 0; i < 3; ++i) {
                local[j] += bmatrix[i][j] * thermal_stress[i] * weight;
            }
        }
    }
    ccx_membrane_local_to_global(geometry, local, global);
    for (k = 0; k < dof_count; ++k) {
        load[k] += global[k];
    }
    return CCX_OK;
}

/*
 * 计算薄膜单元各积分点的小应变应力、总应变和机械应变并旋转到整体坐标。
 * geometry：薄膜几何；material：各向同性线弹性材料副本；
 * nodal_displacement：长度 3*node_count 的整体节点位移；
 * nodal_temperature_change：节点温差；points：输出积分点结果；point_capacity：
 * 容量；point_count：输出积分点数；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料、几何或温度无效返回错误码。
 */
int ccx_membrane_integration_results(
    const CcxMembraneGeometry *geometry, const CcxMaterial *material,
    const double *nodal_displacement,
    const double nodal_temperature_change[], CcxSolidPointResult *points,
    int point_capacity, int *point_count, CcxError *error)
{
    const CcxQuadraturePoint *rule_points = NULL;
    double dmatrix[3][3];
    double bmatrix[3][CCX_MAX_ELEMENT_DOFS];
    double local_displacement[CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double strain[3];
    double thermal[3];
    double mechanical[3];
    double stress[3];
    double local_strain[6];
    double local_mechanical[6];
    double local_stress[6];
    double delta_temperature;
    double jacobian;
    int rule_count = 0;
    int dof_count;
    int p;
    int i;
    int j;
    int status;

    if (geometry == NULL || material == NULL ||
        nodal_displacement == NULL || points == NULL || point_count == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "薄膜积分点结果输入为空");
        return error->code;
    }
    if (!ccx_membrane_quadrature(geometry->type, &rule_points, &rule_count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "薄膜单元类型不支持");
        return error->code;
    }
    if (point_capacity < rule_count) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "薄膜积分点结果容量不足");
        return error->code;
    }
    status = ccx_membrane_plane_stress_matrix(material, dmatrix, error);
    if (status != CCX_OK) {
        return status;
    }
    dof_count = geometry->node_count * 3;
    ccx_membrane_global_to_local(geometry, nodal_displacement,
                                 local_displacement);
    for (p = 0; p < rule_count; ++p) {
        double weight;
        status = ccx_membrane_point_basis(
            geometry, rule_points[p].natural[0], rule_points[p].natural[1],
            shape, dshape, &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        status = membrane_strain_matrix(geometry, shape, dshape, bmatrix,
                                        error);
        if (status != CCX_OK) {
            return status;
        }
        memset(strain, 0, sizeof(strain));
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < dof_count; ++j) {
                strain[i] += bmatrix[i][j] * local_displacement[j];
            }
        }
        delta_temperature = 0.0;
        if (nodal_temperature_change != NULL) {
            for (i = 0; i < geometry->node_count; ++i) {
                delta_temperature +=
                    shape[i] * nodal_temperature_change[i];
            }
        }
        status = ccx_membrane_thermal_strain(material, delta_temperature, thermal,
                                         error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < 3; ++i) {
            mechanical[i] = strain[i] - thermal[i];
        }
        for (i = 0; i < 3; ++i) {
            stress[i] = 0.0;
            for (j = 0; j < 3; ++j) {
                stress[i] += dmatrix[i][j] * mechanical[j];
            }
        }
        memset(local_strain, 0, sizeof(local_strain));
        memset(local_mechanical, 0, sizeof(local_mechanical));
        memset(local_stress, 0, sizeof(local_stress));
        local_strain[0] = strain[0];
        local_strain[1] = strain[1];
        local_strain[3] = strain[2];
        local_stress[0] = stress[0];
        local_stress[1] = stress[1];
        local_stress[3] = stress[2];
        local_mechanical[0] = mechanical[0];
        local_mechanical[1] = mechanical[1];
        local_mechanical[3] = mechanical[2];
        local_mechanical[2] = -thermal[0];
        memset(&points[p], 0, sizeof(points[p]));
        points[p].natural[0] = rule_points[p].natural[0];
        points[p].natural[1] = rule_points[p].natural[1];
        points[p].weight = rule_points[p].weight * jacobian *
                           geometry->thickness;
        ccx_membrane_transform_result(geometry->axes, local_strain,
                                  points[p].strain, 1);
        ccx_membrane_transform_result(geometry->axes, local_mechanical,
                                  points[p].mechanical_strain, 1);
        ccx_membrane_transform_result(geometry->axes, local_stress,
                                  points[p].stress, 0);
        weight = points[p].weight;
        (void)weight;
    }
    *point_count = rule_count;
    return CCX_OK;
}
