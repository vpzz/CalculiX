#include "element.h"

#include "material.h"

#include <math.h>
#include <string.h>

/*
 * 三节点二次桁架的积分规则与形函数。
 * 节点顺序为端节点 1、中间节点、端节点 2；自然坐标 xi 从 -1 到 1，
 * 端节点对应 xi=±1，中间节点对应 xi=0。采用三点高斯积分，可精确
 * 积分三次多项式导数乘积，并满足大变形下轴向内力与一致切线的精度要求。
 */
static const double truss3_gauss_xi[3] = {
    -0.77459666924148337704, 0.0, 0.77459666924148337704
};
static const double truss3_gauss_weight[3] = {
    0.55555555555555555556, 0.88888888888888888889,
    0.55555555555555555556
};

/*
 * 计算三节点二次桁架在自然坐标 xi 处的形函数及对 xi 的导数。
 * xi：自然坐标；shape：输出三个形函数值；derivative：输出三个形函数导数。
 */
static void truss3_shape(double xi, double shape[3], double derivative[3])
{
    shape[0] = 0.5 * xi * (xi - 1.0);
    shape[1] = 1.0 - xi * xi;
    shape[2] = 0.5 * xi * (xi + 1.0);
    derivative[0] = xi - 0.5;
    derivative[1] = -2.0 * xi;
    derivative[2] = xi + 0.5;
}

/*
 * 校验三节点二次桁架的材料与截面面积。
 * material：材料对象；area：截面面积；error：错误对象。
 * 返回值：有效返回 CCX_OK；材料非各向同性线弹性、弹性模量非正、
 * 面积非正或参数非有限返回相应错误码。
 */
static int truss3_validate(const CcxMaterial *material, double area,
                           CcxError *error)
{
    if (material == NULL || !material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "三节点桁架材料缺少线弹性定义");
        return error->code;
    }
    if (material->elastic_type != CCX_ELASTIC_ISOTROPIC) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "三节点桁架只支持各向同性线弹性材料");
        return error->code;
    }
    if (!(material->young > 0.0) || !isfinite(material->young)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "三节点桁架弹性模量无效");
        return error->code;
    }
    if (!(area > 0.0) || !isfinite(area)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "三节点桁架截面面积无效");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算参考构型节点坐标的最大特征尺寸。
 * node_coordinates：三个节点参考坐标；返回值：最大节点间距，退化时返回 0。
 */
static double truss3_reference_scale(const double node_coordinates[3][3])
{
    double scale = 0.0;
    int i;
    int a;

    for (i = 1; i < 3; ++i) {
        double distance_squared = 0.0;

        for (a = 0; a < 3; ++a) {
            double delta = node_coordinates[i][a] -
                           node_coordinates[0][a];

            distance_squared += delta * delta;
        }
        if (sqrt(distance_squared) > scale) {
            scale = sqrt(distance_squared);
        }
    }
    return scale;
}

/*
 * 在自然坐标点计算参考切线向量与长度雅可比。
 * node_coordinates：三个节点参考坐标；xi：自然坐标；shape：输出形函数；
 * derivative：输出形函数导数；tangent：输出参考切线 dX/dxi；
 * jacobian：输出参考雅可比长度 |dX/dxi|；scale：节点参考尺寸；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；节点坐标非有限或雅可比退化返回 CCX_ERR_INPUT。
 */
static int truss3_reference_point(const double node_coordinates[3][3],
                                  double xi, double shape[3],
                                  double derivative[3], double tangent[3],
                                  double *jacobian, double scale,
                                  CcxError *error)
{
    double tolerance = 1.0e-14 * fmax(scale, 1.0e-30);
    int i;
    int a;

    truss3_shape(xi, shape, derivative);
    for (a = 0; a < 3; ++a) {
        tangent[a] = 0.0;
    }
    for (i = 0; i < 3; ++i) {
        for (a = 0; a < 3; ++a) {
            if (!isfinite(node_coordinates[i][a])) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "三节点桁架节点坐标必须为有限数");
                return error->code;
            }
            tangent[a] += derivative[i] * node_coordinates[i][a];
        }
    }
    *jacobian = sqrt(tangent[0] * tangent[0] +
                     tangent[1] * tangent[1] +
                     tangent[2] * tangent[2]);
    if (!(*jacobian > tolerance) || !isfinite(*jacobian)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "三节点桁架参考构型雅可比退化或非正");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 将轴向标量按参考切线方向展开为整体坐标六分量张量。
 * scalar：轴向标量；direction：参考切线单位向量；tensor：输出六分量，
 * 顺序 xx、yy、zz、xy、xz、yz。
 */
static void truss3_tensor_from_axial(double scalar,
                                     const double direction[3],
                                     double tensor[6])
{
    tensor[0] = scalar * direction[0] * direction[0];
    tensor[1] = scalar * direction[1] * direction[1];
    tensor[2] = scalar * direction[2] * direction[2];
    tensor[3] = scalar * direction[0] * direction[1];
    tensor[4] = scalar * direction[0] * direction[2];
    tensor[5] = scalar * direction[1] * direction[2];
}

/*
 * 计算三节点二次桁架的参考弧长。
 * node_coordinates：三个节点参考坐标；length：输出参考弧长；error：错误对象。
 * 返回值：成功返回 CCX_OK；节点坐标非有限、参考几何退化或弧长无效返回
 * 相应错误码。
 */
int ccx_truss_3d_reference_length(const double node_coordinates[3][3],
                                  double *length, CcxError *error)
{
    double scale;
    double arc_length = 0.0;
    int g;

    if (node_coordinates == NULL || length == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "三节点桁架参考几何输入为空");
        return error->code;
    }
    scale = truss3_reference_scale(node_coordinates);
    for (g = 0; g < 3; ++g) {
        double shape[3];
        double derivative[3];
        double tangent[3];
        double jacobian;
        int status;

        status = truss3_reference_point(node_coordinates,
                                        truss3_gauss_xi[g], shape, derivative,
                                        tangent, &jacobian, scale, error);
        if (status != CCX_OK) {
            return status;
        }
        arc_length += truss3_gauss_weight[g] * jacobian;
    }
    if (!(arc_length > 0.0) || !isfinite(arc_length)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "三节点桁架参考弧长必须为正的有限数");
        return error->code;
    }
    *length = arc_length;
    return CCX_OK;
}

/*
 * 计算三节点二次桁架的小应变参考刚度矩阵。
 * node_coordinates：三个节点参考坐标；material：各向同性线弹性材料；
 * area：截面面积；stiffness：输出 9x9 按行存放的整体刚度矩阵；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；材料、面积或参考几何无效返回相应错误码。
 * 刚度由参考构型上的线弹性 Green 应变线性化积分得到：
 * K = ∫ E A (X'⊗X')/|X'|^3 (dN_i/dξ)(dN_j/dξ) dξ。
 */
int ccx_truss_3d_stiffness(const double node_coordinates[3][3],
                           const CcxMaterial *material, double area,
                           double stiffness[81], CcxError *error)
{
    double scale;
    int i;
    int j;
    int a;
    int b;
    int g;
    int status;

    if (node_coordinates == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "三节点桁架刚度输入为空");
        return error->code;
    }
    status = truss3_validate(material, area, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(stiffness, 0, 81 * sizeof(*stiffness));
    scale = truss3_reference_scale(node_coordinates);
    for (g = 0; g < 3; ++g) {
        double shape[3];
        double derivative[3];
        double tangent[3];
        double jacobian;
        double factor;

        status = truss3_reference_point(node_coordinates,
                                        truss3_gauss_xi[g], shape, derivative,
                                        tangent, &jacobian, scale, error);
        if (status != CCX_OK) {
            return status;
        }
        factor = material->young * area * truss3_gauss_weight[g] /
                 (jacobian * jacobian * jacobian);
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                double coefficient = factor * derivative[i] * derivative[j];

                for (a = 0; a < 3; ++a) {
                    for (b = 0; b < 3; ++b) {
                        stiffness[(3 * i + a) * 9 + (3 * j + b)] +=
                            coefficient * tangent[a] * tangent[b];
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算三节点二次桁架在参考构型重力体力下的等效节点载荷。
 * node_coordinates：三个节点参考坐标；density：质量密度；acceleration：
 * 体力加速度向量（已乘重力幅值）；area：截面面积；load：输出长度 9 的
 * 整体节点载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK；密度、面积、加速度或参考几何无效返回相应错误码。
 * 一致载荷为 ∫ N_i ρ A a |dX/dξ| dξ，三个节点按端/中/端顺序排列。
 */
int ccx_truss_3d_body_load(const double node_coordinates[3][3],
                           double density, const double acceleration[3],
                           double area, double load[9], CcxError *error)
{
    double scale;
    int a;
    int g;
    int i;
    int status;

    if (node_coordinates == NULL || acceleration == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "三节点桁架体力载荷输入为空");
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "三节点桁架体力载荷需要正的有限密度");
        return error->code;
    }
    if (!(area > 0.0) || !isfinite(area)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "三节点桁架截面面积无效");
        return error->code;
    }
    for (a = 0; a < 3; ++a) {
        if (!isfinite(acceleration[a])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "三节点桁架体力加速度必须为有限数");
            return error->code;
        }
    }
    memset(load, 0, 9 * sizeof(*load));
    scale = truss3_reference_scale(node_coordinates);
    for (g = 0; g < 3; ++g) {
        double shape[3];
        double derivative[3];
        double tangent[3];
        double jacobian;
        double factor;

        status = truss3_reference_point(node_coordinates,
                                        truss3_gauss_xi[g], shape, derivative,
                                        tangent, &jacobian, scale, error);
        if (status != CCX_OK) {
            return status;
        }
        factor = density * area * truss3_gauss_weight[g] * jacobian;
        for (i = 0; i < 3; ++i) {
            for (a = 0; a < 3; ++a) {
                load[3 * i + a] += factor * shape[i] * acceleration[a];
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算三节点二次桁架的轴向结果、内力和切线。
 * node_coordinates：三个节点参考坐标；displacement：9 个节点位移（端/中/端，
 * 每节点 x、y、z）；material：各向同性线弹性材料；area：截面面积；
 * nonlinear：非零按总拉格朗日 Green-Lagrange 有限应变计算，零按小应变
 * 线性化计算；compute_tangent：非零时输出 9x9 一致切线；
 * force：输出长度 9 的局部节点内力（可为 NULL）；stiffness：输出 81 个
 * 元素的局部切线矩阵（compute_tangent 非零且非 NULL 时使用）；
 * points：输出三个高斯点结果（可为 NULL）；point_count：输出积分点数
 * （可为 NULL）；axial_stress：输出参考长度加权平均轴向应力（可为 NULL）；
 * axial_force：输出轴向力（可为 NULL）；volume：输出参考体积（可为 NULL）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；材料、几何、位移或当前构型退化返回相应错误码。
 * nonlinear 分支的轴向应力按二阶 Piola-Kirchhoff 应力乘当前伸长比给出，
 * 应力/应变张量按参考切线方向展开；一致切线包含材料项与几何项。
 */
static int truss3_evaluate(const double node_coordinates[3][3],
                           const double displacement[9],
                           const CcxMaterial *material, double area,
                           int nonlinear, int compute_tangent, double *force,
                           double *stiffness, CcxTruss3PointResult *points,
                           int *point_count, double *axial_stress,
                           double *axial_force, double *volume,
                           CcxError *error)
{
    double scale;
    double reference_length = 0.0;
    double weighted_stress = 0.0;
    int i;
    int a;
    int j;
    int b;
    int g;
    int status;

    if (node_coordinates == NULL || displacement == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "三节点桁架计算输入为空");
        return error->code;
    }
    status = truss3_validate(material, area, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 9; ++i) {
        if (!isfinite(displacement[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "三节点桁架节点位移必须为有限数");
            return error->code;
        }
    }
    if (force != NULL) {
        memset(force, 0, 9 * sizeof(*force));
    }
    if (compute_tangent && stiffness != NULL) {
        memset(stiffness, 0, 81 * sizeof(*stiffness));
    }
    scale = truss3_reference_scale(node_coordinates);
    for (g = 0; g < 3; ++g) {
        double shape[3];
        double derivative[3];
        double tangent[3];
        double displacement_tangent[3];
        double reference_jacobian;
        double current_tangent[3];
        double direction[3];
        double current_jacobian;
        double stretch;
        double strain_scalar;
        double stress_scalar;
        double mechanical_scalar;
        double axial_point_stress;
        double weight;
        double thermal = 0.0;

        (void)shape;
        status = truss3_reference_point(node_coordinates,
                                        truss3_gauss_xi[g], shape, derivative,
                                        tangent, &reference_jacobian, scale,
                                        error);
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < 3; ++a) {
            double derivative_displacement = 0.0;

            for (i = 0; i < 3; ++i) {
                derivative_displacement +=
                    derivative[i] * displacement[3 * i + a];
            }
            displacement_tangent[a] = derivative_displacement;
            current_tangent[a] = tangent[a] + derivative_displacement;
        }
        current_jacobian = sqrt(
            current_tangent[0] * current_tangent[0] +
            current_tangent[1] * current_tangent[1] +
            current_tangent[2] * current_tangent[2]);
        if (!(current_jacobian > 1.0e-14 * fmax(scale, 1.0e-30)) ||
            !isfinite(current_jacobian)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "三节点桁架当前构型切线退化或非正");
            return error->code;
        }
        for (a = 0; a < 3; ++a) {
            direction[a] = tangent[a] / reference_jacobian;
        }
        if (nonlinear) {
            double axial_term = tangent[0] * displacement_tangent[0] +
                                tangent[1] * displacement_tangent[1] +
                                tangent[2] * displacement_tangent[2];
            double quadratic_term =
                displacement_tangent[0] * displacement_tangent[0] +
                displacement_tangent[1] * displacement_tangent[1] +
                displacement_tangent[2] * displacement_tangent[2];

            /*
             * Green-Lagrange 应变按 (X'·u' + 0.5 u'·u')/|X'|^2 直接计算，
             * 避免 (|x'|^2/|X'|^2 - 1)/2 在微小应变下的相消舍入误差。
             */
            strain_scalar =
                (axial_term + 0.5 * quadratic_term) /
                (reference_jacobian * reference_jacobian);
            if (1.0 + 2.0 * strain_scalar <= 0.0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "三节点桁架当前伸长比非正");
                return error->code;
            }
            stretch = sqrt(1.0 + 2.0 * strain_scalar);
            stress_scalar = material->young * (strain_scalar - thermal);
            mechanical_scalar = strain_scalar - thermal;
            axial_point_stress = stress_scalar * stretch;
        } else {
            double axial_displacement_derivative = 0.0;

            for (a = 0; a < 3; ++a) {
                axial_displacement_derivative +=
                    tangent[a] * displacement_tangent[a];
            }
            strain_scalar = axial_displacement_derivative /
                            (reference_jacobian * reference_jacobian);
            stress_scalar = material->young * (strain_scalar - thermal);
            mechanical_scalar = strain_scalar - thermal;
            axial_point_stress = stress_scalar;
            stretch = 1.0;
        }
        weight = truss3_gauss_weight[g] * reference_jacobian;
        reference_length += weight;
        weighted_stress += weight * axial_point_stress;
        if (points != NULL) {
            points[g].natural = truss3_gauss_xi[g];
            points[g].weight = weight;
            points[g].axial_strain = strain_scalar;
            points[g].axial_stress = axial_point_stress;
            for (a = 0; a < 3; ++a) {
                points[g].direction[a] = direction[a];
            }
            truss3_tensor_from_axial(strain_scalar, direction,
                                     points[g].strain);
            truss3_tensor_from_axial(axial_point_stress, direction,
                                     points[g].stress);
            truss3_tensor_from_axial(mechanical_scalar, direction,
                                     points[g].mechanical_strain);
        }
        if (force != NULL) {
            double factor = area * stress_scalar * truss3_gauss_weight[g] /
                            reference_jacobian;

            for (i = 0; i < 3; ++i) {
                for (a = 0; a < 3; ++a) {
                    double vector_component =
                        nonlinear ? current_tangent[a] : tangent[a];

                    force[3 * i + a] +=
                        factor * derivative[i] * vector_component;
                }
            }
        }
        if (nonlinear && compute_tangent && stiffness != NULL) {
            double base_factor = area * truss3_gauss_weight[g];
            double material_coefficient =
                material->young /
                (reference_jacobian * reference_jacobian *
                 reference_jacobian);
            double geometric_coefficient =
                stress_scalar / reference_jacobian;

            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    double derivative_product =
                        derivative[i] * derivative[j];

                    for (a = 0; a < 3; ++a) {
                        for (b = 0; b < 3; ++b) {
                            double value = base_factor * derivative_product *
                                (material_coefficient *
                                     current_tangent[a] * current_tangent[b] +
                                 geometric_coefficient *
                                     (a == b ? 1.0 : 0.0));

                            stiffness[(3 * i + a) * 9 + (3 * j + b)] +=
                                value;
                        }
                    }
                }
            }
        }
    }
    if (!(reference_length > 0.0) || !isfinite(reference_length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "三节点桁架参考弧长或体积无效");
        return error->code;
    }
    if (point_count != NULL) {
        *point_count = 3;
    }
    if (axial_stress != NULL) {
        *axial_stress = weighted_stress / reference_length;
    }
    if (axial_force != NULL) {
        *axial_force = (weighted_stress / reference_length) * area;
    }
    if (volume != NULL) {
        *volume = area * reference_length;
    }
    return CCX_OK;
}

/*
 * 计算三节点二次桁架的小应变线性结果。
 * node_coordinates：三个节点参考坐标；displacement：9 个节点位移；
 * material：各向同性线弹性材料；area：截面面积；points：输出三个高斯点
 * 结果；point_count：输出积分点数；axial_stress：输出平均轴向应力；
 * axial_force：输出轴向力；volume：输出参考体积；error：错误对象。
 * 返回值：成功返回 CCX_OK；材料、几何或位移无效返回相应错误码。
 */
int ccx_truss_3d_linear_results(const double node_coordinates[3][3],
                                const double displacement[9],
                                const CcxMaterial *material, double area,
                                CcxTruss3PointResult points[3],
                                int *point_count, double *axial_stress,
                                double *axial_force, double *volume,
                                CcxError *error)
{
    return truss3_evaluate(node_coordinates, displacement, material, area,
                           0, 0, NULL, NULL, points, point_count,
                           axial_stress, axial_force, volume, error);
}

/*
 * 计算三节点二次桁架的总拉格朗日几何非线性内力和一致切线。
 * node_coordinates：三个节点参考坐标；displacement：9 个节点位移；
 * material：各向同性线弹性材料；area：截面面积；compute_tangent：非零时
 * 计算 9x9 一致切线；force：输出局部内力；stiffness：输出局部切线矩阵；
 * points：输出三个高斯点结果（可为 NULL）；point_count：输出积分点数；
 * axial_stress：输出平均轴向应力；axial_force：输出轴向力；volume：输出
 * 参考体积；error：错误对象。
 * 返回值：成功返回 CCX_OK；材料、几何或当前构型退化返回相应错误码。
 */
int ccx_truss_3d_internal(const double node_coordinates[3][3],
                          const double displacement[9],
                          const CcxMaterial *material, double area,
                          int compute_tangent, double force[9],
                          double stiffness[81], CcxTruss3PointResult points[3],
                          int *point_count, double *axial_stress,
                          double *axial_force, double *volume,
                          CcxError *error)
{
    return truss3_evaluate(node_coordinates, displacement, material, area,
                           1, compute_tangent, force, stiffness, points,
                           point_count, axial_stress, axial_force, volume,
                           error);
}

/*
 * 在参考构型切线的横向（y、z）自由度叠加微小的数值稳定刚度。
 * node_coordinates：三个节点参考坐标；material：各向同性线弹性材料；
 * area：截面面积；factor：相对轴向参考刚度的无量纲稳定系数；stiffness：
 * 累加输出的 9x9 局部切线矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK；材料、面积或参考几何无效返回相应错误码。
 * 稳定项采用与轴向一致的三节点二次形函数导数积分
 * Σ factor*E*A*(dN_i/dξ)(dN_j/dξ)/|dX/dξ|，仅叠加到 y、z 平动块，
 * 用于直杆初始零应力横向切线奇异的数值启动；平衡残差和收敛解不使用该项。
 */
int ccx_truss_3d_stabilization(const double node_coordinates[3][3],
                               const CcxMaterial *material, double area,
                               double factor, double stiffness[81],
                               CcxError *error)
{
    double scale;
    int g;
    int i;
    int j;
    int status;

    if (node_coordinates == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "三节点桁架稳定刚度输入为空");
        return error->code;
    }
    if (!isfinite(factor) || factor < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "三节点桁架稳定系数必须为非负有限数");
        return error->code;
    }
    status = truss3_validate(material, area, error);
    if (status != CCX_OK) {
        return status;
    }
    scale = truss3_reference_scale(node_coordinates);
    for (g = 0; g < 3; ++g) {
        double shape[3];
        double derivative[3];
        double tangent[3];
        double jacobian;
        double factor_axial;

        status = truss3_reference_point(node_coordinates,
                                        truss3_gauss_xi[g], shape, derivative,
                                        tangent, &jacobian, scale, error);
        if (status != CCX_OK) {
            return status;
        }
        factor_axial = factor * material->young * area *
                       truss3_gauss_weight[g] / jacobian;
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                double value = factor_axial * derivative[i] * derivative[j];

                stiffness[(3 * i + 1) * 9 + (3 * j + 1)] += value;
                stiffness[(3 * i + 2) * 9 + (3 * j + 2)] += value;
            }
        }
    }
    return CCX_OK;
}
