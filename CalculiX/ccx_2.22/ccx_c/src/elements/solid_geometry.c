/*
 * 实体单元：solid_geometry 源文件。
 */

#include "solid_internal.h"

/*
 * 返回单元类型对应的静态积分规则。
 * type：单元类型。
 * 返回值：支持的实体单元返回规则视图；桁架返回单点规则；无效类型返回 NULL。
 */
const CcxQuadratureRule *ccx_solid_quadrature(CcxElementType type)
{
    static const CcxQuadratureRule truss_rule = {
        1, tri1_rule_points
    };
    static const CcxQuadratureRule tri1_rule = {
        (int)(sizeof(tri1_rule_points) / sizeof(tri1_rule_points[0])),
        tri1_rule_points
    };
    static const CcxQuadratureRule tri3_rule = {
        (int)(sizeof(tri3_rule_points) / sizeof(tri3_rule_points[0])),
        tri3_rule_points
    };
    static const CcxQuadratureRule quad4_rule = {
        (int)(sizeof(quad4_rule_points) / sizeof(quad4_rule_points[0])),
        quad4_rule_points
    };
    static const CcxQuadratureRule quad1_rule = {
        (int)(sizeof(quad1_rule_points) / sizeof(quad1_rule_points[0])),
        quad1_rule_points
    };
    static const CcxQuadratureRule quad8_rule = {
        (int)(sizeof(quad8_rule_points) / sizeof(quad8_rule_points[0])),
        quad8_rule_points
    };
    static const CcxQuadratureRule tet1_rule = {
        (int)(sizeof(tet1_rule_points) / sizeof(tet1_rule_points[0])),
        tet1_rule_points
    };
    static const CcxQuadratureRule tet4_rule = {
        (int)(sizeof(tet4_rule_points) / sizeof(tet4_rule_points[0])),
        tet4_rule_points
    };
    static const CcxQuadratureRule hex8_rule = {
        (int)(sizeof(hex8_rule_points) / sizeof(hex8_rule_points[0])),
        hex8_rule_points
    };
    static const CcxQuadratureRule hex1_rule = {
        (int)(sizeof(hex1_rule_points) / sizeof(hex1_rule_points[0])),
        hex1_rule_points
    };
    static const CcxQuadratureRule hex20_rule = {
        (int)(sizeof(hex20_rule_points) / sizeof(hex20_rule_points[0])),
        hex20_rule_points
    };
    static const CcxQuadratureRule hex20r_rule = {
        (int)(sizeof(hex20r_rule_points) / sizeof(hex20r_rule_points[0])),
        hex20r_rule_points
    };
    static const CcxQuadratureRule wedge6_rule = {
        (int)(sizeof(wedge6_rule_points) / sizeof(wedge6_rule_points[0])),
        wedge6_rule_points
    };
    static const CcxQuadratureRule wedge15_rule = {
        (int)(sizeof(wedge15_rule_points) / sizeof(wedge15_rule_points[0])),
        wedge15_rule_points
    };

    switch (type) {
    case CCX_ELEMENT_T3D2:
        return &truss_rule;
    case CCX_ELEMENT_CPS3:
    case CCX_ELEMENT_CPE3:
        return &tri1_rule;
    case CCX_ELEMENT_CPS6:
    case CCX_ELEMENT_CPE6:
    case CCX_ELEMENT_CAX6:
        return &tri3_rule;
    case CCX_ELEMENT_CAX3:
        return &tri3_rule;
    case CCX_ELEMENT_CPS4:
    case CCX_ELEMENT_CPE4:
    case CCX_ELEMENT_CAX4:
        return &quad4_rule;
    case CCX_ELEMENT_CPS4R:
    case CCX_ELEMENT_CPE4R:
    case CCX_ELEMENT_CAX4R:
        return &quad1_rule;
    case CCX_ELEMENT_CPS8:
    case CCX_ELEMENT_CPE8:
    case CCX_ELEMENT_CAX8:
        return &quad8_rule;
    case CCX_ELEMENT_CAX8R:
        return &quad4_rule;
    case CCX_ELEMENT_C3D4:
        return &tet1_rule;
    case CCX_ELEMENT_C3D10:
        return &tet4_rule;
    case CCX_ELEMENT_C3D8:
        return &hex8_rule;
    case CCX_ELEMENT_C3D8R:
        return &hex1_rule;
    case CCX_ELEMENT_C3D20:
        return &hex20_rule;
    case CCX_ELEMENT_C3D20R:
        return &hex20r_rule;
    case CCX_ELEMENT_C3D6:
        return &wedge6_rule;
    case CCX_ELEMENT_C3D15:
        return &wedge15_rule;
    default:
        return NULL;
    }
}

/*
 * 判断单元类型是否为采用单点减缩积分和沙漏控制的实体单元。
 * type：单元类型。
 * 返回值：是减缩积分实体单元返回 1，否则返回 0。
 */
static int solid_is_reduced_one_point(CcxElementType type)
{
    return type == CCX_ELEMENT_CPS4R || type == CCX_ELEMENT_CPE4R ||
           type == CCX_ELEMENT_C3D8R || type == CCX_ELEMENT_CAX4R;
}

/*
 * 判断二维实体单元类型是否按平面应变矩阵计算。
 * type：单元类型。
 * 返回值：平面应变类型返回 1，平面应力类型或非二维类型返回 0。
 */
int solid_plane_strain_type(CcxElementType type)
{
    return type == CCX_ELEMENT_CPE3 || type == CCX_ELEMENT_CPE4 ||
           type == CCX_ELEMENT_CPE4R || type == CCX_ELEMENT_CPE6 ||
           type == CCX_ELEMENT_CPE8;
}

/*
 * 返回用于质量矩阵和体力载荷积分的规则。
 * type：单元类型。减缩积分四节点四边形和八节点六面体的质量与体力使用
 * 完全积分，使单元体积、总质量和总重力载荷保持精确；其他类型沿用其标准规则。
 * 轴对称 CAX4R 的质量和体力使用 2x2 完全积分，CAX8R 使用 3x3 完全积分；
 * 返回值：积分规则只读视图，无效类型返回 NULL。
 */
const CcxQuadratureRule *solid_load_quadrature(CcxElementType type)
{
    if (type == CCX_ELEMENT_CPS4R || type == CCX_ELEMENT_CPE4R ||
        type == CCX_ELEMENT_CAX4R) {
        return &quad4_full_rule;
    }
    if (type == CCX_ELEMENT_CAX8R) {
        return &quad8_full_rule;
    }
    if (type == CCX_ELEMENT_C3D8R) {
        return &hex8_full_rule;
    }
    return ccx_solid_quadrature(type);
}

/*
 * 计算积分点的轴对称半径和体积权重。
 * geometry：实体单元几何；shape：当前积分点形状函数；rule_weight：积分规则
 * 权重；volume_weight：输出体积（二维为面积乘厚度或 2*pi*r）权重；radius：输出
 * 轴对称半径，非轴对称单元或调用方不需要时可为 NULL；error：错误对象。
 * 轴对称单元以节点 x 坐标为径向坐标、y 坐标为轴向坐标，体积权重为
 * rule_weight*jacobian_det*2*pi*r；其他二维单元乘厚度，三维单元不附加因子。
 * 返回值：成功返回 CCX_OK，轴对称半径非正或非有限返回 CCX_ERR_MODEL。
 */
int solid_integration_measure(const CcxSolidGeometry *geometry,
                                     const CcxSolidShape *shape,
                                     double rule_weight,
                                     double *volume_weight, double *radius,
                                     CcxError *error)
{
    double point_radius = 0.0;
    int i;

    if (ccx_element_type_is_axisymmetric(geometry->type)) {
        for (i = 0; i < geometry->node_count; ++i) {
            point_radius += shape->shape[i] * geometry->node_coordinates[i][0];
        }
        if (!(point_radius > 0.0) || !isfinite(point_radius)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "轴对称单元积分点半径必须为正");
            return error->code;
        }
        *volume_weight = rule_weight * shape->jacobian_det * 2.0 * ccx_pi *
                         point_radius;
    } else {
        *volume_weight = rule_weight * shape->jacobian_det;
        if (geometry->dimension == 2) {
            *volume_weight *= geometry->thickness;
        }
    }
    if (radius != NULL) {
        *radius = point_radius;
    }
    return CCX_OK;
}

/*
 * 按实体单元类型形成线弹性本构矩阵。
 * geometry：实体几何，轴对称单元使用完整三维各向同性矩阵并把 z 分量作为环向；
 * material：线弹性材料；temperature：积分点温度；point_coordinates：积分点
 * 整体坐标，圆柱材料方向按该点计算径向、环向、轴向局部轴，矩形方向不使用；
 * d_matrix：输出 6x6 扁平矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或维数无效、二维实体引用材料方向、圆柱方向
 * 缺少积分点坐标或方向计算失败返回相应错误码。
 * 各向异性/正交各向异性/工程常数二维实体按整体材料轴不旋转：平面应变
 * 返回完整矩阵（εzz=0，σzz 由结果路径按完整矩阵计算），平面应力返回
 * σzz=0 缩聚的面内 3x3 矩阵（其余分量清零），轴对称使用完整矩阵并把
 * z 分量作为环向；三维实体的方向旋转/圆柱方向行为保持不变。
 */
int solid_material_matrix(const CcxSolidGeometry *geometry,
                                 const CcxMaterial *material,
                                 double temperature,
                                 const double point_coordinates[3],
                                 double d_matrix[36], CcxError *error)
{
    int dimension = ccx_element_type_is_axisymmetric(geometry->type)
                        ? 3
                        : geometry->dimension;
    double local_matrix[36];
    int status;

    if (ccx_material_is_anisotropic_elastic(material)) {
        if (geometry->dimension != 3 &&
            (geometry->material_rotation_defined ||
             geometry->material_cylindrical_defined)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "二维实体的各向异性线弹性不支持材料方向旋转：%s",
                          material->name);
            return error->code;
        }
        if (!geometry->material_cylindrical_defined &&
            !geometry->material_rotation_defined) {
            return ccx_elastic_solid_matrix_temperature(
                material, temperature, dimension,
                solid_plane_strain_type(geometry->type), d_matrix, error);
        }
        status = ccx_material_elastic_matrix_temperature(
            material, temperature, local_matrix, error);
        if (status != CCX_OK) {
            return status;
        }
        if (geometry->material_cylindrical_defined) {
            double axes[9];

            if (point_coordinates == NULL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "圆柱材料方向需要积分点整体坐标");
                return error->code;
            }
            status = ccx_solid_orientation_axes_at(
                geometry, point_coordinates, axes, error);
            if (status != CCX_OK) {
                return status;
            }
            return ccx_elastic_matrix_rotate(local_matrix, axes, d_matrix,
                                             error);
        }
        if (geometry->material_rotation_defined) {
            return ccx_elastic_matrix_rotate(
                local_matrix, geometry->material_rotation, d_matrix, error);
        }
        memcpy(d_matrix, local_matrix, sizeof(local_matrix));
        return CCX_OK;
    }
    return ccx_elastic_solid_matrix_temperature(
        material, temperature, dimension,
        solid_plane_strain_type(geometry->type), d_matrix, error);
}

/*
 * 按形函数插值实体单元积分点的总温度。
 * geometry：实体单元几何；shape：当前积分点形状函数。
 * 返回值：几何未设置节点温度时返回 0，否则返回各节点温度的形状函数加权和。
 */
double solid_point_temperature(const CcxSolidGeometry *geometry,
                                      const CcxSolidShape *shape)
{
    double temperature = 0.0;
    int i;

    if (!geometry->temperature_defined) {
        return 0.0;
    }
    for (i = 0; i < geometry->node_count; ++i) {
        temperature += shape->shape[i] * geometry->node_temperature[i];
    }
    return temperature;
}

/*
 * 按形函数插值实体单元积分点的整体坐标。
 * geometry：实体单元几何；shape：当前积分点形状函数；point：输出三个整体
 * 坐标分量。返回值：无；函数不修改几何数据。
 */
void solid_point_coordinates(const CcxSolidGeometry *geometry,
                             const CcxSolidShape *shape, double point[3])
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
 * 计算沙漏稳定刚度所用的剪切模量。
 * material：材料对象；shear：输出剪切模量；error：错误对象。
 * 线弹性材料按 E/(2(1+nu)) 计算；各向异性/正交各向异性/工程常数取 6x6 矩阵三个
 * 剪切对角元 D1212、D1313、D2323 的平均值作为等效剪切模量；
 * 超弹性材料按各模型初始小应变剪切模量计算。
 * 返回值：成功返回 CCX_OK，参数无效返回相应错误码。
 */
static int solid_hourglass_shear_modulus(const CcxMaterial *material,
                                         double *shear, CcxError *error)
{
    double value = 0.0;
    int k;

    if (material == NULL || shear == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "沙漏控制输入为空");
        return error->code;
    }
    if (material->elastic_defined) {
        if (ccx_material_is_anisotropic_elastic(material)) {
            double shear_sum =
                material->elastic_matrix[21] +
                material->elastic_matrix[28] +
                material->elastic_matrix[35];
            if (!(shear_sum > 0.0) || !isfinite(shear_sum)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "各向异性材料没有有效的剪切刚度用于沙漏控制");
                return error->code;
            }
            value = shear_sum / 3.0;
        } else {
            if (!(material->young > 0.0) || !isfinite(material->young) ||
                !(material->poisson > -1.0) || !(material->poisson < 0.5)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "沙漏控制需要有效的弹性模量和泊松比");
                return error->code;
            }
            value = material->young / (2.0 * (1.0 + material->poisson));
        }
    } else if (material->hyperelastic_defined) {
        switch (material->hyperelastic_model) {
        case 1:
        case 3:
            value = 2.0 * material->hyperelastic_c10;
            break;
        case 2:
            value = 2.0 * (material->hyperelastic_c10 +
                           material->hyperelastic_c01);
            break;
        case 4:
            value = material->hyperelastic_mu;
            break;
        case 5:
            for (k = 0; k < material->hyperelastic_order; ++k) {
                value += material->hyperelastic_ogden_mu[k];
            }
            break;
        case 6:
            value = 2.0 * (material->hyperelastic_poly_c[0] +
                           material->hyperelastic_poly_c[1]);
            break;
        case 7:
            value = 2.0 * material->hyperelastic_poly_c[0];
            break;
        case 8:
            for (k = 0; k < material->hyperfoam_order; ++k) {
                value += material->hyperfoam_mu[k];
            }
            break;
        default:
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "超弹性模型没有可用的初始剪切模量");
            return error->code;
        }
    } else {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "沙漏控制需要弹性或超弹性材料");
        return error->code;
    }
    if (!isfinite(value) || !(value > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "沙漏控制剪切模量非正");
        return error->code;
    }
    *shear = value;
    return CCX_OK;
}

/*
 * 构造四节点四边形或八节点六面体的正交沙漏模态向量。
 * geometry：实体几何；modes：输出各沙漏模态的节点幅值，行数为模态数；
 * mode_count：输出模态数；error：错误对象。
 * 模态由自然坐标乘积生成，并相对于节点线性物理场 {1,X,Y,Z} 作双遍
 * Gram-Schmidt 正交化，使沙漏刚度不作用于刚体平移、刚体转动和常应变场。
 * 返回值：成功返回 CCX_OK，几何退化或类型不支持返回相应错误码。
 */
static int solid_hourglass_modes(const CcxSolidGeometry *geometry,
                                 double modes[4][CCX_MAX_ELEMENT_NODES],
                                 int *mode_count, CcxError *error)
{
    double basis[4][CCX_MAX_ELEMENT_NODES];
    double base[4][CCX_MAX_ELEMENT_NODES];
    double vector[CCX_MAX_ELEMENT_NODES];
    const double (*natural_table)[3];
    double center[3] = {0.0, 0.0, 0.0};
    int base_count;
    int basis_count;
    int node;
    int axis;
    int mode;
    int pass;
    int b;
    int i;
    double dot;
    double denominator;
    double norm2;

    memset(basis, 0, sizeof(basis));
    memset(base, 0, sizeof(base));
    if (geometry->dimension == 2 &&
        geometry->info->family == CCX_SHAPE_QUAD4) {
        natural_table = quad4_node_natural;
        base_count = 1;
    } else if (geometry->dimension == 3 &&
               geometry->info->family == CCX_SHAPE_HEX8) {
        natural_table = hex8_node_natural;
        base_count = 4;
    } else {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "沙漏控制只支持四边形和八节点六面体");
        return error->code;
    }
    for (node = 0; node < geometry->node_count; ++node) {
        for (axis = 0; axis < 3; ++axis) {
            center[axis] += geometry->node_coordinates[node][axis];
        }
    }
    for (axis = 0; axis < 3; ++axis) {
        center[axis] /= (double)geometry->node_count;
    }
    basis_count = 1 + geometry->dimension;
    for (node = 0; node < geometry->node_count; ++node) {
        basis[0][node] = 1.0;
        for (axis = 0; axis < geometry->dimension; ++axis) {
            basis[axis + 1][node] =
                geometry->node_coordinates[node][axis] - center[axis];
        }
    }
    for (b = 0; b < basis_count; ++b) {
        for (pass = 0; pass < 2; ++pass) {
            for (i = 0; i < b; ++i) {
                dot = 0.0;
                for (node = 0; node < geometry->node_count; ++node) {
                    dot += basis[b][node] * basis[i][node];
                }
                for (node = 0; node < geometry->node_count; ++node) {
                    basis[b][node] -= dot * basis[i][node];
                }
            }
        }
        norm2 = 0.0;
        for (node = 0; node < geometry->node_count; ++node) {
            norm2 += basis[b][node] * basis[b][node];
        }
        if (norm2 <= 1.0e-12 * (double)geometry->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "单元几何退化，线性模态正交化失败");
            return error->code;
        }
        norm2 = sqrt(norm2);
        for (node = 0; node < geometry->node_count; ++node) {
            basis[b][node] /= norm2;
        }
    }
    for (node = 0; node < geometry->node_count; ++node) {
        double r = natural_table[node][0];
        double s = natural_table[node][1];
        double t = natural_table[node][2];

        if (geometry->dimension == 2) {
            base[0][node] = r * s;
        } else {
            base[0][node] = r * s;
            base[1][node] = s * t;
            base[2][node] = t * r;
            base[3][node] = r * s * t;
        }
    }
    *mode_count = 0;
    for (mode = 0; mode < base_count; ++mode) {
        for (node = 0; node < geometry->node_count; ++node) {
            vector[node] = base[mode][node];
        }
        for (pass = 0; pass < 2; ++pass) {
            for (b = 0; b < basis_count; ++b) {
                dot = 0.0;
                denominator = 0.0;
                for (node = 0; node < geometry->node_count; ++node) {
                    dot += vector[node] * basis[b][node];
                    denominator += basis[b][node] * basis[b][node];
                }
                if (denominator > 0.0) {
                    dot /= denominator;
                    for (node = 0; node < geometry->node_count; ++node) {
                        vector[node] -= dot * basis[b][node];
                    }
                }
            }
            for (b = 0; b < *mode_count; ++b) {
                dot = 0.0;
                denominator = 0.0;
                for (node = 0; node < geometry->node_count; ++node) {
                    dot += vector[node] * modes[b][node];
                    denominator += modes[b][node] * modes[b][node];
                }
                if (denominator > 0.0) {
                    dot /= denominator;
                    for (node = 0; node < geometry->node_count; ++node) {
                        vector[node] -= dot * modes[b][node];
                    }
                }
            }
        }
        norm2 = 0.0;
        for (node = 0; node < geometry->node_count; ++node) {
            norm2 += vector[node] * vector[node];
        }
        if (norm2 <= 1.0e-12 * (double)geometry->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "单元几何退化，沙漏模态正交化失败");
            return error->code;
        }
        for (node = 0; node < geometry->node_count; ++node) {
            modes[*mode_count][node] = vector[node];
        }
        ++(*mode_count);
    }
    return CCX_OK;
}

/*
 * 把单点减缩积分单元的沙漏稳定刚度累加到单元刚度矩阵。
 * geometry：实体几何；material：材料对象；stiffness：已按 dof*dof 扁平存储的
 * 单元刚度矩阵，函数在其上累加沙漏贡献；error：错误对象。
 * 沙漏刚度按各正交模态的物理梯度积分计算，每个模态的缩放为
 * kappa*G*integral(|grad(N*gamma)|^2 dV)，其中 kappa 为沙漏控制系数。
 * 轴对称 CAX4R 使用 2*pi*r 体积测度，并在径向自由度分量的梯度积分中
 * 加入环向沙漏应变 u_r/r 的贡献；轴向分量只使用径向和轴向梯度。
 * 返回值：成功返回 CCX_OK，输入无效或积分失败返回相应错误码。
 */
int solid_hourglass_accumulate(const CcxSolidGeometry *geometry,
                                      const CcxMaterial *material,
                                      double *stiffness, CcxError *error)
{
    const CcxQuadratureRule *fill_rule;
    CcxSolidShape shape;
    double modes[4][CCX_MAX_ELEMENT_NODES];
    double shear = 0.0;
    double d_matrix[36];
    double average_temperature = 0.0;
    CcxMaterial resolved_material;
    double weight;
    double gradient;
    double hoop_gradient;
    double point_radius = 0.0;
    double integral;
    double hoop_integral;
    double scale;
    double radial_scale;
    double value;
    int mode_count = 0;
    int node_count;
    int dof_count;
    int dof_per_node;
    int dimension;
    int mode;
    int point;
    int node;
    int node_j;
    int axis;
    int component;
    int status;
    int axisymmetric;

    if (geometry == NULL || material == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "沙漏刚度输入为空");
        return error->code;
    }
    if (!solid_is_reduced_one_point(geometry->type)) {
        return CCX_OK;
    }
    if (geometry->temperature_defined) {
        for (node = 0; node < geometry->node_count; ++node) {
            average_temperature += geometry->node_temperature[node];
        }
        average_temperature /= (double)geometry->node_count;
    }
    status = ccx_material_resolve_temperature(
        material, average_temperature, &resolved_material, error);
    if (status != CCX_OK) {
        return status;
    }
    if (ccx_material_is_anisotropic_elastic(&resolved_material)) {
        if (geometry->dimension == 2) {
            /*
             * 二维各向异性减缩单元以对应二维有效材料矩阵的面内剪切刚度
             * D[3][3] 作为沙漏等效剪切模量：平面应力为 σzz=0 缩聚后的
             * 面内剪切刚度，平面应变/轴对称为完整矩阵的面内剪切刚度。
             */
            status = solid_material_matrix(
                geometry, &resolved_material, average_temperature, NULL,
                d_matrix, error);
            if (status != CCX_OK) {
                return status;
            }
            shear = d_matrix[3 * 6 + 3];
            if (!(shear > 0.0) || !isfinite(shear)) {
                ccx_error_set(
                    error, CCX_ERR_MODEL, 0,
                    "二维各向异性材料没有有效的面内剪切刚度用于沙漏控制");
                return error->code;
            }
        } else {
            if (geometry->material_rotation_defined ||
                geometry->material_cylindrical_defined) {
                double rotated_matrix[36];
                double axes[9];

                if (geometry->material_cylindrical_defined) {
                    const CcxQuadratureRule *center_rule =
                        ccx_solid_quadrature(geometry->type);
                    double center_point[3];

                    if (center_rule == NULL ||
                        center_rule->point_count <= 0) {
                        ccx_error_set(
                            error, CCX_ERR_MODEL, 0,
                            "圆柱材料方向沙漏控制缺少积分规则");
                        return error->code;
                    }
                    status = ccx_solid_shape_evaluate(
                        geometry, &center_rule->points[0], &shape, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                    solid_point_coordinates(geometry, &shape, center_point);
                    status = ccx_solid_orientation_axes_at(
                        geometry, center_point, axes, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                } else {
                    memcpy(axes, geometry->material_rotation, sizeof(axes));
                }

                status = ccx_elastic_matrix_rotate(
                    resolved_material.elastic_matrix, axes, rotated_matrix,
                    error);
                if (status != CCX_OK) {
                    return status;
                }
                memcpy(resolved_material.elastic_matrix, rotated_matrix,
                       sizeof(rotated_matrix));
            }
            status = solid_hourglass_shear_modulus(&resolved_material,
                                                   &shear, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    } else {
        status = solid_hourglass_shear_modulus(&resolved_material, &shear,
                                               error);
        if (status != CCX_OK) {
            return status;
        }
    }
    memset(modes, 0, sizeof(modes));
    status = solid_hourglass_modes(geometry, modes, &mode_count, error);
    if (status != CCX_OK) {
        return status;
    }
    node_count = geometry->node_count;
    dof_per_node = geometry->dof_per_node;
    dof_count = node_count * dof_per_node;
    dimension = geometry->dimension;
    axisymmetric = ccx_element_type_is_axisymmetric(geometry->type);
    fill_rule = (dimension == 2) ? &quad4_full_rule : &hex8_full_rule;
    for (mode = 0; mode < mode_count; ++mode) {
        integral = 0.0;
        hoop_integral = 0.0;
        for (point = 0; point < fill_rule->point_count; ++point) {
            status = ccx_solid_shape_evaluate(geometry,
                                              &fill_rule->points[point],
                                              &shape, error);
            if (status != CCX_OK) {
                return status;
            }
            weight = fill_rule->points[point].weight * shape.jacobian_det;
            if (axisymmetric) {
                point_radius = 0.0;
                for (node = 0; node < node_count; ++node) {
                    point_radius += shape.shape[node] *
                                    geometry->node_coordinates[node][0];
                }
                if (!(point_radius > 0.0) || !isfinite(point_radius)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "轴对称单元沙漏积分半径必须为正");
                    return error->code;
                }
                weight *= 2.0 * ccx_pi * point_radius;
            } else if (dimension == 2) {
                weight *= geometry->thickness;
            }
            for (axis = 0; axis < dimension; ++axis) {
                gradient = 0.0;
                for (node = 0; node < node_count; ++node) {
                    gradient += modes[mode][node] *
                                shape.derivative_global[node][axis];
                }
                integral += weight * gradient * gradient;
            }
            if (axisymmetric) {
                gradient = 0.0;
                for (node = 0; node < node_count; ++node) {
                    gradient += modes[mode][node] * shape.shape[node];
                }
                hoop_gradient = gradient / point_radius;
                hoop_integral += weight * hoop_gradient * hoop_gradient;
            }
        }
        scale = CCX_HOURGLASS_COEFFICIENT * shear * integral;
        radial_scale = scale;
        if (axisymmetric) {
            radial_scale = CCX_HOURGLASS_COEFFICIENT * shear *
                           (integral + hoop_integral);
        }
        for (node = 0; node < node_count; ++node) {
            for (node_j = 0; node_j < node_count; ++node_j) {
                for (component = 0; component < dof_per_node; ++component) {
                    value = (axisymmetric && component == 0 ? radial_scale
                                                            : scale) *
                            modes[mode][node] * modes[mode][node_j];
                    stiffness[(size_t)(node * dof_per_node + component) *
                                  (size_t)dof_count +
                              (size_t)(node_j * dof_per_node + component)] +=
                        value;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算单点减缩积分单元的沙漏稳定刚度矩阵。
 * geometry：实体几何；material：材料对象；stiffness：输出 dof*dof 扁平矩阵，
 * 非减缩积分单元输出全零矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效返回相应错误码。
 */
int ccx_solid_hourglass_stiffness(const CcxSolidGeometry *geometry,
                                  const CcxMaterial *material,
                                  double *stiffness, CcxError *error)
{
    int dof_count;

    if (geometry == NULL || material == NULL || stiffness == NULL ||
        geometry->node_count <= 0 || geometry->dof_per_node <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "沙漏刚度输入无效");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(stiffness, 0, (size_t)dof_count * (size_t)dof_count *
                             sizeof(*stiffness));
    return solid_hourglass_accumulate(geometry, material, stiffness, error);
}

/*
 * 计算二维等参形状函数及其对自然坐标的导数。
 * family：TRI3、QUAD4、TRI6 或 QUAD8；node_count：节点数；
 * r、s：自然坐标；shape：输出形状函数；dshape：输出导数，第二维为 r、s、t。
 */
void shape_function_2d(CcxShapeFamily family, int node_count,
                              double r, double s, double *shape,
                              double dshape[][3])
{
    static const double corner_r[4] = {-1.0, 1.0, 1.0, -1.0};
    static const double corner_s[4] = {-1.0, -1.0, 1.0, 1.0};
    double l1;
    double l2;
    double l3;
    int i;

    memset(shape, 0, CCX_MAX_ELEMENT_NODES * sizeof(*shape));
    memset(dshape, 0, CCX_MAX_ELEMENT_NODES * 3 * sizeof(**dshape));
    if (family == CCX_SHAPE_TRI3) {
        shape[0] = 1.0 - r - s;
        shape[1] = r;
        shape[2] = s;
        dshape[0][0] = -1.0;
        dshape[0][1] = -1.0;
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
        dshape[0][0] = (4.0 * l1 - 1.0) * -1.0;
        dshape[0][1] = (4.0 * l1 - 1.0) * -1.0;
        dshape[1][0] = 4.0 * l2 - 1.0;
        dshape[2][1] = 4.0 * l3 - 1.0;
        dshape[3][0] = 4.0 * (-l2 + l1);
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
 * 计算三维等参形状函数及其对自然坐标的导数。
 * family：TET4、HEX8、TET10 或 HEX20；node_count：节点数；
 * r、s、t：自然坐标；shape：输出形状函数；dshape：输出导数。
 */
static void shape_function_3d(CcxShapeFamily family, int node_count,
                              double r, double s, double t, double *shape,
                              double dshape[][3])
{
    double coord[3];
    double l[4];
    double value;
    double product;
    int i;
    int axis;
    int zero_axis;
    int nonzero;
    int other[2];
    int k;
    int a;
    static const double corner_r[8] = {-1.0, 1.0, 1.0, -1.0, -1.0, 1.0, 1.0, -1.0};
    static const double corner_s[8] = {-1.0, -1.0, 1.0, 1.0, -1.0, -1.0, 1.0, 1.0};
    static const double corner_t[8] = {-1.0, -1.0, -1.0, -1.0, 1.0, 1.0, 1.0, 1.0};
    static const int tet_edge_start[6] = {0, 1, 2, 0, 1, 2};
    static const int tet_edge_end[6] = {1, 2, 0, 3, 3, 3};

    memset(shape, 0, CCX_MAX_ELEMENT_NODES * sizeof(*shape));
    memset(dshape, 0, CCX_MAX_ELEMENT_NODES * 3 * sizeof(**dshape));
    coord[0] = r;
    coord[1] = s;
    coord[2] = t;
    if (family == CCX_SHAPE_TET4) {
        shape[0] = 1.0 - r - s - t;
        shape[1] = r;
        shape[2] = s;
        shape[3] = t;
        dshape[0][0] = -1.0;
        dshape[0][1] = -1.0;
        dshape[0][2] = -1.0;
        dshape[1][0] = 1.0;
        dshape[2][1] = 1.0;
        dshape[3][2] = 1.0;
    } else if (family == CCX_SHAPE_HEX8) {
        for (i = 0; i < 8; ++i) {
            shape[i] = 0.125 * (1.0 + r * corner_r[i]) *
                       (1.0 + s * corner_s[i]) *
                       (1.0 + t * corner_t[i]);
            dshape[i][0] = 0.125 * corner_r[i] *
                           (1.0 + s * corner_s[i]) *
                           (1.0 + t * corner_t[i]);
            dshape[i][1] = 0.125 * corner_s[i] *
                           (1.0 + r * corner_r[i]) *
                           (1.0 + t * corner_t[i]);
            dshape[i][2] = 0.125 * corner_t[i] *
                           (1.0 + r * corner_r[i]) *
                           (1.0 + s * corner_s[i]);
        }
    } else if (family == CCX_SHAPE_TET10) {
        l[0] = 1.0 - r - s - t;
        l[1] = r;
        l[2] = s;
        l[3] = t;
        for (i = 0; i < 4; ++i) {
            shape[i] = l[i] * (2.0 * l[i] - 1.0);
            dshape[i][0] = (4.0 * l[i] - 1.0) *
                           ((i == 0) ? -1.0 : ((i == 1) ? 1.0 : 0.0));
            dshape[i][1] = (4.0 * l[i] - 1.0) *
                           ((i == 0) ? -1.0 : ((i == 2) ? 1.0 : 0.0));
            dshape[i][2] = (4.0 * l[i] - 1.0) *
                           ((i == 0) ? -1.0 : ((i == 3) ? 1.0 : 0.0));
        }
        for (i = 0; i < 6; ++i) {
            int first = tet_edge_start[i];
            int second = tet_edge_end[i];
            int node = 4 + i;
            shape[node] = 4.0 * l[first] * l[second];
            for (a = 0; a < 3; ++a) {
                double dl_first = (first == 0) ? -1.0 :
                                  ((first == a + 1) ? 1.0 : 0.0);
                double dl_second = (second == 0) ? -1.0 :
                                   ((second == a + 1) ? 1.0 : 0.0);
                dshape[node][a] = 4.0 * (dl_first * l[second] +
                                         l[first] * dl_second);
            }
        }
    } else if (family == CCX_SHAPE_HEX20) {
        for (i = 0; i < node_count; ++i) {
            zero_axis = -1;
            nonzero = 0;
            for (axis = 0; axis < 3; ++axis) {
                if (hex20_node_natural[i][axis] == 0.0) {
                    zero_axis = axis;
                } else {
                    nonzero++;
                }
            }
            if (nonzero == 3) {
                value = 0.125 *
                        (1.0 + r * hex20_node_natural[i][0]) *
                        (1.0 + s * hex20_node_natural[i][1]) *
                        (1.0 + t * hex20_node_natural[i][2]);
                product = r * hex20_node_natural[i][0] +
                          s * hex20_node_natural[i][1] +
                          t * hex20_node_natural[i][2] - 2.0;
                shape[i] = value * product;
                for (axis = 0; axis < 3; ++axis) {
                    product = 1.0;
                    for (k = 0; k < 3; ++k) {
                        if (k != axis) {
                            product *= 1.0 + coord[k] *
                                       hex20_node_natural[i][k];
                        }
                    }
                    dshape[i][axis] = 0.125 *
                                      hex20_node_natural[i][axis] *
                                      product *
                                      (coord[axis] *
                                           hex20_node_natural[i][axis] +
                                       r * hex20_node_natural[i][0] +
                                       s * hex20_node_natural[i][1] +
                                       t * hex20_node_natural[i][2] - 1.0);
                }
            } else if (nonzero == 2 && zero_axis >= 0) {
                other[0] = (zero_axis + 1) % 3;
                other[1] = (zero_axis + 2) % 3;
                shape[i] = 0.25 *
                           (1.0 - coord[zero_axis] * coord[zero_axis]) *
                           (1.0 + coord[other[0]] *
                                      hex20_node_natural[i][other[0]]) *
                           (1.0 + coord[other[1]] *
                                      hex20_node_natural[i][other[1]]);
                dshape[i][zero_axis] =
                    -0.5 * coord[zero_axis] *
                    (1.0 + coord[other[0]] *
                               hex20_node_natural[i][other[0]]) *
                    (1.0 + coord[other[1]] *
                               hex20_node_natural[i][other[1]]);
                dshape[i][other[0]] =
                    0.25 * (1.0 - coord[zero_axis] * coord[zero_axis]) *
                    hex20_node_natural[i][other[0]] *
                    (1.0 + coord[other[1]] *
                               hex20_node_natural[i][other[1]]);
                dshape[i][other[1]] =
                    0.25 * (1.0 - coord[zero_axis] * coord[zero_axis]) *
                    (1.0 + coord[other[0]] *
                               hex20_node_natural[i][other[0]]) *
                    hex20_node_natural[i][other[1]];
            }
        }
    } else if (family == CCX_SHAPE_WEDGE6) {
        double l[3];
        double bottom;
        double top;
        double dl[3][2];
        int j;
        l[0] = 1.0 - r - s;
        l[1] = r;
        l[2] = s;
        dl[0][0] = -1.0; dl[0][1] = -1.0;
        dl[1][0] = 1.0;  dl[1][1] = 0.0;
        dl[2][0] = 0.0;  dl[2][1] = 1.0;
        bottom = 0.5 * (1.0 - t);
        top = 0.5 * (1.0 + t);
        for (i = 0; i < 3; ++i) {
            shape[i] = l[i] * bottom;
            shape[i + 3] = l[i] * top;
            dshape[i][0] = dl[i][0] * bottom;
            dshape[i][1] = dl[i][1] * bottom;
            dshape[i][2] = -0.5 * l[i];
            dshape[i + 3][0] = dl[i][0] * top;
            dshape[i + 3][1] = dl[i][1] * top;
            dshape[i + 3][2] = 0.5 * l[i];
            for (j = 0; j < 2; ++j) {
                dshape[i + 3][j] = dl[i][j] * top;
            }
        }
    } else if (family == CCX_SHAPE_WEDGE15) {
        double l[3];
        double tri[6];
        double dtri[6][2];
        double mb = 0.5 * t * (t - 1.0);
        double mt = 0.5 * t * (t + 1.0);
        double mm = 1.0 - t * t;
        double dmb = t - 0.5;
        double dmt = t + 0.5;
        double dmm = -2.0 * t;
        double nb = 0.5 * (1.0 - t);
        double nt = 0.5 * (1.0 + t);
        int j;
        l[0] = 1.0 - r - s;
        l[1] = r;
        l[2] = s;
        tri[0] = l[0] * (2.0 * l[0] - 1.0);
        tri[1] = l[1] * (2.0 * l[1] - 1.0);
        tri[2] = l[2] * (2.0 * l[2] - 1.0);
        tri[3] = 4.0 * l[0] * l[1];
        tri[4] = 4.0 * l[1] * l[2];
        tri[5] = 4.0 * l[2] * l[0];
        dtri[0][0] = -(4.0 * l[0] - 1.0);
        dtri[0][1] = -(4.0 * l[0] - 1.0);
        dtri[1][0] = 4.0 * l[1] - 1.0;
        dtri[1][1] = 0.0;
        dtri[2][0] = 0.0;
        dtri[2][1] = 4.0 * l[2] - 1.0;
        dtri[3][0] = 4.0 * (l[0] - l[1]);
        dtri[3][1] = -4.0 * l[1];
        dtri[4][0] = 4.0 * l[2];
        dtri[4][1] = 4.0 * l[1];
        dtri[5][0] = -4.0 * l[2];
        dtri[5][1] = 4.0 * (l[0] - l[2]);
        for (i = 0; i < 3; ++i) {
            shape[i] = tri[i] * mb;
            shape[i + 3] = tri[i] * mt;
            dshape[i][0] = dtri[i][0] * mb;
            dshape[i][1] = dtri[i][1] * mb;
            dshape[i][2] = tri[i] * dmb;
            dshape[i + 3][0] = dtri[i][0] * mt;
            dshape[i + 3][1] = dtri[i][1] * mt;
            dshape[i + 3][2] = tri[i] * dmt;
        }
        for (i = 0; i < 3; ++i) {
            shape[i + 6] = tri[i + 3] * nb;
            shape[i + 9] = tri[i + 3] * nt;
            dshape[i + 6][0] = dtri[i + 3][0] * nb;
            dshape[i + 6][1] = dtri[i + 3][1] * nb;
            dshape[i + 6][2] = -0.5 * tri[i + 3];
            dshape[i + 9][0] = dtri[i + 3][0] * nt;
            dshape[i + 9][1] = dtri[i + 3][1] * nt;
            dshape[i + 9][2] = 0.5 * tri[i + 3];
        }
        for (i = 0; i < 3; ++i) {
            shape[i + 12] = tri[i] * mm;
            dshape[i + 12][0] = dtri[i][0] * mm;
            dshape[i + 12][1] = dtri[i][1] * mm;
            dshape[i + 12][2] = tri[i] * dmm;
        }
        (void)j;
    }
}

/*
 * 计算一维线单元形状函数及其导数，用于二维实体边压力积分。
 * node_count：2 或 3；r：[-1,1] 上的自然坐标；shape：输出形状函数；
 * dshape：输出对 r 的导数。
 */
void shape_function_line(int node_count, double r, double *shape,
                                double *dshape)
{
    memset(shape, 0, CCX_MAX_ELEMENT_NODES * sizeof(*shape));
    memset(dshape, 0, CCX_MAX_ELEMENT_NODES * sizeof(*dshape));
    if (node_count == 2) {
        shape[0] = 0.5 * (1.0 - r);
        shape[1] = 0.5 * (1.0 + r);
        dshape[0] = -0.5;
        dshape[1] = 0.5;
    } else {
        shape[0] = 0.5 * r * (r - 1.0);
        shape[1] = 0.5 * r * (r + 1.0);
        shape[2] = 1.0 - r * r;
        dshape[0] = r - 0.5;
        dshape[1] = r + 0.5;
        dshape[2] = -2.0 * r;
    }
}

/*
 * 计算三维 3x3 矩阵的行列式并求逆，用于等参映射导数变换。
 * matrix：按行存储的 3x3 矩阵；inverse：输出逆矩阵；singular：输出行列式。
 * 返回值：行列式绝对值大于阈值返回 1，否则返回 0。
 */
static int invert_3x3(const double matrix[9], double inverse[9],
                      double *determinant)
{
    double det;
    double inv_det;

    det = matrix[0] * (matrix[4] * matrix[8] - matrix[5] * matrix[7]) -
          matrix[1] * (matrix[3] * matrix[8] - matrix[5] * matrix[6]) +
          matrix[2] * (matrix[3] * matrix[7] - matrix[4] * matrix[6]);
    *determinant = det;
    if (fabs(det) <= CCX_MATRIX_SINGULAR_TOL) {
        return 0;
    }
    inv_det = 1.0 / det;
    inverse[0] = (matrix[4] * matrix[8] - matrix[5] * matrix[7]) * inv_det;
    inverse[1] = (matrix[2] * matrix[7] - matrix[1] * matrix[8]) * inv_det;
    inverse[2] = (matrix[1] * matrix[5] - matrix[2] * matrix[4]) * inv_det;
    inverse[3] = (matrix[5] * matrix[6] - matrix[3] * matrix[8]) * inv_det;
    inverse[4] = (matrix[0] * matrix[8] - matrix[2] * matrix[6]) * inv_det;
    inverse[5] = (matrix[2] * matrix[3] - matrix[0] * matrix[5]) * inv_det;
    inverse[6] = (matrix[3] * matrix[7] - matrix[4] * matrix[6]) * inv_det;
    inverse[7] = (matrix[1] * matrix[6] - matrix[0] * matrix[7]) * inv_det;
    inverse[8] = (matrix[0] * matrix[4] - matrix[1] * matrix[3]) * inv_det;
    return 1;
}

/*
 * 初始化实体单元几何对象并校验类型、节点数量和厚度。
 * type：单元类型；node_coordinates：节点整体坐标数组；node_count：节点数；
 * thickness：二维单元厚度，三维单元忽略；geometry：输出几何对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_geometry_init(CcxElementType type,
                            const double node_coordinates[][3], int node_count,
                            double thickness, CcxSolidGeometry *geometry,
                            CcxError *error)
{
    const CcxElementTypeInfo *info;
    int i;

    info = ccx_element_type_info(type);
    if (info == NULL || info->dimension < 2) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是支持的实体单元类型");
        return error->code;
    }
    if (node_count != info->node_count || node_coordinates == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "实体单元节点数量与类型不符");
        return error->code;
    }
    if (info->dimension == 2 && (!(thickness > 0.0) || !isfinite(thickness))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "二维实体单元厚度必须为正的有限数");
        return error->code;
    }
    memset(geometry, 0, sizeof(*geometry));
    geometry->type = type;
    geometry->info = info;
    geometry->node_count = node_count;
    geometry->dimension = info->dimension;
    geometry->dof_per_node = info->dof_per_node;
    geometry->thickness = (info->dimension == 2) ? thickness : 1.0;
    for (i = 0; i < 3; ++i) {
        geometry->material_rotation[i * 3 + i] = 1.0;
    }
    for (i = 0; i < node_count; ++i) {
        geometry->node_coordinates[i][0] = node_coordinates[i][0];
        geometry->node_coordinates[i][1] = node_coordinates[i][1];
        geometry->node_coordinates[i][2] = node_coordinates[i][2];
    }
    return CCX_OK;
}

/*
 * 为实体单元几何设置各节点总温度，供温度相关材料参数求值使用。
 * geometry：实体单元几何；nodal_temperature：节点温度数组；node_count：温度
 * 数组长度，必须等于几何节点数；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入为空、长度不符或温度非有限返回相应错误码。
 * 函数复制节点温度并置位温度定义标记，不修改节点坐标。
 */
int ccx_solid_geometry_set_temperature(CcxSolidGeometry *geometry,
                                       const double nodal_temperature[],
                                       int node_count, CcxError *error)
{
    int i;

    if (geometry == NULL || nodal_temperature == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体节点温度输入为空");
        return error->code;
    }
    if (node_count != geometry->node_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "实体节点温度数量与单元节点数不符");
        return error->code;
    }
    for (i = 0; i < node_count; ++i) {
        if (!isfinite(nodal_temperature[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "实体节点温度必须为有限数");
            return error->code;
        }
    }
    for (i = 0; i < node_count; ++i) {
        geometry->node_temperature[i] = nodal_temperature[i];
    }
    geometry->temperature_defined = 1;
    return CCX_OK;
}

/*
 * 为实体单元几何设置材料方向变换矩阵。
 * geometry：实体单元几何；axes：行主序 3x3 方向余弦，第 j 列为局部轴 j 在
 * 整体坐标中的单位向量；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入为空或方向余弦非有限返回相应错误码。
 * 函数复制方向余弦并置位材料方向标记；各向同性材料不使用该方向，各向异性
 * 和正交各向异性材料在形成整体刚度矩阵时按该方向旋转局部矩阵。
 */
int ccx_solid_geometry_set_orientation(CcxSolidGeometry *geometry,
                                       const double axes[9],
                                       CcxError *error)
{
    int i;

    if (geometry == NULL || axes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体材料方向输入为空");
        return error->code;
    }
    for (i = 0; i < 9; ++i) {
        if (!isfinite(axes[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "实体材料方向余弦必须为有限数");
            return error->code;
        }
        geometry->material_rotation[i] = axes[i];
    }
    geometry->material_rotation_defined = 1;
    return CCX_OK;
}

/*
 * 为实体单元几何设置圆柱坐标系材料方向轴定义。
 * geometry：实体单元几何；axis_origin：圆柱轴线上一点（整体坐标）；
 * axis_direction：圆柱轴向向量，函数内归一化；error：错误对象。
 * 返回值：成功返回 CCX_OK；输入为空、数据非有限、方向退化或已设置其他
 * 材料方向返回相应错误码。
 * 函数保存归一化轴向并置位圆柱方向标记；各积分点的局部径向、环向和
 * 轴向由 ccx_solid_orientation_axes_at 按该点整体坐标计算。
 */
int ccx_solid_geometry_set_cylindrical_orientation(
    CcxSolidGeometry *geometry, const double axis_origin[3],
    const double axis_direction[3], CcxError *error)
{
    double length;
    int i;

    if (geometry == NULL || axis_origin == NULL || axis_direction == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "圆柱材料方向输入为空");
        return error->code;
    }
    if (geometry->material_rotation_defined ||
        geometry->material_cylindrical_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "实体材料方向已经定义，不能重复设置");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(axis_origin[i]) || !isfinite(axis_direction[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "圆柱材料方向轴数据必须为有限数");
            return error->code;
        }
    }
    length = sqrt(axis_direction[0] * axis_direction[0] +
                  axis_direction[1] * axis_direction[1] +
                  axis_direction[2] * axis_direction[2]);
    if (!(length > 1.0e-12) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "圆柱材料方向轴向退化或长度为零");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        geometry->material_axis_origin[i] = axis_origin[i];
        geometry->material_axis_direction[i] = axis_direction[i] / length;
    }
    geometry->material_cylindrical_defined = 1;
    return CCX_OK;
}

/*
 * 计算给定整体坐标点处的材料方向正交基。
 * geometry：实体单元几何；point：整体坐标；axes：输出行主序 3x3 方向余弦，
 * 第 j 列为局部轴 j 在整体坐标中的单位向量；error：错误对象。
 * 返回值：成功返回 CCX_OK；输入为空或非有限、圆柱方向缺少坐标返回相应
 * 错误码；点在圆柱轴上或离轴不足 1e-10 时按旧程序选取与轴向垂直的任意
 * 单位向量作为局部 1 轴，局部 2 轴由 e3 叉乘 e1 得到。
 * 矩形方向直接返回 geometry->material_rotation；圆柱方向的局部 1、2、3 轴
 * 依次为径向、环向、轴向，径向取从轴上原点指向该点的向量在垂直于轴向
 * 平面上的投影并归一化，轴向由轴定义归一化得到。
 */
int ccx_solid_orientation_axes_at(const CcxSolidGeometry *geometry,
                                  const double point[3], double axes[9],
                                  CcxError *error)
{
    double e1[3];
    double e2[3];
    double e3[3];
    double offset[3];
    double dot;
    double length;
    int j;

    if (geometry == NULL || point == NULL || axes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体材料方向按点查询输入为空");
        return error->code;
    }
    if (!geometry->material_cylindrical_defined) {
        for (j = 0; j < 9; ++j) {
            axes[j] = geometry->material_rotation[j];
        }
        return CCX_OK;
    }
    for (j = 0; j < 3; ++j) {
        if (!isfinite(point[j])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "圆柱材料方向查询点坐标必须为有限数");
            return error->code;
        }
        e3[j] = geometry->material_axis_direction[j];
        offset[j] = point[j] - geometry->material_axis_origin[j];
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
    if (!(length > 1.0e-12) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "圆柱材料方向径向基退化");
        return error->code;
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
    return CCX_OK;
}

/*
 * 在指定自然坐标点计算形状函数、自然/整体导数及雅可比行列式。
 * geometry：实体单元几何；point：积分点；shape：输出形状信息；error：错误对象。
 * 返回值：成功返回 CCX_OK，雅可比非正或无效返回 CCX_ERR_MODEL。
 */
int ccx_solid_shape_evaluate(const CcxSolidGeometry *geometry,
                             const CcxQuadraturePoint *point,
                             CcxSolidShape *shape, CcxError *error)
{
    double matrix[9];
    double inverse[9];
    double determinant;
    double r = point->natural[0];
    double s = point->natural[1];
    double t = point->natural[2];
    double a11;
    double a12;
    double a21;
    double a22;
    double inv_det;
    int i;
    int axis;

    memset(shape, 0, sizeof(*shape));
    if (geometry->dimension == 2) {
        if (geometry->info->family == CCX_SHAPE_QUAD4 ||
            geometry->info->family == CCX_SHAPE_QUAD8) {
            shape_function_2d(geometry->info->family, geometry->node_count,
                              r, s, shape->shape, shape->derivative_natural);
        } else {
            shape_function_2d(geometry->info->family, geometry->node_count,
                              r, s, shape->shape, shape->derivative_natural);
        }
        a11 = 0.0;
        a12 = 0.0;
        a21 = 0.0;
        a22 = 0.0;
        for (i = 0; i < geometry->node_count; ++i) {
            a11 += shape->derivative_natural[i][0] *
                   geometry->node_coordinates[i][0];
            a12 += shape->derivative_natural[i][0] *
                   geometry->node_coordinates[i][1];
            a21 += shape->derivative_natural[i][1] *
                   geometry->node_coordinates[i][0];
            a22 += shape->derivative_natural[i][1] *
                   geometry->node_coordinates[i][1];
        }
        determinant = a11 * a22 - a12 * a21;
        if (!(determinant > CCX_MATRIX_SINGULAR_TOL)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "二维实体单元雅可比行列式非正");
            return error->code;
        }
        inv_det = 1.0 / determinant;
        shape->jacobian_det = determinant;
        for (i = 0; i < geometry->node_count; ++i) {
            shape->derivative_global[i][0] =
                (a22 * shape->derivative_natural[i][0] -
                 a12 * shape->derivative_natural[i][1]) * inv_det;
            shape->derivative_global[i][1] =
                (-a21 * shape->derivative_natural[i][0] +
                 a11 * shape->derivative_natural[i][1]) * inv_det;
        }
    } else if (geometry->dimension == 3) {
        shape_function_3d(geometry->info->family, geometry->node_count,
                          r, s, t, shape->shape, shape->derivative_natural);
        memset(matrix, 0, sizeof(matrix));
        for (i = 0; i < geometry->node_count; ++i) {
            for (axis = 0; axis < 3; ++axis) {
                matrix[axis * 3 + 0] += shape->derivative_natural[i][axis] *
                                        geometry->node_coordinates[i][0];
                matrix[axis * 3 + 1] += shape->derivative_natural[i][axis] *
                                        geometry->node_coordinates[i][1];
                matrix[axis * 3 + 2] += shape->derivative_natural[i][axis] *
                                        geometry->node_coordinates[i][2];
            }
        }
        if (!invert_3x3(matrix, inverse, &determinant) || determinant <= 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "三维实体单元雅可比行列式非正");
            return error->code;
        }
        shape->jacobian_det = determinant;
        for (i = 0; i < geometry->node_count; ++i) {
            for (axis = 0; axis < 3; ++axis) {
                shape->derivative_global[i][axis] =
                    inverse[axis * 3 + 0] *
                        shape->derivative_natural[i][0] +
                    inverse[axis * 3 + 1] *
                        shape->derivative_natural[i][1] +
                    inverse[axis * 3 + 2] *
                        shape->derivative_natural[i][2];
            }
        }
    } else {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体形状函数维数无效");
        return error->code;
    }
    return CCX_OK;
}
