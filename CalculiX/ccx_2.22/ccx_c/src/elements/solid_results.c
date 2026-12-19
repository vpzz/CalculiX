/*
 * 实体单元：solid_results 源文件。
 */

#include "solid_internal.h"

/*
 * 计算实体单元全部积分点的总应变、机械应变和应力，并可扣除初始塑性应变
 * 或叠加初始残余应力。
 * geometry：实体单元几何；material：线弹性材料；nodal_displacement：节点位移；
 * nodal_temperature_change：节点温差；initial_plastic_strain：按积分点顺序
 * 排列的六分量初始塑性应变数组，允许为 NULL；initial_stress：按积分点顺序
 * 排列的六分量初始残余应力数组，允许为 NULL；points：输出积分点结果数组；
 * point_capacity：输出数组容量；point_count：输出实际积分点数；error：错误
 * 对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 机械应变定义为总应变减热应变再减初始塑性应变，应力由该机械应变经材料
 * 矩阵计算后叠加初始残余应力；总应变与热应变本身保持不变。
 */
static int solid_integration_results_common(
    const CcxSolidGeometry *geometry, const CcxMaterial *material,
    const double nodal_displacement[],
    const double nodal_temperature_change[],
    const double *initial_plastic_strain, const double *initial_stress,
    CcxSolidPointResult *points, int point_capacity, int *point_count,
    CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    CcxSolidPointResult *result;
    double d_matrix[36];
    double full_matrix[36];
    double b_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double thermal_strain[CCX_SOLID_COMPONENTS];
    double mechanical_strain[CCX_SOLID_COMPONENTS];
    double delta_temperature;
    double shape_temperature;
    double point_temperature;
    double point_poisson;
    CcxMaterial resolved_material;
    double volume_weight = 0.0;
    double radius = 0.0;
    double point_coordinates[3];
    int dof_count;
    int point;
    int i;
    int j;
    int status;
    int plane_strain;

    if (geometry == NULL || material == NULL || nodal_displacement == NULL ||
        points == NULL || point_count == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体积分结果输入为空");
        return error->code;
    }
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL || rule->point_count > point_capacity) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体积分结果容量不足");
        return error->code;
    }
    plane_strain = solid_plane_strain_type(geometry->type);
    dof_count = geometry->node_count * geometry->dof_per_node;
    for (point = 0; point < rule->point_count; ++point) {
        result = &points[point];
        memset(result, 0, sizeof(*result));
        result->natural[0] = rule->points[point].natural[0];
        result->natural[1] = rule->points[point].natural[1];
        result->natural[2] = rule->points[point].natural[2];
        result->weight = rule->points[point].weight;
        status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &volume_weight, &radius, error);
        if (status != CCX_OK) {
            return status;
        }
        point_temperature = solid_point_temperature(geometry, &shape, point);
        solid_point_coordinates(geometry, &shape, point_coordinates);
        status = solid_material_matrix(geometry, material, point_temperature,
                                       point_coordinates, d_matrix, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_material_resolve_temperature(
            material, point_temperature, &resolved_material, error);
        if (status != CCX_OK) {
            return status;
        }
        point_poisson = resolved_material.poisson;
        build_b_matrix(geometry, &shape, radius, b_matrix);
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            result->strain[i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                result->strain[i] += b_matrix[i][j] * nodal_displacement[j];
            }
        }
        delta_temperature = 0.0;
        if (nodal_temperature_change != NULL) {
            delta_temperature = solid_point_temperature_values(
                geometry, &shape, point, nodal_temperature_change);
        }
        if (material->expansion_temperature_dependent &&
            !geometry->temperature_defined && delta_temperature != 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度相关热膨胀需要设置实体节点温度");
            return error->code;
        }
        status = solid_point_thermal_strain(
            geometry, material, point_temperature, delta_temperature,
            point_coordinates, thermal_strain, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            mechanical_strain[i] = result->strain[i] - thermal_strain[i];
            if (initial_plastic_strain != NULL) {
                mechanical_strain[i] -=
                    initial_plastic_strain[point * CCX_SOLID_COMPONENTS + i];
            }
            result->mechanical_strain[i] = mechanical_strain[i];
        }
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            result->stress[i] = 0.0;
            for (j = 0; j < CCX_SOLID_COMPONENTS; ++j) {
                result->stress[i] +=
                    d_matrix[i * CCX_SOLID_COMPONENTS + j] *
                    mechanical_strain[j];
            }
            if (initial_stress != NULL) {
                result->stress[i] +=
                    initial_stress[point * CCX_SOLID_COMPONENTS + i];
            }
        }
        if (geometry->dimension == 2 && !plane_strain &&
            !ccx_element_type_is_axisymmetric(geometry->type)) {
            shape_temperature = thermal_strain[2];
            if (ccx_material_is_anisotropic_elastic(material)) {
                double in_plane_strain[3];
                double out_of_plane_strain = 0.0;

                in_plane_strain[0] = mechanical_strain[0];
                in_plane_strain[1] = mechanical_strain[1];
                in_plane_strain[2] = mechanical_strain[3];
                status = solid_material_full_matrix(
                    geometry, material, point_temperature,
                    point_coordinates, full_matrix, error);
                if (status != CCX_OK) {
                    return status;
                }
                status = ccx_elastic_matrix_plane_stress_ezz(
                    full_matrix, in_plane_strain,
                    &out_of_plane_strain, error);
                if (status != CCX_OK) {
                    return status;
                }
                result->strain[2] =
                    out_of_plane_strain + shape_temperature;
            } else {
                double mechanical_ezz =
                    -point_poisson / (1.0 - point_poisson) *
                    (mechanical_strain[0] + mechanical_strain[1]);
                result->strain[2] = mechanical_ezz + shape_temperature;
            }
            result->stress[2] = 0.0;
            result->mechanical_strain[2] =
                result->strain[2] - shape_temperature;
        }
    }
    *point_count = rule->point_count;
    return CCX_OK;
}

/*
 * 计算实体单元全部积分点的总应变、机械应变和应力，并扣除积分点初始
 * 塑性应变。
 * geometry：实体单元几何；material：线弹性材料；nodal_displacement：节点位移；
 * nodal_temperature_change：节点温差；initial_plastic_strain：按积分点顺序
 * 排列的六分量初始塑性应变数组；points：输出积分点结果数组；
 * point_capacity：输出数组容量；point_count：输出实际积分点数；error：错误
 * 对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_integration_results_initial_strain(
    const CcxSolidGeometry *geometry, const CcxMaterial *material,
    const double nodal_displacement[],
    const double nodal_temperature_change[],
    const double *initial_plastic_strain, CcxSolidPointResult *points,
    int point_capacity, int *point_count, CcxError *error)
{
    return solid_integration_results_common(
        geometry, material, nodal_displacement, nodal_temperature_change,
        initial_plastic_strain, NULL, points, point_capacity, point_count,
        error);
}

/*
 * 计算三维实体单元全部积分点的总应变、机械应变和应力，并叠加积分点
 * 初始残余应力。
 * geometry：三维实体单元几何；material：线弹性材料；nodal_displacement：
 * 节点位移；nodal_temperature_change：节点温差；initial_stress：按积分点
 * 顺序排列的六分量初始应力数组；points：输出积分点结果数组；
 * point_capacity：输出数组容量；point_count：输出实际积分点数；error：错误
 * 对象。
 * 返回值：成功返回 CCX_OK；输入无效、非三维几何、容量不足或求值失败返回
 * 相应错误码。
 */
int ccx_solid_integration_results_initial_stress(
    const CcxSolidGeometry *geometry, const CcxMaterial *material,
    const double nodal_displacement[],
    const double nodal_temperature_change[],
    const double *initial_stress, CcxSolidPointResult *points,
    int point_capacity, int *point_count, CcxError *error)
{
    if (geometry == NULL || initial_stress == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "初始应力结果输入为空");
        return error->code;
    }
    if (geometry->dimension != 3) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始应力结果仅支持三维实体单元");
        return error->code;
    }
    return solid_integration_results_common(
        geometry, material, nodal_displacement, nodal_temperature_change,
        NULL, initial_stress, points, point_capacity, point_count, error);
}

/*
 * 计算实体单元全部积分点的总应变和应力（无初始塑性应变）。
 * geometry：实体单元几何；material：线弹性材料；nodal_displacement：节点位移；
 * nodal_temperature_change：节点温差；points：输出积分点结果数组；
 * point_capacity：输出数组容量；point_count：输出实际积分点数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_integration_results(const CcxSolidGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double nodal_displacement[],
                                  const double nodal_temperature_change[],
                                  CcxSolidPointResult *points, int point_capacity,
                                  int *point_count, CcxError *error)
{
    return solid_integration_results_common(
        geometry, material, nodal_displacement, nodal_temperature_change,
        NULL, NULL, points, point_capacity, point_count, error);
}

/*
 * 计算实体单元各积分点的参考构型体积积分权重和单元总体积。
 * geometry：实体单元几何；weights：输出各积分点体积权重数组；
 * point_capacity：weights 容量；point_count：输出实际积分点数；
 * volume：输出单元总体积（二维含厚度/轴对称 2*pi*r）；error：错误对象。
 * 返回值：成功返回 CCX_OK，形状或积分测度失败返回相应错误码。
 */
int ccx_solid_integration_weights(const CcxSolidGeometry *geometry,
                                  double *weights, int point_capacity,
                                  int *point_count, double *volume,
                                  CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double total = 0.0;
    int point;
    int status;

    if (geometry == NULL || weights == NULL || point_count == NULL ||
        volume == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体体积积分输入为空");
        return error->code;
    }
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL || rule->point_count > point_capacity) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体积分权重容量不足");
        return error->code;
    }
    for (point = 0; point < rule->point_count; ++point) {
        double volume_weight = 0.0;
        double radius = 0.0;

        status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &volume_weight, &radius, error);
        if (status != CCX_OK) {
            return status;
        }
        weights[point] = volume_weight;
        total += volume_weight;
    }
    *point_count = rule->point_count;
    *volume = total;
    return CCX_OK;
}

/*
 * 返回形状函数族各节点的自然坐标。
 * family：形状函数族；node：节点序号；natural：输出三个自然坐标。
 * 返回值：有效返回 1，无效返回 0。
 */
static int node_natural_coordinates(CcxShapeFamily family, int node,
                                    double natural[3])
{
    const double (*table)[3] = NULL;
    int count = 0;

    switch (family) {
    case CCX_SHAPE_TRI3:
        table = tri3_node_natural;
        count = 3;
        break;
    case CCX_SHAPE_QUAD4:
        table = quad4_node_natural;
        count = 4;
        break;
    case CCX_SHAPE_TRI6:
        table = tri6_node_natural;
        count = 6;
        break;
    case CCX_SHAPE_QUAD8:
        table = quad8_node_natural;
        count = 8;
        break;
    case CCX_SHAPE_TET4:
        table = tet4_node_natural;
        count = 4;
        break;
    case CCX_SHAPE_HEX8:
        table = hex8_node_natural;
        count = 8;
        break;
    case CCX_SHAPE_TET10:
        table = tet10_node_natural;
        count = 10;
        break;
    case CCX_SHAPE_HEX20:
        table = hex20_node_natural;
        count = 20;
        break;
    case CCX_SHAPE_WEDGE6:
        table = wedge6_node_natural;
        count = 6;
        break;
    case CCX_SHAPE_WEDGE15:
        table = wedge15_node_natural;
        count = 15;
        break;
    default:
        return 0;
    }
    if (node < 0 || node >= count) {
        return 0;
    }
    natural[0] = table[node][0];
    natural[1] = table[node][1];
    natural[2] = table[node][2];
    return 1;
}

/*
 * 计算应力/应变外推所用的自然坐标多项式基函数。
 * family：形状函数族；natural：自然坐标；basis：输出基函数值。
 * 返回值：基函数项数；不支持的类型返回 0。
 */
static int polynomial_basis(CcxShapeFamily family, const double natural[3],
                            double basis[27])
{
    double r = natural[0];
    double s = natural[1];
    double t = natural[2];
    int count = 0;
    int a;
    int b;
    int c;

    if (family == CCX_SHAPE_TRI3 || family == CCX_SHAPE_TET4) {
        basis[0] = 1.0;
        return 1;
    }
    if (family == CCX_SHAPE_TRI6) {
        basis[0] = 1.0;
        basis[1] = r;
        basis[2] = s;
        return 3;
    }
    if (family == CCX_SHAPE_TET10) {
        basis[0] = 1.0;
        basis[1] = r;
        basis[2] = s;
        basis[3] = t;
        return 4;
    }
    if (family == CCX_SHAPE_QUAD4) {
        for (a = 0; a <= 1; ++a) {
            for (b = 0; b <= 1; ++b) {
                basis[count++] = pow(r, (double)a) * pow(s, (double)b);
            }
        }
        return count;
    }
    if (family == CCX_SHAPE_QUAD8) {
        for (a = 0; a <= 2; ++a) {
            for (b = 0; b <= 2; ++b) {
                basis[count++] = pow(r, (double)a) * pow(s, (double)b);
            }
        }
        return count;
    }
    if (family == CCX_SHAPE_HEX8) {
        for (a = 0; a <= 1; ++a) {
            for (b = 0; b <= 1; ++b) {
                for (c = 0; c <= 1; ++c) {
                    basis[count++] = pow(r, (double)a) * pow(s, (double)b) *
                                     pow(t, (double)c);
                }
            }
        }
        return count;
    }
    if (family == CCX_SHAPE_HEX20) {
        for (a = 0; a <= 2; ++a) {
            for (b = 0; b <= 2; ++b) {
                for (c = 0; c <= 2; ++c) {
                    basis[count++] = pow(r, (double)a) * pow(s, (double)b) *
                                     pow(t, (double)c);
                }
            }
        }
        return count;
    }
    if (family == CCX_SHAPE_WEDGE6) {
        basis[0] = 1.0;
        basis[1] = r;
        basis[2] = s;
        basis[3] = t;
        return 4;
    }
    if (family == CCX_SHAPE_WEDGE15) {
        basis[0] = 1.0;
        basis[1] = r;
        basis[2] = s;
        basis[3] = r * r;
        basis[4] = s * s;
        basis[5] = r * s;
        basis[6] = t;
        basis[7] = r * t;
        basis[8] = s * t;
        return 9;
    }
    return 0;
}

/*
 * 用高斯-约当消元求小规模方阵逆矩阵。
 * matrix：输入方阵，按行存储；size：矩阵阶数；inverse：输出逆矩阵；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，奇异或分配失败返回相应错误码。
 */
static int invert_square(const double *matrix, int size, double *inverse,
                         CcxError *error)
{
    double *augmented;
    double *row_i;
    double *row_pivot;
    double pivot;
    double factor;
    double temp;
    int i;
    int j;
    int k;
    int pivot_row;

    augmented = (double *)calloc((size_t)size * (size_t)(2 * size),
                                 sizeof(*augmented));
    if (augmented == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配外推矩阵失败");
        return error->code;
    }
    for (i = 0; i < size; ++i) {
        for (j = 0; j < size; ++j) {
            augmented[i * (2 * size) + j] = matrix[i * size + j];
        }
        augmented[i * (2 * size) + size + i] = 1.0;
    }
    for (k = 0; k < size; ++k) {
        pivot_row = k;
        for (i = k + 1; i < size; ++i) {
            if (fabs(augmented[i * (2 * size) + k]) >
                fabs(augmented[pivot_row * (2 * size) + k])) {
                pivot_row = i;
            }
        }
        pivot = augmented[pivot_row * (2 * size) + k];
        if (fabs(pivot) <= CCX_MATRIX_SINGULAR_TOL) {
            free(augmented);
            ccx_error_set(error, CCX_ERR_MODEL, 0, "积分点外推矩阵奇异");
            return error->code;
        }
        if (pivot_row != k) {
            for (j = 0; j < 2 * size; ++j) {
                temp = augmented[k * (2 * size) + j];
                augmented[k * (2 * size) + j] =
                    augmented[pivot_row * (2 * size) + j];
                augmented[pivot_row * (2 * size) + j] = temp;
            }
        }
        row_pivot = &augmented[k * (2 * size)];
        for (j = 0; j < 2 * size; ++j) {
            row_pivot[j] /= pivot;
        }
        for (i = 0; i < size; ++i) {
            if (i == k) {
                continue;
            }
            factor = augmented[i * (2 * size) + k];
            if (factor == 0.0) {
                continue;
            }
            row_i = &augmented[i * (2 * size)];
            for (j = 0; j < 2 * size; ++j) {
                row_i[j] -= factor * row_pivot[j];
            }
        }
    }
    for (i = 0; i < size; ++i) {
        for (j = 0; j < size; ++j) {
            inverse[i * size + j] =
                augmented[i * (2 * size) + size + j];
        }
    }
    free(augmented);
    return CCX_OK;
}

/*
 * 选择节点外推所用的多项式基函数族。
 * geometry：实体单元几何。C3D20R 虽使用 20 节点形状函数族，但只有 8 个减缩
 * 积分点，因此外推基函数采用与 HEX8 相同的 8 项三线性基；其他类型沿用形状
 * 函数族。CAX8R、CPS8R 和 CPE8R 使用 8 节点形状函数族但只有 4 个 2x2
 * 积分点，外推基函数采用与 QUAD4 相同的 4 项双线性基。返回值：用于多项式
 * 基函数的形状函数族。
 */
static CcxShapeFamily extrapolation_basis_family(
    const CcxSolidGeometry *geometry)
{
    if (geometry->type == CCX_ELEMENT_C3D20R) {
        return CCX_SHAPE_HEX8;
    }
    if (geometry->type == CCX_ELEMENT_CAX8R ||
        geometry->type == CCX_ELEMENT_CPS8R ||
        geometry->type == CCX_ELEMENT_CPE8R) {
        return CCX_SHAPE_QUAD4;
    }
    return geometry->info->family;
}

/*
 * 把积分点结果按形状函数族外推到单元节点并输出节点值。
 * geometry：实体单元几何；point_values：按积分点连续存放的多分量结果；
 * point_count：积分点数量；nodal_results：输出节点结果；component_count：分量数；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_extrapolate_to_nodes(const CcxSolidGeometry *geometry,
                                   const double *point_values, int point_count,
                                   double *nodal_results, int component_count,
                                   CcxError *error)
{
    const CcxQuadratureRule *rule;
    double *vandermonde = NULL;
    double *normal = NULL;
    double *inverse = NULL;
    double *tmp = NULL;
    double *weights = NULL;
    double basis[27];
    double node_basis[27];
    double natural[3];
    int basis_count;
    int i;
    int j;
    int k;
    int l;
    int component;
    int status;
    int extrapolation_nodes;
    CcxShapeFamily basis_family;

    if (geometry == NULL || point_values == NULL || nodal_results == NULL ||
        point_count <= 0 || component_count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点外推输入无效");
        return error->code;
    }
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL || rule->point_count != point_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点外推积分点数量不符");
        return error->code;
    }
    if (point_count == 1) {
        memset(nodal_results, 0,
               (size_t)geometry->node_count * (size_t)component_count *
                   sizeof(*nodal_results));
        for (i = 0; i < geometry->node_count; ++i) {
            for (component = 0; component < component_count; ++component) {
                nodal_results[(size_t)i * (size_t)component_count +
                              (size_t)component] =
                    point_values[component];
            }
        }
        return CCX_OK;
    }
    natural[0] = 0.0;
    natural[1] = 0.0;
    natural[2] = 0.0;
    basis_family = extrapolation_basis_family(geometry);
    basis_count = polynomial_basis(basis_family, natural, basis);
    if (basis_count <= 0 || basis_count > point_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点外推基函数数量不符");
        return error->code;
    }
    vandermonde = (double *)calloc((size_t)point_count * (size_t)basis_count,
                                   sizeof(*vandermonde));
    normal = (double *)calloc((size_t)basis_count * (size_t)basis_count,
                              sizeof(*normal));
    inverse = (double *)calloc((size_t)basis_count * (size_t)basis_count,
                               sizeof(*inverse));
    tmp = (double *)calloc((size_t)basis_count, sizeof(*tmp));
    weights = (double *)calloc((size_t)point_count, sizeof(*weights));
    if (vandermonde == NULL || normal == NULL || inverse == NULL ||
        tmp == NULL || weights == NULL) {
        free(vandermonde);
        free(normal);
        free(inverse);
        free(tmp);
        free(weights);
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配节点外推数组失败");
        return error->code;
    }
    for (i = 0; i < point_count; ++i) {
        polynomial_basis(basis_family, rule->points[i].natural, basis);
        for (j = 0; j < basis_count; ++j) {
            vandermonde[i * basis_count + j] = basis[j];
        }
    }
    for (i = 0; i < point_count; ++i) {
        for (j = 0; j < basis_count; ++j) {
            for (k = 0; k < basis_count; ++k) {
                normal[j * basis_count + k] +=
                    vandermonde[i * basis_count + j] *
                    vandermonde[i * basis_count + k];
            }
        }
    }
    status = invert_square(normal, basis_count, inverse, error);
    if (status != CCX_OK) {
        free(vandermonde);
        free(normal);
        free(inverse);
        free(tmp);
        free(weights);
        return status;
    }
    memset(nodal_results, 0,
           (size_t)geometry->node_count * (size_t)component_count *
               sizeof(*nodal_results));
    /*
     * C3D8I 的积分点结果只外推到 8 个角节点，3 个内部不协调模式节点
     * 与旧程序 extrapolate 一致保持零值且不参与节点平均输出。
     */
    extrapolation_nodes = (geometry->type == CCX_ELEMENT_C3D8I)
                              ? 8
                              : geometry->node_count;
    for (i = 0; i < extrapolation_nodes; ++i) {
        if (!node_natural_coordinates(geometry->info->family, i, natural)) {
            free(vandermonde);
            free(normal);
            free(inverse);
            free(tmp);
            free(weights);
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点自然坐标表无效");
            return error->code;
        }
        polynomial_basis(basis_family, natural, node_basis);
        for (l = 0; l < basis_count; ++l) {
            tmp[l] = 0.0;
            for (k = 0; k < basis_count; ++k) {
                tmp[l] += node_basis[k] * inverse[k * basis_count + l];
            }
        }
        for (j = 0; j < point_count; ++j) {
            weights[j] = 0.0;
            for (l = 0; l < basis_count; ++l) {
                weights[j] += tmp[l] * vandermonde[j * basis_count + l];
            }
        }
        for (component = 0; component < component_count; ++component) {
            for (j = 0; j < point_count; ++j) {
                nodal_results[i * component_count + component] +=
                    weights[j] * point_values[j * component_count + component];
            }
        }
    }
    free(vandermonde);
    free(normal);
    free(inverse);
    free(tmp);
    free(weights);
    return CCX_OK;
}
