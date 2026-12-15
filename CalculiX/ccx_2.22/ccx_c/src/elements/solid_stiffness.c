/*
 * 实体单元：solid_stiffness 源文件。
 */

#include "solid_internal.h"

/*
 * 形成当前积分点的应变-位移矩阵 B，列顺序按节点自由度排列。
 * geometry：实体单元几何；shape：形状函数；radius：当前积分点的轴对称半径，
 * 非轴对称单元不使用；b_matrix：输出 6x60 矩阵。
 * 轴对称单元把 z 分量作为环向应变，B[2][径向自由度] = N/r。
 */
void build_b_matrix(const CcxSolidGeometry *geometry,
                           const CcxSolidShape *shape,
                           double radius,
                           double b_matrix[CCX_SOLID_COMPONENTS]
                                           [CCX_MAX_ELEMENT_DOFS])
{
    int node;
    int col;
    int axisymmetric = ccx_element_type_is_axisymmetric(geometry->type);

    memset(b_matrix, 0,
           CCX_SOLID_COMPONENTS * CCX_MAX_ELEMENT_DOFS * sizeof(**b_matrix));
    for (node = 0; node < geometry->node_count; ++node) {
        if (geometry->dimension == 2) {
            col = node * 2;
            b_matrix[0][col] = shape->derivative_global[node][0];
            b_matrix[1][col + 1] = shape->derivative_global[node][1];
            b_matrix[3][col] = shape->derivative_global[node][1];
            b_matrix[3][col + 1] = shape->derivative_global[node][0];
            if (axisymmetric) {
                b_matrix[2][col] = shape->shape[node] / radius;
            }
        } else {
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
}

/*
 * 计算实体单元整体刚度矩阵。
 * geometry：实体单元几何；material：线弹性材料；stiffness：输出 dof*dof 扁平矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_stiffness(const CcxSolidGeometry *geometry,
                        const CcxMaterial *material, double *stiffness,
                        CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double d_matrix[36];
    double b_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double db_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double volume_weight;
    double radius = 0.0;
    double point_coordinates[3];
    double value;
    int dof_count;
    int point;
    int i;
    int j;
    int k;
    int status;

    if (geometry == NULL || material == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体刚度输入为空");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(stiffness, 0, (size_t)dof_count * (size_t)dof_count *
                             sizeof(*stiffness));
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    for (point = 0; point < rule->point_count; ++point) {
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
        solid_point_coordinates(geometry, &shape, point_coordinates);
        status = solid_material_matrix(
            geometry, material, solid_point_temperature(geometry, &shape),
            point_coordinates, d_matrix, error);
        if (status != CCX_OK) {
            return status;
        }
        build_b_matrix(geometry, &shape, radius, b_matrix);
        memset(db_matrix, 0, sizeof(db_matrix));
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            for (j = 0; j < dof_count; ++j) {
                value = 0.0;
                for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                    value += d_matrix[i * CCX_SOLID_COMPONENTS + k] *
                             b_matrix[k][j];
                }
                db_matrix[i][j] = value;
            }
        }
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                value = 0.0;
                for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                    value += b_matrix[k][i] * db_matrix[k][j];
                }
                stiffness[(size_t)i * (size_t)dof_count + (size_t)j] +=
                    value * volume_weight;
            }
        }
    }
    return solid_hourglass_accumulate(geometry, material, stiffness, error);
}

/*
 * 计算实体单元的一致质量矩阵。
 * geometry：实体几何；material：含密度的材料；mass：输出 dof*dof 扁平矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，缺少密度或积分失败返回错误码。
 */
int ccx_solid_mass(const CcxSolidGeometry *geometry,
                   const CcxMaterial *material, double *mass,
                   CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double weight;
    int dof_count;
    int point;
    int i;
    int j;
    int component;
    int status;

    if (geometry == NULL || material == NULL || mass == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体质量矩阵输入为空");
        return error->code;
    }
    if (!material->density_defined || !(material->density > 0.0) ||
        !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "质量矩阵需要材料定义正的 *DENSITY：%s",
                      material->name);
        return error->code;
    }
    rule = solid_load_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(mass, 0, (size_t)dof_count * (size_t)dof_count * sizeof(*mass));
    for (point = 0; point < rule->point_count; ++point) {
        status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &weight, NULL, error);
        if (status != CCX_OK) {
            return status;
        }
        weight *= material->density;
        for (i = 0; i < geometry->node_count; ++i) {
            for (j = 0; j < geometry->node_count; ++j) {
                for (component = 0; component < geometry->dof_per_node;
                     ++component) {
                    mass[(size_t)(i * geometry->dof_per_node + component) *
                             (size_t)dof_count +
                         (size_t)(j * geometry->dof_per_node + component)] +=
                        weight * shape.shape[i] * shape.shape[j];
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算实体单元由当前应力产生的初始应力刚度矩阵。
 * geometry：实体几何；point_stresses：按积分点顺序排列的六分量整体应力；
 * point_count：应力积分点数量；stiffness：输出 dof*dof 扁平矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，输入或积分失败返回错误码。
 */
int ccx_solid_geometric_stiffness(const CcxSolidGeometry *geometry,
                                  const double *point_stresses,
                                  int point_count, double *stiffness,
                                  CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double stress_matrix[3][3];
    double axisym_stress[3][3];
    double axisym_gradient[CCX_MAX_ELEMENT_NODES][2][3];
    double radius = 0.0;
    double value;
    double weight;
    int dof_count;
    int point;
    int i;
    int j;
    int p;
    int q;
    int a;
    int b;
    int status;
    int component;

    if (geometry == NULL || point_stresses == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体几何刚度输入为空");
        return error->code;
    }
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    if (point_count != rule->point_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体应力积分点数量与单元不符");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(stiffness, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*stiffness));
    for (point = 0; point < point_count; ++point) {
        const double *stress = &point_stresses[(size_t)point * 6];
        status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &weight, &radius, error);
        if (status != CCX_OK) {
            return status;
        }
        if (ccx_element_type_is_axisymmetric(geometry->type)) {
            memset(axisym_stress, 0, sizeof(axisym_stress));
            axisym_stress[0][0] = stress[0];
            axisym_stress[1][1] = stress[2];
            axisym_stress[2][2] = stress[1];
            axisym_stress[0][2] = stress[3];
            axisym_stress[2][0] = stress[3];
            for (a = 0; a < geometry->node_count; ++a) {
                axisym_gradient[a][0][0] = shape.derivative_global[a][0];
                axisym_gradient[a][0][1] = shape.shape[a] / radius;
                axisym_gradient[a][0][2] = shape.derivative_global[a][1];
                axisym_gradient[a][1][0] = shape.derivative_global[a][0];
                axisym_gradient[a][1][1] = 0.0;
                axisym_gradient[a][1][2] = shape.derivative_global[a][1];
            }
            for (a = 0; a < geometry->node_count; ++a) {
                for (b = 0; b < geometry->node_count; ++b) {
                    for (component = 0; component < 2; ++component) {
                        value = 0.0;
                        for (p = 0; p < 3; ++p) {
                            for (q = 0; q < 3; ++q) {
                                value += axisym_gradient[a][component][p] *
                                         axisym_stress[p][q] *
                                         axisym_gradient[b][component][q];
                            }
                        }
                        stiffness[(size_t)(a * geometry->dof_per_node +
                                          component) *
                                      (size_t)dof_count +
                                  (size_t)(b * geometry->dof_per_node +
                                           component)] += value * weight;
                    }
                }
            }
            continue;
        }
        stress_matrix[0][0] = stress[0];
        stress_matrix[1][1] = stress[1];
        stress_matrix[2][2] = stress[2];
        stress_matrix[0][1] = stress[3];
        stress_matrix[1][0] = stress[3];
        stress_matrix[0][2] = stress[4];
        stress_matrix[2][0] = stress[4];
        stress_matrix[1][2] = stress[5];
        stress_matrix[2][1] = stress[5];
        for (a = 0; a < geometry->node_count; ++a) {
            for (b = 0; b < geometry->node_count; ++b) {
                value = 0.0;
                for (p = 0; p < geometry->dimension; ++p) {
                    for (q = 0; q < geometry->dimension; ++q) {
                        value += shape.derivative_global[a][p] *
                                 stress_matrix[p][q] *
                                 shape.derivative_global[b][q];
                    }
                }
                for (i = 0; i < geometry->dof_per_node; ++i) {
                    for (j = 0; j < geometry->dof_per_node; ++j) {
                        if (i == j) {
                            stiffness[(size_t)(a * geometry->dof_per_node + i) *
                                          (size_t)dof_count +
                                      (size_t)(b * geometry->dof_per_node + j)] +=
                                value * weight;
                        }
                    }
                }
            }
        }
    }
    return CCX_OK;
}
