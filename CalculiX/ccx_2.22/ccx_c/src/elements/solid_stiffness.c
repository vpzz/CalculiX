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
 * 按给定积分规则装配实体单元刚度矩阵（不含减缩单元沙漏项）。
 * geometry：实体单元几何；material：线弹性材料；stiffness：输出 dof*dof
 * 扁平矩阵；rule：积分规则；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入或积分失败返回相应错误码。
 */
static int solid_stiffness_with_rule(const CcxSolidGeometry *geometry,
                                     const CcxMaterial *material,
                                     double *stiffness,
                                     const CcxQuadratureRule *rule,
                                     CcxError *error)
{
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
            geometry, material,
            solid_point_temperature(geometry, &shape, point),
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
    return CCX_OK;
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
    int status;

    if (geometry == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体刚度输入为空");
        return error->code;
    }
    status = solid_stiffness_with_rule(geometry, material, stiffness,
                                       ccx_solid_quadrature(geometry->type),
                                       error);
    if (status != CCX_OK) {
        return status;
    }
    return solid_hourglass_accumulate(geometry, material, stiffness, error);
}

/*
 * 按旧程序隐式动力初始加速度步骤口径计算实体单元刚度矩阵。
 * geometry：实体单元几何；material：线弹性材料；stiffness：输出 dof*dof
 * 扁平矩阵；error：错误对象。旧程序以 intscheme=1 在初始加速度装配质量与
 * 刚度：C3D20R 用 3x3x3 完全积分、C3D4 用 4 点完全积分、C3D8R 与二维减缩
 * 单元用对应完全积分，且此时不加沙漏刚度；普通路径保持减缩规则不变。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_stiffness_implicit(const CcxSolidGeometry *geometry,
                                 const CcxMaterial *material,
                                 double *stiffness, CcxError *error)
{
    if (geometry == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体刚度输入为空");
        return error->code;
    }
    return solid_stiffness_with_rule(
        geometry, material, stiffness,
        solid_implicit_mass_quadrature(geometry->type), error);
}

/*
 * 按给定积分规则计算实体单元的一致质量矩阵。
 * geometry：实体几何；material：含密度的材料；mass：输出 dof*dof 扁平矩阵；
 * rule：质量积分规则；error：错误对象。
 * 返回值：成功返回 CCX_OK，缺少密度或积分失败返回错误码。
 */
static int solid_mass_with_rule(const CcxSolidGeometry *geometry,
                                const CcxMaterial *material, double *mass,
                                const CcxQuadratureRule *rule,
                                CcxError *error)
{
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
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(mass, 0, (size_t)dof_count * (size_t)dof_count * sizeof(*mass));
    for (point = 0; point < rule->point_count; ++point) {
        double point_density = material->density;
        if (geometry->type == CCX_ELEMENT_C3D8I) {
            status = ccx_solid_mass_shape_evaluate(
                geometry, &rule->points[point], &shape, error);
        } else {
            status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                              &shape, error);
        }
        if (status != CCX_OK) {
            return status;
        }
        if (material->density_temperature_dependent &&
            geometry->temperature_defined) {
            double point_temperature =
                solid_point_temperature(geometry, &shape, point);
            status = ccx_material_density_temperature(
                material, point_temperature, &point_density, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &weight, NULL, error);
        if (status != CCX_OK) {
            return status;
        }
        weight *= point_density;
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
 * 计算实体单元的一致质量矩阵。
 * geometry：实体几何；material：含密度的材料；mass：输出 dof*dof 扁平矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，缺少密度或积分失败返回错误码。
 */
int ccx_solid_mass(const CcxSolidGeometry *geometry,
                   const CcxMaterial *material, double *mass,
                   CcxError *error)
{
    if (geometry == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体质量矩阵输入为空");
        return error->code;
    }
    return solid_mass_with_rule(geometry, material, mass,
                                solid_load_quadrature(geometry->type),
                                error);
}

/*
 * 按旧程序隐式动力口径计算实体单元一致质量矩阵。
 * geometry：实体几何；material：含密度的材料；mass：输出 dof*dof 扁平矩阵；
 * error：错误对象。C3D20R 使用 3x3x3 完全积分、C3D4 使用 4 点完全积分，
 * 其余单元与 ccx_solid_mass 相同。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_mass_implicit(const CcxSolidGeometry *geometry,
                            const CcxMaterial *material, double *mass,
                            CcxError *error)
{
    if (geometry == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体质量矩阵输入为空");
        return error->code;
    }
    return solid_mass_with_rule(
        geometry, material, mass,
        solid_implicit_mass_quadrature(geometry->type), error);
}

/*
 * 按旧程序显式动力口径计算实体单元一致质量积分矩阵。
 * geometry：实体几何；material：含密度的材料；mass：输出 dof*dof 扁平矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 使用单元标准积分规则（C3D8R 单点、C3D8 与 C3D20R 八点、C3D20 二十七点、
 * C3D4 单点、C3D10 四点、C3D6 两点、C3D15 九点），供显式路径按旧程序
 * 集中质量缩放因子处理节点质量。
 */
int ccx_solid_mass_explicit(const CcxSolidGeometry *geometry,
                            const CcxMaterial *material, double *mass,
                            CcxError *error)
{
    if (geometry == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体质量矩阵输入为空");
        return error->code;
    }
    return solid_mass_with_rule(geometry, material, mass,
                                ccx_solid_quadrature(geometry->type), error);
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

/*
 * 计算三维实体单元在预载位移梯度下的二阶切线刚度（初始位移贡献）。
 * geometry：三维实体几何；material：线弹性材料；nodal_displacements：
 * 单元局部节点位移，按节点连续存储三个平移分量，长度 3*node_count；
 * stiffness：输出 dof*dof 扁平切线矩阵（调用前已分配并初始化，本函数累加）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效、非三维实体或积分失败返回相应错误码。
 * 按总拉格朗日二阶变分计算 δ²W 中由预载变形梯度 F=I+H 与材料刚度 D
 * 产生的部分相对于小应变材料刚度 ∫ B_0^T D B_0 dV 的增量
 * ∫ (B_F^T D B_F - B_0^T D B_0) dV，其中 H 为预载位移梯度、B_F 为变形
 * 梯度作用后的对称应变-位移算子；初始应力项由
 * ccx_solid_geometric_stiffness 单独提供，本函数不重复加入应力项。
 */
int ccx_solid_initial_displacement_stiffness(
    const CcxSolidGeometry *geometry, const CcxMaterial *material,
    const double *nodal_displacements, double *stiffness, CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double d_matrix[36];
    double b_vectors[CCX_MAX_ELEMENT_DOFS][6];
    double b_reference[CCX_MAX_ELEMENT_DOFS][6];
    double db_vectors[CCX_MAX_ELEMENT_DOFS][6];
    double db_reference[CCX_MAX_ELEMENT_DOFS][6];
    double deformation[3][3];
    double displacement_gradient[3][3];
    double b_tensor[3][3];
    double point_temperature;
    double point_coordinates[3];
    double weight;
    double radius;
    double value;
    int dof_count;
    int point;
    int a;
    int b;
    int component;
    int m;
    int n;
    int status;

    if (geometry == NULL || material == NULL ||
        nodal_displacements == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "实体初始位移切线刚度输入为空");
        return error->code;
    }
    if (geometry->dimension != 3 || geometry->dof_per_node != 3) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "实体初始位移切线刚度仅支持三维实体单元");
        return error->code;
    }
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "实体单元没有积分规则");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    for (point = 0; point < rule->point_count; ++point) {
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
        point_temperature = solid_point_temperature(geometry, &shape, point);
        solid_point_coordinates(geometry, &shape, point_coordinates);
        status = solid_material_matrix(geometry, material, point_temperature,
                                       point_coordinates, d_matrix, error);
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                displacement_gradient[a][b] = 0.0;
            }
        }
        for (a = 0; a < geometry->node_count; ++a) {
            for (component = 0; component < 3; ++component) {
                double displacement =
                    nodal_displacements[(size_t)a * 3 + (size_t)component];

                for (b = 0; b < 3; ++b) {
                    displacement_gradient[component][b] +=
                        displacement * shape.derivative_global[a][b];
                }
            }
        }
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                deformation[a][b] = displacement_gradient[a][b] +
                                    ((a == b) ? 1.0 : 0.0);
            }
        }
        for (a = 0; a < geometry->node_count; ++a) {
            for (component = 0; component < 3; ++component) {
                double gradient[3];
                double row[3];
                int index = a * geometry->dof_per_node + component;

                for (m = 0; m < 3; ++m) {
                    gradient[m] = shape.derivative_global[a][m];
                    row[m] = deformation[component][m];
                }
                for (m = 0; m < 3; ++m) {
                    for (n = 0; n < 3; ++n) {
                        b_tensor[m][n] =
                            0.5 * (row[m] * gradient[n] +
                                   gradient[m] * row[n]);
                    }
                }
                b_vectors[index][0] = b_tensor[0][0];
                b_vectors[index][1] = b_tensor[1][1];
                b_vectors[index][2] = b_tensor[2][2];
                b_vectors[index][3] = 2.0 * b_tensor[0][1];
                b_vectors[index][4] = 2.0 * b_tensor[0][2];
                b_vectors[index][5] = 2.0 * b_tensor[1][2];
                for (m = 0; m < 3; ++m) {
                    row[m] = (m == component) ? 1.0 : 0.0;
                }
                for (m = 0; m < 3; ++m) {
                    for (n = 0; n < 3; ++n) {
                        b_tensor[m][n] =
                            0.5 * (row[m] * gradient[n] +
                                   gradient[m] * row[n]);
                    }
                }
                b_reference[index][0] = b_tensor[0][0];
                b_reference[index][1] = b_tensor[1][1];
                b_reference[index][2] = b_tensor[2][2];
                b_reference[index][3] = 2.0 * b_tensor[0][1];
                b_reference[index][4] = 2.0 * b_tensor[0][2];
                b_reference[index][5] = 2.0 * b_tensor[1][2];
            }
        }
        for (a = 0; a < dof_count; ++a) {
            for (n = 0; n < 6; ++n) {
                double reference_value = 0.0;

                value = 0.0;
                for (m = 0; m < 6; ++m) {
                    value += b_vectors[a][m] * d_matrix[m * 6 + n];
                    reference_value +=
                        b_reference[a][m] * d_matrix[m * 6 + n];
                }
                db_vectors[a][n] = value;
                db_reference[a][n] = reference_value;
            }
        }
        for (a = 0; a < dof_count; ++a) {
            for (b = 0; b < dof_count; ++b) {
                double reference_value = 0.0;

                value = 0.0;
                for (n = 0; n < 6; ++n) {
                    value += b_vectors[b][n] * db_vectors[a][n];
                    reference_value +=
                        b_reference[b][n] * db_reference[a][n];
                }
                stiffness[(size_t)a * (size_t)dof_count + (size_t)b] +=
                    (value - reference_value) * weight;
            }
        }
        (void)radius;
    }
    return CCX_OK;
}
