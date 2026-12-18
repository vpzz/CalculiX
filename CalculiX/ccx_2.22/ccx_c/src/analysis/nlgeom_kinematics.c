/*
 * 几何非线性静力分析：nlgeom_kinematics 源文件。
 */

#include "nlgeom_internal.h"

/*
 * 计算 3x3 矩阵与向量的乘积。
 * matrix：3x3 行主序矩阵；vector：输入向量；result：输出向量。
 */
void nl_mat3_vec(double matrix[3][3], const double vector[3],
                        double result[3])
{
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        result[i] = 0.0;
        for (j = 0; j < 3; ++j) {
            result[i] += matrix[i][j] * vector[j];
        }
    }
}

/*
 * 计算 3x3 矩阵乘积。
 * left、right：输入矩阵；result：输出矩阵。
 */
void nl_mat3_mul(double left[3][3], double right[3][3],
                        double result[3][3])
{
    int i;
    int j;
    int k;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            result[i][j] = 0.0;
            for (k = 0; k < 3; ++k) {
                result[i][j] += left[i][k] * right[k][j];
            }
        }
    }
}

/*
 * 计算 3x3 矩阵转置。
 * matrix：输入矩阵；result：输出转置矩阵。
 */
void nl_mat3_transpose(double matrix[3][3], double result[3][3])
{
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            result[i][j] = matrix[j][i];
        }
    }
}

/*
 * 计算 3x3 矩阵行列式。
 * matrix：输入矩阵。
 * 返回值：行列式值。
 */
double nl_mat3_det(double matrix[3][3])
{
    return matrix[0][0] * (matrix[1][1] * matrix[2][2] -
                           matrix[1][2] * matrix[2][1]) -
           matrix[0][1] * (matrix[1][0] * matrix[2][2] -
                           matrix[1][2] * matrix[2][0]) +
           matrix[0][2] * (matrix[1][0] * matrix[2][1] -
                           matrix[1][1] * matrix[2][0]);
}

/*
 * 计算以旋转向量表示的指数映射旋转矩阵。
 * rotation_vector：整体旋转向量，模长为转角；result：输出旋转矩阵。
 */
void nl_rotation_exp(const double rotation_vector[3],
                            double result[3][3])
{
    double angle = sqrt(rotation_vector[0] * rotation_vector[0] +
                        rotation_vector[1] * rotation_vector[1] +
                        rotation_vector[2] * rotation_vector[2]);
    double x;
    double y;
    double z;
    double c;
    double s;
    double v;
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            result[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    if (angle < 1.0e-12) {
        result[0][1] = -rotation_vector[2];
        result[0][2] = rotation_vector[1];
        result[1][0] = rotation_vector[2];
        result[1][2] = -rotation_vector[0];
        result[2][0] = -rotation_vector[1];
        result[2][1] = rotation_vector[0];
        return;
    }
    x = rotation_vector[0] / angle;
    y = rotation_vector[1] / angle;
    z = rotation_vector[2] / angle;
    c = cos(angle);
    s = sin(angle);
    v = 1.0 - c;
    result[0][0] = c + x * x * v;
    result[0][1] = x * y * v - z * s;
    result[0][2] = x * z * v + y * s;
    result[1][0] = y * x * v + z * s;
    result[1][1] = c + y * y * v;
    result[1][2] = y * z * v - x * s;
    result[2][0] = z * x * v - y * s;
    result[2][1] = z * y * v + x * s;
    result[2][2] = c + z * z * v;
}

/*
 * 计算旋转矩阵的对数映射旋转向量。
 * rotation：输入旋转矩阵；rotation_vector：输出旋转向量。
 */
void nl_rotation_log(double rotation[3][3],
                            double rotation_vector[3])
{
    double trace = rotation[0][0] + rotation[1][1] + rotation[2][2];
    double cosine = 0.5 * (trace - 1.0);
    double angle;
    double scale;

    if (cosine > 1.0) {
        cosine = 1.0;
    } else if (cosine < -1.0) {
        cosine = -1.0;
    }
    angle = acos(cosine);
    if (angle < 1.0e-8) {
        rotation_vector[0] = 0.5 * (rotation[2][1] - rotation[1][2]);
        rotation_vector[1] = 0.5 * (rotation[0][2] - rotation[2][0]);
        rotation_vector[2] = 0.5 * (rotation[1][0] - rotation[0][1]);
        return;
    }
    if (fabs(CCX_NL_PI - angle) < 1.0e-5) {
        double x;
        double y;
        double z;
        double x2 = fmax(0.0, (1.0 + rotation[0][0] - rotation[1][1] -
                               rotation[2][2]) * 0.25);
        double y2 = fmax(0.0, (1.0 + rotation[1][1] - rotation[0][0] -
                               rotation[2][2]) * 0.25);
        double z2 = fmax(0.0, (1.0 + rotation[2][2] - rotation[0][0] -
                               rotation[1][1]) * 0.25);
        if (x2 >= y2 && x2 >= z2) {
            x = sqrt(x2);
            y = (x > 0.0) ? (rotation[0][1] + rotation[1][0]) / (4.0 * x) : 0.0;
            z = (x > 0.0) ? (rotation[0][2] + rotation[2][0]) / (4.0 * x) : 0.0;
        } else if (y2 >= z2) {
            y = sqrt(y2);
            x = (y > 0.0) ? (rotation[0][1] + rotation[1][0]) / (4.0 * y) : 0.0;
            z = (y > 0.0) ? (rotation[1][2] + rotation[2][1]) / (4.0 * y) : 0.0;
        } else {
            z = sqrt(z2);
            x = (z > 0.0) ? (rotation[0][2] + rotation[2][0]) / (4.0 * z) : 0.0;
            y = (z > 0.0) ? (rotation[1][2] + rotation[2][1]) / (4.0 * z) : 0.0;
        }
        scale = sqrt(x * x + y * y + z * z);
        if (scale > 0.0) {
            rotation_vector[0] = angle * x / scale;
            rotation_vector[1] = angle * y / scale;
            rotation_vector[2] = angle * z / scale;
        } else {
            rotation_vector[0] = angle;
            rotation_vector[1] = 0.0;
            rotation_vector[2] = 0.0;
        }
        return;
    }
    scale = angle / (2.0 * sin(angle));
    rotation_vector[0] = scale * (rotation[2][1] - rotation[1][2]);
    rotation_vector[1] = scale * (rotation[0][2] - rotation[2][0]);
    rotation_vector[2] = scale * (rotation[1][0] - rotation[0][1]);
}

/*
 * 计算刚性体有限转动 Rodrigues 矩阵及其对转动向量的解析导数。
 * rotation_vector：整体有限转动向量 w，模长为转角；
 * result：输出旋转矩阵 R(w)=cos|w| I+sin|w|/|w| [w]x+(1-cos|w|)/|w|^2 w⊗w；
 * derivative：输出三阶导数数组 dR[i][j][k]=∂R_ij/∂w_k，小转角采用
 * 泰勒展开以避免除零和有效数字损失。
 */
void nl_rigid_rotation_derivative(const double rotation_vector[3],
                                  double result[3][3],
                                  double derivative[3][3][3])
{
    double w0 = rotation_vector[0];
    double w1 = rotation_vector[1];
    double w2 = rotation_vector[2];
    double theta_squared = w0 * w0 + w1 * w1 + w2 * w2;
    double theta = sqrt(theta_squared);
    double c1;
    double c2;
    double c3;
    double c4;
    double c5;
    double c6;
    double skew[3][3];
    int i;
    int j;
    int k;

    if (theta < 0.01) {
        double t4 = theta_squared * theta_squared;
        double t6 = t4 * theta_squared;

        c1 = 1.0 - theta_squared / 2.0 + t4 / 24.0 -
             t6 / 720.0 + t4 * t4 / 40320.0;
        c2 = 1.0 - theta_squared / 6.0 + t4 / 120.0 -
             t6 / 5040.0 + t4 * t4 / 362880.0;
        c3 = 0.5 - theta_squared / 24.0 + t4 / 720.0 -
             t6 / 40320.0 + t4 * t4 / 3628800.0;
        c4 = -c2;
        c5 = -1.0 / 3.0 + theta_squared / 30.0 - t4 / 840.0 +
             t6 / 45360.0;
        c6 = -1.0 / 12.0 + theta_squared / 180.0 - t4 / 6720.0 +
             t6 / 453600.0;
    } else {
        double sine = sin(theta);
        double cosine = cos(theta);

        c1 = cosine;
        c2 = sine / theta;
        c3 = (1.0 - cosine) / theta_squared;
        c4 = -c2;
        c5 = (theta * cosine - sine) / (theta_squared * theta);
        c6 = (theta * sine - 2.0 + 2.0 * cosine) /
             (theta_squared * theta_squared);
    }
    skew[0][0] = 0.0;
    skew[0][1] = -w2;
    skew[0][2] = w1;
    skew[1][0] = w2;
    skew[1][1] = 0.0;
    skew[1][2] = -w0;
    skew[2][0] = -w1;
    skew[2][1] = w0;
    skew[2][2] = 0.0;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            result[i][j] =
                ((i == j) ? c1 : 0.0) + c2 * skew[i][j] +
                c3 * rotation_vector[i] * rotation_vector[j];
            for (k = 0; k < 3; ++k) {
                int delta_ij = (i == j) ? 1 : 0;
                int delta_ik = (i == k) ? 1 : 0;
                int delta_jk = (j == k) ? 1 : 0;
                double epsilon = 0.0;

                if (i != k && k != j && i != j) {
                    epsilon = (((k - i + 3) % 3) == 1 &&
                               ((j - k + 3) % 3) == 1) ? 1.0 : -1.0;
                }
                derivative[i][j][k] =
                    c4 * rotation_vector[k] * delta_ij +
                    c5 * rotation_vector[k] * skew[i][j] +
                    c2 * epsilon +
                    c6 * rotation_vector[k] * rotation_vector[i] *
                        rotation_vector[j] +
                    c3 * (delta_ik * rotation_vector[j] +
                          delta_jk * rotation_vector[i]);
            }
        }
    }
}

/*
 * 计算把单位向量 from 转到 to 的最小旋转矩阵。
 * from：起始单位向量；to：目标单位向量；result：输出旋转矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，向量无效返回 CCX_ERR_MODEL。
 */
int nl_rotation_between(const double from[3], const double to[3],
                               double result[3][3], CcxError *error)
{
    double dot = from[0] * to[0] + from[1] * to[1] + from[2] * to[2];
    double cross[3];
    double norm;
    double angle;
    double axis[3];
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            result[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    if (dot > 1.0) {
        dot = 1.0;
    } else if (dot < -1.0) {
        dot = -1.0;
    }
    cross[0] = from[1] * to[2] - from[2] * to[1];
    cross[1] = from[2] * to[0] - from[0] * to[2];
    cross[2] = from[0] * to[1] - from[1] * to[0];
    norm = sqrt(cross[0] * cross[0] + cross[1] * cross[1] +
                cross[2] * cross[2]);
    if (norm < 1.0e-12) {
        if (dot >= 0.0) {
            return CCX_OK;
        }
        axis[0] = (fabs(from[0]) < 0.9) ? 1.0 : 0.0;
        axis[1] = (fabs(from[0]) < 0.9) ? 0.0 : 1.0;
        axis[2] = 0.0;
        norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1]);
        if (norm < 1.0e-12) {
            axis[0] = 0.0;
            axis[1] = 0.0;
            axis[2] = 1.0;
        } else {
            axis[0] /= norm;
            axis[1] /= norm;
        }
        angle = CCX_NL_PI;
    } else {
        axis[0] = cross[0] / norm;
        axis[1] = cross[1] / norm;
        axis[2] = cross[2] / norm;
        angle = atan2(norm, dot);
    }
    {
        double rotation_vector[3] = {axis[0] * angle, axis[1] * angle,
                                     axis[2] * angle};
        nl_rotation_exp(rotation_vector, result);
    }
    (void)error;
    return CCX_OK;
}

/*
 * 用按行存放的局部坐标轴把节点自由度向量从局部坐标变换到整体坐标。
 * axes：三行依次为局部坐标轴在整体坐标中的分量；node_count：节点数；
 * local_values：长度 6*node_count 的局部向量；global_values：输出整体向量。
 */
void nl_transform_vector_to_global(double axes[3][3],
                                          int node_count,
                                          const double *local_values,
                                          double *global_values)
{
    int node;
    int block;
    int i;
    int j;

    for (node = 0; node < node_count; ++node) {
        for (block = 0; block < 2; ++block) {
            for (j = 0; j < 3; ++j) {
                double value = 0.0;
                for (i = 0; i < 3; ++i) {
                    value += axes[i][j] *
                             local_values[node * 6 + block * 3 + i];
                }
                global_values[node * 6 + block * 3 + j] = value;
            }
        }
    }
}

/*
 * 把梁或壳的整体刚度矩阵按局部坐标轴变换为局部刚度矩阵。
 * axes：按行存放的局部坐标轴；node_count：节点数；dof_count：局部自由度数；
 * global_matrix：整体刚度矩阵；local_matrix：输出局部刚度矩阵。
 */
void nl_transform_matrix_to_local(double axes[3][3],
                                         int node_count, int dof_count,
                                         const double *global_matrix,
                                         double *local_matrix)
{
    int a;
    int b;
    int node_a;
    int node_b;
    int block_a;
    int block_b;
    int comp_a;
    int comp_b;
    int i;
    int j;
    int col_a;
    int col_b;
    double sum;

    for (a = 0; a < dof_count; ++a) {
        node_a = a / 6;
        block_a = (a % 6) / 3;
        comp_a = a % 3;
        for (b = 0; b < dof_count; ++b) {
            node_b = b / 6;
            block_b = (b % 6) / 3;
            comp_b = b % 3;
            sum = 0.0;
            for (i = 0; i < 3; ++i) {
                col_a = node_a * 6 + block_a * 3 + i;
                for (j = 0; j < 3; ++j) {
                    col_b = node_b * 6 + block_b * 3 + j;
                    sum += axes[comp_a][i] *
                           global_matrix[(size_t)col_a * (size_t)dof_count +
                                         (size_t)col_b] *
                           axes[comp_b][j];
                }
            }
            local_matrix[(size_t)a * (size_t)dof_count + (size_t)b] = sum;
        }
    }
    (void)node_count;
}

/*
 * 由模型参考几何构造一个单元的非线性缓存数据。
 * model：模型；element_index：单元索引；cache：输出缓存；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int nl_build_element_cache(const CcxModel *model, ccx_int element_index,
                                  CcxNlElementCache *cache, CcxError *error)
{
    const CcxElement *element = &model->elements[element_index];
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    int i;
    int status;
    double max_extent = 0.0;
    double *global_stiffness = NULL;

    memset(cache, 0, sizeof(*cache));
    cache->model = model;
    cache->element = element;
    cache->info = info;
    cache->node_count = element->node_count;
    cache->local_dof_count = element->node_count * info->dof_per_node;
    for (i = 0; i < element->node_count; ++i) {
        const CcxNode *node = &model->nodes[element->node_index[i]];
        cache->reference_coordinates[i][0] = node->xyz[0];
        cache->reference_coordinates[i][1] = node->xyz[1];
        cache->reference_coordinates[i][2] = node->xyz[2];
        if (i > 0) {
            double dx = node->xyz[0] -
                        model->nodes[element->node_index[0]].xyz[0];
            double dy = node->xyz[1] -
                        model->nodes[element->node_index[0]].xyz[1];
            double dz = node->xyz[2] -
                        model->nodes[element->node_index[0]].xyz[2];
            double extent = sqrt(dx * dx + dy * dy + dz * dz);
            if (extent > max_extent) {
                max_extent = extent;
            }
        }
    }
    cache->length_scale = fmax(1.0, max_extent);
    if (info->category == CCX_CATEGORY_SPRING ||
        info->category == CCX_CATEGORY_DASHPOT ||
        info->category == CCX_CATEGORY_GAP) {
        return CCX_OK;
    }
    cache->section = &model->sections[element->section_index];
    cache->base_material = &model->materials[cache->section->material_index];
    cache->material = cache->base_material;
    {
        double average_temperature = 0.0;
        double weight;

        for (i = 0; i < element->node_count; ++i) {
            if ((element->type == CCX_ELEMENT_B32 ||
                 element->type == CCX_ELEMENT_B32R) &&
                element->node_count == 3) {
                weight = (i == 1) ? (4.0 / 6.0) : (1.0 / 6.0);
            } else {
                weight = 1.0 / (double)element->node_count;
            }
            average_temperature +=
                weight *
                model->nodes[element->node_index[i]].initial_temperature;
        }
        status = ccx_material_resolve_temperature(
            cache->base_material, average_temperature,
            &cache->resolved_material,
            error);
        if (status != CCX_OK) {
            return status;
        }
        cache->material = &cache->resolved_material;
        cache->average_initial_temperature = average_temperature;
        cache->material_temperature = average_temperature;
        cache->material_temperature_valid = 1;
    }
    if (info->category == CCX_CATEGORY_SOLID) {
        double temperatures[CCX_MAX_ELEMENT_NODES];
        double nodal_thickness[CCX_MAX_ELEMENT_NODES];

        cache->length_scale = fmax(cache->length_scale, max_extent);
        status = ccx_solid_geometry_init(
            element->type,
            (const double (*)[3])cache->reference_coordinates,
            element->node_count, cache->section->area, &cache->solid, error);
        if (status != CCX_OK) {
            return status;
        }
        if (cache->section->nodal_thickness) {
            status = ccx_model_element_nodal_thickness(
                model, element, nodal_thickness, error);
            if (status != CCX_OK) {
                return status;
            }
            status = ccx_solid_geometry_set_nodal_thickness(
                &cache->solid, nodal_thickness, element->node_count, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        for (i = 0; i < element->node_count; ++i) {
            temperatures[i] =
                model->nodes[element->node_index[i]].initial_temperature;
        }
        status = ccx_solid_geometry_set_temperature(
            &cache->solid, temperatures, element->node_count, error);
        if (status != CCX_OK) {
            return status;
        }
        if (cache->section->orientation_index != CCX_INDEX_NONE) {
            double axes[9];
            double axis_origin[3];
            double axis_direction[3];
            int system = 1;

            status = ccx_model_orientation_definition_for_element(
                model, cache->section->orientation_index, element->id,
                &system, axes, axis_origin, axis_direction, error);
            if (status != CCX_OK) {
                return status;
            }
            if (system == 2) {
                status = ccx_solid_geometry_set_cylindrical_orientation(
                    &cache->solid, axis_origin, axis_direction, error);
            } else {
                status = ccx_solid_geometry_set_orientation(
                    &cache->solid, axes, error);
            }
            if (status != CCX_OK) {
                return status;
            }
        }
    } else if (info->category == CCX_CATEGORY_TRUSS) {
        if (element->type == CCX_ELEMENT_T3D3) {
            double reference_length;

            status = ccx_truss_3d_reference_length(
                (const double (*)[3])cache->reference_coordinates,
                &reference_length, error);
            if (status != CCX_OK) {
                return status;
            }
            cache->truss.length = reference_length;
            cache->truss.direction[0] = 0.0;
            cache->truss.direction[1] = 0.0;
            cache->truss.direction[2] = 0.0;
        } else if (element->type == CCX_ELEMENT_T2D2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "T2D2 二维桁架不支持几何非线性：%" PRId64,
                          element->id);
            return error->code;
        } else {
            status = ccx_truss_geometry(cache->reference_coordinates[0],
                                        cache->reference_coordinates[1],
                                        &cache->truss, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    } else if (info->category == CCX_CATEGORY_BEAM) {
        status = ccx_beam_geometry(
            element->type,
            (const double (*)[3])cache->reference_coordinates,
            element->node_count, cache->section->beam_axis, &cache->beam,
            error);
        if (status != CCX_OK) {
            return status;
        }
        cache->length_scale = fmax(cache->length_scale, cache->beam.length);
        cache->local_stiffness = (double *)calloc(
            (size_t)cache->local_dof_count *
                (size_t)cache->local_dof_count,
            sizeof(*cache->local_stiffness));
        global_stiffness = (double *)calloc(
            (size_t)cache->local_dof_count *
                (size_t)cache->local_dof_count,
            sizeof(*global_stiffness));
        if (cache->local_stiffness == NULL || global_stiffness == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配梁局部刚度失败");
            free(global_stiffness);
            return error->code;
        }
        status = ccx_beam_stiffness(element->type, &cache->beam,
                                    cache->section, cache->material,
                                    global_stiffness, error);
        if (status == CCX_OK) {
            nl_transform_matrix_to_local(
                cache->beam.axes, element->node_count, cache->local_dof_count,
                global_stiffness, cache->local_stiffness);
        }
        free(global_stiffness);
        if (status != CCX_OK) {
            return status;
        }
    } else if (info->category == CCX_CATEGORY_MEMBRANE) {
        status = ccx_membrane_geometry_init(
            element->type,
            (const double (*)[3])cache->reference_coordinates,
            element->node_count, cache->section->area, &cache->membrane,
            error);
        if (status != CCX_OK) {
            return status;
        }
    } else if (info->category == CCX_CATEGORY_SHELL) {
        status = ccx_shell_geometry_build(
            model, element, cache->section, NULL, &cache->shell, error);
        if (status != CCX_OK) {
            return status;
        }
        cache->local_stiffness = (double *)calloc(
            (size_t)cache->local_dof_count *
                (size_t)cache->local_dof_count,
            sizeof(*cache->local_stiffness));
        global_stiffness = (double *)calloc(
            (size_t)cache->local_dof_count *
                (size_t)cache->local_dof_count,
            sizeof(*global_stiffness));
        if (cache->local_stiffness == NULL || global_stiffness == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配壳局部刚度失败");
            free(global_stiffness);
            return error->code;
        }
        status = ccx_shell_stiffness(&cache->shell, cache->material,
                                     global_stiffness, error);
        if (status == CCX_OK) {
            nl_transform_matrix_to_local(
                cache->shell.axes, element->node_count, cache->local_dof_count,
                global_stiffness, cache->local_stiffness);
        }
        free(global_stiffness);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 按节点当前总温度更新非实体单元的单元平均温度材料副本。
 * cache：桁架、梁或壳单元缓存；model：模型；temperature_total：长度
 * node_count 的节点总温度数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料温度解析或壳局部刚度重建失败返回相应错误码。
 * 平均温度权重与线性静力一致：B32/B32R 使用 (1,4,1)/6，其余单元使用节点
 * 算术平均；温度相关 *ELASTIC 与 *EXPANSION 按平均温度解析，后者转换为平均温度
 * 区间上的 secant 等效膨胀系数。材料或温度无关时保持既有常值副本；壳单元
 * 在温度相关材料重新解析后重建参考局部刚度，梁和桁架的内力实时读取当前材料。
 */
int nl_update_element_temperature_material(
    CcxNlElementCache *cache, const double *temperature_total,
    CcxError *error)
{
    const CcxMaterial *base = cache->base_material;
    const CcxElement *element = cache->element;
    double average_temperature = 0.0;
    double weight;
    int i;
    int status;
    double *global_stiffness;

    if (base == NULL || element == NULL) {
        return CCX_OK;
    }
    if (!(base->elastic_temperature_dependent ||
          base->expansion_temperature_dependent)) {
        return CCX_OK;
    }
    for (i = 0; i < element->node_count; ++i) {
        if ((element->type == CCX_ELEMENT_B32 ||
             element->type == CCX_ELEMENT_B32R) &&
            element->node_count == 3) {
            weight = (i == 1) ? (4.0 / 6.0) : (1.0 / 6.0);
        } else {
            weight = 1.0 / (double)element->node_count;
        }
        average_temperature +=
            weight * temperature_total[element->node_index[i]];
    }
    if (cache->material_temperature_valid &&
        average_temperature == cache->material_temperature) {
        return CCX_OK;
    }
    status = ccx_material_resolve_temperature(
        base, average_temperature, &cache->resolved_material, error);
    if (status != CCX_OK) {
        return status;
    }
    cache->material = &cache->resolved_material;
    if (base->expansion_defined &&
        base->expansion_temperature_dependent) {
        double alpha_current;
        double alpha_initial;
        double thermal;
        double delta;

        status = ccx_material_expansion_coefficient(
            base, average_temperature, &alpha_current, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_material_expansion_coefficient(
            base, cache->average_initial_temperature, &alpha_initial,
            error);
        if (status != CCX_OK) {
            return status;
        }
        thermal = alpha_current *
                      (average_temperature - base->expansion_zero) -
                  alpha_initial *
                      (cache->average_initial_temperature -
                       base->expansion_zero);
        delta = average_temperature - cache->average_initial_temperature;
        cache->resolved_material.expansion =
            (delta != 0.0) ? (thermal / delta) : alpha_current;
    }
    cache->material_temperature = average_temperature;
    cache->material_temperature_valid = 1;
    if (cache->info->category == CCX_CATEGORY_SHELL) {
        global_stiffness = (double *)calloc(
            (size_t)cache->local_dof_count *
                (size_t)cache->local_dof_count,
            sizeof(*global_stiffness));
        if (global_stiffness == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配壳温度材料局部刚度失败");
            return error->code;
        }
        status = ccx_shell_stiffness(&cache->shell, cache->material,
                                     global_stiffness, error);
        if (status == CCX_OK) {
            nl_transform_matrix_to_local(
                cache->shell.axes, element->node_count,
                cache->local_dof_count, global_stiffness,
                cache->local_stiffness);
        }
        free(global_stiffness);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 用中心差分计算单元内力关于整体局部自由度的切线矩阵。
 * cache：单元缓存；u_local：当前局部自由度向量；f_local：输出当前内力；
 * k_local：输出切线矩阵；force_function：内力计算函数；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足或内力计算失败返回相应错误码。
 */
int nl_numerical_tangent(
    const CcxNlElementCache *cache, const double *u_local, double *f_local,
    double *k_local,
    int (*force_function)(const CcxNlElementCache *, const double *, double *,
                          const double *, CcxError *),
    const double *nodal_temperature_change,
    CcxError *error)
{
    int dof_count = cache->local_dof_count;
    double *perturbed = (double *)malloc((size_t)dof_count * sizeof(*perturbed));
    double *plus = (double *)malloc((size_t)dof_count * sizeof(*plus));
    double *minus = (double *)malloc((size_t)dof_count * sizeof(*minus));
    int i;
    int j;
    int status;
    double step;
    double value;

    if (perturbed == NULL || plus == NULL || minus == NULL) {
        free(perturbed);
        free(plus);
        free(minus);
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配数值切线工作数组失败");
        return error->code;
    }
    status = force_function(cache, u_local, f_local,
                            nodal_temperature_change, error);
    if (status != CCX_OK) {
        free(perturbed);
        free(plus);
        free(minus);
        return status;
    }
    for (j = 0; j < dof_count; ++j) {
        memcpy(perturbed, u_local, (size_t)dof_count * sizeof(*perturbed));
        step = ((j % 6) < 3) ? 1.0e-8 * cache->length_scale : 1.0e-8;
        perturbed[j] += step;
        status = force_function(cache, perturbed, plus,
                                nodal_temperature_change, error);
        if (status != CCX_OK) {
            free(perturbed);
            free(plus);
            free(minus);
            return status;
        }
        memcpy(perturbed, u_local, (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] -= step;
        status = force_function(cache, perturbed, minus,
                                nodal_temperature_change, error);
        if (status != CCX_OK) {
            free(perturbed);
            free(plus);
            free(minus);
            return status;
        }
        for (i = 0; i < dof_count; ++i) {
            k_local[(size_t)i * (size_t)dof_count + (size_t)j] =
                (plus[i] - minus[i]) / (2.0 * step);
        }
    }
    if (cache->symmetrize_tangent) {
        for (i = 0; i < dof_count; ++i) {
            for (j = i + 1; j < dof_count; ++j) {
                value = 0.5 *
                        (k_local[(size_t)i * (size_t)dof_count + (size_t)j] +
                         k_local[(size_t)j * (size_t)dof_count + (size_t)i]);
                k_local[(size_t)i * (size_t)dof_count + (size_t)j] = value;
                k_local[(size_t)j * (size_t)dof_count + (size_t)i] = value;
            }
        }
    }
    free(perturbed);
    free(plus);
    free(minus);
    return CCX_OK;
}
