/*
 * 几何非线性静力分析：nlgeom_beam_shell 源文件。
 */

#include "nlgeom_internal.h"

/*
 * 计算梁单元的当前共旋局部变形。
 * cache：梁单元缓存；u_local：长度 6*node_count 的整体自由度向量；
 * d_local：输出共旋局部变形向量；axes_current：输出当前局部坐标轴；
 * error：错误对象。返回值：成功返回 CCX_OK，几何退化返回 CCX_ERR_MODEL。
 */
int nl_beam_local_deformation(const CcxNlElementCache *cache,
                                     const double *u_local, double *d_local,
                                     double axes_current[3][3],
                                     CcxError *error)
{
    int node_count = cache->node_count;
    double current_position[CCX_MAX_ELEMENT_NODES][3];
    double nodal_rotation[CCX_MAX_ELEMENT_NODES][3][3];
    double reference_axes[3][3];
    double reversed[3][3];
    double current_axes[3][3];
    double rotation_vector[3];
    double align[3][3];
    double chord[3];
    double chord_length;
    double chord_direction[3];
    double reference_local[CCX_MAX_ELEMENT_NODES][3];
    double current_local[3];
    double relative[3];
    double rotation_matrix[3][3];
    double nodal_transpose[3][3];
    int i;
    int j;
    int status;

    memcpy(reference_axes, cache->beam.axes, sizeof(reference_axes));
    for (i = 0; i < node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            current_position[i][j] =
                cache->reference_coordinates[i][j] + u_local[i * 6 + j];
            rotation_vector[j] = u_local[i * 6 + 3 + j];
        }
        nl_rotation_exp(rotation_vector, rotation_matrix);
        nl_mat3_transpose(rotation_matrix, reversed);
        nl_mat3_mul(reference_axes, reversed, nodal_rotation[i]);
    }
    for (i = 0; i < node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            relative[j] = cache->reference_coordinates[i][j] -
                          cache->reference_coordinates[0][j];
        }
        nl_mat3_vec(reference_axes, relative, reference_local[i]);
    }
    for (i = 0; i < 3; ++i) {
        chord[i] = current_position[node_count - 1][i] -
                   current_position[0][i];
    }
    chord_length = sqrt(chord[0] * chord[0] + chord[1] * chord[1] +
                        chord[2] * chord[2]);
    if (!(chord_length > 1.0e-14) || !isfinite(chord_length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁单元当前长度非正：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        chord_direction[i] = chord[i] / chord_length;
    }
    status = nl_rotation_between(reference_axes[0], chord_direction, align,
                                 error);
    if (status != CCX_OK) {
        return status;
    }
    nl_mat3_transpose(align, reversed);
    nl_mat3_mul(reference_axes, reversed, current_axes);
    for (i = 0; i < node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            relative[j] = current_position[i][j] - current_position[0][j];
        }
        nl_mat3_vec(current_axes, relative, current_local);
        for (j = 0; j < 3; ++j) {
            d_local[i * 6 + j] = current_local[j] - reference_local[i][j];
        }
        nl_mat3_transpose(nodal_rotation[i], nodal_transpose);
        nl_mat3_mul(current_axes, nodal_transpose, rotation_matrix);
        nl_rotation_log(rotation_matrix, rotation_vector);
        for (j = 0; j < 3; ++j) {
            d_local[i * 6 + 3 + j] = rotation_vector[j];
        }
    }
    if (axes_current != NULL) {
        memcpy(axes_current, current_axes, sizeof(current_axes));
    }
    return CCX_OK;
}

/*
 * 按梁单元当前弦长构造共旋局部切线刚度。
 * cache：梁单元缓存；current_length：当前弦长；stiffness：输出局部刚度；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int nl_beam_current_local_stiffness(const CcxNlElementCache *cache,
                                           double current_length,
                                           double *stiffness,
                                           CcxError *error)
{
    CcxBeamGeometry current_geometry = cache->beam;
    double global_stiffness[18 * 18];
    double axes[3][3];
    int dof_count = cache->local_dof_count;
    int status;

    current_geometry.length = current_length;
    memset(global_stiffness, 0, sizeof(global_stiffness));
    status = ccx_beam_stiffness(cache->element->type, &current_geometry,
                                cache->section, cache->material,
                                global_stiffness, error);
    if (status != CCX_OK) {
        return status;
    }
    memcpy(axes, cache->beam.axes, sizeof(axes));
    nl_transform_matrix_to_local(axes, cache->node_count, dof_count,
                                 global_stiffness, stiffness);
    if (current_length != cache->beam.length) {
        double scale = current_length / cache->beam.length;
        int a;
        int b;
        for (a = 0; a < dof_count; ++a) {
            if (a % 6 != 0) {
                continue;
            }
            for (b = 0; b < dof_count; ++b) {
                if (b % 6 == 0) {
                    stiffness[(size_t)a * (size_t)dof_count + (size_t)b] *=
                        scale;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 用共旋梁局部刚度计算当前整体内力。
 * cache：梁单元缓存；u_local：整体局部自由度向量；f_local：输出整体内力；
 * nodal_temperature_change：节点当前温差数组，传 NULL 表示无温差；
 * error：错误对象。返回值：成功返回 CCX_OK，几何或刚度错误返回相应错误码。
 * 局部内力扣除按单元温度加权的轴向热等效节点力后再变换到当前局部坐标轴，
 * 热轴力为 E*A*alpha_eff*ΔT，弯曲项不含热应变。
 */
static int nl_beam_force_only(const CcxNlElementCache *cache,
                              const double *u_local, double *f_local,
                              const double *nodal_temperature_change,
                              CcxError *error)
{
    double d_local[CCX_MAX_ELEMENT_DOFS];
    double local_force[CCX_MAX_ELEMENT_DOFS];
    double thermal_local[18];
    double current_stiffness[18 * 18];
    double axes_current[3][3];
    double chord[3];
    double chord_length;
    int dof_count = cache->local_dof_count;
    int i;
    int j;
    int status;

    status = nl_beam_local_deformation(cache, u_local, d_local,
                                       axes_current, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 3; ++i) {
        chord[i] = cache->reference_coordinates[cache->node_count - 1][i] +
                   u_local[(cache->node_count - 1) * 6 + i] -
                   cache->reference_coordinates[0][i] - u_local[i];
    }
    chord_length = sqrt(chord[0] * chord[0] + chord[1] * chord[1] +
                        chord[2] * chord[2]);
    if (!(chord_length > 1.0e-14) || !isfinite(chord_length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁单元当前长度非正：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    memset(current_stiffness, 0, sizeof(current_stiffness));
    status = nl_beam_current_local_stiffness(cache, chord_length,
                                             current_stiffness, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < dof_count; ++i) {
        double value = 0.0;
        for (j = 0; j < dof_count; ++j) {
            value += current_stiffness[
                         (size_t)i * (size_t)dof_count + (size_t)j] *
                     d_local[j];
        }
        local_force[i] = value;
    }
    if (nodal_temperature_change != NULL) {
        CcxBeamGeometry identity_geometry = cache->beam;
        memset(identity_geometry.axes, 0, sizeof(identity_geometry.axes));
        identity_geometry.axes[0][0] = 1.0;
        identity_geometry.axes[1][1] = 1.0;
        identity_geometry.axes[2][2] = 1.0;
        memset(thermal_local, 0, sizeof(thermal_local));
        status = ccx_beam_thermal_load(
            cache->element->type, &identity_geometry, cache->section,
            cache->material, nodal_temperature_change, thermal_local, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < dof_count; ++i) {
            local_force[i] -= thermal_local[i];
        }
    }
    nl_transform_vector_to_global(axes_current, cache->node_count,
                                  local_force, f_local);
    return CCX_OK;
}

/*
 * 计算壳单元的当前共旋局部变形。
 * cache：壳单元缓存；u_local：长度 6*node_count 的整体自由度向量；
 * d_local：输出共旋局部变形；axes_current：输出当前局部坐标轴；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何退化返回 CCX_ERR_MODEL。
 */
int nl_shell_local_deformation(const CcxNlElementCache *cache,
                                      const double *u_local, double *d_local,
                                      double axes_current[3][3],
                                      CcxError *error)
{
    int node_count = cache->node_count;
    int corner_third = (cache->info->family == CCX_SHAPE_TRI3 ||
                        cache->info->family == CCX_SHAPE_TRI6)
                           ? 2
                           : 3;
    double current_position[CCX_MAX_ELEMENT_NODES][3];
    double reference_axes[3][3];
    double current_axes[3][3];
    double nodal_rotation[CCX_MAX_ELEMENT_NODES][3][3];
    double rotation_matrix[3][3];
    double reversed[3][3];
    double first_edge[3];
    double second_edge[3];
    double edge_length;
    double normal[3];
    double normal_length;
    double second_axis[3];
    double relative[3];
    double current_local[3];
    double reference_local[3];
    double rotation_vector[3];
    double nodal_transpose[3][3];
    double relative_rotation[3][3];
    int i;
    int j;
    int status;

    memcpy(reference_axes, cache->shell.axes, sizeof(reference_axes));
    for (i = 0; i < node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            current_position[i][j] =
                cache->reference_coordinates[i][j] + u_local[i * 6 + j];
            rotation_vector[j] = u_local[i * 6 + 3 + j];
        }
        nl_rotation_exp(rotation_vector, rotation_matrix);
        nl_mat3_transpose(rotation_matrix, reversed);
        nl_mat3_mul(reference_axes, reversed, nodal_rotation[i]);
    }
    for (i = 0; i < 3; ++i) {
        first_edge[i] = current_position[1][i] - current_position[0][i];
        second_edge[i] = current_position[corner_third][i] -
                         current_position[0][i];
    }
    edge_length = sqrt(first_edge[0] * first_edge[0] +
                       first_edge[1] * first_edge[1] +
                       first_edge[2] * first_edge[2]);
    if (!(edge_length > 1.0e-14) || !isfinite(edge_length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元当前第一条边长度非正：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        first_edge[i] /= edge_length;
    }
    normal[0] = first_edge[1] * second_edge[2] -
                first_edge[2] * second_edge[1];
    normal[1] = first_edge[2] * second_edge[0] -
                first_edge[0] * second_edge[2];
    normal[2] = first_edge[0] * second_edge[1] -
                first_edge[1] * second_edge[0];
    normal_length = sqrt(normal[0] * normal[0] + normal[1] * normal[1] +
                         normal[2] * normal[2]);
    if (!(normal_length > 1.0e-14) || !isfinite(normal_length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元当前面积为零：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        normal[i] /= normal_length;
    }
    second_axis[0] = normal[1] * first_edge[2] -
                     normal[2] * first_edge[1];
    second_axis[1] = normal[2] * first_edge[0] -
                     normal[0] * first_edge[2];
    second_axis[2] = normal[0] * first_edge[1] -
                     normal[1] * first_edge[0];
    for (i = 0; i < 3; ++i) {
        current_axes[0][i] = first_edge[i];
        current_axes[1][i] = second_axis[i];
        current_axes[2][i] = normal[i];
    }
    for (i = 0; i < node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            relative[j] = current_position[i][j] - current_position[0][j];
        }
        nl_mat3_vec(current_axes, relative, current_local);
        reference_local[0] = cache->shell.node_xy[i][0];
        reference_local[1] = cache->shell.node_xy[i][1];
        reference_local[2] = 0.0;
        for (j = 0; j < 3; ++j) {
            d_local[i * 6 + j] = current_local[j] - reference_local[j];
        }
        nl_mat3_transpose(nodal_rotation[i], nodal_transpose);
        nl_mat3_mul(current_axes, nodal_transpose, relative_rotation);
        nl_rotation_log(relative_rotation, rotation_vector);
        for (j = 0; j < 3; ++j) {
            d_local[i * 6 + 3 + j] = rotation_vector[j];
        }
    }
    if (axes_current != NULL) {
        memcpy(axes_current, current_axes, sizeof(current_axes));
    }
    status = CCX_OK;
    return status;
}

/*
 * 用共旋壳局部刚度计算当前整体内力。
 * cache：壳单元缓存；u_local：整体局部自由度向量；f_local：输出整体内力；
 * nodal_temperature_change：节点当前温差数组，传 NULL 表示无温差；
 * error：错误对象。返回值：成功返回 CCX_OK，几何或刚度错误返回相应错误码。
 * 局部膜内力扣除按形函数积分得到的各向同性膜热等效节点力后再变换到当前
 * 局部坐标轴；弯曲和横向剪切分量不含热应变。
 */
static int nl_shell_force_only(const CcxNlElementCache *cache,
                               const double *u_local, double *f_local,
                               const double *nodal_temperature_change,
                               CcxError *error)
{
    double d_local[CCX_MAX_ELEMENT_DOFS];
    double local_force[CCX_MAX_ELEMENT_DOFS];
    double global_thermal[CCX_MAX_ELEMENT_DOFS];
    double local_thermal[CCX_MAX_ELEMENT_DOFS];
    double axes_current[3][3];
    int dof_count = cache->local_dof_count;
    int i;
    int j;
    int status;

    status = nl_shell_local_deformation(cache, u_local, d_local,
                                        axes_current, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < dof_count; ++i) {
        double value = 0.0;
        for (j = 0; j < dof_count; ++j) {
            value += cache->local_stiffness[
                         (size_t)i * (size_t)dof_count + (size_t)j] *
                     d_local[j];
        }
        local_force[i] = value;
    }
    if (nodal_temperature_change != NULL) {
        memset(global_thermal, 0, sizeof(global_thermal));
        status = ccx_shell_thermal_load(
            &cache->shell, cache->material, nodal_temperature_change,
            global_thermal, error);
        if (status != CCX_OK) {
            return status;
        }
        ccx_shell_global_to_local(&cache->shell, global_thermal,
                                  local_thermal);
        for (i = 0; i < dof_count; ++i) {
            local_force[i] -= local_thermal[i];
        }
    }
    nl_transform_vector_to_global(axes_current, cache->node_count,
                                  local_force, f_local);
    return CCX_OK;
}

/*
 * 计算梁单元的当前位置内力和切线刚度。
 * cache：梁单元缓存；u_local：整体局部自由度向量；f_local：输出内力；
 * k_local：输出切线，传 NULL 时跳过；
 * nodal_temperature_change：节点当前温差数组，传 NULL 表示无温差；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或求解错误返回相应错误码。
 */
static int nl_beam_internal(const CcxNlElementCache *cache,
                            const double *u_local, double *f_local,
                            double *k_local,
                            const double *nodal_temperature_change,
                            CcxError *error)
{
    if (k_local == NULL) {
        return nl_beam_force_only(cache, u_local, f_local,
                                  nodal_temperature_change, error);
    }
    return nl_numerical_tangent(cache, u_local, f_local, k_local,
                                nl_beam_force_only, nodal_temperature_change,
                                error);
}

/*
 * 计算壳单元的当前位置内力和切线刚度。
 * cache：壳单元缓存；u_local：整体局部自由度向量；f_local：输出内力；
 * k_local：输出切线，传 NULL 时跳过；
 * nodal_temperature_change：节点当前温差数组，传 NULL 表示无温差；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或求解错误返回相应错误码。
 */
static int nl_shell_internal(const CcxNlElementCache *cache,
                             const double *u_local, double *f_local,
                             double *k_local,
                             const double *nodal_temperature_change,
                             CcxError *error)
{
    if (k_local == NULL) {
        return nl_shell_force_only(cache, u_local, f_local,
                                   nodal_temperature_change, error);
    }
    return nl_numerical_tangent(cache, u_local, f_local, k_local,
                                nl_shell_force_only,
                                nodal_temperature_change, error);
}

/*
 * 计算连接单元（弹簧）的局部查询温度。
 * cache：连接单元缓存；nodal_total_temperature：长度 node_count 的节点总温度
 * 数组，传 NULL 时回退到模型节点初始温度。
 * SPRINGA/SPRING2 取两节点温度算术平均，SPRING1 取单节点温度；通用按单元
 * 节点数取算术平均以实现上述约定。
 * 返回值：局部温度。
 */
static double nl_connection_temperature(
    const CcxNlElementCache *cache, const double *nodal_total_temperature)
{
    const CcxElement *element = cache->element;
    int node_count = element->node_count;
    double sum = 0.0;
    int a;

    if (node_count <= 0) {
        return 0.0;
    }
    for (a = 0; a < node_count; ++a) {
        if (nodal_total_temperature != NULL) {
            sum += nodal_total_temperature[a];
        } else if (cache->model != NULL &&
                   element->node_index[a] >= 0 &&
                   element->node_index[a] < cache->model->node_count) {
            sum += cache->model->nodes[element->node_index[a]]
                       .initial_temperature;
        }
    }
    return sum / (double)node_count;
}

/*
 * 按单元类别分派并计算当前位置内力和切线刚度。
 * cache：单元缓存；u_local：局部自由度向量；f_local：输出内力；
 * k_local：输出切线，传 NULL 时跳过；history：已提交的积分点材料历史；
 * trial_history：输出试验材料历史，传 NULL 时跳过；
 * nodal_temperature：节点当前温差数组；time_increment：当前增量时间增量；
 * step_time：增量结束时的分析步时间；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int nl_element_internal(const CcxNlElementCache *cache,
                               const double *u_local, double *f_local,
                               double *k_local,
                               const CcxMaterialHistory *history,
                               CcxMaterialHistory *trial_history,
                               const double *nodal_temperature,
                               const double *nodal_total_temperature,
                               double time_increment, double step_time,
                               CcxError *error)
{
    const CcxElementCategory category = cache->info->category;

    if (category == CCX_CATEGORY_SOLID) {
        return nl_solid_internal(cache, u_local, f_local, k_local, NULL,
                                 NULL, history, trial_history,
                                 nodal_temperature, nodal_total_temperature,
                                 time_increment, step_time, error);
    }
    if (category == CCX_CATEGORY_TRUSS) {
        if (cache->element->type == CCX_ELEMENT_T3D3) {
            return nl_truss3_internal(cache, u_local, f_local, k_local,
                                      nodal_temperature, error);
        }
        return nl_truss_internal(cache, u_local, f_local, k_local,
                                 nodal_temperature, error);
    }
    if (category == CCX_CATEGORY_BEAM) {
        return nl_beam_internal(cache, u_local, f_local, k_local,
                                nodal_temperature, error);
    }
    if (category == CCX_CATEGORY_SHELL) {
        return nl_shell_internal(cache, u_local, f_local, k_local,
                                 nodal_temperature, error);
    }
    if (category == CCX_CATEGORY_MEMBRANE) {
        return nl_membrane_internal(cache, u_local, f_local, k_local, NULL,
                                    NULL, nodal_temperature, time_increment,
                                    step_time, error);
    }
    if (category == CCX_CATEGORY_SPRING ||
        category == CCX_CATEGORY_DASHPOT) {
        double temperature = nl_connection_temperature(
            cache, nodal_total_temperature);
        return nl_connection_internal(cache, u_local, f_local, k_local,
                                      temperature, error);
    }
    if (category == CCX_CATEGORY_GAP) {
        return nl_gap_internal(cache, u_local, f_local, k_local, error);
    }
    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "几何非线性单元类别不支持");
    return error->code;
}
