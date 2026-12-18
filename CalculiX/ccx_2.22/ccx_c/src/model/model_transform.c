/*
 * 模型数据：model_transform 源文件。
 * 保存 *TRANSFORM 节点局部坐标变换定义并按旧程序约定构造逐节点局部基矩阵。
 */

#include "model_internal.h"

/*
 * 计算三个分量的点积。
 * a、b：长度 3 的向量。
 * 返回值：a 与 b 的点积。
 */
static double transform_dot(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/*
 * 计算两个三分量向量的叉积。
 * a、b：输入向量；out：输出叉积 a×b。
 */
static void transform_cross(const double a[3], const double b[3],
                            double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

/*
 * 归一化三分量向量。
 * vector：待归一化的向量，函数就地修改；limit：最小长度容差。
 * 返回值：有限且长度大于 limit 时返回 1，否则返回 0 且不修改 vector。
 */
static int transform_normalize(double vector[3], double limit)
{
    double norm;

    if (!isfinite(vector[0]) || !isfinite(vector[1]) ||
        !isfinite(vector[2])) {
        return 0;
    }
    norm = sqrt(transform_dot(vector, vector));
    if (!isfinite(norm) || norm <= limit) {
        return 0;
    }
    vector[0] /= norm;
    vector[1] /= norm;
    vector[2] /= norm;
    return 1;
}

/*
 * 按定义和节点坐标构造局部坐标基矩阵。
 * definition：变换定义；xyz：节点整体坐标；matrix：输出行主序 3x3 矩阵，
 * 第 j 列为局部轴 j 在整体坐标中的单位向量；error：错误对象。
 * 返回值：定义有效返回 CCX_OK，零长度轴/方向或平行方向返回输入错误。
 */
static int transform_build_matrix(const CcxTransform *definition,
                                  const double xyz[3], double matrix[9],
                                  CcxError *error)
{
    double e1[3];
    double e2[3];
    double e3[3];
    int row;

    if (definition->system == 1) {
        e1[0] = definition->raw[0];
        e1[1] = definition->raw[1];
        e1[2] = definition->raw[2];
        e2[0] = definition->raw[3];
        e2[1] = definition->raw[4];
        e2[2] = definition->raw[5];
        if (!transform_normalize(e1, CCX_TRANSFORM_AXIS_TOL)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*TRANSFORM 矩形的第一方向向量长度为零或无效");
            return error->code;
        }
        {
            double projection = transform_dot(e1, e2);

            e2[0] -= projection * e1[0];
            e2[1] -= projection * e1[1];
            e2[2] -= projection * e1[2];
        }
        if (!transform_normalize(e2, CCX_TRANSFORM_AXIS_TOL)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*TRANSFORM 矩形的第二方向向量与第一方向平行或为零");
            return error->code;
        }
        transform_cross(e1, e2, e3);
    } else if (definition->system == 2) {
        double axis[3];
        double radial[3];
        double projection;

        axis[0] = definition->raw[3] - definition->raw[0];
        axis[1] = definition->raw[4] - definition->raw[1];
        axis[2] = definition->raw[5] - definition->raw[2];
        if (!transform_normalize(axis, CCX_TRANSFORM_AXIS_TOL)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*TRANSFORM 圆柱轴线上两点重合或轴向量无效");
            return error->code;
        }
        radial[0] = xyz[0] - definition->raw[0];
        radial[1] = xyz[1] - definition->raw[1];
        radial[2] = xyz[2] - definition->raw[2];
        projection = transform_dot(radial, axis);
        e1[0] = radial[0] - projection * axis[0];
        e1[1] = radial[1] - projection * axis[1];
        e1[2] = radial[2] - projection * axis[2];
        if (sqrt(transform_dot(e1, e1)) <
            CCX_TRANSFORM_AXIS_COMPONENT_TOL) {
            if (fabs(axis[0]) > CCX_TRANSFORM_AXIS_COMPONENT_TOL) {
                e1[0] = -axis[1] / axis[0];
                e1[1] = 1.0;
                e1[2] = 0.0;
            } else if (fabs(axis[1]) >
                       CCX_TRANSFORM_AXIS_COMPONENT_TOL) {
                e1[0] = 0.0;
                e1[1] = -axis[2] / axis[1];
                e1[2] = 1.0;
            } else {
                e1[0] = 1.0;
                e1[1] = 0.0;
                e1[2] = -axis[0] / axis[2];
            }
        }
        if (!transform_normalize(e1, CCX_TRANSFORM_AXIS_TOL)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "*TRANSFORM 圆柱轴上节点局部基构造失败");
            return error->code;
        }
        e3[0] = axis[0];
        e3[1] = axis[1];
        e3[2] = axis[2];
        transform_cross(e3, e1, e2);
        if (!transform_normalize(e2, CCX_TRANSFORM_AXIS_TOL)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*TRANSFORM 圆柱局部基正交化失败");
            return error->code;
        }
    } else {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*TRANSFORM 坐标系类型无效");
        return error->code;
    }
    for (row = 0; row < 3; ++row) {
        matrix[row * 3 + 0] = e1[row];
        matrix[row * 3 + 1] = e2[row];
        matrix[row * 3 + 2] = e3[row];
    }
    return CCX_OK;
}

/*
 * 向模型追加一条 *TRANSFORM 定义并赋给指定节点集合。
 * model：模型；nset_name：节点集合名称；system：1 矩形、2 圆柱；
 * raw：六个变换数据；error：错误对象。
 * 返回值：成功返回 CCX_OK；集合不存在/为空、节点不存在/重复变换、数据无效
 * 或内存不足返回相应错误码。成功修改模型变换数组和相关节点的变换索引。
 */
int ccx_model_add_transform(CcxModel *model, const char *nset_name,
                            int system, const double raw[6],
                            CcxError *error)
{
    ccx_int set_index;
    const CcxIdSet *set;
    CcxTransform *transform;
    ccx_int i;
    int status;

    if (model == NULL || nset_name == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "*TRANSFORM 参数为空");
        return error->code;
    }
    if (system != 1 && system != 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*TRANSFORM 坐标系类型无效");
        return error->code;
    }
    if (raw == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*TRANSFORM 缺少六个数据值");
        return error->code;
    }
    for (i = 0; i < 6; ++i) {
        if (!isfinite(raw[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*TRANSFORM 数据必须为有限数");
            return error->code;
        }
    }
    set_index = ccx_model_find_node_set(model, nset_name);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*TRANSFORM 引用了未定义的节点集合：%s", nset_name);
        return error->code;
    }
    set = &model->node_sets[set_index];
    if (set->count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*TRANSFORM 引用的节点集合为空：%s", nset_name);
        return error->code;
    }
    for (i = 0; i < set->count; ++i) {
        ccx_int node_index = ccx_model_find_node(model, set->ids[i]);

        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*TRANSFORM 节点集合引用了不存在的节点：%" PRId64,
                          set->ids[i]);
            return error->code;
        }
        if (model->nodes[node_index].transform_index >= 0) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*TRANSFORM 节点重复定义：%" PRId64,
                          set->ids[i]);
            return error->code;
        }
    }
    {
        CcxTransform candidate;
        double matrix[9];

        candidate.system = system;
        for (i = 0; i < 6; ++i) {
            candidate.raw[i] = raw[i];
        }
        status = transform_build_matrix(
            &candidate,
            (set->count > 0 &&
             ccx_model_find_node(model, set->ids[0]) != CCX_INDEX_NONE)
                ? model->nodes[ccx_model_find_node(model, set->ids[0])].xyz
                : (const double[3]){0.0, 0.0, 0.0},
            matrix, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    status = reserve_array((void **)&model->transforms,
                           &model->transform_capacity,
                           (size_t)model->transform_count + 1,
                           sizeof(*model->transforms), "局部坐标变换数组",
                           error);
    if (status != CCX_OK) {
        return status;
    }
    transform = &model->transforms[model->transform_count];
    transform->system = system;
    for (i = 0; i < 6; ++i) {
        transform->raw[i] = raw[i];
    }
    {
        ccx_int transform_index = model->transform_count;

        ++model->transform_count;
        for (i = 0; i < set->count; ++i) {
            ccx_int node_index = ccx_model_find_node(model, set->ids[i]);

            model->nodes[node_index].transform_index = transform_index;
        }
    }
    return CCX_OK;
}

/*
 * 判断模型中是否定义了任意节点局部坐标变换。
 * model：模型。
 * 返回值：存在 *TRANSFORM 定义返回 1，否则返回 0。
 */
int ccx_model_has_transforms(const CcxModel *model)
{
    return (model != NULL && model->transform_count > 0) ? 1 : 0;
}

/*
 * 判断指定节点是否定义了局部坐标变换。
 * model：模型；node_index：节点数组索引。
 * 返回值：节点有效且已变换返回 1，否则返回 0。
 */
int ccx_model_node_has_transform(const CcxModel *model, ccx_int node_index)
{
    if (model == NULL || node_index < 0 ||
        node_index >= model->node_count) {
        return 0;
    }
    return model->nodes[node_index].transform_index >= 0 ? 1 : 0;
}

/*
 * 计算节点局部坐标基矩阵，未变换节点返回单位矩阵。
 * model：模型；node_index：节点数组索引；matrix：输出行主序 3x3 矩阵，
 * 第 j 列为局部轴 j 在整体坐标中的单位向量。
 */
void ccx_model_node_transform_matrix(const CcxModel *model,
                                     ccx_int node_index, double matrix[9])
{
    ccx_int transform_index;

    matrix[0] = 1.0;
    matrix[1] = 0.0;
    matrix[2] = 0.0;
    matrix[3] = 0.0;
    matrix[4] = 1.0;
    matrix[5] = 0.0;
    matrix[6] = 0.0;
    matrix[7] = 0.0;
    matrix[8] = 1.0;
    if (model == NULL || node_index < 0 ||
        node_index >= model->node_count) {
        return;
    }
    transform_index = model->nodes[node_index].transform_index;
    if (transform_index < 0 ||
        transform_index >= model->transform_count) {
        return;
    }
    {
        const CcxTransform *definition =
            &model->transforms[transform_index];
        CcxError error;
        ccx_error_init(&error);
        if (transform_build_matrix(
                definition, model->nodes[node_index].xyz, matrix,
                &error) != CCX_OK) {
            matrix[0] = 1.0;
            matrix[4] = 1.0;
            matrix[8] = 1.0;
            matrix[1] = matrix[2] = matrix[3] = 0.0;
            matrix[5] = matrix[6] = matrix[7] = 0.0;
        }
    }
}

/*
 * 把节点整体三分量向量旋转到局部坐标。
 * model：模型；node_index：节点数组索引；global：整体分量；local：输出局部
 * 分量（local_j = e_j·global）；未变换节点直接复制。
 */
void ccx_model_node_transform_global_to_local(const CcxModel *model,
                                              ccx_int node_index,
                                              const double global[3],
                                              double local[3])
{
    double matrix[9];
    int component;

    if (!ccx_model_node_has_transform(model, node_index)) {
        local[0] = global[0];
        local[1] = global[1];
        local[2] = global[2];
        return;
    }
    ccx_model_node_transform_matrix(model, node_index, matrix);
    for (component = 0; component < 3; ++component) {
        local[component] = matrix[0 * 3 + component] * global[0] +
                           matrix[1 * 3 + component] * global[1] +
                           matrix[2 * 3 + component] * global[2];
    }
}

/*
 * 把节点局部三分量向量旋转回整体坐标。
 * model：模型；node_index：节点数组索引；local：局部分量；global：输出整体
 * 分量（global_g = Σ_j e_j[g]*local_j）；未变换节点直接复制。
 */
void ccx_model_node_transform_local_to_global(const CcxModel *model,
                                              ccx_int node_index,
                                              const double local[3],
                                              double global[3])
{
    double matrix[9];
    int component;

    if (!ccx_model_node_has_transform(model, node_index)) {
        global[0] = local[0];
        global[1] = local[1];
        global[2] = local[2];
        return;
    }
    ccx_model_node_transform_matrix(model, node_index, matrix);
    for (component = 0; component < 3; ++component) {
        global[component] = matrix[component * 3 + 0] * local[0] +
                            matrix[component * 3 + 1] * local[1] +
                            matrix[component * 3 + 2] * local[2];
    }
}
