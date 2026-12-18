/*
 * 分析辅助：analysis_transform 源文件。
 * 在线性静力与特征值装配中按节点局部坐标变换旋转单元矩阵、载荷和结果，
 * 并校验 *TRANSFORM 与既有分析/单元组合的边界。
 */

#include "analysis_internal.h"

/*
 * 把长度 p（3 或 6）的块向量按节点局部基进行 T^T 混合：
 * 前三个平动分量做局部到整体变量基的转置旋转，转动分量保持不变。
 * a：行主序 3x3 局部基矩阵，第 j 列为局部轴 j；p：每节点自由度数；
 * in：输入块分量；out：输出块分量。
 */
static void transform_mix_block_vector(const double a[9], int p,
                                       const double *in, double *out)
{
    int component;

    for (component = 0; component < 3; ++component) {
        out[component] = a[0 * 3 + component] * in[0] +
                         a[1 * 3 + component] * in[1] +
                         a[2 * 3 + component] * in[2];
    }
    for (component = 3; component < p; ++component) {
        out[component] = in[component];
    }
}

/*
 * 校验 *TRANSFORM 与当前分析类型、单元和模型组合的兼容性。
 * model：模型；spec：当前分析请求；eigen_mode：1 表示模态/屈曲路径，0 表示
 * 线性静力路径；error：错误对象。
 * 返回值：允许返回 CCX_OK；组合不支持返回 CCX_ERR_UNSUPPORTED。
 */
int analysis_validate_transforms(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 int eigen_mode, CcxError *error)
{
    if (!ccx_model_has_transforms(model)) {
        return CCX_OK;
    }
    if (ccx_model_has_c3d8i(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持 C3D8I 不协调模式单元");
        return error->code;
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持与接触或绑定组合");
        return error->code;
    }
    if (model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持与 *PRE-TENSION SECTION 组合");
        return error->code;
    }
    if (model->rigid_body_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->coupling_definition_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持与 *RIGID BODY、*COUPLING、"
                      "*DISTRIBUTING 或 *DISTRIBUTING COUPLING 组合");
        return error->code;
    }
    if (ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持非线性弹簧 (*SPRING,NONLINEAR)");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持材料非线性模型");
        return error->code;
    }
    if (spec->nlgeom || spec->preload_nlgeom || spec->has_visco) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持几何非线性、*VISCO 或非线性静力");
        return error->code;
    }
    if (spec->has_dynamic || spec->has_modal_dynamic ||
        spec->has_steady_state) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持动力、模态动力或稳态频响分析");
        return error->code;
    }
    (void)eigen_mode;
    return CCX_OK;
}

/*
 * 校验每个变换节点至少具有一个活动的平动自由度 1～3。
 * model：模型；active：整体自由度活动掩码；error：错误对象。
 * 返回值：全部满足返回 CCX_OK，否则返回输入错误。
 */
int analysis_validate_transform_active_dofs(const CcxModel *model,
                                            const unsigned char *active,
                                            CcxError *error)
{
    size_t node;

    if (!ccx_model_has_transforms(model) || active == NULL) {
        return CCX_OK;
    }
    for (node = 0; node < (size_t)model->node_count; ++node) {
        size_t base;

        if (!ccx_model_node_has_transform(model, (ccx_int)node)) {
            continue;
        }
        base = node * 6;
        if (!active[base] && !active[base + 1] && !active[base + 2]) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*TRANSFORM 节点缺少平动自由度：%" PRId64,
                          model->nodes[node].id);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 把单元矩阵从整体坐标刚度旋转到含节点局部变量的分析自由度基：
 * K_var = T^T K T；未变换单元直接返回。
 * model：模型；element：单元；dof_per_node：每节点自由度数；
 * matrix：按节点连续存放的 local_dof_count×local_dof_count 列主序矩阵，
 * 函数就地修改；local_dof_count：矩阵阶数。
 */
void analysis_rotate_element_matrix(const CcxModel *model,
                                    const CcxElement *element,
                                    int dof_per_node, double *matrix,
                                    int local_dof_count)
{
    double bases[CCX_MAX_ELEMENT_NODES][9];
    int rotated[CCX_MAX_ELEMENT_NODES];
    double input[6];
    double output[6];
    int node_position;
    int any = 0;
    int n = local_dof_count;
    int p = dof_per_node;

    if (!ccx_model_has_transforms(model) || matrix == NULL ||
        element == NULL || p <= 0 || p > 6 || n <= 0) {
        return;
    }
    for (node_position = 0; node_position < element->node_count;
         ++node_position) {
        ccx_int node_index = element->node_index[node_position];

        rotated[node_position] = 0;
        if (ccx_model_node_has_transform(model, node_index)) {
            ccx_model_node_transform_matrix(model, node_index,
                                            bases[node_position]);
            rotated[node_position] = 1;
            any = 1;
        }
    }
    if (!any) {
        return;
    }
    {
        int row;
        int column;

        for (node_position = 0; node_position < element->node_count;
             ++node_position) {
            int j;
            int c;
            int l;

            if (!rotated[node_position]) {
                continue;
            }
            j = node_position;
            for (row = 0; row < n; ++row) {
                for (c = 0; c < p; ++c) {
                    input[c] = matrix[(size_t)row * (size_t)n +
                                      (size_t)j * (size_t)p + (size_t)c];
                }
                transform_mix_block_vector(bases[j], p, input, output);
                for (l = 0; l < p; ++l) {
                    matrix[(size_t)row * (size_t)n +
                           (size_t)j * (size_t)p + (size_t)l] = output[l];
                }
            }
        }
        for (node_position = 0; node_position < element->node_count;
             ++node_position) {
            int i;
            int c;
            int l;

            if (!rotated[node_position]) {
                continue;
            }
            i = node_position;
            for (column = 0; column < n; ++column) {
                for (c = 0; c < p; ++c) {
                    input[c] = matrix[((size_t)i * (size_t)p + (size_t)c) *
                                          (size_t)n +
                                      (size_t)column];
                }
                transform_mix_block_vector(bases[i], p, input, output);
                for (l = 0; l < p; ++l) {
                    matrix[((size_t)i * (size_t)p + (size_t)l) *
                               (size_t)n +
                           (size_t)column] = output[l];
                }
            }
        }
    }
}

/*
 * 把单元载荷向量从整体分量旋转到节点局部变量分量（f_local=T^T f_global）。
 * model：模型；element：单元；dof_per_node：每节点自由度数；
 * vector：长度 local_dof_count 的单元向量，函数就地修改；
 * local_dof_count：向量长度。
 */
void analysis_rotate_element_vector_to_local(const CcxModel *model,
                                             const CcxElement *element,
                                             int dof_per_node, double *vector,
                                             int local_dof_count)
{
    int node_position;
    int p = dof_per_node;

    if (!ccx_model_has_transforms(model) || vector == NULL ||
        element == NULL || p <= 0 || p > 6 || local_dof_count <= 0) {
        return;
    }
    for (node_position = 0; node_position < element->node_count;
         ++node_position) {
        ccx_int node_index = element->node_index[node_position];
        double basis[9];
        double input[6];
        double output[6];
        int c;

        if (!ccx_model_node_has_transform(model, node_index)) {
            continue;
        }
        ccx_model_node_transform_matrix(model, node_index, basis);
        for (c = 0; c < p; ++c) {
            input[c] = vector[(size_t)node_position * (size_t)p +
                              (size_t)c];
        }
        transform_mix_block_vector(basis, p, input, output);
        for (c = 0; c < p; ++c) {
            vector[(size_t)node_position * (size_t)p + (size_t)c] =
                output[c];
        }
    }
}

/*
 * 把节点数组中的三分量平移量从局部变量旋转回整体坐标。
 * model：模型；values：按节点连续存放的数组；node_count：节点数量；
 * stride：每节点分量数；offset：每节点平移分量起始偏移。
 * 函数就地修改 values，转动分量不变。
 */
void analysis_rotate_node_values_local_to_global(const CcxModel *model,
                                                 double *values,
                                                 size_t node_count,
                                                 size_t stride,
                                                 size_t offset)
{
    size_t node;

    if (!ccx_model_has_transforms(model) || values == NULL ||
        offset + 3 > stride) {
        return;
    }
    for (node = 0; node < node_count; ++node) {
        double local[3];
        double global[3];

        if (!ccx_model_node_has_transform(model, (ccx_int)node)) {
            continue;
        }
        local[0] = values[node * stride + offset];
        local[1] = values[node * stride + offset + 1];
        local[2] = values[node * stride + offset + 2];
        ccx_model_node_transform_local_to_global(model, (ccx_int)node,
                                                 local, global);
        values[node * stride + offset] = global[0];
        values[node * stride + offset + 1] = global[1];
        values[node * stride + offset + 2] = global[2];
    }
}

/*
 * 把节点数组中的三分量平移量从整体坐标旋转到局部变量。
 * model：模型；values：按节点连续存放的数组；node_count：节点数量；
 * stride：每节点分量数；offset：每节点平移分量起始偏移。
 * 函数就地修改 values，转动分量不变。
 */
void analysis_rotate_node_values_global_to_local(const CcxModel *model,
                                                 double *values,
                                                 size_t node_count,
                                                 size_t stride,
                                                 size_t offset)
{
    size_t node;

    if (!ccx_model_has_transforms(model) || values == NULL ||
        offset + 3 > stride) {
        return;
    }
    for (node = 0; node < node_count; ++node) {
        double global[3];
        double local[3];

        if (!ccx_model_node_has_transform(model, (ccx_int)node)) {
            continue;
        }
        global[0] = values[node * stride + offset];
        global[1] = values[node * stride + offset + 1];
        global[2] = values[node * stride + offset + 2];
        ccx_model_node_transform_global_to_local(model, (ccx_int)node,
                                                 global, local);
        values[node * stride + offset] = local[0];
        values[node * stride + offset + 1] = local[1];
        values[node * stride + offset + 2] = local[2];
    }
}
