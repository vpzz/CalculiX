/*
 * 模型数据：*MPC 几何约束定义与方程登记源文件。
 */

#include "model_internal.h"

/*
 * 登记一个 *MPC 几何约束定义并复制节点索引数组。
 * model：模型；kind：约束类型；label：标签名称；node_indices：按定义顺序的
 * 节点数组索引；node_count：节点数量；reference_length：BEAM 初始长度；
 * jmax：主导坐标方向 0 到 2；out_index：输出定义数组索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_model_add_mpc_definition(CcxModel *model, int kind, const char *label,
                                 const ccx_int *node_indices,
                                 ccx_int node_count, double reference_length,
                                 int jmax, ccx_int *out_index,
                                 CcxError *error)
{
    CcxMpcDefinition *record;
    ccx_int i;
    int status;

    if (model == NULL || error == NULL || label == NULL ||
        label[0] == '\0' || strlen(label) >= CCX_NAME_MAX ||
        node_indices == NULL || node_count <= 0 || jmax < 0 || jmax > 2 ||
        kind < CCX_MPC_CONSTRAINT_BEAM ||
        (kind > CCX_MPC_CONSTRAINT_PLANE &&
         kind != CCX_MPC_CONSTRAINT_DIST)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "*MPC 几何约束定义参数无效");
        return error->code;
    }
    for (i = 0; i < node_count; ++i) {
        if (node_indices[i] < 0 ||
            node_indices[i] >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "*MPC 几何约束引用了不存在的节点");
            return error->code;
        }
    }
    status = reserve_array((void **)&model->mpc_definitions,
                           &model->mpc_definition_capacity,
                           (size_t)model->mpc_definition_count + 1,
                           sizeof(*model->mpc_definitions),
                           "*MPC 几何约束定义数组", error);
    if (status != CCX_OK) {
        return status;
    }
    record = &model->mpc_definitions[model->mpc_definition_count];
    memset(record, 0, sizeof(*record));
    record->node_indices = (ccx_int *)malloc(
        (size_t)node_count * sizeof(*record->node_indices));
    if (record->node_indices == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配 *MPC 几何约束节点数组失败");
        return error->code;
    }
    memcpy(record->node_indices, node_indices,
           (size_t)node_count * sizeof(*record->node_indices));
    snprintf(record->label, sizeof(record->label), "%s", label);
    record->kind = kind;
    record->node_count = node_count;
    record->reference_length = reference_length;
    record->jmax = jmax;
    record->axis_node_index = -1;
    if (out_index != NULL) {
        *out_index = model->mpc_definition_count;
    }
    ++model->mpc_definition_count;
    return CCX_OK;
}

/*
 * 登记一个 MEANROT *MPC 定义并复制唯一节点云节点索引。
 * model：模型；label：输入标签；cloud_nodes：节点云唯一节点索引数组；
 * cloud_count：节点云节点数量；axis_node_index：转轴节点数组索引；
 * out_index：输出定义数组索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_model_add_mpc_meanrot_definition(CcxModel *model, const char *label,
                                         const ccx_int *cloud_nodes,
                                         ccx_int cloud_count,
                                         ccx_int axis_node_index,
                                         ccx_int *out_index, CcxError *error)
{
    CcxMpcDefinition *record;
    ccx_int i;
    int status;

    if (model == NULL || error == NULL || label == NULL ||
        label[0] == '\0' || strlen(label) >= CCX_NAME_MAX ||
        cloud_nodes == NULL || cloud_count <= 0 ||
        axis_node_index < 0 || axis_node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "MEANROT *MPC 定义参数无效");
        return error->code;
    }
    for (i = 0; i < cloud_count; ++i) {
        if (cloud_nodes[i] < 0 || cloud_nodes[i] >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "MEANROT *MPC 引用了不存在的节点");
            return error->code;
        }
    }
    status = reserve_array((void **)&model->mpc_definitions,
                           &model->mpc_definition_capacity,
                           (size_t)model->mpc_definition_count + 1,
                           sizeof(*model->mpc_definitions),
                           "*MPC 几何约束定义数组", error);
    if (status != CCX_OK) {
        return status;
    }
    record = &model->mpc_definitions[model->mpc_definition_count];
    memset(record, 0, sizeof(*record));
    record->node_indices = (ccx_int *)malloc(
        (size_t)cloud_count * sizeof(*record->node_indices));
    if (record->node_indices == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配 MEANROT 节点云数组失败");
        return error->code;
    }
    memcpy(record->node_indices, cloud_nodes,
           (size_t)cloud_count * sizeof(*record->node_indices));
    snprintf(record->label, sizeof(record->label), "%s", label);
    record->kind = CCX_MPC_CONSTRAINT_MEANROT;
    record->node_count = cloud_count;
    record->reference_length = 0.0;
    record->jmax = 0;
    record->axis_node_index = axis_node_index;
    if (out_index != NULL) {
        *out_index = model->mpc_definition_count;
    }
    ++model->mpc_definition_count;
    return CCX_OK;
}

/*
 * 判断几何 *MPC 定义是否要求自动进入几何非线性路径。
 * model：模型。
 * 返回值：存在 BEAM/STRAIGHT/PLANE 定义返回 1，仅 MEANROT 或无定义返回 0。
 */
int ccx_model_mpc_requires_nlgeom(const CcxModel *model)
{
    ccx_int i;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < model->mpc_definition_count; ++i) {
        int kind = model->mpc_definitions[i].kind;

        if ((kind >= CCX_MPC_CONSTRAINT_BEAM &&
             kind <= CCX_MPC_CONSTRAINT_PLANE) ||
            kind == CCX_MPC_CONSTRAINT_DIST) {
            return 1;
        }
    }
    return 0;
}

/*
 * 登记一条几何 MPC 方程并检查依赖自由度冲突。
 * model：模型；terms：方程项数组，第一项为依赖自由度；term_count：项数；
 * mpc_kind：约束类型；mpc_group：对应几何约束定义索引；mpc_target_node：
 * 被约束节点索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，依赖自由度重复、参数无效或内存不足返回错误码。
 */
int ccx_model_add_mpc_equation(CcxModel *model, const CcxMpcTerm *terms,
                               int term_count, int mpc_kind,
                               ccx_int mpc_group, ccx_int mpc_target_node,
                               CcxError *error)
{
    ccx_int i;

    if (model == NULL || error == NULL || terms == NULL ||
        term_count < 2 || mpc_kind < CCX_MPC_CONSTRAINT_BEAM ||
        mpc_kind > CCX_MPC_CONSTRAINT_DIST || mpc_group < 0 ||
        mpc_group >= model->mpc_definition_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "*MPC 几何约束方程参数无效");
        return error->code;
    }
    for (i = 0; i < model->equation_count; ++i) {
        const CcxMpcEquation *existing = &model->equations[i];

        if (existing->terms == NULL || existing->term_count < 1) {
            continue;
        }
        if (existing->terms[0].node_index == terms[0].node_index &&
            existing->terms[0].dof == terms[0].dof) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "节点已有依赖自由度约束冲突：节点 %" PRId64
                          " 自由度 %d 已作为其他多点约束的依赖自由度",
                          model->nodes[terms[0].node_index].id,
                          terms[0].dof);
            return error->code;
        }
    }
    return model_add_equation_with_kind(model, terms, term_count, mpc_kind,
                                        mpc_group, mpc_target_node, error);
}
