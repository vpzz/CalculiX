/*
 * 模型数据：刚性体线性约束（*RIGID BODY）源文件。
 * 保存刚性体记录，生成线性小转动多点约束方程，并校验从节点的自由度类别。
 */

#include "model_internal.h"

/*
 * 判断节点是否通过单元连接具有转动自由度或非三个平移自由度。
 * model：模型；node：节点数组索引。
 * 返回值：梁、壳、二维实体节点或连接单元在该节点使用 4 到 6 自由度时返回 1，
 * 否则返回 0。无单元连接的节点返回 0。
 */
static int rigid_body_node_has_rotation(const CcxModel *model, ccx_int node)
{
    size_t i;
    int j;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;
        int contains = 0;
        int first_dof;
        int second_dof;

        for (j = 0; j < element->node_count; ++j) {
            if (element->node_index[j] == node) {
                contains = 1;
                break;
            }
        }
        if (!contains) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            continue;
        }
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            if (element->type == CCX_ELEMENT_SPRINGA ||
                element->type == CCX_ELEMENT_DASHPOTA) {
                continue;
            }
            if (info->category == CCX_CATEGORY_SPRING) {
                first_dof = element->spring_dof1;
                second_dof = element->spring_dof2;
            } else {
                first_dof = element->dashpot_dof1;
                second_dof = element->dashpot_dof2;
            }
            if (element->type == CCX_ELEMENT_SPRING1 ||
                element->type == CCX_ELEMENT_DASHPOT1) {
                if (element->node_index[0] == node && first_dof > 3) {
                    return 1;
                }
            } else {
                if (element->node_index[0] == node && first_dof > 3) {
                    return 1;
                }
                if (element->node_index[1] == node && second_dof > 3) {
                    return 1;
                }
            }
            continue;
        }
        if (info->category == CCX_CATEGORY_BEAM ||
            info->category == CCX_CATEGORY_SHELL) {
            return 1;
        }
        if (info->category == CCX_CATEGORY_SOLID && info->dimension != 3) {
            return 1;
        }
        if (info->dof_per_node != 3) {
            return 1;
        }
    }
    return 0;
}

/*
 * 查询现有方程中是否存在以给定自由度为首项的依赖关系。
 * model：模型；node：节点数组索引；dof：整体自由度编号 1 到 6。
 * 返回值：存在返回 1，否则返回 0。
 */
static int rigid_body_has_dependent_equation(const CcxModel *model,
                                             ccx_int node, int dof)
{
    size_t i;

    for (i = 0; i < (size_t)model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        if (equation->term_count > 0 &&
            equation->terms[0].node_index == node &&
            equation->terms[0].dof == dof) {
            return 1;
        }
    }
    return 0;
}

/*
 * 向模型加入一个 *RIGID BODY 记录并生成对应的线性刚性体多点约束方程。
 * model：模型；nset_name：节点集或单元集名称；ref_node_index：REF NODE 节点数组
 * 索引，其坐标作为转动中心；rot_node_index：ROT NODE 节点数组索引，其 1 到
 * 3 自由度作为绕整体 x、y、z 轴的小转动广义坐标；node_indices：节点集合
 * 展开得到的从节点数组索引；node_count：从节点数量；error：错误对象。
 * 副作用：在 model 中追加刚性体记录并追加 3*node_count 个齐次方程；从节点
 * 为 REF 或 ROT 节点时按旧程序语义跳过。若任何一步失败，已追加的方程和记录
 * 全部回滚。
 * 返回值：成功返回 CCX_OK，输入无效、依赖自由度重复或内存不足返回相应错误码。
 */
int ccx_model_add_rigid_body(CcxModel *model, const char *nset_name,
                             ccx_int ref_node_index, ccx_int rot_node_index,
                             const ccx_int *node_indices, ccx_int node_count,
                             CcxError *error)
{
    ccx_int *filtered = NULL;
    ccx_int filtered_count = 0;
    size_t i;
    ccx_int n;
    int j;
    int k;
    int status;
    size_t equation_start;
    CcxRigidBody *record;

    if (model == NULL || nset_name == NULL || error == NULL ||
        nset_name[0] == '\0') {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "刚性体定义参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    if (ref_node_index < 0 || ref_node_index >= model->node_count ||
        rot_node_index < 0 || rot_node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "刚性体 REF NODE 或 ROT NODE 不存在");
        return error->code;
    }
    if (node_indices == NULL || node_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "刚性体节点集为空");
        return error->code;
    }
    filtered = (ccx_int *)malloc((size_t)node_count * sizeof(*filtered));
    if (filtered == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配刚性体节点数组失败");
        return error->code;
    }
    for (n = 0; n < node_count; ++n) {
        ccx_int node = node_indices[n];
        ccx_int existing;

        if (node < 0 || node >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "刚性体引用了不存在的节点");
            free(filtered);
            return error->code;
        }
        if (node == ref_node_index || node == rot_node_index) {
            continue;
        }
        for (existing = 0; existing < filtered_count; ++existing) {
            if (filtered[existing] == node) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "刚性体节点重复：%" PRId64,
                              model->nodes[node].id);
                free(filtered);
                return error->code;
            }
        }
        filtered[filtered_count++] = node;
    }
    if (filtered_count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "刚性体节点集为空或仅包含 REF NODE 与 ROT NODE");
        free(filtered);
        return error->code;
    }
    for (n = 0; n < filtered_count; ++n) {
        for (j = 0; j < 3; ++j) {
            if (rigid_body_has_dependent_equation(model, filtered[n],
                                                  j + 1)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "刚性体从节点 %" PRId64
                              " 第 %d 自由度已被其他多点约束作为依赖自由度",
                              model->nodes[filtered[n]].id, j + 1);
                free(filtered);
                return error->code;
            }
        }
    }
    status = reserve_array((void **)&model->rigid_bodies,
                           &model->rigid_body_capacity,
                           (size_t)model->rigid_body_count + 1,
                           sizeof(*model->rigid_bodies), "刚性体记录数组",
                           error);
    if (status != CCX_OK) {
        free(filtered);
        return status;
    }
    equation_start = (size_t)model->equation_count;
    for (n = 0; n < filtered_count && status == CCX_OK; ++n) {
        const CcxNode *node = &model->nodes[filtered[n]];
        const CcxNode *ref = &model->nodes[ref_node_index];
        double r[3];
        int axis;

        for (axis = 0; axis < 3; ++axis) {
            r[axis] = node->xyz[axis] - ref->xyz[axis];
        }
        for (j = 0; j < 3; ++j) {
            CcxMpcTerm terms[5];
            double coefficient[3];
            int term_count = 0;

            terms[term_count].node_index = filtered[n];
            terms[term_count].dof = j + 1;
            terms[term_count].coefficient = 1.0;
            ++term_count;
            terms[term_count].node_index = ref_node_index;
            terms[term_count].dof = j + 1;
            terms[term_count].coefficient = -1.0;
            ++term_count;
            coefficient[0] = 0.0;
            coefficient[1] = 0.0;
            coefficient[2] = 0.0;
            if (j == 0) {
                coefficient[1] = -r[2];
                coefficient[2] = r[1];
            } else if (j == 1) {
                coefficient[0] = r[2];
                coefficient[2] = -r[0];
            } else {
                coefficient[0] = -r[1];
                coefficient[1] = r[0];
            }
            for (k = 0; k < 3; ++k) {
                if (coefficient[k] != 0.0) {
                    terms[term_count].node_index = rot_node_index;
                    terms[term_count].dof = k + 1;
                    terms[term_count].coefficient = coefficient[k];
                    ++term_count;
                }
            }
            status = ccx_model_add_equation(model, terms, term_count, error);
            if (status != CCX_OK) {
                break;
            }
        }
    }
    if (status != CCX_OK) {
        for (i = equation_start; i < (size_t)model->equation_count; ++i) {
            free(model->equations[i].terms);
        }
        model->equation_count = (ccx_int)equation_start;
        free(filtered);
        return status;
    }
    record = &model->rigid_bodies[model->rigid_body_count];
    memset(record, 0, sizeof(*record));
    snprintf(record->nset, sizeof(record->nset), "%s", nset_name);
    record->ref_node_index = ref_node_index;
    record->rot_node_index = rot_node_index;
    record->node_indices = filtered;
    record->node_count = filtered_count;
    ++model->rigid_body_count;
    return CCX_OK;
}

/*
 * 校验模型中全部刚性体记录的节点范围、从节点唯一性和节点自由度类别。
 * model：模型；error：错误对象。
 * 返回值：全部有效返回 CCX_OK；存在梁、壳、二维实体或带转动自由度的连接
 * 单元从节点时返回 CCX_ERR_UNSUPPORTED，索引无效返回相应错误码。
 */
int ccx_model_validate_rigid_bodies(const CcxModel *model, CcxError *error)
{
    size_t i;
    ccx_int n;
    int j;

    if (model == NULL || error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "刚性体校验参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    for (i = 0; i < (size_t)model->rigid_body_count; ++i) {
        const CcxRigidBody *body = &model->rigid_bodies[i];
        if (body->ref_node_index < 0 ||
            body->ref_node_index >= model->node_count ||
            body->rot_node_index < 0 ||
            body->rot_node_index >= model->node_count ||
            body->node_count <= 0 || body->node_indices == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "刚性体记录无效");
            return error->code;
        }
        for (n = 0; n < body->node_count; ++n) {
            ccx_int node = body->node_indices[n];
            if (node < 0 || node >= model->node_count ||
                node == body->ref_node_index ||
                node == body->rot_node_index) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "刚性体从节点索引无效");
                return error->code;
            }
            for (j = 0; j < n; ++j) {
                if (body->node_indices[j] == node) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "刚性体从节点重复：%" PRId64,
                                  model->nodes[node].id);
                    return error->code;
                }
            }
            if (rigid_body_node_has_rotation(model, node)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "刚性体从节点 %" PRId64
                              " 为梁/壳、二维实体或带转动自由度的节点，"
                              "本阶段只支持仅含三个平移自由度的节点",
                              model->nodes[node].id);
                return error->code;
            }
        }
    }
    return CCX_OK;
}
