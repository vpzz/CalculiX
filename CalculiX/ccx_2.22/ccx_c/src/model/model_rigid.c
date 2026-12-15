/*
 * 模型数据：刚性体线性约束（*RIGID BODY）源文件。
 * 保存刚性体记录，生成线性小转动多点约束方程，并校验从节点的自由度类别。
 * 梁/壳等带转动自由度的从节点同时约束平移和转角：转角方程把节点整体
 * 转动自由度 4～6 约束为 ROT NODE 的 1～3 广义转角坐标。
 */

#include "model_internal.h"

/*
 * 计算节点因单元连接而具有的自由度掩码并校验是否可作为刚性体从节点。
 * model：模型；node：节点数组索引；dof_mask：输出位掩码，位 0～2 表示三个
 * 平移自由度，位 3～5 表示三个整体转动自由度；error：错误对象。
 * 返回值：成功返回 CCX_OK；二维实体/轴对称节点或只通过带转动自由度的
 * 弹簧/阻尼器连接的节点返回 CCX_ERR_UNSUPPORTED；内存或索引错误返回相应
 * 错误码。三维实体、桁架、三维实体与梁/壳混合节点、梁/壳节点以及无单元
 * 连接的节点都返回可支持的自由度掩码；无单元连接节点保持三个平移自由度
 * 的既有语义。梁/壳节点即使同时连接带转动自由度的弹簧/阻尼器也按 6
 * 自由度支持，弹簧/阻尼器只贡献该自由度的刚度。
 */
static int rigid_body_node_dof_mask(const CcxModel *model, ccx_int node,
                                    int *dof_mask, CcxError *error)
{
    size_t i;
    int translation = 0;
    int rotation = 0;
    int spring_rotation = 0;
    int planar_solid = 0;
    int connected = 0;
    int j;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;
        int contains = 0;

        for (j = 0; j < element->node_count; ++j) {
            if (element->node_index[j] == node) {
                contains = 1;
                break;
            }
        }
        if (!contains) {
            continue;
        }
        connected = 1;
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "刚性体从节点连接了无效单元类型");
            return error->code;
        }
        if (info->category == CCX_CATEGORY_SOLID) {
            if (info->dimension == 3) {
                translation = 1;
            } else {
                planar_solid = 1;
            }
        } else if (info->category == CCX_CATEGORY_TRUSS) {
            translation = 1;
        } else if (info->category == CCX_CATEGORY_BEAM ||
                   info->category == CCX_CATEGORY_SHELL) {
            translation = 1;
            rotation = 1;
        } else if (info->category == CCX_CATEGORY_MASS) {
            translation = 1;
        } else if (info->category == CCX_CATEGORY_SPRING ||
                   info->category == CCX_CATEGORY_DASHPOT) {
            int first_dof;
            int second_dof;

            if (element->type == CCX_ELEMENT_SPRINGA ||
                element->type == CCX_ELEMENT_DASHPOTA) {
                translation = 1;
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
                if (element->node_index[0] == node) {
                    if (first_dof > 3) {
                        spring_rotation = 1;
                    } else {
                        translation = 1;
                    }
                }
            } else {
                if (element->node_index[0] == node) {
                    if (first_dof > 3) {
                        spring_rotation = 1;
                    } else {
                        translation = 1;
                    }
                }
                if (element->node_index[1] == node) {
                    if (second_dof > 3) {
                        spring_rotation = 1;
                    } else {
                        translation = 1;
                    }
                }
            }
        }
    }
    if (planar_solid) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "刚性体从节点 %" PRId64
                      " 为二维实体/轴对称节点，暂不支持",
                      model->nodes[node].id);
        return error->code;
    }
    if (!rotation && spring_rotation) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "刚性体从节点 %" PRId64
                      " 通过带转动自由度的弹簧/阻尼器连接，暂不支持",
                      model->nodes[node].id);
        return error->code;
    }
    if (!connected) {
        translation = 1;
    }
    *dof_mask = (translation ? 7 : 0) | (rotation ? 56 : 0);
    return CCX_OK;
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
 * 副作用：在 model 中追加刚性体记录；对每个从节点按其单元连接的活动自由度
 * 追加方程：三个平移自由度生成 u_j(node)-u_j(ref)-(q×r)_j=0，梁/壳等带
 * 转动自由度的节点再为三个整体转动自由度生成 θ_j(node)-q_j=0（θ_j 为节点
 * 整体自由度 3+j），r=x_node-x_ref。仅平移的实体/桁架节点只生成三个平移
 * 方程。若任何一步失败，已追加的方程和记录全部回滚。
 * 返回值：成功返回 CCX_OK，输入无效、从节点类型不支持、依赖自由度重复或
 * 内存不足返回相应错误码。
 */
int ccx_model_add_rigid_body(CcxModel *model, const char *nset_name,
                             ccx_int ref_node_index, ccx_int rot_node_index,
                             const ccx_int *node_indices, ccx_int node_count,
                             CcxError *error)
{
    ccx_int *filtered = NULL;
    unsigned char *dof_masks = NULL;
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
    dof_masks = (unsigned char *)calloc((size_t)node_count,
                                        sizeof(*dof_masks));
    if (filtered == NULL || dof_masks == NULL) {
        free(filtered);
        free(dof_masks);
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
            free(dof_masks);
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
                free(dof_masks);
                return error->code;
            }
        }
        filtered[filtered_count++] = node;
    }
    if (filtered_count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "刚性体节点集为空或仅包含 REF NODE 与 ROT NODE");
        free(filtered);
        free(dof_masks);
        return error->code;
    }
    for (n = 0; n < filtered_count; ++n) {
        int mask = 0;

        status = rigid_body_node_dof_mask(model, filtered[n], &mask, error);
        if (status != CCX_OK) {
            free(filtered);
            free(dof_masks);
            return status;
        }
        if (mask != 7 && mask != 63) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "刚性体从节点自由度组合不受支持：%" PRId64,
                          model->nodes[filtered[n]].id);
            free(filtered);
            free(dof_masks);
            return error->code;
        }
        dof_masks[n] = (unsigned char)mask;
        for (j = 0; j < 6; ++j) {
            if ((mask & (1 << j)) == 0) {
                continue;
            }
            if (rigid_body_has_dependent_equation(model, filtered[n],
                                                  j + 1)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "刚性体从节点 %" PRId64
                              " 第 %d 自由度已被其他多点约束作为依赖自由度",
                              model->nodes[filtered[n]].id, j + 1);
                free(filtered);
                free(dof_masks);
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
        free(dof_masks);
        return status;
    }
    equation_start = (size_t)model->equation_count;
    for (n = 0; n < filtered_count && status == CCX_OK; ++n) {
        const CcxNode *node = &model->nodes[filtered[n]];
        const CcxNode *ref = &model->nodes[ref_node_index];
        double r[3];
        int axis;
        int mask = (int)dof_masks[n];

        for (axis = 0; axis < 3; ++axis) {
            r[axis] = node->xyz[axis] - ref->xyz[axis];
        }
        for (j = 0; j < 3; ++j) {
            CcxMpcTerm terms[5];
            double coefficient[3];
            int term_count = 0;

            if ((mask & (1 << j)) == 0) {
                continue;
            }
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
        for (j = 0; status == CCX_OK && j < 3; ++j) {
            CcxMpcTerm terms[2];

            if ((mask & (1 << (3 + j))) == 0) {
                continue;
            }
            terms[0].node_index = filtered[n];
            terms[0].dof = 4 + j;
            terms[0].coefficient = 1.0;
            terms[1].node_index = rot_node_index;
            terms[1].dof = j + 1;
            terms[1].coefficient = -1.0;
            status = ccx_model_add_equation(model, terms, 2, error);
        }
    }
    if (status != CCX_OK) {
        for (i = equation_start; i < (size_t)model->equation_count; ++i) {
            free(model->equations[i].terms);
        }
        model->equation_count = (ccx_int)equation_start;
        free(filtered);
        free(dof_masks);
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
    free(dof_masks);
    return CCX_OK;
}

/*
 * 校验模型中全部刚性体记录的节点范围、从节点唯一性和节点自由度类别。
 * model：模型；error：错误对象。
 * 返回值：全部有效返回 CCX_OK；存在二维实体/轴对称或仅由带转动自由度
 * 弹簧/阻尼器支持的从节点时返回 CCX_ERR_UNSUPPORTED，索引无效返回相应
 * 错误码。梁/壳节点按 6 自由度支持，实体/桁架节点按 3 自由度支持。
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
            int mask = 0;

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
            if (rigid_body_node_dof_mask(model, node, &mask, error) != CCX_OK) {
                return error->code;
            }
            if (mask != 7 && mask != 63) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "刚性体从节点 %" PRId64
                              " 的自由度组合不受支持",
                              model->nodes[node].id);
                return error->code;
            }
        }
    }
    return CCX_OK;
}
