/*
 * 模型数据：model_contact 源文件。
 */

#include "model_internal.h"
#include "../elements/solid_face.h"

/*
 * 加入一条多点约束方程并复制方程项。
 * model：模型；terms：方程项数组，node_index 为节点索引，dof 为 1 到 6；
 * term_count：方程项数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int model_add_equation_with_kind(CcxModel *model, const CcxMpcTerm *terms,
                                 int term_count, int mpc_kind,
                                 ccx_int mpc_group, ccx_int mpc_target_node,
                                 CcxError *error)
{
    int status;
    int i;
    int j;
    CcxMpcEquation *equation;

    if (terms == NULL || term_count < 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "多点约束方程至少需要两项");
        return error->code;
    }
    for (i = 0; i < term_count; ++i) {
        if (terms[i].node_index < 0 || terms[i].node_index >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束引用了不存在的节点");
            return error->code;
        }
        if (terms[i].dof < 1 || terms[i].dof > 6 ||
            !isfinite(terms[i].coefficient)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "多点约束项的自由度或系数无效");
            return error->code;
        }
        for (j = 0; j < i; ++j) {
            if (terms[j].node_index == terms[i].node_index &&
                terms[j].dof == terms[i].dof) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "多点约束同一方程中自由度重复");
                return error->code;
            }
        }
    }
    if (fabs(terms[0].coefficient) <= 1.0e-300) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "多点约束依赖自由度系数为零");
        return error->code;
    }
    status = reserve_array((void **)&model->equations, &model->equation_capacity,
                           model->equation_count + 1, sizeof(*model->equations),
                           "多点约束方程数组", error);
    if (status != CCX_OK) {
        return status;
    }
    equation = &model->equations[model->equation_count];
    equation->terms = (CcxMpcTerm *)calloc((size_t)term_count,
                                           sizeof(*equation->terms));
    if (equation->terms == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配多点约束项失败");
        return error->code;
    }
    equation->term_count = term_count;
    equation->mpc_kind = mpc_kind;
    equation->mpc_group = mpc_group;
    equation->mpc_target_node = mpc_target_node;
    for (i = 0; i < term_count; ++i) {
        equation->terms[i] = terms[i];
    }
    ++model->equation_count;
    return CCX_OK;
}

/*
 * 加入一条普通线性多点约束方程并复制方程项。
 * model：模型；terms：方程项数组；term_count：方程项数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_equation(CcxModel *model, const CcxMpcTerm *terms,
                           int term_count, CcxError *error)
{
    return model_add_equation_with_kind(model, terms, term_count,
                                        CCX_MPC_CONSTRAINT_NONE, -1, -1,
                                        error);
}

/*
 * 按依赖自由度移除一条多点约束方程并压缩方程数组。
 * model：模型；node_index：依赖自由度节点数组索引；dof：自由度 1 到 6；
 * error：错误对象。未找到匹配方程或参数无效时写入错误信息，不修改模型。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_remove_equation_dof(CcxModel *model, ccx_int node_index,
                                  int dof, CcxError *error)
{
    ccx_int i;

    if (model == NULL || error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "移除多点约束参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    if (node_index < 0 || node_index >= model->node_count ||
        dof < 1 || dof > 6) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "移除多点约束的节点或自由度无效");
        return error->code;
    }
    for (i = 0; i < model->equation_count; ++i) {
        CcxMpcEquation *equation = &model->equations[i];

        if (equation->term_count < 1 || equation->terms == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束方程结构无效");
            return error->code;
        }
        if (equation->terms[0].node_index != node_index ||
            equation->terms[0].dof != dof) {
            continue;
        }
        if (equation->mpc_kind != CCX_MPC_CONSTRAINT_NONE) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "不能通过 *EQUATION,REMOVE 移除几何 MPC 约束");
            return error->code;
        }
        free(equation->terms);
        equation->terms = NULL;
        equation->term_count = 0;
        for (; i + 1 < model->equation_count; ++i) {
            model->equations[i] = model->equations[i + 1];
        }
        --model->equation_count;
        model->equations[model->equation_count].terms = NULL;
        model->equations[model->equation_count].term_count = 0;
        model->equations[model->equation_count].mpc_kind =
            CCX_MPC_CONSTRAINT_NONE;
        model->equations[model->equation_count].mpc_group = -1;
        model->equations[model->equation_count].mpc_target_node = -1;
        return CCX_OK;
    }
    ccx_error_set(error, CCX_ERR_INPUT, 0,
                  "未找到与节点 %" PRId64 " 自由度 %d 对应的多点约束方程",
                  model->nodes[node_index].id, dof);
    return error->code;
}

/*
 * 清空模型中的全部多点约束方程并释放各项数组。
 * model：模型，允许为 NULL；保留方程数组容量供后续使用。
 */
void ccx_model_remove_all_equations(CcxModel *model)
{
    ccx_int i;

    if (model == NULL) {
        return;
    }
    for (i = 0; i < model->equation_count; ++i) {
        free(model->equations[i].terms);
        model->equations[i].terms = NULL;
        model->equations[i].term_count = 0;
        model->equations[i].mpc_kind = CCX_MPC_CONSTRAINT_NONE;
        model->equations[i].mpc_group = -1;
        model->equations[i].mpc_target_node = -1;
    }
    model->equation_count = 0;
}

/*
 * 深拷贝模型的多点约束方程及其项数组，用于预载静力步方程快照。
 * model：源模型；out_equations：输出方程数组地址，成功时由调用方拥有；
 * out_count：输出方程数量地址；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足或参数无效返回相应错误码；
 * 失败时不保留任何部分分配。
 */
int ccx_model_copy_equations(const CcxModel *model,
                             CcxMpcEquation **out_equations,
                             ccx_int *out_count, CcxError *error)
{
    CcxMpcEquation *copy;
    ccx_int i;

    if (out_equations == NULL || out_count == NULL || error == NULL ||
        model == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "拷贝多点约束方程参数无效");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    *out_equations = NULL;
    *out_count = 0;
    if (model->equation_count <= 0) {
        return CCX_OK;
    }
    if ((size_t)model->equation_count >
        SIZE_MAX / sizeof(*copy)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "多点约束方程数量过多");
        return error->code;
    }
    copy = (CcxMpcEquation *)calloc((size_t)model->equation_count,
                                    sizeof(*copy));
    if (copy == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配多点约束方程快照失败");
        return error->code;
    }
    for (i = 0; i < model->equation_count; ++i) {
        const CcxMpcEquation *source = &model->equations[i];

        if (source->term_count < 1 || source->terms == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束方程结构无效");
            ccx_model_free_equation_snapshot(copy, i);
            return error->code;
        }
        copy[i].term_count = source->term_count;
        copy[i].mpc_kind = source->mpc_kind;
        copy[i].mpc_group = source->mpc_group;
        copy[i].mpc_target_node = source->mpc_target_node;
        copy[i].terms = (CcxMpcTerm *)malloc(
            (size_t)source->term_count * sizeof(*copy[i].terms));
        if (copy[i].terms == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配多点约束方程项快照失败");
            ccx_model_free_equation_snapshot(copy, i);
            return error->code;
        }
        memcpy(copy[i].terms, source->terms,
               (size_t)source->term_count * sizeof(*copy[i].terms));
    }
    *out_equations = copy;
    *out_count = model->equation_count;
    return CCX_OK;
}

/*
 * 释放多点约束方程快照及其项数组。
 * equations：快照方程数组，允许为 NULL；equation_count：方程数量。
 */
void ccx_model_free_equation_snapshot(CcxMpcEquation *equations,
                                      ccx_int equation_count)
{
    ccx_int i;

    if (equations == NULL) {
        return;
    }
    for (i = 0; i < equation_count; ++i) {
        free(equations[i].terms);
    }
    free(equations);
}

/*
 * 创建节点面；名称已存在时直接返回其索引。
 * model：模型；name：面名称；surface_index：输出面索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_surface(CcxModel *model, const char *name,
                          ccx_int *surface_index, CcxError *error)
{
    ccx_int existing;
    int status;
    CcxSurface *surface;
    size_t length;

    length = strlen(name);
    if (length == 0 || length >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "面名称长度无效");
        return error->code;
    }
    existing = ccx_model_find_surface(model, name);
    if (existing != CCX_INDEX_NONE) {
        if (surface_index != NULL) {
            *surface_index = existing;
        }
        return CCX_OK;
    }
    status = reserve_array((void **)&model->surfaces, &model->surface_capacity,
                           model->surface_count + 1, sizeof(*model->surfaces),
                           "面数组", error);
    if (status != CCX_OK) {
        return status;
    }
    surface = &model->surfaces[model->surface_count];
    memset(surface, 0, sizeof(*surface));
    snprintf(surface->name, sizeof(surface->name), "%s", name);
    if (surface_index != NULL) {
        *surface_index = (ccx_int)model->surface_count;
    }
    ++model->surface_count;
    return CCX_OK;
}

/*
 * 设置面的类型；同一面重复给出不同类型时报错。
 * model：模型；surface_index：面索引；type：目标面类型；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引或类型冲突返回相应错误码。
 */
int ccx_model_set_surface_type(CcxModel *model, ccx_int surface_index,
                               CcxSurfaceType type, CcxError *error)
{
    CcxSurface *surface;

    if (surface_index < 0 || surface_index >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "面索引无效");
        return error->code;
    }
    if (type != CCX_SURFACE_ELEMENT && type != CCX_SURFACE_NODE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "面类型无效");
        return error->code;
    }
    surface = &model->surfaces[surface_index];
    if (surface->face_count > 0 && type != CCX_SURFACE_ELEMENT) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "单元面不能改为节点面：%s",
                      surface->name);
        return error->code;
    }
    surface->type = type;
    return CCX_OK;
}

/*
 * 按名称查找面定义。
 * model：模型；name：面名称。
 * 返回值：找到返回面索引，找不到返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_surface(const CcxModel *model, const char *name)
{
    size_t i;

    for (i = 0; i < (size_t)model->surface_count; ++i) {
        if (ccx_names_equal(model->surfaces[i].name, name)) {
            return (ccx_int)i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 向面加入一个节点索引，重复节点忽略。
 * model：模型；surface_index：面索引；node_index：节点索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_surface_node(CcxModel *model, ccx_int surface_index,
                               ccx_int node_index, CcxError *error)
{
    int status;
    CcxSurface *surface;
    size_t i;

    if (surface_index < 0 || surface_index >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "面索引无效");
        return error->code;
    }
    if (node_index < 0 || node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "面引用了不存在的节点");
        return error->code;
    }
    surface = &model->surfaces[surface_index];
    for (i = 0; i < (size_t)surface->node_count; ++i) {
        if (surface->node_indices[i] == node_index) {
            return CCX_OK;
        }
    }
    status = reserve_array((void **)&surface->node_indices,
                           &surface->node_capacity, surface->node_count + 1,
                           sizeof(*surface->node_indices), "面节点数组", error);
    if (status != CCX_OK) {
        return status;
    }
    surface->node_indices[surface->node_count++] = node_index;
    return CCX_OK;
}

/*
 * 向单元面加入一个单元面记录，并把其节点加入面节点列表。
 * model：模型；surface_index：面索引；element_index：单元索引；
 * face：单元面编号；node_indices、node_count：有序面节点与数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存、索引或面节点数量错误返回相应错误码。
 */
int ccx_model_add_surface_face(CcxModel *model, ccx_int surface_index,
                               ccx_int element_index, int face,
                               const ccx_int *node_indices, int node_count,
                               CcxError *error)
{
    CcxSurface *surface;
    CcxSurfaceFace *record;
    const CcxElement *element;
    const CcxElementTypeInfo *info;
    double face_center[3] = {0.0, 0.0, 0.0};
    double element_center[3] = {0.0, 0.0, 0.0};
    double normal[3] = {0.0, 0.0, 0.0};
    double outward[3];
    int orientation = 1;
    int status;
    int i;

    if (surface_index < 0 || surface_index >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "面索引无效");
        return error->code;
    }
    surface = &model->surfaces[surface_index];
    if (surface->type != CCX_SURFACE_ELEMENT) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "节点面不能加入单元面：%s",
                      surface->name);
        return error->code;
    }
    if (element_index < 0 || element_index >= model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "面引用了不存在的单元");
        return error->code;
    }
    if (node_count < 2 || node_count > 8 || node_indices == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "面只支持 2、3、4、6、8 节点面：%s", surface->name);
        return error->code;
    }
    element = &model->elements[element_index];
    info = ccx_element_type_info(element->type);
    if (node_count == 2 &&
        !(info != NULL && info->category == CCX_CATEGORY_SOLID &&
          info->dimension == 2)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "接触面只支持 3、4、6、8 节点面：%s", surface->name);
        return error->code;
    }
    for (i = 0; i < node_count; ++i) {
        if (node_indices[i] < 0 || node_indices[i] >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "面引用了不存在的节点");
            return error->code;
        }
        face_center[0] += model->nodes[node_indices[i]].xyz[0];
        face_center[1] += model->nodes[node_indices[i]].xyz[1];
        face_center[2] += model->nodes[node_indices[i]].xyz[2];
    }
    for (i = 0; i < element->node_count; ++i) {
        const CcxNode *node = &model->nodes[element->node_index[i]];
        element_center[0] += node->xyz[0];
        element_center[1] += node->xyz[1];
        element_center[2] += node->xyz[2];
    }
    for (i = 0; i < 3; ++i) {
        face_center[i] /= (double)node_count;
        element_center[i] /= (double)element->node_count;
        outward[i] = face_center[i] - element_center[i];
    }
    element = &model->elements[element_index];
    {
        if (info != NULL && info->category == CCX_CATEGORY_SOLID &&
            info->dimension == 2) {
            const double *p0 = model->nodes[node_indices[0]].xyz;
            const double *p1 = model->nodes[node_indices[1]].xyz;
            double line_normal[3];
            double dot;

            line_normal[0] = p1[1] - p0[1];
            line_normal[1] = -(p1[0] - p0[0]);
            line_normal[2] = 0.0;
            dot = line_normal[0] * outward[0] +
                  line_normal[1] * outward[1];
            if (dot < 0.0) {
                orientation = -1;
            }
        } else if (info != NULL && info->category == CCX_CATEGORY_SOLID) {
            const double *p0 = model->nodes[node_indices[0]].xyz;
            const double *p1 = model->nodes[node_indices[1]].xyz;
            const double *p2 = model->nodes[node_indices[2]].xyz;
            double e1[3];
            double e2[3];
            double dot;
            for (i = 0; i < 3; ++i) {
                e1[i] = p1[i] - p0[i];
                e2[i] = p2[i] - p0[i];
            }
            normal[0] = e1[1] * e2[2] - e1[2] * e2[1];
            normal[1] = e1[2] * e2[0] - e1[0] * e2[2];
            normal[2] = e1[0] * e2[1] - e1[1] * e2[0];
            dot = normal[0] * outward[0] + normal[1] * outward[1] +
                  normal[2] * outward[2];
            if (dot < 0.0) {
                orientation = -1;
            }
        }
    }
    status = reserve_array((void **)&surface->faces, &surface->face_capacity,
                           (size_t)surface->face_count + 1,
                           sizeof(*surface->faces), "面记录数组", error);
    if (status != CCX_OK) {
        return status;
    }
    record = &surface->faces[surface->face_count];
    memset(record, 0, sizeof(*record));
    record->element_index = element_index;
    record->face = face;
    record->node_count = node_count;
    record->orientation = orientation;
    for (i = 0; i < node_count; ++i) {
        record->node_indices[i] = node_indices[i];
    }
    ++surface->face_count;
    for (i = 0; i < node_count; ++i) {
        status = ccx_model_add_surface_node(model, surface_index,
                                            node_indices[i], error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 返回实体或壳单元某个面的节点索引。
 * model：模型；element：模型内单元；face：从 1 开始的面编号；
 * node_indices：输出节点索引数组，容量至少为 20；node_count：输出节点数量；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，面无效或单元类别不支持返回相应错误码。
 */
int ccx_model_element_face_nodes(const CcxModel *model, const CcxElement *element,
                                 int face, ccx_int *node_indices,
                                 int *node_count, CcxError *error)
{
    static const int tri3[3][2] = {{0, 1}, {1, 2}, {2, 0}};
    static const int tri6[3][3] = {{0, 1, 3}, {1, 2, 4}, {2, 0, 5}};
    static const int quad4[4][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};
    static const int quad8[4][3] = {{0, 1, 4}, {1, 2, 5}, {2, 3, 6}, {3, 0, 7}};
    static const int tet4[4][3] = {{0, 1, 2}, {0, 3, 1}, {1, 3, 2}, {2, 3, 0}};
    static const int tet10[4][6] = {
        {0, 1, 2, 4, 5, 6}, {0, 3, 1, 7, 8, 4},
        {1, 3, 2, 8, 9, 5}, {2, 3, 0, 9, 7, 6}};
    static const int hex8[6][4] = {
        {0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4},
        {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
    static const int hex20[6][8] = {
        {0, 3, 2, 1, 11, 10, 9, 8}, {4, 5, 6, 7, 12, 13, 14, 15},
        {0, 1, 5, 4, 8, 17, 12, 16}, {1, 2, 6, 5, 9, 18, 13, 17},
        {2, 3, 7, 6, 10, 19, 14, 18}, {3, 0, 4, 7, 11, 16, 15, 19}};
    static const int wedge6[5][4] = {
        {0, 2, 1, -1}, {3, 4, 5, -1}, {0, 1, 4, 3},
        {1, 2, 5, 4}, {2, 0, 3, 5}};
    static const int wedge15[5][8] = {
        {0, 2, 1, 8, 7, 6, -1, -1}, {3, 4, 5, 9, 10, 11, -1, -1},
        {0, 1, 4, 3, 6, 13, 9, 12}, {1, 2, 5, 4, 7, 14, 10, 13},
        {2, 0, 3, 5, 8, 12, 11, 14}};
    static const int shell_tri3[2][3] = {{0, 1, 2}, {0, 2, 1}};
    static const int shell_quad4[2][4] = {{0, 1, 2, 3}, {0, 3, 2, 1}};
    static const int shell_tri6[2][6] = {{0, 1, 2, 3, 4, 5}, {0, 2, 1, 5, 4, 3}};
    static const int shell_quad8[2][8] = {
        {0, 1, 2, 3, 4, 5, 6, 7}, {0, 3, 2, 1, 7, 6, 5, 4}};
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    const int *mapping = NULL;
    int count = 0;
    int i;

    (void)model;
    if (info == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
        return error->code;
    }
    if (info->category == CCX_CATEGORY_SHELL) {
        if (face < 1 || face > 2) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "壳单元面编号无效：%d", face);
            return error->code;
        }
        switch (info->family) {
        case CCX_SHAPE_TRI3: mapping = shell_tri3[face - 1]; count = 3; break;
        case CCX_SHAPE_QUAD4: mapping = shell_quad4[face - 1]; count = 4; break;
        case CCX_SHAPE_TRI6: mapping = shell_tri6[face - 1]; count = 6; break;
        case CCX_SHAPE_QUAD8: mapping = shell_quad8[face - 1]; count = 8; break;
        default: break;
        }
    } else if (info->category == CCX_CATEGORY_SOLID) {
        if (face < 1 || face > info->face_count) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "实体单元面编号无效：%d", face);
            return error->code;
        }
        switch (info->family) {
        case CCX_SHAPE_TRI3: mapping = tri3[face - 1]; count = 2; break;
        case CCX_SHAPE_TRI6: mapping = tri6[face - 1]; count = 3; break;
        case CCX_SHAPE_QUAD4: mapping = quad4[face - 1]; count = 2; break;
        case CCX_SHAPE_QUAD8: mapping = quad8[face - 1]; count = 3; break;
        case CCX_SHAPE_TET4: mapping = tet4[face - 1]; count = 3; break;
        case CCX_SHAPE_TET10: mapping = tet10[face - 1]; count = 6; break;
        case CCX_SHAPE_HEX8: mapping = hex8[face - 1]; count = 4; break;
        case CCX_SHAPE_HEX20: mapping = hex20[face - 1]; count = 8; break;
        case CCX_SHAPE_WEDGE6: mapping = wedge6[face - 1]; count = 3;
            if (face > 2) { count = 4; }
            break;
        case CCX_SHAPE_WEDGE15: mapping = wedge15[face - 1]; count = 6;
            if (face > 2) { count = 8; }
            break;
        default: break;
        }
    }
    if (mapping == NULL || count == 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "单元类别不支持面定义");
        return error->code;
    }
    for (i = 0; i < count; ++i) {
        if (mapping[i] < 0 || mapping[i] >= element->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元面节点映射无效");
            return error->code;
        }
        node_indices[i] = element->node_index[mapping[i]];
    }
    *node_count = count;
    return CCX_OK;
}

/*
 * 校验模型表面是否为可用于三维实体面处理的 ELEMENT 表面。
 * model：模型；surface_index：模型表面索引；context：错误信息中使用的
 * 调用上下文名称；error：错误对象。
 * 返回值：表面为已定义、非空、全部由支持的三维实体单元面组成的 ELEMENT
 * 表面返回 CCX_OK；否则设置带上下文名称的明确错误并返回相应错误码。
 */
int ccx_model_validate_solid_face_surface(const CcxModel *model,
                                          ccx_int surface_index,
                                          const char *context,
                                          CcxError *error)
{
    const CcxSurface *surface;
    ccx_int i;
    const char *name = (context != NULL) ? context : "实体面处理";

    if (model == NULL || surface_index < 0 ||
        surface_index >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "%s 引用了不存在的表面", name);
        return error->code;
    }
    surface = &model->surfaces[surface_index];
    if (surface->type != CCX_SURFACE_ELEMENT) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "%s 仅支持 ELEMENT 单元面表面：%s", name,
                      surface->name);
        return error->code;
    }
    if (surface->face_count <= 0 || surface->faces == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "%s 引用的表面为空：%s", name, surface->name);
        return error->code;
    }
    for (i = 0; i < surface->face_count; ++i) {
        const CcxSurfaceFace *face = &surface->faces[i];
        const CcxElement *element;
        const CcxElementTypeInfo *info;
        int k;

        if (face->element_index < 0 ||
            face->element_index >= model->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "%s 表面引用了不存在的单元：%s", name,
                          surface->name);
            return error->code;
        }
        element = &model->elements[face->element_index];
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 ||
            !ccx_solid_face_element_supported(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "%s 仅支持三维实体单元表面：%s", name,
                          surface->name);
            return error->code;
        }
        if (face->node_count != 3 && face->node_count != 4 &&
            face->node_count != 6 && face->node_count != 8) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "%s 不支持该实体单元面节点数量：%s", name,
                          surface->name);
            return error->code;
        }
        for (k = 0; k < face->node_count; ++k) {
            if (face->node_indices[k] < 0 ||
                face->node_indices[k] >= model->node_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "%s 表面引用了不存在的节点：%s", name,
                              surface->name);
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 校验模型表面是否可用于 *SECTION PRINT 截面统计输出。
 * model：模型；surface_index：模型表面索引；error：错误对象。
 * 返回值：表面有效返回 CCX_OK，否则返回相应错误码。
 */
int ccx_model_validate_section_print_surface(const CcxModel *model,
                                             ccx_int surface_index,
                                             CcxError *error)
{
    return ccx_model_validate_solid_face_surface(model, surface_index,
                                                 "*SECTION PRINT", error);
}

/*
 * 创建接触面相互作用；名称已存在时返回已有索引。
 * model：模型；name：相互作用名称；interaction_index：输出索引；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_interaction(CcxModel *model, const char *name,
                              ccx_int *interaction_index, CcxError *error)
{
    ccx_int existing;
    int status;
    size_t length;
    CcxSurfaceInteraction *interaction;

    length = strlen(name);
    if (length == 0 || length >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "相互作用名称长度无效");
        return error->code;
    }
    existing = ccx_model_find_interaction(model, name);
    if (existing != CCX_INDEX_NONE) {
        if (interaction_index != NULL) {
            *interaction_index = existing;
        }
        return CCX_OK;
    }
    status = reserve_array((void **)&model->interactions,
                           &model->interaction_capacity,
                           (size_t)model->interaction_count + 1,
                           sizeof(*model->interactions), "相互作用数组", error);
    if (status != CCX_OK) {
        return status;
    }
    interaction = &model->interactions[model->interaction_count];
    memset(interaction, 0, sizeof(*interaction));
    snprintf(interaction->name, sizeof(interaction->name), "%s", name);
    if (interaction_index != NULL) {
        *interaction_index = model->interaction_count;
    }
    ++model->interaction_count;
    return CCX_OK;
}

/*
 * 按名称查找接触面相互作用。
 * model：模型；name：相互作用名称。
 * 返回值：找到返回索引，否则返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_interaction(const CcxModel *model, const char *name)
{
    size_t i;

    for (i = 0; i < (size_t)model->interaction_count; ++i) {
        if (ccx_names_equal(model->interactions[i].name, name)) {
            return (ccx_int)i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 为相互作用设置线性压力-过盈关系（仅第一字段，保留阶段7既有双线性律）。
 * model：模型；interaction_index：相互作用索引；normal_stiffness：法向罚刚度；
 * error：错误对象。返回值：成功返回 CCX_OK，参数或重复定义无效返回错误码。
 */
int ccx_model_set_surface_behavior_linear(CcxModel *model,
                                          ccx_int interaction_index,
                                          double normal_stiffness,
                                          CcxError *error)
{
    return ccx_model_set_surface_behavior_linear_fields(
        model, interaction_index, normal_stiffness, 0.0, 0, 0.0, 0, error);
}

/*
 * 为相互作用设置线性压力-过盈关系及可选第二、第三数据字段。
 * model：模型；interaction_index：相互作用索引；normal_stiffness：法向罚刚度；
 * tension：大间隙张拉值 sigma_inf（tension_given 为 0 时忽略）；
 * tension_given：数据行是否给出第二字段；c0：接触弹簧激活阈值系数
 * （c0_given 为 0 时忽略）；c0_given：数据行是否给出第三字段；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或重复定义返回错误码。
 * 修改相互作用的压力-过盈标志、法向刚度、线性扩展字段和表格指针清空状态。
 */
int ccx_model_set_surface_behavior_linear_fields(
    CcxModel *model, ccx_int interaction_index, double normal_stiffness,
    double tension, int tension_given, double c0, int c0_given,
    CcxError *error)
{
    CcxSurfaceInteraction *interaction;

    if (interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "相互作用索引无效");
        return error->code;
    }
    interaction = &model->interactions[interaction_index];
    if (interaction->behavior_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "相互作用重复定义 *SURFACE BEHAVIOR：%s",
                      interaction->name);
        return error->code;
    }
    if (!isfinite(normal_stiffness) || !(normal_stiffness > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "线性接触法向刚度必须为正数");
        return error->code;
    }
    if (tension_given) {
        if (!isfinite(tension) || !(tension > 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "线性接触大间隙张拉值必须为正的有限数");
            return error->code;
        }
    } else {
        tension = normal_stiffness / 70000.0;
    }
    if (c0_given) {
        if (!isfinite(c0) || !(c0 > 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "线性接触 c0 系数必须为正的有限数");
            return error->code;
        }
    } else {
        c0 = 1.0e-3;
    }
    interaction->behavior_defined = 1;
    interaction->behavior_linear = 1;
    interaction->behavior_hard = 0;
    interaction->behavior_exponential = 0;
    interaction->behavior_tied = 0;
    interaction->behavior_tabular = 0;
    interaction->normal_stiffness = normal_stiffness;
    interaction->linear_extended = (tension_given || c0_given) ? 1 : 0;
    interaction->linear_tension = interaction->linear_extended ? tension : 0.0;
    interaction->linear_c0 = interaction->linear_extended ? c0 : 0.0;
    return CCX_OK;
}

/*
 * 开始表格压力-过盈关系定义。
 * model：模型；interaction_index：相互作用索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引无效或重复定义返回错误码。
 * 函数设置表格行为标志、清空旧表格数组并清零其他行为标志；随后由
 * ccx_model_add_surface_tabular_point 逐行追加数据点。
 */
int ccx_model_set_surface_behavior_tabular(CcxModel *model,
                                           ccx_int interaction_index,
                                           CcxError *error)
{
    CcxSurfaceInteraction *interaction;

    if (interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "相互作用索引无效");
        return error->code;
    }
    interaction = &model->interactions[interaction_index];
    if (interaction->behavior_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "相互作用重复定义 *SURFACE BEHAVIOR：%s",
                      interaction->name);
        return error->code;
    }
    free(interaction->tabular_points);
    interaction->tabular_points = NULL;
    interaction->tabular_count = 0;
    interaction->tabular_capacity = 0;
    interaction->behavior_defined = 1;
    interaction->behavior_linear = 0;
    interaction->behavior_hard = 0;
    interaction->behavior_exponential = 0;
    interaction->behavior_tied = 0;
    interaction->behavior_tabular = 1;
    interaction->normal_stiffness = 0.0;
    interaction->linear_tension = 0.0;
    interaction->linear_c0 = 0.0;
    interaction->linear_extended = 0;
    return CCX_OK;
}

/*
 * 向表格压力-过盈关系追加一个数据点。
 * model：模型；interaction_index：相互作用索引；pressure：数据行第一字段压力；
 * overclosure：数据行第二字段过盈量；error：错误对象。
 * 返回值：成功返回 CCX_OK；索引无效、行为不是 TABULAR、数值非有限或过盈量
 * 未严格递增（且间隔不大于 1e-10）返回错误码。函数修改表格点数组和点数。
 */
int ccx_model_add_surface_tabular_point(CcxModel *model,
                                        ccx_int interaction_index,
                                        double pressure, double overclosure,
                                        CcxError *error)
{
    CcxSurfaceInteraction *interaction;
    CcxContactTabularPoint *point;
    int status;

    if (interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "相互作用索引无效");
        return error->code;
    }
    interaction = &model->interactions[interaction_index];
    if (!interaction->behavior_tabular) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "表格接触数据点缺少 TABULAR 行为定义");
        return error->code;
    }
    if (!isfinite(pressure) || !isfinite(overclosure)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "表格接触压力和过盈量必须为有限数");
        return error->code;
    }
    if (interaction->tabular_count > 0) {
        double previous =
            interaction->tabular_points[interaction->tabular_count - 1]
                .overclosure;
        if (!(overclosure > previous + 1.0e-10)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "表格接触过盈量必须严格递增且相邻间隔大于 1e-10");
            return error->code;
        }
    }
    status = reserve_array(
        (void **)&interaction->tabular_points,
        &interaction->tabular_capacity,
        (size_t)interaction->tabular_count + 1,
        sizeof(*interaction->tabular_points), "表格接触数据点", error);
    if (status != CCX_OK) {
        return status;
    }
    point =
        &interaction->tabular_points[interaction->tabular_count];
    point->overclosure = overclosure;
    point->pressure = pressure;
    ++interaction->tabular_count;
    return CCX_OK;
}

/*
 * 为相互作用设置 HARD 压力-过盈行为，罚刚度在接触求解初始化时按首个弹性
 * 材料的弹性模量 50 倍确定。
 * model：模型；interaction_index：相互作用索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引无效返回错误码。
 */
int ccx_model_set_surface_behavior_hard(CcxModel *model,
                                        ccx_int interaction_index,
                                        CcxError *error)
{
    if (interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "相互作用索引无效");
        return error->code;
    }
    if (model->interactions[interaction_index].behavior_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "相互作用重复定义 *SURFACE BEHAVIOR：%s",
                      model->interactions[interaction_index].name);
        return error->code;
    }
    model->interactions[interaction_index].behavior_defined = 1;
    model->interactions[interaction_index].behavior_linear = 0;
    model->interactions[interaction_index].behavior_hard = 1;
    model->interactions[interaction_index].behavior_exponential = 0;
    model->interactions[interaction_index].behavior_tied = 0;
    model->interactions[interaction_index].behavior_tabular = 0;
    model->interactions[interaction_index].linear_extended = 0;
    model->interactions[interaction_index].normal_stiffness = 0.0;
    return CCX_OK;
}

/*
 * 为相互作用设置指数压力-过盈行为。
 * model：模型；interaction_index：相互作用索引；c0：压力降至 p0 的 1% 时的
 * 距离；p0：零间隙接触压力；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引或参数无效返回错误码。
 */
int ccx_model_set_surface_behavior_exponential(CcxModel *model,
                                               ccx_int interaction_index,
                                               double c0, double p0,
                                               CcxError *error)
{
    if (interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "相互作用索引无效");
        return error->code;
    }
    if (!isfinite(c0) || !(c0 > 0.0) || !isfinite(p0) || !(p0 > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "指数接触参数 c0 和 p0 必须为正的有限数");
        return error->code;
    }
    if (model->interactions[interaction_index].behavior_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "相互作用重复定义 *SURFACE BEHAVIOR：%s",
                      model->interactions[interaction_index].name);
        return error->code;
    }
    model->interactions[interaction_index].behavior_defined = 1;
    model->interactions[interaction_index].behavior_linear = 0;
    model->interactions[interaction_index].behavior_hard = 0;
    model->interactions[interaction_index].behavior_exponential = 1;
    model->interactions[interaction_index].behavior_tied = 0;
    model->interactions[interaction_index].behavior_tabular = 0;
    model->interactions[interaction_index].linear_extended = 0;
    model->interactions[interaction_index].exponential_c0 = c0;
    model->interactions[interaction_index].exponential_p0 = p0;
    return CCX_OK;
}

/*
 * 为相互作用设置 TIED 绑定型压力-过盈行为。
 * model：模型；interaction_index：相互作用索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引无效返回错误码。
 * TIED 接触对在求解时按绑定罚函数约束处理；可选数据行给出的法向罚刚度
 * 由 ccx_model_set_surface_behavior_tied_stiffness 在随后解析数据行时保存。
 */
int ccx_model_set_surface_behavior_tied(CcxModel *model,
                                        ccx_int interaction_index,
                                        CcxError *error)
{
    if (interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "相互作用索引无效");
        return error->code;
    }
    if (model->interactions[interaction_index].behavior_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "相互作用重复定义 *SURFACE BEHAVIOR：%s",
                      model->interactions[interaction_index].name);
        return error->code;
    }
    model->interactions[interaction_index].behavior_defined = 1;
    model->interactions[interaction_index].behavior_linear = 0;
    model->interactions[interaction_index].behavior_hard = 0;
    model->interactions[interaction_index].behavior_exponential = 0;
    model->interactions[interaction_index].behavior_tied = 1;
    model->interactions[interaction_index].behavior_tabular = 0;
    model->interactions[interaction_index].linear_extended = 0;
    model->interactions[interaction_index].normal_stiffness = 0.0;
    return CCX_OK;
}

/*
 * 为 TIED 绑定型压力-过盈行为保存数据行给出的法向罚刚度。
 * model：模型；interaction_index：相互作用索引；normal_stiffness：正的法向
 * 罚刚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引无效、行为不是 TIED 或刚度非正返回错误码。
 * 函数只更新相互作用的法向刚度字段，不改变 TIED 行为标志。
 */
int ccx_model_set_surface_behavior_tied_stiffness(CcxModel *model,
                                                  ccx_int interaction_index,
                                                  double normal_stiffness,
                                                  CcxError *error)
{
    CcxSurfaceInteraction *interaction;

    if (interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "相互作用索引无效");
        return error->code;
    }
    interaction = &model->interactions[interaction_index];
    if (!interaction->behavior_tied) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "TIED 法向刚度缺少 TIED 行为定义");
        return error->code;
    }
    if (!isfinite(normal_stiffness) || !(normal_stiffness > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "TIED 接触法向刚度必须为正的有限数");
        return error->code;
    }
    interaction->normal_stiffness = normal_stiffness;
    return CCX_OK;
}

/*
 * 为相互作用设置库仑摩擦参数。
 * model：模型；interaction_index：相互作用索引；friction_coefficient：
 * 摩擦系数；friction_stiffness：切向罚刚度，0 表示采用法向刚度；
 * error：错误对象。返回值：成功返回 CCX_OK，参数无效返回错误码。
 */
int ccx_model_set_friction(CcxModel *model, ccx_int interaction_index,
                           double friction_coefficient,
                           double friction_stiffness, CcxError *error)
{
    if (interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "相互作用索引无效");
        return error->code;
    }
    if (!isfinite(friction_coefficient) ||
        !(friction_coefficient > 0.0) ||
        !isfinite(friction_stiffness) || friction_stiffness < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "摩擦系数必须为正数，切向刚度必须为非负数");
        return error->code;
    }
    model->interactions[interaction_index].friction_defined = 1;
    model->interactions[interaction_index].friction_coefficient =
        friction_coefficient;
    model->interactions[interaction_index].friction_stiffness =
        friction_stiffness;
    return CCX_OK;
}

/*
 * 为相互作用保存 *CONTACT DAMPING 的法向阻尼系数与切向比例。
 * model：模型；interaction_index：相互作用索引；damping：非负有限法向
 * 阻尼系数；tangent_fraction：非负有限切向阻尼相对法向比例；
 * error：错误对象。同一相互作用重复定义、索引无效或数值非法时返回错误码；
 * 成功时置位定义标志并写入两个阻尼字段。
 */
int ccx_model_set_contact_damping(CcxModel *model, ccx_int interaction_index,
                                  double damping,
                                  double tangent_fraction, CcxError *error)
{
    CcxSurfaceInteraction *interaction;

    if (model == NULL || interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触阻尼相互作用索引无效");
        return error->code;
    }
    interaction = &model->interactions[interaction_index];
    if (interaction->contact_damping_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "相互作用重复定义 *CONTACT DAMPING：%s",
                      interaction->name);
        return error->code;
    }
    if (!isfinite(damping) || damping < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CONTACT DAMPING 法向阻尼系数必须为非负有限数");
        return error->code;
    }
    if (!isfinite(tangent_fraction) || tangent_fraction < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CONTACT DAMPING 的 TANGENTFRACTION 必须为非负有限数");
        return error->code;
    }
    interaction->contact_damping_defined = 1;
    interaction->contact_damping = damping;
    interaction->contact_damping_tangent_fraction = tangent_fraction;
    return CCX_OK;
}

/*
 * 按指定接触类型与 ADJUST 参数向模型加入接触对。
 * model：模型；slave_surface、master_surface：从面和主面索引；
 * interaction_name：相互作用名称；type：1 节点面，2 面面，3 显式质量less，4 MORTAR；
 * adjust_mode：0 无调整，1 数值阈值，2 节点集；adjust_value：数值阈值；
 * adjust_nset：节点集名称（模式 2 使用）；error：错误对象。
 * 返回值：成功返回 CCX_OK，面、类型、ADJUST 或名称无效返回相应错误码。
 */
int ccx_model_add_contact_pair_typed(CcxModel *model, ccx_int slave_surface,
                                     ccx_int master_surface,
                                     const char *interaction_name, int type,
                                     int adjust_mode, double adjust_value,
                                     const char *adjust_nset, CcxError *error)
{
    CcxContactPair *pair;
    int status;
    size_t length;

    if (slave_surface < 0 || slave_surface >= model->surface_count ||
        master_surface < 0 || master_surface >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "接触对引用了不存在的面");
        return error->code;
    }
    if (slave_surface == master_surface) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "接触对从面和主面不能相同");
        return error->code;
    }
    if (type != 1 && type != 2 && type != 3 && type != 4) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触对类型无效");
        return error->code;
    }
    if (adjust_mode != 0 && adjust_mode != 1 && adjust_mode != 2) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触对 ADJUST 模式无效");
        return error->code;
    }
    if (adjust_mode == 1 && (!isfinite(adjust_value) || adjust_value < 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "接触对 ADJUST 数值必须为非负有限数");
        return error->code;
    }
    if (adjust_mode == 2 &&
        (adjust_nset == NULL || adjust_nset[0] == '\0' ||
         strlen(adjust_nset) >= CCX_NAME_MAX)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "接触对 ADJUST 节点集名称无效");
        return error->code;
    }
    length = strlen(interaction_name);
    if (length == 0 || length >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "接触对相互作用名称无效");
        return error->code;
    }
    status = reserve_array((void **)&model->contact_pairs,
                           &model->contact_pair_capacity,
                           (size_t)model->contact_pair_count + 1,
                           sizeof(*model->contact_pairs), "接触对数组", error);
    if (status != CCX_OK) {
        return status;
    }
    pair = &model->contact_pairs[model->contact_pair_count++];
    memset(pair, 0, sizeof(*pair));
    pair->slave_surface = slave_surface;
    pair->master_surface = master_surface;
    pair->type = type;
    pair->adjust_mode = adjust_mode;
    pair->adjust_value = adjust_value;
    if (adjust_mode == 2 && adjust_nset != NULL) {
        snprintf(pair->adjust_nset, sizeof(pair->adjust_nset), "%s",
                 adjust_nset);
    }
    snprintf(pair->interaction, sizeof(pair->interaction), "%s",
             interaction_name);
    return CCX_OK;
}

/*
 * 向模型加入一个节点到面接触对。
 * model：模型；slave_surface、master_surface：从面和主面索引；
 * interaction_name：相互作用名称；error：错误对象。
 * 返回值：成功返回 CCX_OK，面或名称无效返回相应错误码。
 */
int ccx_model_add_contact_pair(CcxModel *model, ccx_int slave_surface,
                               ccx_int master_surface,
                               const char *interaction_name,
                               CcxError *error)
{
    return ccx_model_add_contact_pair_typed(
        model, slave_surface, master_surface, interaction_name, 1, 0, 0.0,
        NULL, error);
}

/*
 * 为已定义的接触对设置 *CLEARANCE 初始间隙调整值。
 * model：模型；slave_surface、master_surface：从面和主面索引；
 * clearance：目标初始间隙；error：错误对象。
 * 返回值：成功返回 CCX_OK，面索引无效、找不到匹配接触对或重复设置返回错误码。
 */
int ccx_model_set_contact_clearance(CcxModel *model, ccx_int slave_surface,
                                    ccx_int master_surface, double clearance,
                                    CcxError *error)
{
    ccx_int i;

    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触间隙设置模型为空");
        return error->code;
    }
    if (slave_surface < 0 || slave_surface >= model->surface_count ||
        master_surface < 0 || master_surface >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "接触间隙引用了不存在的面");
        return error->code;
    }
    if (!isfinite(clearance)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CLEARANCE 的 VALUE 必须为有限数");
        return error->code;
    }
    for (i = 0; i < model->contact_pair_count; ++i) {
        CcxContactPair *pair = &model->contact_pairs[i];
        if (pair->slave_surface == slave_surface &&
            pair->master_surface == master_surface) {
            if (pair->clearance_defined) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*CLEARANCE 对同一接触对重复定义");
                return error->code;
            }
            if (pair->adjust_mode != 0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "同一接触对暂不支持同时使用 ADJUST 与 *CLEARANCE");
                return error->code;
            }
            pair->clearance = clearance;
            pair->clearance_defined = 1;
            return CCX_OK;
        }
    }
    ccx_error_set(error, CCX_ERR_INPUT, 0,
                  "*CLEARANCE 没有匹配的接触对");
    return error->code;
}

/*
 * 向模型加入绑定定义。
 * model：模型；name：绑定名称；slave_surface、master_surface：从面和主面索引；
 * position_tolerance：初始投影允许距离，0 表示自动；error：错误对象。
 * 返回值：成功返回 CCX_OK，面或参数无效返回相应错误码。
 */
int ccx_model_add_tie(CcxModel *model, const char *name,
                      ccx_int slave_surface, ccx_int master_surface,
                      double position_tolerance, int adjust, CcxError *error)
{
    CcxTie *tie;
    int status;
    size_t length;

    if (slave_surface < 0 || slave_surface >= model->surface_count ||
        master_surface < 0 || master_surface >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "绑定引用了不存在的面");
        return error->code;
    }
    if (slave_surface == master_surface) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "绑定从面和主面不能相同");
        return error->code;
    }
    length = strlen(name);
    if (length >= CCX_NAME_MAX ||
        !isfinite(position_tolerance) || position_tolerance < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "绑定名称或位置容差无效");
        return error->code;
    }
    status = reserve_array((void **)&model->ties, &model->tie_capacity,
                           (size_t)model->tie_count + 1, sizeof(*model->ties),
                           "绑定数组", error);
    if (status != CCX_OK) {
        return status;
    }
    tie = &model->ties[model->tie_count++];
    memset(tie, 0, sizeof(*tie));
    snprintf(tie->name, sizeof(tie->name), "%s", name);
    tie->slave_surface = slave_surface;
    tie->master_surface = master_surface;
    tie->position_tolerance = position_tolerance;
    tie->adjust = (adjust != 0) ? 1 : 0;
    return CCX_OK;
}

/*
 * 按名称查找绑定定义。
 * model：模型；name：绑定名称。
 * 返回值：找到返回索引，否则返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_tie(const CcxModel *model, const char *name)
{
    size_t i;

    for (i = 0; i < (size_t)model->tie_count; ++i) {
        if (ccx_names_equal(model->ties[i].name, name)) {
            return (ccx_int)i;
        }
    }
    return CCX_INDEX_NONE;
}
