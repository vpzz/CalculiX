/*
 * 模型数据：model 源文件。
 */

#include "model_internal.h"

/*
 * 按需扩展一维动态数组。
 * data：数组指针地址；capacity：当前容量地址；needed：所需元素数；
 * element_size：单个元素字节数；what：用于错误信息的对象名称；error：错误对象。
 * 返回值：成功返回 CCX_OK，分配失败返回 CCX_ERR_MEMORY。
 */
int reserve_array(void **data, size_t *capacity, size_t needed,
                         size_t element_size, const char *what, CcxError *error)
{
    size_t new_capacity;
    void *new_data;

    if (needed <= *capacity) {
        return CCX_OK;
    }
    new_capacity = (*capacity == 0) ? 16 : *capacity;
    while (new_capacity < needed) {
        if (new_capacity > SIZE_MAX / 2) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "内存需求过大：%s", what);
            return CCX_ERR_MEMORY;
        }
        new_capacity *= 2;
    }
    if (element_size != 0 && new_capacity > SIZE_MAX / element_size) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "内存需求过大：%s", what);
        return CCX_ERR_MEMORY;
    }
    new_data = realloc(*data, new_capacity * element_size);
    if (new_data == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配内存失败：%s", what);
        return CCX_ERR_MEMORY;
    }
    *data = new_data;
    *capacity = new_capacity;
    return CCX_OK;
}

/*
 * 初始化空模型；所有指针和计数清零。
 * model：待初始化的模型。
 */
void ccx_model_init(CcxModel *model)
{
    if (model != NULL) {
        memset(model, 0, sizeof(*model));
    }
}

/*
 * 释放模型中由程序拥有的全部动态内存，并把计数清零。
 * model：待释放的模型，允许为 NULL。
 */
void ccx_model_free(CcxModel *model)
{
    size_t i;

    if (model == NULL) {
        return;
    }
    for (i = 0; i < (size_t)model->node_set_count; ++i) {
        free(model->node_sets[i].ids);
    }
    for (i = 0; i < (size_t)model->element_set_count; ++i) {
        free(model->element_sets[i].ids);
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        free(model->equations[i].terms);
    }
    for (i = 0; i < (size_t)model->rigid_body_count; ++i) {
        free(model->rigid_bodies[i].node_indices);
    }
    for (i = 0; i < (size_t)model->mpc_definition_count; ++i) {
        free(model->mpc_definitions[i].node_indices);
    }
    for (i = 0; i < (size_t)model->surface_count; ++i) {
        free(model->surfaces[i].node_indices);
        free(model->surfaces[i].faces);
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        free(model->materials[i].plastic_points);
        free(model->materials[i].cyclic_points);
        free(model->materials[i].elastic_points);
        free(model->materials[i].elastic_matrix_points);
        free(model->materials[i].expansion_points);
        free(model->materials[i].density_points);
        free(model->materials[i].creep_points);
        free(model->materials[i].mohr_points);
    }
    for (i = 0; i < (size_t)model->amplitude_count; ++i) {
        free(model->amplitudes[i].points);
    }
    for (i = 0; i < (size_t)model->interaction_count; ++i) {
        size_t g;

        free(model->interactions[i].tabular_points);
        for (g = 0;
             g < model->interactions[i].gap_conductance_group_count; ++g) {
            free(model->interactions[i].gap_conductance_groups[g].points);
        }
        free(model->interactions[i].gap_conductance_groups);
    }
    for (i = 0; i < (size_t)model->distribution_count; ++i) {
        free(model->distributions[i].entries);
    }
    for (i = 0; i < (size_t)model->spring_curve_count; ++i) {
        size_t g;

        free(model->spring_curves[i].points);
        for (g = 0; g < model->spring_curves[i].group_count; ++g) {
            free(model->spring_curves[i].groups[g].points);
        }
        free(model->spring_curves[i].groups);
    }
    free(model->spring_curves);
    for (i = 0; i < (size_t)model->dashpot_table_count; ++i) {
        free(model->dashpot_tables[i].points);
    }
    for (i = 0; i < (size_t)model->section_count; ++i) {
        free(model->sections[i].layers);
    }
    for (i = 0; i < (size_t)model->distributing_coupling_count; ++i) {
        free(model->distributing_couplings[i].node_indices);
        free(model->distributing_couplings[i].weights);
        free(model->distributing_couplings[i].coefficients);
    }
    free(model->distributing_couplings);
    free(model->coupling_definitions);
    free(model->pretension.copy_original);
    free(model->pretension.copy_nodes);
    free(model->dashpot_tables);
    free(model->amplitudes);
    free(model->equations);
    free(model->mpc_definitions);
    free(model->rigid_bodies);
    free(model->interactions);
    free(model->contact_pairs);
    free(model->ties);
    free(model->surfaces);
    free(model->node_sets);
    free(model->element_sets);
    free(model->nodes);
    free(model->elements);
    free(model->materials);
    free(model->sections);
    free(model->orientations);
    free(model->distributions);
    free(model->transforms);
    free(model->constraints);
    free(model->loads);
    free(model->dloads);
    free(model->initial_plastic_strains);
    free(model->initial_stresses);
    ccx_model_init(model);
}

/*
 * 按节点号查找节点，返回从 0 开始的数组索引。
 * model：模型；id：用户节点号。
 * 返回值：找到返回索引，找不到返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_node(const CcxModel *model, ccx_int id)
{
    size_t i;

    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (model->nodes[i].id == id) {
            return (ccx_int)i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 按单元号查找单元，返回从 0 开始的数组索引。
 * model：模型；id：用户单元号。
 * 返回值：找到返回索引，找不到返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_element(const CcxModel *model, ccx_int id)
{
    size_t i;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        if (model->elements[i].id == id) {
            return (ccx_int)i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 按名称查找材料，名称比较不区分大小写。
 * model：模型；name：材料名称。
 * 返回值：找到返回索引，找不到返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_material(const CcxModel *model, const char *name)
{
    size_t i;

    for (i = 0; i < (size_t)model->material_count; ++i) {
        if (ccx_names_equal(model->materials[i].name, name)) {
            return (ccx_int)i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 按名称查找材料方向定义，名称比较不区分大小写。
 * model：模型；name：方向名称。
 * 返回值：找到返回从 0 开始的数组索引，找不到返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_orientation(const CcxModel *model, const char *name)
{
    size_t i;

    for (i = 0; i < (size_t)model->orientation_count; ++i) {
        if (ccx_names_equal(model->orientations[i].name, name)) {
            return (ccx_int)i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 按名称查找分布方向定义，名称比较不区分大小写。
 * model：模型；name：分布名称。
 * 返回值：找到返回从 0 开始的数组索引，找不到返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_distribution(const CcxModel *model, const char *name)
{
    size_t i;

    for (i = 0; i < (size_t)model->distribution_count; ++i) {
        if (ccx_names_equal(model->distributions[i].name, name)) {
            return (ccx_int)i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 按名称查找节点集合，名称比较不区分大小写。
 * model：模型；name：集合名称。
 * 返回值：找到返回索引，找不到返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_node_set(const CcxModel *model, const char *name)
{
    size_t i;

    for (i = 0; i < (size_t)model->node_set_count; ++i) {
        if (ccx_names_equal(model->node_sets[i].name, name)) {
            return (ccx_int)i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 按名称查找单元集合，名称比较不区分大小写。
 * model：模型；name：集合名称。
 * 返回值：找到返回索引，找不到返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_element_set(const CcxModel *model, const char *name)
{
    size_t i;

    for (i = 0; i < (size_t)model->element_set_count; ++i) {
        if (ccx_names_equal(model->element_sets[i].name, name)) {
            return (ccx_int)i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 向模型加入一个节点，校验节点号、坐标有限性和节点号唯一性。
 * model：模型；id：用户节点号；xyz：三个坐标；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_node(CcxModel *model, ccx_int id, const double xyz[3], CcxError *error)
{
    int status;
    CcxNode *node;

    if (id <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "节点号必须为正整数：%" PRId64, id);
        return error->code;
    }
    if (ccx_model_find_node(model, id) != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "节点重复定义：%" PRId64, id);
        return error->code;
    }
    if (!isfinite(xyz[0]) || !isfinite(xyz[1]) || !isfinite(xyz[2])) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "节点坐标必须为有限数：%" PRId64, id);
        return error->code;
    }
    status = reserve_array((void **)&model->nodes, &model->node_capacity,
                           model->node_count + 1, sizeof(*model->nodes), "节点数组", error);
    if (status != CCX_OK) {
        return status;
    }
    node = &model->nodes[model->node_count++];
    node->id = id;
    node->xyz[0] = xyz[0];
    node->xyz[1] = xyz[1];
    node->xyz[2] = xyz[2];
    node->initial_temperature = 0.0;
    node->initial_temperature_defined = 0;
    node->nodal_thickness = 0.0;
    node->nodal_thickness_defined = 0;
    node->internal = 0;
    node->transform_index = -1;
    return CCX_OK;
}

/*
 * 为模型中的全部 C3D8I 单元生成 3 个内部不协调模式节点。
 * model：模型；error：错误对象。
 * 按旧程序语义在每个 C3D8I 单元的 8 个角节点平均坐标处追加 3 个新节点，
 * 节点号取当前最大节点号之后连续编号，节点标记为 internal；单元拓扑扩展
 * 为 11 节点并保存内部节点索引。函数应在输入解析结束、集合和输出请求均已
 * 建立之后调用，内部节点不自动加入任何用户节点集合或输出集合；重复调用时
 * 已展开的单元直接跳过。返回值：成功返回 CCX_OK，单元拓扑或坐标无效返回
 * 相应错误码，内存不足返回 CCX_ERR_MEMORY。
 */
int ccx_model_expand_incompatible_nodes(CcxModel *model, CcxError *error)
{
    ccx_int max_id = 0;
    size_t i;
    int status;

    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "生成内部节点时模型为空");
        return error->code;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (model->nodes[i].id > max_id) {
            max_id = model->nodes[i].id;
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        CcxElement *element = &model->elements[i];
        double center[3] = {0.0, 0.0, 0.0};
        int corner;
        int generated;

        if (element->type != CCX_ELEMENT_C3D8I) {
            continue;
        }
        if (element->node_count == 11) {
            continue;
        }
        if (element->node_count != 8) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "C3D8I 单元节点数必须为 8：%" PRId64, element->id);
            return error->code;
        }
        for (corner = 0; corner < 8; ++corner) {
            ccx_int node_index = element->node_index[corner];

            if (node_index < 0 || node_index >= model->node_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "C3D8I 单元引用了不存在的节点：%" PRId64,
                              element->id);
                return error->code;
            }
            center[0] += model->nodes[node_index].xyz[0];
            center[1] += model->nodes[node_index].xyz[1];
            center[2] += model->nodes[node_index].xyz[2];
        }
        center[0] /= 8.0;
        center[1] /= 8.0;
        center[2] /= 8.0;
        for (generated = 0; generated < 3; ++generated) {
            CcxNode *node;

            status = reserve_array((void **)&model->nodes,
                                   &model->node_capacity,
                                   (size_t)model->node_count + 1,
                                   sizeof(*model->nodes), "节点数组", error);
            if (status != CCX_OK) {
                return status;
            }
            node = &model->nodes[model->node_count];
            node->id = ++max_id;
            node->xyz[0] = center[0];
            node->xyz[1] = center[1];
            node->xyz[2] = center[2];
            node->initial_temperature = 0.0;
            node->initial_temperature_defined = 0;
            node->nodal_thickness = 0.0;
            node->nodal_thickness_defined = 0;
            node->internal = 1;
            node->transform_index = -1;
            element->node_index[8 + generated] =
                (ccx_int)model->node_count;
            ++model->node_count;
            element->node_count = 11;
        }
    }
    return CCX_OK;
}

/*
 * 返回用于节点结果输出的非内部节点数量。
 * model：模型。
 * 返回值：节点总数减去 internal 标记节点数；空模型返回 0。
 */
ccx_int ccx_model_output_node_count(const CcxModel *model)
{
    size_t i;
    ccx_int count = 0;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (!model->nodes[i].internal) {
            ++count;
        }
    }
    return count;
}

/*
 * 判断模型是否包含 C3D8I 不协调模式实体单元。
 * model：模型。
 * 返回值：存在至少一个 C3D8I 单元返回 1，否则返回 0。
 */
int ccx_model_has_c3d8i(const CcxModel *model)
{
    size_t i;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        if (model->elements[i].type == CCX_ELEMENT_C3D8I) {
            return 1;
        }
    }
    return 0;
}

/*
 * 向模型加入一个指定类型的单元并校验单元号、节点数量、节点索引和重复节点。
 * model：模型；id：用户单元号；type：单元类型；node_indices：节点索引数组；
 * node_count：数组长度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_element_typed(CcxModel *model, ccx_int id, CcxElementType type,
                                const ccx_int *node_indices, int node_count,
                                CcxError *error)
{
    int status;
    int i;
    int j;
    const CcxElementTypeInfo *info;
    CcxElement *element;

    info = ccx_element_type_info(type);
    if (info == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "未支持的单元类型");
        return error->code;
    }
    if (id <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "单元号必须为正整数：%" PRId64, id);
        return error->code;
    }
    if (ccx_model_find_element(model, id) != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "单元重复定义：%" PRId64, id);
        return error->code;
    }
    if (node_count != info->node_count || node_indices == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "单元 %" PRId64 " 的节点数量与类型 %s 不符",
                      id, info->name);
        return error->code;
    }
    for (i = 0; i < node_count; ++i) {
        if (node_indices[i] < 0 || node_indices[i] >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "单元引用了不存在的节点：%" PRId64, id);
            return error->code;
        }
        for (j = 0; j < i; ++j) {
            if (node_indices[j] == node_indices[i]) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "单元节点重复：%" PRId64, id);
                return error->code;
            }
        }
    }
    status = reserve_array((void **)&model->elements, &model->element_capacity,
                           model->element_count + 1, sizeof(*model->elements),
                           "单元数组", error);
    if (status != CCX_OK) {
        return status;
    }
    element = &model->elements[model->element_count++];
    element->id = id;
    element->type = type;
    element->node_count = node_count;
    for (i = 0; i < node_count; ++i) {
        element->node_index[i] = node_indices[i];
    }
    for (i = node_count; i < CCX_MAX_ELEMENT_NODES; ++i) {
        element->node_index[i] = CCX_INDEX_NONE;
    }
    element->section_index = CCX_INDEX_NONE;
    element->spring_defined = 0;
    element->spring_stiffness = 0.0;
    element->spring_dof1 = 0;
    element->spring_dof2 = 0;
    element->spring_nonlinear = 0;
    element->spring_curve_index = CCX_INDEX_NONE;
    element->dashpot_defined = 0;
    element->dashpot_coefficient = 0.0;
    element->dashpot_table_index = CCX_INDEX_NONE;
    element->dashpot_dof1 = 0;
    element->dashpot_dof2 = 0;
    element->mass_defined = 0;
    element->mass_value = 0.0;
    element->gap_defined = 0;
    element->gap_clearance = 0.0;
    element->gap_normal[0] = 0.0;
    element->gap_normal[1] = 0.0;
    element->gap_normal[2] = 0.0;
    element->gap_stiffness = 0.0;
    element->gap_infinity_force = 0.0;
    element->removed = 0;
    return CCX_OK;
}

/*
 * 向模型加入一个尚未定义弹性常数的材料。
 * model：模型；name：材料名称；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_material(CcxModel *model, const char *name, CcxError *error)
{
    int status;
    CcxMaterial *material;
    size_t length;

    length = strlen(name);
    if (length == 0 || length >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料名称长度无效");
        return error->code;
    }
    if (ccx_model_find_material(model, name) != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料重复定义：%s", name);
        return error->code;
    }
    status = reserve_array((void **)&model->materials, &model->material_capacity,
                           model->material_count + 1, sizeof(*model->materials),
                           "材料数组", error);
    if (status != CCX_OK) {
        return status;
    }
    material = &model->materials[model->material_count];
    memset(material, 0, sizeof(*material));
    material->id = (ccx_int)model->material_count + 1;
    snprintf(material->name, sizeof(material->name), "%s", name);
    material->elastic_defined = 0;
    ++model->material_count;
    return CCX_OK;
}

/*
 * 创建节点集合；名称已存在时直接返回其索引。
 * model：模型；name：集合名称；set_index：输出集合索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_node_set(CcxModel *model, const char *name, ccx_int *set_index,
                           CcxError *error)
{
    ccx_int existing;
    int status;
    CcxIdSet *set;
    size_t length;

    length = strlen(name);
    if (length == 0 || length >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "节点集合名称长度无效");
        return error->code;
    }
    existing = ccx_model_find_node_set(model, name);
    if (existing != CCX_INDEX_NONE) {
        if (set_index != NULL) {
            *set_index = existing;
        }
        return CCX_OK;
    }
    status = reserve_array((void **)&model->node_sets, &model->node_set_capacity,
                           model->node_set_count + 1, sizeof(*model->node_sets),
                           "节点集合数组", error);
    if (status != CCX_OK) {
        return status;
    }
    set = &model->node_sets[model->node_set_count];
    memset(set, 0, sizeof(*set));
    snprintf(set->name, sizeof(set->name), "%s", name);
    if (set_index != NULL) {
        *set_index = (ccx_int)model->node_set_count;
    }
    ++model->node_set_count;
    return CCX_OK;
}

/*
 * 创建单元集合；名称已存在时直接返回其索引。
 * model：模型；name：集合名称；set_index：输出集合索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_element_set(CcxModel *model, const char *name, ccx_int *set_index,
                              CcxError *error)
{
    ccx_int existing;
    int status;
    CcxIdSet *set;
    size_t length;

    length = strlen(name);
    if (length == 0 || length >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "单元集合名称长度无效");
        return error->code;
    }
    existing = ccx_model_find_element_set(model, name);
    if (existing != CCX_INDEX_NONE) {
        if (set_index != NULL) {
            *set_index = existing;
        }
        return CCX_OK;
    }
    status = reserve_array((void **)&model->element_sets, &model->element_set_capacity,
                           model->element_set_count + 1, sizeof(*model->element_sets),
                           "单元集合数组", error);
    if (status != CCX_OK) {
        return status;
    }
    set = &model->element_sets[model->element_set_count];
    memset(set, 0, sizeof(*set));
    snprintf(set->name, sizeof(set->name), "%s", name);
    if (set_index != NULL) {
        *set_index = (ccx_int)model->element_set_count;
    }
    ++model->element_set_count;
    return CCX_OK;
}

/*
 * 向集合追加一个编号，拒绝重复编号。
 * model：用于错误信息的模型；set：目标集合；id：待加入编号；kind：节点或单元类别名；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int add_id_to_set(const CcxModel *model, CcxIdSet *set, ccx_int id,
                         const char *kind, CcxError *error)
{
    int status;
    size_t i;

    for (i = 0; i < (size_t)set->count; ++i) {
        if (set->ids[i] == id) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "%s集合重复包含编号：%" PRId64,
                          kind, id);
            return error->code;
        }
    }
    status = reserve_array((void **)&set->ids, &set->capacity, set->count + 1,
                           sizeof(*set->ids), "集合成员数组", error);
    if (status != CCX_OK) {
        return status;
    }
    (void)model;
    set->ids[set->count++] = id;
    return CCX_OK;
}

/*
 * 向节点集合加入已存在的节点号；重复定义同一节点时保持已有成员不变。
 * model：模型；set_index：集合索引；node_id：用户节点号；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_node_to_set(CcxModel *model, ccx_int set_index, ccx_int node_id,
                              CcxError *error)
{
    size_t i;

    if (set_index < 0 || set_index >= model->node_set_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点集合索引无效");
        return error->code;
    }
    if (ccx_model_find_node(model, node_id) == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "节点集合引用了不存在的节点：%" PRId64,
                      node_id);
        return error->code;
    }
    for (i = 0; i < (size_t)model->node_sets[set_index].count; ++i) {
        if (model->node_sets[set_index].ids[i] == node_id) {
            return CCX_OK;
        }
    }
    return add_id_to_set(model, &model->node_sets[set_index], node_id, "节点", error);
}

/*
 * 向单元集合加入已存在的单元号；重复成员按幂等语义忽略。
 * model：模型；set_index：集合索引；element_id：用户单元号；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 重复定义同一单元集合或经 *ELSET,GENERATE 再次列出已由 *ELEMENT,ELSET
 * 建立的成员时保持集合成员不变（与节点集合的幂等合并语义一致）；不存在的
 * 单元号仍明确报错。
 */
int ccx_model_add_element_to_set(CcxModel *model, ccx_int set_index, ccx_int element_id,
                                 CcxError *error)
{
    size_t i;

    if (set_index < 0 || set_index >= model->element_set_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元集合索引无效");
        return error->code;
    }
    if (ccx_model_find_element(model, element_id) == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "单元集合引用了不存在的单元：%" PRId64,
                      element_id);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        if (model->element_sets[set_index].ids[i] == element_id) {
            return CCX_OK;
        }
    }
    return add_id_to_set(model, &model->element_sets[set_index], element_id,
                         "单元", error);
}

/*
 * 设置 *PHYSICAL CONSTANTS 的牛顿引力常数。
 * model：模型；value：引力常数 G；error：错误对象。
 * 返回值：成功返回 CCX_OK；非正、非有限或重复定义返回相应错误码。
 */
int ccx_model_set_newton_gravity(CcxModel *model, double value,
                                 CcxError *error)
{
    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "设置牛顿引力常数时模型为空");
        return error->code;
    }
    if (!isfinite(value) || !(value > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PHYSICAL CONSTANTS 的 NEWTON GRAVITY 必须为正的有限数");
        return error->code;
    }
    if (model->newton_gravity_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PHYSICAL CONSTANTS 的 NEWTON GRAVITY 重复定义");
        return error->code;
    }
    model->newton_gravity = value;
    model->newton_gravity_defined = 1;
    return CCX_OK;
}
