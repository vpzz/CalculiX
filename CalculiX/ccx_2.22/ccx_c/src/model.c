#include "model.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 按需扩展一维动态数组。
 * data：数组指针地址；capacity：当前容量地址；needed：所需元素数；
 * element_size：单个元素字节数；what：用于错误信息的对象名称；error：错误对象。
 * 返回值：成功返回 CCX_OK，分配失败返回 CCX_ERR_MEMORY。
 */
static int reserve_array(void **data, size_t *capacity, size_t needed,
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
    free(model->node_sets);
    free(model->element_sets);
    free(model->nodes);
    free(model->elements);
    free(model->materials);
    free(model->sections);
    free(model->constraints);
    free(model->loads);
    free(model->dloads);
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
    return CCX_OK;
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
    return CCX_OK;
}

/*
 * 向模型加入一个两节点桁架单元，是通用单元添加接口的 T3D2 便捷封装。
 * model：模型；id：单元号；node1_index、node2_index：节点索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_element(CcxModel *model, ccx_int id, ccx_int node1_index,
                          ccx_int node2_index, CcxError *error)
{
    ccx_int nodes[2];

    nodes[0] = node1_index;
    nodes[1] = node2_index;
    return ccx_model_add_element_typed(model, id, CCX_ELEMENT_T3D2, nodes, 2,
                                       error);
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
 * 为材料设置线弹性常数，校验弹性模量、泊松比及重复定义。
 * model：模型；material_index：材料的 0 基索引；young：弹性模量；
 * poisson：泊松比；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_elastic(CcxModel *model, ccx_int material_index, double young,
                          double poisson, CcxError *error)
{
    CcxMaterial *material;

    if (material_index < 0 || material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "弹性常数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料弹性常数重复定义：%s",
                      material->name);
        return error->code;
    }
    if (!(young > 0.0) || !isfinite(young)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "弹性模量必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    if (!(poisson > -1.0 && poisson < 0.5) || !isfinite(poisson)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "泊松比必须在 (-1, 0.5) 内：%s",
                      material->name);
        return error->code;
    }
    material->young = young;
    material->poisson = poisson;
    material->elastic_defined = 1;
    return CCX_OK;
}

/*
 * 为材料设置质量密度，校验正值和重复定义。
 * model：模型；material_index：材料索引；density：质量密度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_density(CcxModel *model, ccx_int material_index, double density,
                          CcxError *error)
{
    CcxMaterial *material;

    if (material_index < 0 || material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "密度引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->density_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料密度重复定义：%s",
                      material->name);
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料密度必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    material->density = density;
    material->density_defined = 1;
    return CCX_OK;
}

/*
 * 为材料设置常热膨胀系数和参考温度，校验重复定义和数值有限性。
 * model：模型；material_index：材料索引；expansion：热膨胀系数；
 * zero_temperature：*EXPANSION 的 ZERO 参考温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_expansion(CcxModel *model, ccx_int material_index,
                            double expansion, double zero_temperature,
                            CcxError *error)
{
    CcxMaterial *material;

    if (material_index < 0 || material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热膨胀引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->expansion_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料热膨胀重复定义：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(expansion) || !isfinite(zero_temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "热膨胀参数必须为有限数：%s",
                      material->name);
        return error->code;
    }
    material->expansion = expansion;
    material->expansion_zero = zero_temperature;
    material->expansion_defined = 1;
    return CCX_OK;
}

/*
 * 为单元集合创建截面并绑定材料；二维截面使用厚度，三维截面不需要面积数据。
 * model：模型；elset_name：单元集合名称；material_name：材料名称；
 * area：桁架截面积或二维厚度；offset：平面截面偏移；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_section_full(CcxModel *model, const char *elset_name,
                               const char *material_name, double area, double offset,
                               CcxError *error)
{
    ccx_int set_index;
    ccx_int material_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    int dimension = 0;
    int status;
    size_t i;
    CcxSection *section;

    if (!isfinite(area) || !isfinite(offset)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "截面参数必须为有限数");
        return error->code;
    }
    if (fabs(offset) > 1.0e-14) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "阶段2只支持 OFFSET=0 的平面截面");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "截面引用了不存在的单元集合：%s",
                      elset_name);
        return error->code;
    }
    if (model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "截面引用的单元集合为空：%s",
                      elset_name);
        return error->code;
    }
    material_index = ccx_model_find_material(model, material_name);
    if (material_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "截面引用了不存在的材料：%s",
                      material_name);
        return error->code;
    }
    if (!model->materials[material_index].elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料缺少 *ELASTIC：%s",
                      material_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(model,
                                               model->element_sets[set_index].ids[i]);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元集合引用了不存在的单元");
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            return error->code;
        }
        if (dimension == 0) {
            dimension = info->dimension;
        } else if (dimension != info->dimension) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "同一截面的单元集合混用了不同维数的单元");
            return error->code;
        }
        if (model->elements[element_index].section_index != CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元截面重复定义：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    if (dimension != 3 && (!(area > 0.0) || !isfinite(area))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "截面面积或厚度必须为正的有限数");
        return error->code;
    }
    status = reserve_array((void **)&model->sections, &model->section_capacity,
                           model->section_count + 1, sizeof(*model->sections),
                           "截面数组", error);
    if (status != CCX_OK) {
        return status;
    }
    section = &model->sections[model->section_count];
    memset(section, 0, sizeof(*section));
    section->material_index = material_index;
    section->dimension = dimension;
    section->area = (dimension == 3) ? 1.0 : area;
    section->offset = offset;
    snprintf(section->elset, sizeof(section->elset), "%s", elset_name);
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(model,
                                               model->element_sets[set_index].ids[i]);
        model->elements[element_index].section_index = (ccx_int)model->section_count;
    }
    ++model->section_count;
    return CCX_OK;
}

/*
 * 为单元集合创建无偏移截面，是通用截面接口的便捷封装。
 * model：模型；elset_name：单元集合名称；material_name：材料名称；
 * area：截面积或二维厚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_section(CcxModel *model, const char *elset_name,
                          const char *material_name, double area, CcxError *error)
{
    return ccx_model_add_section_full(model, elset_name, material_name, area,
                                      0.0, error);
}

/*
 * 为节点添加固定自由度约束，同一位号重复约束会报错。
 * model：模型；node_index：节点的 0 基索引；first_dof、last_dof：起止自由度数，
 * 范围为 1 到 3；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_constraint(CcxModel *model, ccx_int node_index, int first_dof,
                             int last_dof, CcxError *error)
{
    unsigned int mask = 0;
    int dof;
    int status;
    size_t i;
    CcxConstraint *constraint;

    if (node_index < 0 || node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "约束引用了不存在的节点");
        return error->code;
    }
    if (first_dof < 1 || first_dof > 3 || last_dof < first_dof || last_dof > 3) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "约束自由度范围必须位于 1 到 3");
        return error->code;
    }
    for (dof = first_dof; dof <= last_dof; ++dof) {
        mask |= 1U << (unsigned int)(dof - 1);
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        if (model->constraints[i].node_index == node_index) {
            if ((model->constraints[i].dof_mask & mask) != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "节点约束重复定义：%" PRId64, model->nodes[node_index].id);
                return error->code;
            }
            model->constraints[i].dof_mask |= mask;
            return CCX_OK;
        }
    }
    status = reserve_array((void **)&model->constraints, &model->constraint_capacity,
                           model->constraint_count + 1, sizeof(*model->constraints),
                           "约束数组", error);
    if (status != CCX_OK) {
        return status;
    }
    constraint = &model->constraints[model->constraint_count++];
    constraint->node_index = node_index;
    constraint->dof_mask = mask;
    return CCX_OK;
}

/*
 * 向模型加入一条集中力记录，校验节点索引、自由度和数值有限性。
 * model：模型；node_index：节点的 0 基索引；dof：自由度方向 1 到 3；
 * value：集中力值；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_load(CcxModel *model, ccx_int node_index, int dof, double value,
                       CcxError *error)
{
    int status;
    CcxLoad *load;

    if (node_index < 0 || node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "集中力引用了不存在的节点");
        return error->code;
    }
    if (dof < 1 || dof > 3) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "集中力自由度必须为 1、2 或 3");
        return error->code;
    }
    if (!isfinite(value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "集中力数值必须为有限数");
        return error->code;
    }
    status = reserve_array((void **)&model->loads, &model->load_capacity,
                           model->load_count + 1, sizeof(*model->loads),
                           "集中力数组", error);
    if (status != CCX_OK) {
        return status;
    }
    load = &model->loads[model->load_count++];
    load->node_index = node_index;
    load->dof = dof;
    load->value = value;
    return CCX_OK;
}

/*
 * 为指定实体单元添加一个边或面压力载荷记录。
 * model：模型；element：模型内单元指针；face：边或面编号，从 1 开始；
 * pressure：压力值；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_pressure(CcxModel *model, const CcxElement *element,
                           int face, double pressure, CcxError *error)
{
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    int status;
    CcxDistributedLoad *load;

    if (element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "压力载荷引用了不属于当前模型的单元");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->dimension < 2) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "阶段2只对二维和三维实体施加压力");
        return error->code;
    }
    if (face < 1 || face > info->face_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "单元 %" PRId64 " 的压力面编号超出范围：%d",
                      element->id, face);
        return error->code;
    }
    if (!isfinite(pressure)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "压力值必须为有限数");
        return error->code;
    }
    status = reserve_array((void **)&model->dloads, &model->dload_capacity,
                           model->dload_count + 1, sizeof(*model->dloads),
                           "分布载荷数组", error);
    if (status != CCX_OK) {
        return status;
    }
    load = &model->dloads[model->dload_count++];
    memset(load, 0, sizeof(*load));
    load->kind = CCX_DLOAD_PRESSURE;
    load->element_index = element_index;
    load->face = face;
    load->magnitude = pressure;
    return CCX_OK;
}

/*
 * 为指定实体单元添加重力体力记录，方向向量会被归一化。
 * model：模型；element：模型内单元指针；magnitude：重力加速度幅值；
 * direction：三个方向分量；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_gravity(CcxModel *model, const CcxElement *element,
                          double magnitude, const double direction[3],
                          CcxError *error)
{
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    double norm;
    int status;
    int i;
    CcxDistributedLoad *load;

    if (element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "重力载荷引用了不属于当前模型的单元");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->dimension < 2) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "阶段2只对二维和三维实体施加 GRAV 体力");
        return error->code;
    }
    if (!isfinite(magnitude)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "重力幅值必须为有限数");
        return error->code;
    }
    norm = 0.0;
    for (i = 0; i < 3; ++i) {
        if (!isfinite(direction[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "重力方向分量必须为有限数");
            return error->code;
        }
        norm += direction[i] * direction[i];
    }
    norm = sqrt(norm);
    if (!(norm > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "重力方向向量长度必须为正");
        return error->code;
    }
    status = reserve_array((void **)&model->dloads, &model->dload_capacity,
                           model->dload_count + 1, sizeof(*model->dloads),
                           "分布载荷数组", error);
    if (status != CCX_OK) {
        return status;
    }
    load = &model->dloads[model->dload_count++];
    memset(load, 0, sizeof(*load));
    load->kind = CCX_DLOAD_GRAVITY;
    load->element_index = element_index;
    load->magnitude = magnitude;
    for (i = 0; i < 3; ++i) {
        load->direction[i] = direction[i] / norm;
    }
    return CCX_OK;
}

/*
 * 为节点设置初始温度，供温度载荷计算温差使用。
 * model：模型；node_index：节点索引；temperature：初始温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_initial_temperature(CcxModel *model, ccx_int node_index,
                                      double temperature, CcxError *error)
{
    if (node_index < 0 || node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "初始温度引用了不存在的节点");
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "初始温度必须为有限数");
        return error->code;
    }
    model->nodes[node_index].initial_temperature = temperature;
    model->nodes[node_index].initial_temperature_defined = 1;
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
 * 向节点集合加入已存在的节点号。
 * model：模型；set_index：集合索引；node_id：用户节点号；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_node_to_set(CcxModel *model, ccx_int set_index, ccx_int node_id,
                              CcxError *error)
{
    if (set_index < 0 || set_index >= model->node_set_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点集合索引无效");
        return error->code;
    }
    if (ccx_model_find_node(model, node_id) == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "节点集合引用了不存在的节点：%" PRId64,
                      node_id);
        return error->code;
    }
    return add_id_to_set(model, &model->node_sets[set_index], node_id, "节点", error);
}

/*
 * 向单元集合加入已存在的单元号。
 * model：模型；set_index：集合索引；element_id：用户单元号；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_element_to_set(CcxModel *model, ccx_int set_index, ccx_int element_id,
                                 CcxError *error)
{
    if (set_index < 0 || set_index >= model->element_set_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元集合索引无效");
        return error->code;
    }
    if (ccx_model_find_element(model, element_id) == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "单元集合引用了不存在的单元：%" PRId64,
                      element_id);
        return error->code;
    }
    return add_id_to_set(model, &model->element_sets[set_index], element_id,
                         "单元", error);
}

/*
 * 查询指定节点的指定自由度是否已固定。
 * model：模型；node_index：节点索引；dof：自由度方向 1 到 3。
 * 返回值：已固定返回 1，否则返回 0。
 */
int ccx_model_constrained(const CcxModel *model, ccx_int node_index, int dof)
{
    size_t i;

    if (dof < 1 || dof > 3) {
        return 0;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        if (model->constraints[i].node_index == node_index) {
            return (model->constraints[i].dof_mask &
                    (1U << (unsigned int)(dof - 1))) != 0;
        }
    }
    return 0;
}
