#include "model.h"

#include "beam_section.h"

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
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        free(model->equations[i].terms);
    }
    for (i = 0; i < (size_t)model->surface_count; ++i) {
        free(model->surfaces[i].node_indices);
        free(model->surfaces[i].faces);
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        free(model->materials[i].plastic_points);
        free(model->materials[i].cyclic_points);
        free(model->materials[i].elastic_points);
        free(model->materials[i].expansion_points);
        free(model->materials[i].creep_points);
    }
    for (i = 0; i < (size_t)model->amplitude_count; ++i) {
        free(model->amplitudes[i].points);
    }
    free(model->amplitudes);
    free(model->equations);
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
    node->nodal_thickness = 0.0;
    node->nodal_thickness_defined = 0;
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
    element->spring_defined = 0;
    element->spring_stiffness = 0.0;
    element->spring_dof1 = 0;
    element->spring_dof2 = 0;
    element->dashpot_defined = 0;
    element->dashpot_coefficient = 0.0;
    element->dashpot_dof1 = 0;
    element->dashpot_dof2 = 0;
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
    if (material->elastic_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时使用常值和温度相关弹性数据：%s",
                      material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *ELASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*ELASTIC 必须定义在 *PLASTIC 之前：%s",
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
 * 向材料追加一个温度相关线弹性数据点。
 * model：模型；material_index：材料的 0 基索引；young：该温度下的弹性模量；
 * poisson：泊松比；temperature：数据点温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效、混用常值数据、温度非递增或数值无效
 * 返回相应错误码。数据点按温度严格递增保存，首个数据点同时写入材料常值
 * 字段作为旧接口和接触罚刚度的回退值；弹性点数组由模型拥有。
 */
int ccx_model_add_elastic_point(CcxModel *model, ccx_int material_index,
                                double young, double poisson,
                                double temperature, CcxError *error)
{
    CcxMaterial *material;
    int status;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "弹性数据点引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *ELASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*ELASTIC 必须定义在 *PLASTIC 之前：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined &&
        !material->elastic_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能混合常值和温度相关弹性数据：%s",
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
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "弹性数据温度必须为有限数：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_point_count > 0 &&
        !(temperature >
          material->elastic_points[material->elastic_point_count - 1]
              .temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "弹性数据温度必须严格递增：%s", material->name);
        return error->code;
    }
    status = reserve_array((void **)&material->elastic_points,
                           &material->elastic_point_capacity,
                           (size_t)material->elastic_point_count + 1,
                           sizeof(*material->elastic_points),
                           "温度相关弹性数据", error);
    if (status != CCX_OK) {
        return status;
    }
    material->elastic_points[material->elastic_point_count].temperature =
        temperature;
    material->elastic_points[material->elastic_point_count].young = young;
    material->elastic_points[material->elastic_point_count].poisson = poisson;
    ++material->elastic_point_count;
    material->elastic_temperature_dependent = 1;
    if (!material->elastic_defined) {
        material->young = young;
        material->poisson = poisson;
    }
    material->elastic_defined = 1;
    return CCX_OK;
}

/*
 * 为材料设置 Norton 蠕变参数并校验适用范围。
 * model：模型；material_index：材料的 0 基索引；a：蠕变系数 A；
 * n：应力指数 n；m：时间硬化指数 m；error：错误对象。
 * 返回值：成功返回 CCX_OK，位置、重复定义、材料组合或数值无效返回相应错误码。
 * 只接受各向同性线弹性材料，不支持与 *PLASTIC 或 *HYPERELASTIC 组合；
 * A 和 n 必须为正，m 必须为非负有限数。
 */
int ccx_model_set_creep(CcxModel *model, ccx_int material_index,
                        double a, double n, double m, CcxError *error)
{
    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "蠕变参数引用了不存在的材料");
        return error->code;
    }
    if (model->materials[material_index].creep_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料蠕变定义重复：%s",
                      model->materials[material_index].name);
        return error->code;
    }
    return ccx_model_add_creep_point(model, material_index, a, n, m, 0.0, 0,
                                     error);
}

/*
 * 向材料的 Norton 蠕变数据表追加一个温度点。
 * model：模型；material_index：材料索引；a：Norton 系数 A；
 * n：应力指数 n；m：时间硬化指数 m；temperature：数据点温度；
 * has_temperature：非零表示该数据行给出了温度列；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，位置、材料组合、温度顺序或数值无效返回相应错误码。
 * 同一材料不能混用带温度列和无温度列的数据行；无温度列时只允许一行数据；
 * 带温度列时各数据点温度必须严格递增，a、n 必须为正，m 必须非负。
 */
int ccx_model_add_creep_point(CcxModel *model, ccx_int material_index,
                              double a, double n, double m,
                              double temperature, int has_temperature,
                              CcxError *error)
{
    CcxMaterial *material;
    CcxCreepPoint *points;
    size_t new_capacity;
    int temperature_mode = has_temperature ? 1 : 0;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "蠕变参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *CREEP 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前实现不支持 *CREEP 与 *PLASTIC 同时定义：%s",
                      material->name);
        return error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CREEP 前必须定义 *ELASTIC：%s", material->name);
        return error->code;
    }
    if (!(a > 0.0) || !isfinite(a)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Norton 蠕变系数 A 必须为正的有限数：%s", material->name);
        return error->code;
    }
    if (!(n > 0.0) || !isfinite(n)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Norton 应力指数 n 必须为正的有限数：%s", material->name);
        return error->code;
    }
    if (!(m >= 0.0) || !isfinite(m)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Norton 时间硬化指数 m 必须为非负有限数：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CREEP 温度必须为有限数：%s", material->name);
        return error->code;
    }
    if (material->creep_point_count == 0) {
        material->creep_temperature_dependent = temperature_mode;
    } else {
        const CcxCreepPoint *last;

        if (temperature_mode != material->creep_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CREEP 不能混用常值和温度相关数据行：%s",
                          material->name);
            return error->code;
        }
        last = &material->creep_points[material->creep_point_count - 1];
        if (!material->creep_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CREEP 多个数据行必须给出严格递增的温度：%s",
                          material->name);
            return error->code;
        }
        if (!(temperature > last->temperature)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CREEP 数据温度必须严格递增：%s", material->name);
            return error->code;
        }
    }
    if ((size_t)material->creep_point_count ==
        material->creep_point_capacity) {
        new_capacity = (material->creep_point_capacity == 0)
                           ? 4
                           : material->creep_point_capacity * 2;
        if (new_capacity < material->creep_point_capacity ||
            new_capacity > SIZE_MAX / sizeof(*points)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "*CREEP 数据点过多");
            return error->code;
        }
        points = (CcxCreepPoint *)realloc(
            material->creep_points, new_capacity * sizeof(*points));
        if (points == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配 *CREEP 数据失败");
            return error->code;
        }
        material->creep_points = points;
        material->creep_point_capacity = new_capacity;
    }
    points = &material->creep_points[material->creep_point_count++];
    points->a = a;
    points->n = n;
    points->m = m;
    points->temperature = temperature;
    if (material->creep_point_count == 1) {
        material->creep_a = a;
        material->creep_n = n;
        material->creep_m = m;
    }
    material->creep_defined = 1;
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
    if (material->expansion_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时使用常值和温度相关热膨胀数据：%s",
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
 * 向材料追加一个温度相关热膨胀系数数据点。
 * model：模型；material_index：材料的 0 基索引；expansion：该温度下的热膨胀
 * 系数；temperature：数据点温度；zero_temperature：*EXPANSION 的 ZERO 参考
 * 温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效、混用常值数据、温度非递增或数值无效
 * 返回相应错误码。数据点按温度严格递增保存，ZERO 参考温度在数据点间必须
 * 一致；膨胀点数组由模型拥有。
 */
int ccx_model_add_expansion_point(CcxModel *model, ccx_int material_index,
                                  double expansion, double temperature,
                                  double zero_temperature, CcxError *error)
{
    CcxMaterial *material;
    int status;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热膨胀数据点引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->expansion_defined &&
        !material->expansion_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能混合常值和温度相关热膨胀数据：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(expansion) || !isfinite(temperature) ||
        !isfinite(zero_temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "热膨胀参数必须为有限数：%s", material->name);
        return error->code;
    }
    if (material->expansion_point_count > 0) {
        if (zero_temperature != material->expansion_zero) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热膨胀数据点的 ZERO 参考温度必须一致：%s",
                          material->name);
            return error->code;
        }
        if (!(temperature >
              material->expansion_points[material->expansion_point_count - 1]
                  .temperature)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热膨胀数据温度必须严格递增：%s", material->name);
            return error->code;
        }
    }
    status = reserve_array((void **)&material->expansion_points,
                           &material->expansion_point_capacity,
                           (size_t)material->expansion_point_count + 1,
                           sizeof(*material->expansion_points),
                           "温度相关热膨胀数据", error);
    if (status != CCX_OK) {
        return status;
    }
    material->expansion_points[material->expansion_point_count].temperature =
        temperature;
    material->expansion_points[material->expansion_point_count].expansion =
        expansion;
    ++material->expansion_point_count;
    material->expansion_temperature_dependent = 1;
    if (!material->expansion_defined) {
        material->expansion = expansion;
        material->expansion_zero = zero_temperature;
    }
    material->expansion_defined = 1;
    return CCX_OK;
}

/*
 * 向材料硬化曲线追加一个屈服应力-等效塑性应变数据点。
 * model：模型；material_index：材料索引；yield_stress：屈服应力；
 * plastic_strain：等效塑性应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料、曲线顺序或数值无效返回相应错误码。
 * 第一个数据点的等效塑性应变必须为 0，后续数据点应变必须严格递增，
 * 屈服应力不得下降。
 */
int ccx_model_add_plastic_point(CcxModel *model, ccx_int material_index,
                                double yield_stress, double plastic_strain,
                                CcxError *error)
{
    return ccx_model_add_plastic_point_temperature(
        model, material_index, yield_stress, plastic_strain, 0.0, 0, error);
}

/*
 * 向材料 *PLASTIC 硬化曲线追加一个数据点，支持温度分段数据表。
 * model：模型；material_index：材料索引；yield_stress：屈服应力；
 * plastic_strain：等效塑性应变；temperature：数据点温度；
 * has_temperature：非零表示该数据行给出了温度列；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料、曲线顺序或数值无效返回相应错误码。
 * 同一材料不能混用常值行和温度相关行；每个温度段的第一个数据点应变必须为 0，
 * 段内应变严格递增且屈服应力不下降，各温度段的温度必须严格递增。
 */
int ccx_model_add_plastic_point_temperature(CcxModel *model,
                                            ccx_int material_index,
                                            double yield_stress,
                                            double plastic_strain,
                                            double temperature,
                                            int has_temperature,
                                            CcxError *error)
{
    CcxMaterial *material;
    CcxPlasticPoint *points;
    size_t new_capacity;
    CcxPlasticPoint *last;
    int temperature_mode = has_temperature ? 1 : 0;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "塑性参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *PLASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PLASTIC 前必须定义 *ELASTIC：%s", material->name);
        return error->code;
    }
    if (!isfinite(yield_stress) || !(yield_stress > 0.0) ||
        !isfinite(plastic_strain) || plastic_strain < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "塑性数据必须为有限正值：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PLASTIC 温度必须为有限数：%s", material->name);
        return error->code;
    }
    if (material->plastic_point_count == 0) {
        material->plastic_temperature_dependent = temperature_mode;
        if (fabs(plastic_strain) > 1.0e-14) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*PLASTIC 第一个数据点的等效塑性应变必须为 0：%s",
                          material->name);
            return error->code;
        }
    } else {
        if (temperature_mode != material->plastic_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*PLASTIC 不能混用常值和温度相关数据行：%s",
                          material->name);
            return error->code;
        }
        last = &material->plastic_points[material->plastic_point_count - 1];
        if (material->plastic_temperature_dependent &&
            temperature < last->temperature) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*PLASTIC 数据温度必须严格递增：%s",
                          material->name);
            return error->code;
        }
        if (material->plastic_temperature_dependent &&
            temperature > last->temperature) {
            if (fabs(plastic_strain) > 1.0e-14) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*PLASTIC 每个温度段的第一个数据点等效塑性应变必须为 0：%s",
                              material->name);
                return error->code;
            }
        } else {
            if (!(plastic_strain > last->plastic_strain)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*PLASTIC 等效塑性应变必须严格递增：%s",
                              material->name);
                return error->code;
            }
            if (yield_stress < last->yield_stress) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "当前实现只支持非软化塑性硬化曲线：%s",
                              material->name);
                return error->code;
            }
        }
    }
    if ((size_t)material->plastic_point_count == material->plastic_point_capacity) {
        new_capacity = (material->plastic_point_capacity == 0)
                           ? 8
                           : material->plastic_point_capacity * 2;
        if (new_capacity < material->plastic_point_capacity ||
            new_capacity > SIZE_MAX / sizeof(*points)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "塑性硬化曲线数据过多");
            return error->code;
        }
        points = (CcxPlasticPoint *)realloc(
            material->plastic_points, new_capacity * sizeof(*points));
        if (points == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配塑性硬化曲线失败");
            return error->code;
        }
        material->plastic_points = points;
        material->plastic_point_capacity = new_capacity;
    }
    points = &material->plastic_points[material->plastic_point_count++];
    points->yield_stress = yield_stress;
    points->plastic_strain = plastic_strain;
    points->temperature = temperature;
    material->plastic_defined = 1;
    return CCX_OK;
}

/*
 * 设置材料的 J2 塑性硬化类型。
 * model：模型；material_index：材料数组索引；hardening：硬化类型编号，
 * 0 为各向同性、1 为随动、2 为混合；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或硬化类型无效返回相应错误码。
 * 若已定义 *CYCLIC HARDENING 曲线，则只允许把类型设为混合硬化。
 */
int ccx_model_set_plastic_hardening(CcxModel *model, ccx_int material_index,
                                    int hardening, CcxError *error)
{
    CcxMaterial *material;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "塑性硬化类型引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *PLASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (hardening != CCX_PLASTIC_HARDENING_ISOTROPIC &&
        hardening != CCX_PLASTIC_HARDENING_KINEMATIC &&
        hardening != CCX_PLASTIC_HARDENING_COMBINED) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "不支持的塑性硬化类型：%d", hardening);
        return error->code;
    }
    if (material->cyclic_point_count > 0 &&
        hardening != CCX_PLASTIC_HARDENING_COMBINED) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CYCLIC HARDENING 只能用于 HARDENING=COMBINED：%s",
                      material->name);
        return error->code;
    }
    material->plastic_hardening = hardening;
    return CCX_OK;
}

/*
 * 向材料的 *CYCLIC HARDENING 各向同性硬化曲线追加数据点。
 * model：模型；material_index：材料数组索引；yield_stress：von Mises 屈服应力；
 * plastic_strain：对应等效塑性应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料类型、曲线顺序或数值无效返回相应错误码。
 * 要求材料已定义 *PLASTIC 且硬化类型为 COMBINED；首点等效塑性应变为 0，
 * 后续应变严格递增且屈服应力不下降。
 */
int ccx_model_add_cyclic_point(CcxModel *model, ccx_int material_index,
                               double yield_stress, double plastic_strain,
                               CcxError *error)
{
    return ccx_model_add_cyclic_point_temperature(
        model, material_index, yield_stress, plastic_strain, 0.0, 0, error);
}

/*
 * 向材料 *CYCLIC HARDENING 曲线追加一个数据点，支持温度分段数据表。
 * model：模型；material_index：材料索引；yield_stress：屈服应力；
 * plastic_strain：等效塑性应变；temperature：数据点温度；
 * has_temperature：非零表示该数据行给出了温度列；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料、硬化类型、曲线顺序或数值无效返回相应错误码。
 * 要求材料已定义 *PLASTIC 且硬化类型为 COMBINED；不能混用常值行和温度相关行；
 * 每个温度段首点应变为 0、段内应变严格递增且屈服应力不下降，
 * 各温度段的温度必须严格递增。
 */
int ccx_model_add_cyclic_point_temperature(CcxModel *model,
                                           ccx_int material_index,
                                           double yield_stress,
                                           double plastic_strain,
                                           double temperature,
                                           int has_temperature,
                                           CcxError *error)
{
    CcxMaterial *material;
    CcxPlasticPoint *points;
    size_t new_capacity;
    CcxPlasticPoint *last;
    int temperature_mode = has_temperature ? 1 : 0;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "*CYCLIC HARDENING 引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *PLASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (!material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CYCLIC HARDENING 前必须定义 *PLASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_hardening != CCX_PLASTIC_HARDENING_COMBINED) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CYCLIC HARDENING 只能用于 HARDENING=COMBINED：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(yield_stress) || !(yield_stress > 0.0) ||
        !isfinite(plastic_strain) || plastic_strain < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CYCLIC HARDENING 数据必须为有限正值：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CYCLIC HARDENING 温度必须为有限数：%s",
                      material->name);
        return error->code;
    }
    if (material->cyclic_point_count == 0) {
        material->cyclic_temperature_dependent = temperature_mode;
        if (fabs(plastic_strain) > 1.0e-14) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CYCLIC HARDENING 第一个数据点的等效塑性应变必须为 0：%s",
                          material->name);
            return error->code;
        }
    } else {
        if (temperature_mode != material->cyclic_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CYCLIC HARDENING 不能混用常值和温度相关数据行：%s",
                          material->name);
            return error->code;
        }
        last = &material->cyclic_points[material->cyclic_point_count - 1];
        if (material->cyclic_temperature_dependent &&
            temperature < last->temperature) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CYCLIC HARDENING 数据温度必须严格递增：%s",
                          material->name);
            return error->code;
        }
        if (material->cyclic_temperature_dependent &&
            temperature > last->temperature) {
            if (fabs(plastic_strain) > 1.0e-14) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*CYCLIC HARDENING 每个温度段的第一个数据点等效塑性应变必须为 0：%s",
                              material->name);
                return error->code;
            }
        } else {
            if (!(plastic_strain > last->plastic_strain)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*CYCLIC HARDENING 等效塑性应变必须严格递增：%s",
                              material->name);
                return error->code;
            }
            if (yield_stress < last->yield_stress) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "当前实现只支持非软化 *CYCLIC HARDENING 曲线：%s",
                              material->name);
                return error->code;
            }
        }
    }
    if ((size_t)material->cyclic_point_count == material->cyclic_point_capacity) {
        new_capacity = (material->cyclic_point_capacity == 0)
                           ? 8
                           : material->cyclic_point_capacity * 2;
        if (new_capacity < material->cyclic_point_capacity ||
            new_capacity > SIZE_MAX / sizeof(*points)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "*CYCLIC HARDENING 曲线数据过多");
            return error->code;
        }
        points = (CcxPlasticPoint *)realloc(
            material->cyclic_points, new_capacity * sizeof(*points));
        if (points == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 *CYCLIC HARDENING 曲线失败");
            return error->code;
        }
        material->cyclic_points = points;
        material->cyclic_point_capacity = new_capacity;
    }
    points = &material->cyclic_points[material->cyclic_point_count++];
    points->yield_stress = yield_stress;
    points->plastic_strain = plastic_strain;
    points->temperature = temperature;
    return CCX_OK;
}

/*
 * 为材料设置可压缩 Neo-Hooke 超弹性参数。
 * model：模型；material_index：材料索引；c10：Neo-Hooke 参数 C10；
 * d1：可压缩性参数 D1；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或参数无效返回相应错误码。
 */
int ccx_model_set_hyperelastic_neo_hooke(CcxModel *model,
                                         ccx_int material_index, double c10,
                                         double d1, CcxError *error)
{
    CcxMaterial *material;

    if (material_index < 0 || material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "超弹性参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料超弹性定义重复：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined || material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *HYPERELASTIC 与 *ELASTIC/*PLASTIC：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(c10) || !(c10 > 0.0) || !isfinite(d1) || !(d1 > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Neo-Hooke 参数 C10 和 D1 必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    material->hyperelastic_defined = 1;
    material->hyperelastic_model = 1;
    material->hyperelastic_c10 = c10;
    material->hyperelastic_d1 = d1;
    return CCX_OK;
}

/*
 * 为材料设置可压缩 Ogden 超弹性参数。
 * model：模型；material_index：材料数组索引；order：Ogden 阶数，范围 1 到 3；
 * mu：长度 3 的 μ_i 数组，i=0..order-1 有效；alpha：长度 3 的 α_i 数组；
 * d：长度 3 的体积参数 D_i 数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或参数无效返回相应错误码。
 * 要求各 α_i 非零、初始剪切模量 sum(0.5*μ_i*α_i) 为正、各 D_i 为正；
 * 未使用的高阶数组项被清零。
 */
int ccx_model_set_hyperelastic_ogden(CcxModel *model, ccx_int material_index,
                                     int order, const double mu[3],
                                     const double alpha[3],
                                     const double d[3], CcxError *error)
{
    CcxMaterial *material;
    double shear_modulus = 0.0;
    int i;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "Ogden 参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (order < 1 || order > 3) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Ogden 阶数必须为 1 到 3：%s", material->name);
        return error->code;
    }
    if (mu == NULL || alpha == NULL || d == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "Ogden 参数数组为空");
        return error->code;
    }
    for (i = 0; i < order; ++i) {
        if (!isfinite(mu[i]) || !isfinite(alpha[i]) ||
            !isfinite(d[i]) || !(d[i] > 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "Ogden 参数必须为有限数且 D_i 为正：%s",
                          material->name);
            return error->code;
        }
        if (alpha[i] == 0.0) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "Ogden 指数 α_i 不能为 0：%s", material->name);
            return error->code;
        }
        shear_modulus += mu[i];
    }
    if (!isfinite(shear_modulus) || !(shear_modulus > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Ogden 初始剪切模量必须为正：%s", material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料超弹性定义重复：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined || material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *HYPERELASTIC 与 *ELASTIC/*PLASTIC：%s",
                      material->name);
        return error->code;
    }
    material->hyperelastic_defined = 1;
    material->hyperelastic_model = 5;
    material->hyperelastic_order = order;
    for (i = 0; i < 3; ++i) {
        material->hyperelastic_ogden_mu[i] = (i < order) ? mu[i] : 0.0;
        material->hyperelastic_ogden_alpha[i] = (i < order) ? alpha[i] : 0.0;
        material->hyperelastic_d[i] = (i < order) ? d[i] : 0.0;
    }
    return CCX_OK;
}

/*
 * 为材料设置高阶多项式或减缩多项式超弹性参数。
 * model：模型；material_index：材料数组索引；order：阶数，范围 1 到 3；
 * reduced：非零表示减缩多项式，零表示完整多项式；
 * c：长度 9 的多项式系数数组，按 C10,C01,C20,C11,C02,C30,C21,C12,C03
 * 排列；减缩多项式只使用 C10、C20、C30 对应的 c[0]、c[2]、c[5]；
 * d：长度 3 的体积参数 D_i 数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或参数无效返回相应错误码。
 * 要求完整多项式 C10+C01 为正、减缩多项式 C10 为正且各 D_i 为正；
 * 未使用的系数和体积参数被清零。
 */
int ccx_model_set_hyperelastic_polynomial(CcxModel *model,
                                          ccx_int material_index, int order,
                                          int reduced, const double c[9],
                                          const double d[3], CcxError *error)
{
    CcxMaterial *material;
    int i;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "多项式超弹性参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (order < 1 || order > 3) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "多项式超弹性阶数必须为 1 到 3：%s", material->name);
        return error->code;
    }
    if (c == NULL || d == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "多项式超弹性参数数组为空");
        return error->code;
    }
    for (i = 0; i < 9; ++i) {
        if (!isfinite(c[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "多项式超弹性系数必须为有限数：%s", material->name);
            return error->code;
        }
    }
    for (i = 0; i < order; ++i) {
        if (!isfinite(d[i]) || !(d[i] > 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "多项式超弹性 D_%d 必须为正：%s", i + 1,
                          material->name);
            return error->code;
        }
    }
    if (reduced) {
        if (!(c[0] > 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "减缩多项式超弹性需要 C10>0：%s", material->name);
            return error->code;
        }
    } else if (!(c[0] + c[1] > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "多项式超弹性需要 C10+C01>0：%s", material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料超弹性定义重复：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined || material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *HYPERELASTIC 与 *ELASTIC/*PLASTIC：%s",
                      material->name);
        return error->code;
    }
    material->hyperelastic_defined = 1;
    material->hyperelastic_model = reduced ? 7 : 6;
    material->hyperelastic_order = order;
    for (i = 0; i < 9; ++i) {
        material->hyperelastic_poly_c[i] = c[i];
    }
    if (reduced) {
        for (i = 0; i < 9; ++i) {
            if (i != 0 && i != 2 && i != 5) {
                material->hyperelastic_poly_c[i] = 0.0;
            }
        }
        if (order < 2) {
            material->hyperelastic_poly_c[2] = 0.0;
        }
        if (order < 3) {
            material->hyperelastic_poly_c[5] = 0.0;
        }
    } else {
        if (order < 2) {
            for (i = 2; i < 5; ++i) {
                material->hyperelastic_poly_c[i] = 0.0;
            }
        }
        if (order < 3) {
            for (i = 5; i < 9; ++i) {
                material->hyperelastic_poly_c[i] = 0.0;
            }
        }
    }
    for (i = 0; i < 3; ++i) {
        material->hyperelastic_d[i] = (i < order) ? d[i] : 0.0;
    }
    return CCX_OK;
}

/*
 * 为材料设置超弹性模型参数。
 * model：模型；material_index：材料索引；model_kind：1 Neo-Hooke，
 * 2 Mooney-Rivlin，3 Yeoh，4 Arruda-Boyce；parameters：模型参数数组，
 * 按模型依次为：
 *   1：C10、D1；
 *   2：C10、C01、D1；
 *   3：C10、C20、C30、D1、D2、D3；
 *   4：μ、λm、D；
 * parameter_count：parameters 中有效参数个数；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或参数无效返回相应错误码。
 */
int ccx_model_set_hyperelastic(CcxModel *model, ccx_int material_index,
                               int model_kind, const double parameters[6],
                               int parameter_count, CcxError *error)
{
    CcxMaterial *material;
    int expected;
    int i;

    if (material_index < 0 || material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "超弹性参数引用了不存在的材料");
        return error->code;
    }
    if (parameters == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "超弹性参数数组为空");
        return error->code;
    }
    if (model_kind == 1) {
        expected = 2;
    } else if (model_kind == 2 || model_kind == 4) {
        expected = 3;
    } else if (model_kind == 3) {
        expected = 6;
    } else {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "超弹性模型不支持：%d",
                      model_kind);
        return error->code;
    }
    if (parameter_count != expected) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "超弹性模型 %d 需要 %d 个参数", model_kind, expected);
        return error->code;
    }
    for (i = 0; i < parameter_count; ++i) {
        if (!isfinite(parameters[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "超弹性参数必须为有限数：%s",
                          model->materials[material_index].name);
            return error->code;
        }
    }
    if (model_kind == 1 &&
        (!(parameters[0] > 0.0) || !(parameters[1] > 0.0))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Neo-Hooke 参数 C10 和 D1 必须为正：%s",
                      model->materials[material_index].name);
        return error->code;
    }
    if (model_kind == 2 &&
        (!(parameters[0] + parameters[1] > 0.0) ||
         !(parameters[2] > 0.0))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Mooney-Rivlin 需要 C10+C01>0 且 D1>0：%s",
                      model->materials[material_index].name);
        return error->code;
    }
    if (model_kind == 3 &&
        (!(parameters[0] > 0.0) || !(parameters[3] > 0.0) ||
         !(parameters[4] > 0.0) || !(parameters[5] > 0.0))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Yeoh 需要 C10>0 且 D1、D2、D3>0：%s",
                      model->materials[material_index].name);
        return error->code;
    }
    if (model_kind == 4 &&
        (!(parameters[0] > 0.0) || !(parameters[1] > 0.0) ||
         !(parameters[2] > 0.0))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Arruda-Boyce 需要 μ>0、λm>0、D>0：%s",
                      model->materials[material_index].name);
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料超弹性定义重复：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined || material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *HYPERELASTIC 与 *ELASTIC/*PLASTIC：%s",
                      material->name);
        return error->code;
    }
    material->hyperelastic_defined = 1;
    material->hyperelastic_model = model_kind;
    if (model_kind == 1) {
        material->hyperelastic_c10 = parameters[0];
        material->hyperelastic_d1 = parameters[1];
    } else if (model_kind == 2) {
        material->hyperelastic_c10 = parameters[0];
        material->hyperelastic_c01 = parameters[1];
        material->hyperelastic_d1 = parameters[2];
    } else if (model_kind == 3) {
        material->hyperelastic_c10 = parameters[0];
        material->hyperelastic_c20 = parameters[1];
        material->hyperelastic_c30 = parameters[2];
        material->hyperelastic_d1 = parameters[3];
        material->hyperelastic_d2 = parameters[4];
        material->hyperelastic_d3 = parameters[5];
    } else {
        material->hyperelastic_mu = parameters[0];
        material->hyperelastic_lambda_m = parameters[1];
        material->hyperelastic_d1 = parameters[2];
    }
    return CCX_OK;
}

/*
 * 查找指定名称的振幅曲线。
 * model：模型；name：振幅名称，不区分大小写。
 * 返回值：找到返回从 0 开始的索引，找不到返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_amplitude(const CcxModel *model, const char *name)
{
    ccx_int i;

    for (i = 0; i < model->amplitude_count; ++i) {
        if (ccx_names_equal(model->amplitudes[i].name, name)) {
            return i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 向模型添加一条空振幅曲线。
 * model：模型；name：振幅名称；amplitude_index：输出曲线索引；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_amplitude(CcxModel *model, const char *name,
                            ccx_int *amplitude_index, CcxError *error)
{
    int status;
    CcxAmplitude *amplitude;

    if (name == NULL || strlen(name) == 0 || strlen(name) >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "振幅名称长度无效");
        return error->code;
    }
    if (ccx_model_find_amplitude(model, name) != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "振幅重复定义：%s", name);
        return error->code;
    }
    status = reserve_array((void **)&model->amplitudes,
                           &model->amplitude_capacity,
                           (size_t)model->amplitude_count + 1,
                           sizeof(*model->amplitudes), "振幅数组", error);
    if (status != CCX_OK) {
        return status;
    }
    amplitude = &model->amplitudes[model->amplitude_count];
    memset(amplitude, 0, sizeof(*amplitude));
    snprintf(amplitude->name, sizeof(amplitude->name), "%s", name);
    *amplitude_index = model->amplitude_count++;
    return CCX_OK;
}

/*
 * 向振幅曲线追加一个时间-比例数据点。
 * model：模型；amplitude_index：振幅索引；time：分析步时间；
 * value：载荷比例；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引、时间顺序或数值无效返回相应错误码。
 */
int ccx_model_add_amplitude_point(CcxModel *model, ccx_int amplitude_index,
                                  double time, double value, CcxError *error)
{
    CcxAmplitude *amplitude;
    CcxAmplitudePoint *points;
    size_t new_capacity;
    CcxAmplitudePoint *point;

    if (amplitude_index < 0 || amplitude_index >= model->amplitude_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "振幅引用了不存在的曲线");
        return error->code;
    }
    amplitude = &model->amplitudes[amplitude_index];
    if (!isfinite(time) || !isfinite(value) || time < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*AMPLITUDE 数据必须为非负时间对应的有限数：%s",
                      amplitude->name);
        return error->code;
    }
    if (amplitude->point_count > 0 &&
        !(time > amplitude->points[amplitude->point_count - 1].time)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*AMPLITUDE 时间必须严格递增：%s", amplitude->name);
        return error->code;
    }
    if ((size_t)amplitude->point_count == amplitude->point_capacity) {
        new_capacity = (amplitude->point_capacity == 0)
                           ? 8
                           : amplitude->point_capacity * 2;
        if (new_capacity < amplitude->point_capacity ||
            new_capacity > SIZE_MAX / sizeof(*points)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "振幅数据点过多");
            return error->code;
        }
        points = (CcxAmplitudePoint *)realloc(
            amplitude->points, new_capacity * sizeof(*points));
        if (points == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配振幅数据点失败");
            return error->code;
        }
        amplitude->points = points;
        amplitude->point_capacity = new_capacity;
    }
    point = &amplitude->points[amplitude->point_count++];
    point->time = time;
    point->value = value;
    return CCX_OK;
}

/*
 * 计算振幅曲线在给定分析步时间的载荷比例因子。
 * model：模型；amplitude_index：振幅索引；time：分析步时间。
 * 返回值：曲线范围内按相邻点线性插值；早于首点或晚于末点时分别取
 * 首点或末点值；索引或曲线无效返回 0。
 */
double ccx_model_amplitude_value(const CcxModel *model,
                                 ccx_int amplitude_index, double time)
{
    const CcxAmplitude *amplitude;
    const CcxAmplitudePoint *left;
    const CcxAmplitudePoint *right;
    ccx_int i;

    if (model == NULL || amplitude_index < 0 ||
        amplitude_index >= model->amplitude_count) {
        return 0.0;
    }
    amplitude = &model->amplitudes[amplitude_index];
    if (amplitude->point_count == 0) {
        return 0.0;
    }
    if (time <= amplitude->points[0].time) {
        return amplitude->points[0].value;
    }
    if (time >= amplitude->points[amplitude->point_count - 1].time) {
        return amplitude->points[amplitude->point_count - 1].value;
    }
    for (i = 0; i + 1 < amplitude->point_count; ++i) {
        left = &amplitude->points[i];
        right = &amplitude->points[i + 1];
        if (time <= right->time) {
            double fraction = (time - left->time) /
                              (right->time - left->time);
            return left->value + fraction * (right->value - left->value);
        }
    }
    return amplitude->points[amplitude->point_count - 1].value;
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
                      "当前实现只支持 OFFSET=0 的平面截面");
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
    if (!model->materials[material_index].elastic_defined &&
        !model->materials[material_index].hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料缺少 *ELASTIC 或 *HYPERELASTIC：%s",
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
    section->kind = CCX_SECTION_SOLID;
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
 * 为节点添加自由度约束并保存指定位移值和可选振幅索引，同一位号重复约束会报错。
 * model：模型；node_index：节点的 0 基索引；first_dof、last_dof：起止自由度数，
 * 范围为 1 到 6；value：指定位移值；amplitude_index：振幅曲线索引，-1 表示无振幅；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_constraint(CcxModel *model, ccx_int node_index, int first_dof,
                             int last_dof, double value,
                             ccx_int amplitude_index, CcxError *error)
{
    unsigned int mask = 0;
    int dof;
    int status;
    size_t i;
    int slot;
    CcxConstraint *constraint;

    if (node_index < 0 || node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "约束引用了不存在的节点");
        return error->code;
    }
    if (first_dof < 1 || first_dof > 6 || last_dof < first_dof || last_dof > 6) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "约束自由度范围必须位于 1 到 6");
        return error->code;
    }
    if (!isfinite(value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "指定位移值必须为有限数");
        return error->code;
    }
    if (amplitude_index < -1 || amplitude_index >= model->amplitude_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "边界约束振幅索引无效");
        return error->code;
    }
    for (dof = first_dof; dof <= last_dof; ++dof) {
        mask |= 1U << (unsigned int)(dof - 1);
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        if (model->constraints[i].node_index == node_index) {
            if ((model->constraints[i].dof_mask & mask) != 0) {
                if ((model->constraints[i].dof_mask & mask) == mask) {
                    int identical = 1;
                    for (dof = first_dof; dof <= last_dof; ++dof) {
                        slot = dof - 1;
                        if (model->constraints[i].prescribed[slot] != value ||
                            model->constraints[i].amplitude_index[slot] !=
                                amplitude_index) {
                            identical = 0;
                        }
                    }
                    if (identical) {
                        return CCX_OK;
                    }
                }
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "节点约束重复定义：%" PRId64,
                              model->nodes[node_index].id);
                return error->code;
            }
            model->constraints[i].dof_mask |= mask;
            for (dof = first_dof; dof <= last_dof; ++dof) {
                slot = dof - 1;
                model->constraints[i].prescribed[slot] = value;
                model->constraints[i].amplitude_index[slot] = amplitude_index;
            }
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
    for (slot = 0; slot < 6; ++slot) {
        constraint->prescribed[slot] = 0.0;
        constraint->amplitude_index[slot] = -1;
    }
    for (dof = first_dof; dof <= last_dof; ++dof) {
        slot = dof - 1;
        constraint->prescribed[slot] = value;
        constraint->amplitude_index[slot] = amplitude_index;
    }
    return CCX_OK;
}

/*
 * 判断模型是否存在非零指定位移约束。
 * model：模型对象。
 * 返回值：存在任意非零指定位移返回 1，否则返回 0。
 */
int ccx_model_has_nonzero_constraint(const CcxModel *model)
{
    size_t i;
    int dof;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        for (dof = 0; dof < 6; ++dof) {
            if ((model->constraints[i].dof_mask & (1U << (unsigned int)dof)) != 0 &&
                model->constraints[i].prescribed[dof] != 0.0) {
                return 1;
            }
        }
    }
    return 0;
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
    if (dof < 1 || dof > 6) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "集中载荷自由度必须为 1 到 6");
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
    load->amplitude_index = -1;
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
                      "压力标签施加到了非实体单元");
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
    load->amplitude_index = -1;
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
    if (info == NULL || (info->category != CCX_CATEGORY_SOLID &&
                         info->category != CCX_CATEGORY_BEAM &&
                         info->category != CCX_CATEGORY_SHELL)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "GRAV 体力只作用于实体、梁和壳单元");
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
    load->amplitude_index = -1;
    return CCX_OK;
}

/*
 * 为指定单元添加离心体力载荷记录，保存角速度平方、轴上参考点和归一化轴向。
 * model：模型；element：模型内单元指针；omega_squared：角速度平方 ω²；
 * center：旋转轴上的参考点 (x0,y0,z0)；axis：旋转轴方向向量，函数内部归一化；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；ω²、轴上点、轴向、单元类型、密度或重复载荷无效时
 * 返回相应错误码。平面单元要求轴平行全局 z 轴，轴对称单元要求轴平行全局 y 轴
 * 且轴上点的 x 分量为零；同一单元只允许一个 CENTRIF 记录。
 */
int ccx_model_add_centrifugal(CcxModel *model, const CcxElement *element,
                              double omega_squared, const double center[3],
                              const double axis[3], CcxError *error)
{
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    double norm;
    double normalized[3];
    int status;
    int i;
    CcxDistributedLoad *load;
    const CcxSection *section;
    const CcxMaterial *material;
    ccx_int j;

    if (element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "CENTRIF 载荷引用了不属于当前模型的单元");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL ||
        (info->category != CCX_CATEGORY_SOLID &&
         info->category != CCX_CATEGORY_TRUSS &&
         info->category != CCX_CATEGORY_BEAM &&
         info->category != CCX_CATEGORY_SHELL)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "CENTRIF 离心载荷只作用于实体、桁架、梁和壳单元");
        return error->code;
    }
    if (!isfinite(omega_squared) || !(omega_squared > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "CENTRIF 的 ω² 必须为正的有限数");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(center[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "CENTRIF 轴上参考点分量必须为有限数");
            return error->code;
        }
        if (!isfinite(axis[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "CENTRIF 轴向分量必须为有限数");
            return error->code;
        }
    }
    norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    if (!isfinite(norm) || !(norm > CCX_CENTRIF_AXIS_NORM_TOL)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "CENTRIF 旋转轴向量长度必须大于 1e-14");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        normalized[i] = axis[i] / norm;
    }
    if (info->category == CCX_CATEGORY_SOLID && info->dimension == 2) {
        if (ccx_element_type_is_axisymmetric(element->type)) {
            if (fabs(normalized[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                fabs(normalized[2]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "轴对称单元 CENTRIF 旋转轴必须平行全局 y 轴");
                return error->code;
            }
            if (fabs(center[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "轴对称单元 CENTRIF 旋转轴必须通过 r=0，"
                              "轴上点 x 分量必须为零");
                return error->code;
            }
        } else if (fabs(normalized[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                   fabs(normalized[1]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "平面单元 CENTRIF 旋转轴必须平行全局 z 轴");
            return error->code;
        }
    }
    for (j = 0; j < model->dload_count; ++j) {
        if (model->dloads[j].kind == CCX_DLOAD_CENTRIF &&
            model->dloads[j].element_index == element_index) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "同一单元不能定义多个 CENTRIF 载荷：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    if (element->section_index < 0 ||
        element->section_index >= model->section_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "CENTRIF 目标单元缺少截面：%" PRId64, element->id);
        return error->code;
    }
    section = &model->sections[element->section_index];
    if (section->material_index < 0 ||
        section->material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "CENTRIF 目标单元截面引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[section->material_index];
    if (!material->density_defined || !(material->density > 0.0) ||
        !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "CENTRIF 载荷需要材料定义正的 *DENSITY：%s",
                      material->name);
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
    load->kind = CCX_DLOAD_CENTRIF;
    load->element_index = element_index;
    load->omega_squared = omega_squared;
    for (i = 0; i < 3; ++i) {
        load->center[i] = center[i];
        load->axis[i] = normalized[i];
    }
    load->amplitude_index = -1;
    return CCX_OK;
}

/*
 * 为壳单元添加法向压力载荷记录。
 * model：模型；element：壳单元；pressure：压力值；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_shell_pressure(CcxModel *model, const CcxElement *element,
                                 double pressure, CcxError *error)
{
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    int status;
    CcxDistributedLoad *load;

    if (element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳压力引用了不属于当前模型的单元");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_SHELL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳压力只能作用于壳单元");
        return error->code;
    }
    if (!isfinite(pressure)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳压力必须为有限数");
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
    load->kind = CCX_DLOAD_SHELL_PRESSURE;
    load->element_index = element_index;
    load->magnitude = pressure;
    load->amplitude_index = -1;
    return CCX_OK;
}

/*
 * 把一个 *SURFACE,TYPE=ELEMENT 表面展开为逐单元面压力载荷记录。
 * model：模型；surface_index：表面索引；pressure：压力值，正负号沿用
 * *DLOAD 压力约定；amplitude_index：振幅索引，-1 表示无振幅；error：错误对象。
 * 返回值：成功返回 CCX_OK；表面类型、空面列表、单元类别、压力或振幅无效时
 * 返回相应错误码。
 * 实体面按面编号生成 CCX_DLOAD_PRESSURE 记录；壳面按面 1/2 生成
 * CCX_DLOAD_SHELL_PRESSURE 记录，面 1 保持既有壳压力方向，面 2 取反压力值，
 * 并把面编号写入记录供追溯。所有新记录的振幅索引设为 amplitude_index；
 * 重叠面或重复表面按现有分布载荷规则逐条累加。
 */
int ccx_model_add_surface_pressure(CcxModel *model, ccx_int surface_index,
                                   double pressure, ccx_int amplitude_index,
                                   CcxError *error)
{
    const CcxSurface *surface;
    size_t i;
    int status;

    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "表面压力载荷模型为空");
        return error->code;
    }
    if (surface_index < 0 || surface_index >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "表面压力载荷引用了不存在的表面");
        return error->code;
    }
    if (!isfinite(pressure)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "表面压力值必须为有限数");
        return error->code;
    }
    if (amplitude_index < -1 ||
        amplitude_index >= model->amplitude_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "表面压力载荷的振幅索引无效");
        return error->code;
    }
    surface = &model->surfaces[surface_index];
    if (surface->type != CCX_SURFACE_ELEMENT) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "表面压力只支持 TYPE=ELEMENT 单元面：%s",
                      surface->name);
        return error->code;
    }
    if (surface->face_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "表面压力引用的表面没有单元面：%s", surface->name);
        return error->code;
    }
    for (i = 0; i < (size_t)surface->face_count; ++i) {
        const CcxSurfaceFace *face = &surface->faces[i];
        const CcxElement *element;
        const CcxElementTypeInfo *info;

        if (face->element_index < 0 ||
            face->element_index >= model->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "表面压力面记录引用了不存在的单元");
            return error->code;
        }
        element = &model->elements[face->element_index];
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "表面压力目标单元类型无效");
            return error->code;
        }
        if (info->category == CCX_CATEGORY_SOLID) {
            status = ccx_model_add_pressure(model, element, face->face,
                                            pressure, error);
        } else if (info->category == CCX_CATEGORY_SHELL) {
            double effective;
            if (face->face != 1 && face->face != 2) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "壳压力面编号无效：%d", face->face);
                return error->code;
            }
            effective = (face->face == 2) ? -pressure : pressure;
            status = ccx_model_add_shell_pressure(model, element, effective,
                                                  error);
            if (status == CCX_OK) {
                model->dloads[model->dload_count - 1].face = face->face;
            }
        } else {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "表面压力只支持实体和壳单元：%s", surface->name);
            return error->code;
        }
        if (status != CCX_OK) {
            return status;
        }
        model->dloads[model->dload_count - 1].amplitude_index =
            amplitude_index;
    }
    return CCX_OK;
}

/*
 * 为梁单元添加局部 1 或 2 方向的均布载荷记录。
 * model：模型；element：梁单元；local_axis：1 或 2；magnitude：单位长度载荷；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_beam_pressure(CcxModel *model, const CcxElement *element,
                                int local_axis, double magnitude,
                                CcxError *error)
{
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    int status;
    CcxDistributedLoad *load;

    if (element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁分布载荷引用了不属于当前模型的单元");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_BEAM) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "梁分布载荷只能作用于梁单元");
        return error->code;
    }
    if (local_axis != 1 && local_axis != 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁分布载荷方向必须为 P1 或 P2");
        return error->code;
    }
    if (!isfinite(magnitude)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁分布载荷必须为有限数");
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
    load->kind = CCX_DLOAD_BEAM_PRESSURE;
    load->element_index = element_index;
    load->face = local_axis;
    load->magnitude = magnitude;
    load->amplitude_index = -1;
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
 * 向模型加入带截面偏移的梁截面并绑定单元集合。
 * model：模型；elset_name：梁单元集合名称；material_name：材料名称；
 * shape：1 矩形，2 圆/椭圆，3 圆管，4 箱形；parameters：截面参数数组，
 * 含义见 beam_section.h；axis：梁局部 1 方向参考向量；
 * offset1、offset2：局部 1、2 方向偏移比例（截面尺寸分数，默认 0）；error：
 * 错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 偏移比例接受任意有限数，PIPE/BOX 非零偏移明确按未支持报错。
 */
int ccx_model_add_beam_section_offset(CcxModel *model, const char *elset_name,
                                      const char *material_name, int shape,
                                      const double parameters[6],
                                      const double axis[3], double offset1,
                                      double offset2, CcxError *error)
{
    ccx_int set_index;
    ccx_int material_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    CcxBeamSectionProperties properties;
    double norm;
    size_t i;
    int status;
    CcxSection *section;

    if (parameters == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁截面参数为空");
        return error->code;
    }
    if (!isfinite(offset1) || !isfinite(offset2)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁截面 OFFSET1 和 OFFSET2 必须为有限数");
        return error->code;
    }
    if (shape < (int)CCX_BEAM_SECTION_RECT ||
        shape > (int)CCX_BEAM_SECTION_BOX) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "梁截面形状不支持：%d", shape);
        return error->code;
    }
    if ((shape == (int)CCX_BEAM_SECTION_PIPE ||
         shape == (int)CCX_BEAM_SECTION_BOX) &&
        (offset1 != 0.0 || offset2 != 0.0)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "PIPE/BOX 梁截面暂不支持非零 OFFSET1/OFFSET2");
        return error->code;
    }
    status = ccx_beam_section_properties((CcxBeamSectionShape)shape,
                                         parameters, &properties, error);
    if (status != CCX_OK) {
        return error->code;
    }
    norm = 0.0;
    for (i = 0; i < 3; ++i) {
        if (!isfinite(axis[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "梁截面方向向量必须为有限数");
            return error->code;
        }
        norm += axis[i] * axis[i];
    }
    if (!(norm > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁截面方向向量长度必须为正");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁截面引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    material_index = ccx_model_find_material(model, material_name);
    if (material_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁截面引用了不存在的材料：%s",
                      material_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元集合引用了不存在的单元");
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_BEAM) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "梁截面只能赋予梁单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (model->elements[element_index].section_index != CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元截面重复定义：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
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
    section->kind = CCX_SECTION_BEAM;
    section->dimension = 1;
    section->area = properties.area;
    section->offset = 0.0;
    section->beam_shape = shape;
    section->beam_dim1 = parameters[0];
    section->beam_dim2 = parameters[1];
    section->beam_offset1 = offset1;
    section->beam_offset2 = offset2;
    for (i = 0; i < 6; ++i) {
        section->beam_params[i] = parameters[i];
    }
    for (i = 0; i < 3; ++i) {
        section->beam_axis[i] = axis[i] / sqrt(norm);
    }
    snprintf(section->elset, sizeof(section->elset), "%s", elset_name);
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        model->elements[element_index].section_index = (ccx_int)model->section_count;
    }
    ++model->section_count;
    return CCX_OK;
}

/*
 * 向模型加入零偏移的梁截面并绑定单元集合。
 * model：模型；elset_name：梁单元集合名称；material_name：材料名称；
 * shape：截面形状；parameters：截面参数数组；axis：局部 1 方向参考向量；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_beam_section(CcxModel *model, const char *elset_name,
                               const char *material_name, int shape,
                               const double parameters[6],
                               const double axis[3], CcxError *error)
{
    return ccx_model_add_beam_section_offset(
        model, elset_name, material_name, shape, parameters, axis, 0.0, 0.0,
        error);
}

/*
 * 向模型加入带偏移的壳截面并绑定壳单元集合。
 * model：模型；elset_name：壳单元集合名称；material_name：材料名称；
 * thickness：截面名义厚度；nodal_thickness：非零表示截面使用
 * *NODAL THICKNESS 的逐节点厚度；offset：中面相对参考面的有符号偏移比例
 * （厚度分数）；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 名义厚度始终保存并校验为正，节点厚度模式下由节点表决定实际厚度；
 * 非零偏移只支持等厚壳，与逐节点厚度组合明确报错。
 */
int ccx_model_add_shell_section_nodal_offset(CcxModel *model,
                                             const char *elset_name,
                                             const char *material_name,
                                             double thickness,
                                             int nodal_thickness,
                                             double offset,
                                             CcxError *error)
{
    ccx_int set_index;
    ccx_int material_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    size_t i;
    int status;
    CcxSection *section;

    if (!(thickness > 0.0) || !isfinite(thickness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳厚度必须为正的有限数");
        return error->code;
    }
    if (!isfinite(offset)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳截面偏移必须为有限数");
        return error->code;
    }
    if (nodal_thickness != 0 && offset != 0.0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "壳截面非零 OFFSET 暂不支持与 NODAL THICKNESS 组合");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "壳截面引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    material_index = ccx_model_find_material(model, material_name);
    if (material_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳截面引用了不存在的材料：%s",
                      material_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元集合引用了不存在的单元");
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_SHELL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "壳截面只能赋予壳单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (model->elements[element_index].section_index != CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元截面重复定义：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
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
    section->kind = CCX_SECTION_SHELL;
    section->dimension = 2;
    section->area = thickness;
    section->offset = offset;
    section->nodal_thickness = (nodal_thickness != 0) ? 1 : 0;
    snprintf(section->elset, sizeof(section->elset), "%s", elset_name);
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        model->elements[element_index].section_index = (ccx_int)model->section_count;
    }
    ++model->section_count;
    return CCX_OK;
}

/*
 * 向模型加入零偏移的壳截面并绑定壳单元集合。
 * model：模型；elset_name：壳单元集合名称；material_name：材料名称；
 * thickness：截面名义厚度；nodal_thickness：非零表示截面使用
 * *NODAL THICKNESS 的逐节点厚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_shell_section_nodal(CcxModel *model, const char *elset_name,
                                      const char *material_name,
                                      double thickness, int nodal_thickness,
                                      CcxError *error)
{
    return ccx_model_add_shell_section_nodal_offset(
        model, elset_name, material_name, thickness, nodal_thickness, 0.0,
        error);
}

/*
 * 向模型加入等厚度壳截面并绑定壳单元集合。
 * model：模型；elset_name：壳单元集合名称；material_name：材料名称；
 * thickness：壳厚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_shell_section(CcxModel *model, const char *elset_name,
                                const char *material_name, double thickness,
                                CcxError *error)
{
    return ccx_model_add_shell_section_nodal(model, elset_name, material_name,
                                             thickness, 0, error);
}

/*
 * 为单个节点设置 *NODAL THICKNESS 厚度，同一节点重复定义时报错。
 * model：模型；node_index：节点 0 基索引；thickness：节点厚度；
 * error：错误对象。返回值：成功返回 CCX_OK，输入无效或重复返回错误码。
 */
int ccx_model_set_nodal_thickness(CcxModel *model, ccx_int node_index,
                                  double thickness, CcxError *error)
{
    CcxNode *node;

    if (node_index < 0 || node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "节点厚度引用了不存在的节点");
        return error->code;
    }
    if (!(thickness > 0.0) || !isfinite(thickness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "节点厚度必须为正的有限数：%" PRId64,
                      model->nodes[node_index].id);
        return error->code;
    }
    node = &model->nodes[node_index];
    if (node->nodal_thickness_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "节点厚度重复定义：%" PRId64, node->id);
        return error->code;
    }
    node->nodal_thickness = thickness;
    node->nodal_thickness_defined = 1;
    return CCX_OK;
}

/*
 * 查询节点厚度。
 * model：模型；node_index：节点 0 基索引；thickness：输出节点厚度；
 * 返回值：节点已定义厚度返回 1，未定义或索引无效返回 0。
 */
int ccx_model_get_nodal_thickness(const CcxModel *model, ccx_int node_index,
                                  double *thickness)
{
    if (node_index < 0 || node_index >= model->node_count ||
        !model->nodes[node_index].nodal_thickness_defined) {
        return 0;
    }
    if (thickness != NULL) {
        *thickness = model->nodes[node_index].nodal_thickness;
    }
    return 1;
}

/*
 * 取出一个单元各节点的 *NODAL THICKNESS 厚度。
 * model：模型；element：单元；thicknesses：输出按节点顺序排列的厚度数组；
 * error：错误对象。返回值：全部节点已定义返回 CCX_OK，否则返回错误码。
 */
int ccx_model_element_nodal_thickness(const CcxModel *model,
                                      const CcxElement *element,
                                      double *thicknesses,
                                      CcxError *error)
{
    int i;

    if (model == NULL || element == NULL || thicknesses == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点厚度查询输入为空");
        return error->code;
    }
    for (i = 0; i < element->node_count; ++i) {
        ccx_int node_index = element->node_index[i];
        if (node_index < 0 || node_index >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元节点索引无效");
            return error->code;
        }
        if (!model->nodes[node_index].nodal_thickness_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "使用 NODAL THICKNESS 的壳截面缺少节点 %" PRId64
                          " 的厚度定义（单元 %" PRId64 "）",
                          model->nodes[node_index].id, element->id);
            return error->code;
        }
        thicknesses[i] = model->nodes[node_index].nodal_thickness;
    }
    return CCX_OK;
}

/*
 * 校验所有启用 NODAL THICKNESS 的壳截面：截面内每个壳单元的全部节点必须
 * 已由 *NODAL THICKNESS 定义厚度。
 * model：模型；error：错误对象。
 * 返回值：全部满足返回 CCX_OK，否则返回 CCX_ERR_INPUT。
 */
int ccx_model_validate_nodal_thickness_sections(const CcxModel *model,
                                                CcxError *error)
{
    size_t i;
    size_t j;
    int k;

    for (i = 0; i < (size_t)model->section_count; ++i) {
        const CcxSection *section = &model->sections[i];
        if (section->kind != CCX_SECTION_SHELL ||
            !section->nodal_thickness) {
            continue;
        }
        for (j = 0; j < (size_t)model->element_count; ++j) {
            const CcxElement *element = &model->elements[j];
            if ((size_t)element->section_index != i) {
                continue;
            }
            for (k = 0; k < element->node_count; ++k) {
                ccx_int node_index = element->node_index[k];
                if (!model->nodes[node_index].nodal_thickness_defined) {
                    ccx_error_set(
                        error, CCX_ERR_INPUT, 0,
                        "使用 NODAL THICKNESS 的壳截面缺少节点 %" PRId64
                        " 的厚度定义（单元 %" PRId64 "）",
                        model->nodes[node_index].id, element->id);
                    return error->code;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 为单元集合中的弹簧单元设置线性刚度与方向自由度。
 * model：模型；elset_name：弹簧单元集合；dof1、dof2：SPRING1/2 的自由度编号，
 * SPRINGA 传 0；stiffness：弹簧刚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_spring(CcxModel *model, const char *elset_name,
                         int dof1, int dof2, double stiffness, CcxError *error)
{
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    size_t i;
    int status;

    if (!(stiffness > 0.0) || !isfinite(stiffness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "弹簧刚度必须为正的有限数");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "弹簧定义引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_SPRING) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "弹簧定义只能赋予弹簧单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (info->type == CCX_ELEMENT_SPRINGA) {
            if (dof1 != 0 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "SPRINGA 不接受方向自由度行");
                return error->code;
            }
        } else if (info->type == CCX_ELEMENT_SPRING1) {
            if (dof1 < 1 || dof1 > 6 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "SPRING1 需要一个 1 到 6 的方向自由度");
                return error->code;
            }
        } else if (dof1 < 1 || dof1 > 6 || dof2 < 1 || dof2 > 6) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "SPRING2 需要两个 1 到 6 的方向自由度");
            return error->code;
        }
        status = model->elements[element_index].spring_defined;
        if (status) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "弹簧定义重复：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        model->elements[element_index].spring_defined = 1;
        model->elements[element_index].spring_stiffness = stiffness;
        model->elements[element_index].spring_dof1 = dof1;
        model->elements[element_index].spring_dof2 = dof2;
    }
    return CCX_OK;
}

/*
 * 为单元集合中的阻尼器单元设置线性阻尼系数。
 * model：模型；elset_name：阻尼器单元集合；dof1、dof2：方向自由度；
 * coefficient：阻尼系数；error：错误对象。静态分析中阻尼器不产生刚度。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_dashpot(CcxModel *model, const char *elset_name,
                          int dof1, int dof2, double coefficient,
                          CcxError *error)
{
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    size_t i;

    if (!(coefficient > 0.0) || !isfinite(coefficient)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "阻尼系数必须为正的有限数");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "阻尼器定义引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_DASHPOT) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "阻尼器定义只能赋予阻尼器单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (info->type == CCX_ELEMENT_DASHPOTA) {
            if (dof1 != 0 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "DASHPOTA 不接受方向自由度行");
                return error->code;
            }
        } else if (info->type == CCX_ELEMENT_DASHPOT1) {
            if (dof1 < 1 || dof1 > 6 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "DASHPOT1 需要一个 1 到 6 的方向自由度");
                return error->code;
            }
        } else if (dof1 < 1 || dof1 > 6 || dof2 < 1 || dof2 > 6) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "DASHPOT2 需要两个 1 到 6 的方向自由度");
            return error->code;
        }
        if (model->elements[element_index].dashpot_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "阻尼器定义重复：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        model->elements[element_index].dashpot_defined = 1;
        model->elements[element_index].dashpot_coefficient = coefficient;
        model->elements[element_index].dashpot_dof1 = dof1;
        model->elements[element_index].dashpot_dof2 = dof2;
    }
    return CCX_OK;
}

/*
 * 加入一条多点约束方程并复制方程项。
 * model：模型；terms：方程项数组，node_index 为节点索引，dof 为 1 到 6；
 * term_count：方程项数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_equation(CcxModel *model, const CcxMpcTerm *terms,
                           int term_count, CcxError *error)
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
    for (i = 0; i < term_count; ++i) {
        equation->terms[i] = terms[i];
    }
    ++model->equation_count;
    return CCX_OK;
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
    if (node_count < 3 || node_count > 8 ||
        node_indices == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "接触面只支持 3、4、6、8 节点面：%s", surface->name);
        return error->code;
    }
    element = &model->elements[element_index];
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
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        if (info != NULL && info->category == CCX_CATEGORY_SOLID) {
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
 * 为相互作用设置线性压力-过盈关系。
 * model：模型；interaction_index：相互作用索引；normal_stiffness：法向罚刚度；
 * error：错误对象。返回值：成功返回 CCX_OK，参数无效返回错误码。
 */
int ccx_model_set_surface_behavior_linear(CcxModel *model,
                                          ccx_int interaction_index,
                                          double normal_stiffness,
                                          CcxError *error)
{
    if (interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "相互作用索引无效");
        return error->code;
    }
    if (!isfinite(normal_stiffness) || !(normal_stiffness > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "线性接触法向刚度必须为正数");
        return error->code;
    }
    model->interactions[interaction_index].behavior_defined = 1;
    model->interactions[interaction_index].behavior_linear = 1;
    model->interactions[interaction_index].behavior_hard = 0;
    model->interactions[interaction_index].behavior_exponential = 0;
    model->interactions[interaction_index].behavior_tied = 0;
    model->interactions[interaction_index].normal_stiffness =
        normal_stiffness;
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
    model->interactions[interaction_index].behavior_defined = 1;
    model->interactions[interaction_index].behavior_linear = 0;
    model->interactions[interaction_index].behavior_hard = 1;
    model->interactions[interaction_index].behavior_exponential = 0;
    model->interactions[interaction_index].behavior_tied = 0;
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
    model->interactions[interaction_index].behavior_defined = 1;
    model->interactions[interaction_index].behavior_linear = 0;
    model->interactions[interaction_index].behavior_hard = 0;
    model->interactions[interaction_index].behavior_exponential = 1;
    model->interactions[interaction_index].behavior_tied = 0;
    model->interactions[interaction_index].exponential_c0 = c0;
    model->interactions[interaction_index].exponential_p0 = p0;
    return CCX_OK;
}

/*
 * 为相互作用设置 TIED 绑定型压力-过盈行为。
 * model：模型；interaction_index：相互作用索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引无效返回错误码。
 * TIED 不使用罚刚度数据行和摩擦，接触对在求解时按绑定罚函数约束处理。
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
    model->interactions[interaction_index].behavior_defined = 1;
    model->interactions[interaction_index].behavior_linear = 0;
    model->interactions[interaction_index].behavior_hard = 0;
    model->interactions[interaction_index].behavior_exponential = 0;
    model->interactions[interaction_index].behavior_tied = 1;
    model->interactions[interaction_index].normal_stiffness = 0.0;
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
    pair->type = 1;
    snprintf(pair->interaction, sizeof(pair->interaction), "%s",
             interaction_name);
    return CCX_OK;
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
