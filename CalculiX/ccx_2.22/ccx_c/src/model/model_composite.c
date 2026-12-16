/*
 * 模型数据：model_composite 源文件，复合层合壳截面创建、查询与校验。
 */

#include "model_internal.h"
#include "material_nl.h"

/*
 * 向模型加入复合层合壳截面并绑定壳单元集合。
 * model：模型；elset_name：壳单元集合名称；default_orientation_index：
 * 截面级默认材料方向索引，CCX_INDEX_NONE 表示无默认方向；layers：层记录
 * 数组，按自底向上顺序；layer_count：层数（1 到 CCX_SHELL_MAX_LAYERS）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；层数、厚度、材料、方向、单元集合或重复截面
 * 无效返回相应错误码。section->area 保存各层厚度之和，section->material_index
 * 保存第一层材料索引，层数组复制后由模型拥有，OFFSET 与 NODAL THICKNESS
 * 组合在输入层已拒绝，模型记录保持 offset=0、nodal_thickness=0。
 */
int ccx_model_add_shell_section_composite(CcxModel *model,
                                          const char *elset_name,
                                          ccx_int default_orientation_index,
                                          const CcxShellLayer *layers,
                                          int layer_count, CcxError *error)
{
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    CcxSection *section;
    CcxShellLayer *copy;
    double total_thickness = 0.0;
    size_t i;
    int j;
    int status;

    if (model == NULL || elset_name == NULL || layers == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "复合壳截面输入为空");
        return error->code;
    }
    if (layer_count < 1 || layer_count > CCX_SHELL_MAX_LAYERS) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "复合壳截面层数必须在 1 到 %d 之间",
                      CCX_SHELL_MAX_LAYERS);
        return error->code;
    }
    if (default_orientation_index != CCX_INDEX_NONE &&
        (default_orientation_index < 0 ||
         default_orientation_index >= model->orientation_count)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "复合壳截面引用了不存在的默认材料方向");
        return error->code;
    }
    for (j = 0; j < layer_count; ++j) {
        if (!(layers[j].thickness > 0.0) ||
            !isfinite(layers[j].thickness)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "复合壳第 %d 层厚度必须为正的有限数", j + 1);
            return error->code;
        }
        if (layers[j].material_index < 0 ||
            layers[j].material_index >= model->material_count) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "复合壳第 %d 层引用了不存在的材料", j + 1);
            return error->code;
        }
        if (layers[j].orientation_index != CCX_INDEX_NONE &&
            (layers[j].orientation_index < 0 ||
             layers[j].orientation_index >= model->orientation_count)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "复合壳第 %d 层引用了不存在的材料方向", j + 1);
            return error->code;
        }
        if (layers[j].integration_points < 0 ||
            layers[j].integration_points > 100) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "复合壳第 %d 层积分点数无效", j + 1);
            return error->code;
        }
        total_thickness += layers[j].thickness;
    }
    if (!(total_thickness > 0.0) || !isfinite(total_thickness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "复合壳总厚度必须为正的有限数");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "复合壳截面引用了不存在或为空的单元集合：%s",
                      elset_name);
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
                          "复合壳截面只能赋予壳单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (model->elements[element_index].section_index != CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元截面重复定义：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    copy = (CcxShellLayer *)calloc((size_t)layer_count, sizeof(*copy));
    if (copy == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配复合壳层数组失败");
        return error->code;
    }
    for (j = 0; j < layer_count; ++j) {
        copy[j] = layers[j];
    }
    status = reserve_array((void **)&model->sections, &model->section_capacity,
                           model->section_count + 1, sizeof(*model->sections),
                           "截面数组", error);
    if (status != CCX_OK) {
        free(copy);
        return status;
    }
    section = &model->sections[model->section_count];
    memset(section, 0, sizeof(*section));
    section->material_index = layers[0].material_index;
    section->orientation_index = default_orientation_index;
    section->kind = CCX_SECTION_SHELL;
    section->dimension = 2;
    section->area = total_thickness;
    section->offset = 0.0;
    section->nodal_thickness = 0;
    section->composite = 1;
    section->layer_count = (ccx_int)layer_count;
    section->layers = copy;
    snprintf(section->elset, sizeof(section->elset), "%s", elset_name);
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        model->elements[element_index].section_index =
            (ccx_int)model->section_count;
    }
    ++model->section_count;
    return CCX_OK;
}

/*
 * 判断模型中是否存在复合层合壳截面。
 * model：模型。返回值：存在至少一个 composite 壳截面返回 1，否则返回 0。
 */
int ccx_model_has_composite_shell_section(const CcxModel *model)
{
    size_t i;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < (size_t)model->section_count; ++i) {
        if (model->sections[i].kind == CCX_SECTION_SHELL &&
            model->sections[i].composite) {
            return 1;
        }
    }
    return 0;
}

/*
 * 校验模型全部复合壳截面及其层材料。
 * model：模型；error：错误对象。
 * 返回值：成功返回 CCX_OK；层数据缺失、材料缺失或非线弹性、方向无效或
 * 与 OFFSET/NODAL THICKNESS 组合返回相应错误码。层材料允许各向同性、
 * 各向异性、正交各向异性和工程常数线弹性，不允许塑性、蠕变、超弹性、
 * 泡沫超弹性等材料非线性；热膨胀类型不在此处限制。
 */
int ccx_model_validate_composite_shell_sections(const CcxModel *model,
                                                CcxError *error)
{
    size_t i;
    int j;

    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳截面对话模型为空");
        return error->code;
    }
    for (i = 0; i < (size_t)model->section_count; ++i) {
        const CcxSection *section = &model->sections[i];
        if (section->kind != CCX_SECTION_SHELL || !section->composite) {
            continue;
        }
        if (section->layers == NULL || section->layer_count < 1 ||
            section->layer_count > CCX_SHELL_MAX_LAYERS) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "复合壳截面层数据缺失或层数无效");
            return error->code;
        }
        if (section->offset != 0.0 || section->nodal_thickness) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "复合壳截面暂不支持 OFFSET 或 NODAL THICKNESS");
            return error->code;
        }
        for (j = 0; j < section->layer_count; ++j) {
            const CcxShellLayer *layer = &section->layers[j];
            const CcxMaterial *material;

            if (!(layer->thickness > 0.0) || !isfinite(layer->thickness)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "复合壳第 %d 层厚度无效", j + 1);
                return error->code;
            }
            if (layer->material_index < 0 ||
                layer->material_index >= model->material_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "复合壳第 %d 层材料索引无效", j + 1);
                return error->code;
            }
            material = &model->materials[layer->material_index];
            if (!material->elastic_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "复合壳层材料必须定义线弹性 *ELASTIC：%s",
                              material->name);
                return error->code;
            }
            if (ccx_material_is_nonlinear(material)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "复合壳层材料不支持材料非线性：%s",
                              material->name);
                return error->code;
            }
            if (layer->orientation_index != CCX_INDEX_NONE &&
                (layer->orientation_index < 0 ||
                 layer->orientation_index >= model->orientation_count)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "复合壳第 %d 层材料方向索引无效", j + 1);
                return error->code;
            }
            if (layer->integration_points < 0 ||
                layer->integration_points > 100) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "复合壳第 %d 层积分点数无效", j + 1);
                return error->code;
            }
        }
        if (section->orientation_index != CCX_INDEX_NONE &&
            (section->orientation_index < 0 ||
             section->orientation_index >= model->orientation_count)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "复合壳截面默认材料方向索引无效");
            return error->code;
        }
    }
    return CCX_OK;
}

