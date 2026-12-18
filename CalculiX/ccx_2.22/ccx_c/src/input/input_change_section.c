/*
 * 输入解析：input_change_section 源文件。
 */

#include "input_internal.h"

/*
 * 判断材料是否满足 *CHANGE SOLID SECTION 的常值线弹性要求。
 * material：材料记录。
 * 返回值：常值线弹性返回 1，含材料非线性或温度相关数据返回 0。
 */
static int change_section_material_supported(const CcxMaterial *material)
{
    if (material == NULL || !material->elastic_defined) {
        return 0;
    }
    if (material->elastic_temperature_dependent ||
        material->plastic_temperature_dependent ||
        material->creep_temperature_dependent ||
        material->expansion_temperature_dependent ||
        material->density_temperature_dependent) {
        return 0;
    }
    if (material->plastic_defined || material->creep_defined ||
        material->hyperelastic_defined || material->hyperfoam_defined ||
        material->mohr_coulomb_defined || material->mohr_hardening_defined ||
        material->johnson_cook_defined || material->johnson_cook_rate_defined ||
        material->cyclic_point_count > 0 ||
        material->plastic_point_count > 0 ||
        material->creep_point_count > 0 ||
        material->mohr_point_count > 0) {
        return 0;
    }
    return 1;
}

/*
 * 处理 *CHANGE SOLID SECTION 关键字：解析 ELSET 与 MATERIAL 选项并校验
 * 目标集合为三维实体单元、目标材料为常值线弹性材料，把修改请求追加到
 * 分析请求；本阶段仅在第二线性静力分析步内支持，不修改模型原始材料。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK；位置、选项、集合、材料或数据行非法返回相应
 * 错误码。
 */
int handle_change_solid_section(CcxParserState *state,
                                const CcxKeyword *keyword)
{
    const char *elset = NULL;
    const char *material = NULL;
    int elset_seen = 0;
    int material_seen = 0;
    ccx_int set_index;
    ccx_int material_index;
    size_t k;
    int option_index;
    int status;

    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE SOLID SECTION 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->step_count != 2 ||
        !state->spec->preload_from_static) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CHANGE SOLID SECTION 仅支持位于第二线性静力分析步");
        return state->error->code;
    }
    for (option_index = 0; option_index < keyword->option_count;
         ++option_index) {
        const char *name = keyword->option_name[option_index];
        const char *value = keyword->option_value[option_index];

        if (ccx_names_equal(name, "ELSET")) {
            if (elset_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*CHANGE SOLID SECTION 的 ELSET 选项重复");
                return state->error->code;
            }
            elset_seen = 1;
            if (value == NULL || value[0] == '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*CHANGE SOLID SECTION 的 ELSET 不能为空");
                return state->error->code;
            }
            elset = value;
        } else if (ccx_names_equal(name, "MATERIAL")) {
            if (material_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*CHANGE SOLID SECTION 的 MATERIAL 选项重复");
                return state->error->code;
            }
            material_seen = 1;
            if (value == NULL || value[0] == '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*CHANGE SOLID SECTION 的 MATERIAL 不能为空");
                return state->error->code;
            }
            material = value;
        } else if (ccx_names_equal(name, "ORIENTATION")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*CHANGE SOLID SECTION 的 ORIENTATION 选项尚未支持");
            return state->error->code;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*CHANGE SOLID SECTION 不支持选项 %s", name);
            return state->error->code;
        }
    }
    if (!elset_seen || !material_seen) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE SOLID SECTION 需要 ELSET 和 MATERIAL 选项");
        return state->error->code;
    }
    set_index = ccx_model_find_element_set(state->model, elset);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE SOLID SECTION 引用了未定义的单元集合：%s",
                      elset);
        return state->error->code;
    }
    if (state->model->element_sets[set_index].count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE SOLID SECTION 引用的单元集合为空：%s", elset);
        return state->error->code;
    }
    material_index = ccx_model_find_material(state->model, material);
    if (material_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CHANGE SOLID SECTION 引用了不存在的材料：%s",
                      material);
        return state->error->code;
    }
    if (!change_section_material_supported(
            &state->model->materials[material_index])) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CHANGE SOLID SECTION 只支持常值线弹性材料：%s",
                      material);
        return state->error->code;
    }
    for (k = 0; k < (size_t)state->model->element_sets[set_index].count;
         ++k) {
        ccx_int element_index = ccx_model_find_element(
            state->model, state->model->element_sets[set_index].ids[k]);
        const CcxElement *element;
        const CcxElementTypeInfo *info;

        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "单元集合引用了不存在的单元");
            return state->error->code;
        }
        element = &state->model->elements[element_index];
        info = ccx_element_type_info(element->type);
        if (element->removed || info == NULL ||
            info->category != CCX_CATEGORY_SOLID || info->dimension != 3 ||
            ccx_element_type_is_axisymmetric(info->type)) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*CHANGE SOLID SECTION 只支持三维实体单元：%" PRId64,
                          element->id);
            return state->error->code;
        }
    }
    status = ccx_analysis_spec_add_solid_section_change(
        state->spec, elset, material, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    return CCX_OK;
}
