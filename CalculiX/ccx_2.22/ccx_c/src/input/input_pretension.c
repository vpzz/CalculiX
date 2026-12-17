/*
 * 输入解析：input_pretension 源文件。
 * 处理 *PRE-TENSION SECTION 关键字选项、可选法向数据行、块结束提交
 * 以及最终分析组合校验。
 */

#include "input_internal.h"

/*
 * 处理 *PRE-TENSION SECTION 关键字行：解析 SURFACE=、NODE= 和 ELEMENT= 选项，
 * 校验位置、重复定义、参考节点与表面存在性，并进入可选法向数据块。
 * state：解析器状态；keyword：已解析关键字。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_pretension_section(CcxParserState *state,
                              const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"SURFACE", "NODE", "ELEMENT"};
    const char *surface_name;
    const char *node_text;
    const char *element_text;
    ccx_int node_id;
    ccx_int node_index;
    ccx_int surface_index;
    ccx_int element_index = CCX_INDEX_NONE;
    ccx_int element_id = 0;
    int status;

    if (state->spec->has_step || state->spec->step_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PRE-TENSION SECTION 必须位于所有 *STEP 之前");
        return state->error->code;
    }
    if (state->model->pretension.defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "同一模型只支持一个 *PRE-TENSION SECTION");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    surface_name = find_option(keyword, "SURFACE");
    node_text = find_option(keyword, "NODE");
    element_text = find_option(keyword, "ELEMENT");
    if (element_text != NULL) {
        if (surface_name != NULL) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*PRE-TENSION SECTION 的 ELEMENT 与 SURFACE "
                          "互斥");
            return state->error->code;
        }
        if (!ccx_parse_int64(element_text, &element_id) || element_id <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*PRE-TENSION SECTION 的 ELEMENT 必须为正整数：%s",
                          element_text);
            return state->error->code;
        }
        element_index = ccx_model_find_element(state->model, element_id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*PRE-TENSION SECTION,ELEMENT= 引用了不存在的单元：%"
                          PRId64, element_id);
            return state->error->code;
        }
        if (state->model->elements[element_index].type != CCX_ELEMENT_B31 &&
            state->model->elements[element_index].type != CCX_ELEMENT_B31R) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*PRE-TENSION SECTION,ELEMENT= 仅支持线性梁单元 "
                          "B31/B31R：%" PRId64, element_id);
            return state->error->code;
        }
    }
    if (surface_name == NULL && element_text == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PRE-TENSION SECTION 必须给出 SURFACE= 或 ELEMENT=");
        return state->error->code;
    }
    if (node_text == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PRE-TENSION SECTION 必须给出 NODE=");
        return state->error->code;
    }
    if (!ccx_parse_int64(node_text, &node_id) || node_id <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PRE-TENSION SECTION 的 NODE 必须为正整数：%s",
                      node_text);
        return state->error->code;
    }
    node_index = ccx_model_find_node(state->model, node_id);
    if (node_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "预紧参考节点不存在：%" PRId64, node_id);
        return state->error->code;
    }
    if (surface_name != NULL) {
        surface_index = ccx_model_find_surface(state->model, surface_name);
        if (surface_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "预紧截面引用了不存在的表面：%s", surface_name);
            return state->error->code;
        }
        if (state->model->surfaces[surface_index].type !=
                CCX_SURFACE_ELEMENT ||
            state->model->surfaces[surface_index].face_count <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "预紧截面表面不是单元面或为空：%s", surface_name);
            return state->error->code;
        }
    } else {
        surface_index = CCX_INDEX_NONE;
    }
    state->pretension_surface_index = surface_index;
    state->pretension_element_index = element_index;
    state->pretension_ref_node = node_index;
    state->pretension_has_normal = 0;
    state->pretension_normal[0] = 0.0;
    state->pretension_normal[1] = 0.0;
    state->pretension_normal[2] = 0.0;
    begin_block(state, BLOCK_PRE_TENSION_SECTION);
    return CCX_OK;
}

/*
 * 解析 *PRE-TENSION SECTION 可选法向数据行：要求恰好三个有限实数且
 * 非零，归一化后保存到解析器状态。数据行只能出现一行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数或数值非法返回相应错误码。
 */
int parse_pretension_section_data(CcxParserState *state, char *fields[],
                                  int count)
{
    double values[3];
    double norm;
    int i;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PRE-TENSION SECTION 最多只能有一行法向数据");
        return state->error->code;
    }
    if (count != 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PRE-TENSION SECTION 法向数据行需要三个实数");
        return state->error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!ccx_parse_double(fields[i], &values[i]) ||
            !isfinite(values[i])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*PRE-TENSION SECTION 法向分量必须为有限实数");
            return state->error->code;
        }
    }
    norm = sqrt(values[0] * values[0] + values[1] * values[1] +
                values[2] * values[2]);
    if (!(norm > 1.0e-14) || !isfinite(norm)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PRE-TENSION SECTION 法向向量不能为零");
        return state->error->code;
    }
    for (i = 0; i < 3; ++i) {
        state->pretension_normal[i] = values[i] / norm;
    }
    state->pretension_has_normal = 1;
    return CCX_OK;
}

/*
 * 结束 *PRE-TENSION SECTION 数据块并提交到模型：根据可选法向或默认
 * 平均法向创建预紧截面、复制节点、替换单元面连接和生成预紧方程。
 * state：解析器状态；line：块起始行号。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int finish_pretension_section_block(CcxParserState *state, size_t line)
{
    int status;

    if (state->block_data_count > 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*PRE-TENSION SECTION 最多只能有一行法向数据");
        return state->error->code;
    }
    if (state->pretension_element_index != CCX_INDEX_NONE) {
        status = ccx_model_add_beam_pretension_section(
            state->model, state->pretension_element_index,
            state->pretension_ref_node,
            state->pretension_has_normal ? state->pretension_normal : NULL,
            state->error);
    } else {
        status = ccx_model_add_pretension_section(
            state->model, state->pretension_surface_index,
            state->pretension_ref_node,
            state->pretension_has_normal ? state->pretension_normal : NULL,
            state->error);
    }
    if (status != CCX_OK && state->error->line == 0) {
        state->error->line = line;
    }
    state->pretension_surface_index = CCX_INDEX_NONE;
    state->pretension_element_index = CCX_INDEX_NONE;
    state->pretension_ref_node = CCX_INDEX_NONE;
    state->pretension_has_normal = 0;
    return status;
}

/*
 * 在输入结束时校验预紧截面的分析组合：本阶段只允许单个线性静力分析步、
 * 线弹性材料与线性静力/热弹性路径，拒绝第二分析步、几何/材料非线性、
 * 接触/绑定/耦合/刚性体、动力/模态/屈曲/稳态和截面统计输出组合。
 * state：解析器状态。
 * 返回值：有效或未定义预紧截面返回 CCX_OK，否则返回相应错误码。
 */
int validate_pretension_final(CcxParserState *state)
{
    CcxModel *model = state->model;
    CcxAnalysisSpec *spec = state->spec;

    if (!model->pretension.defined) {
        return CCX_OK;
    }
    if (ccx_model_validate_pretension_section(model,
                                              state->error) != CCX_OK) {
        if (state->error->line == 0) {
            state->error->line = state->line;
        }
        return state->error->code;
    }
    if (spec->step_count != 1 || spec->has_preload ||
        !spec->has_static || spec->nlgeom || spec->perturbation ||
        spec->has_dynamic || spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "预紧截面仅支持单个线性静力分析步（不支持第二分析步、"
                      "NLGEOM、动力、模态、屈曲或稳态频响）");
        return state->error->code;
    }
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "预紧截面仅支持线弹性材料，不支持塑性、蠕变、超弹性"
                      "或泡沫材料非线性");
        return state->error->code;
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0 ||
        model->coupling_definition_count > 0 ||
        (!model->pretension.is_beam &&
         model->distributing_coupling_count > 0) ||
        model->rigid_body_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "预紧截面不支持接触、绑定、耦合或刚性体组合");
        return state->error->code;
    }
    if (model->pretension.is_beam) {
        size_t i;

        for (i = 0; i < (size_t)model->dload_count; ++i) {
            if (model->dloads[i].element_index ==
                model->pretension.beam_element_index) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "梁预紧单元已从活动模型移除，不能同时施加分布载荷");
                return state->error->code;
            }
        }
    }
    if (spec->section_print_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "预紧截面暂不支持 *SECTION PRINT 组合");
        return state->error->code;
    }
    return CCX_OK;
}
