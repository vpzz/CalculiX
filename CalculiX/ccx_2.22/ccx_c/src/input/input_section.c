/*
 * 输入解析：input_section 源文件。
 */

#include "input_internal.h"

/*
 * 解析一行 *SOLID SECTION 数据：桁架截面面积。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int parse_section_data(CcxParserState *state, char *fields[], int count)
{
    double area;
    int status;

    if (count != 1 || !ccx_parse_double(fields[0], &area) ||
        !(area > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 需要且只能给出正的截面面积");
        return state->error->code;
    }
    status = ccx_model_add_section_oriented(
        state->model, state->section_elset, state->section_material, area,
        state->section_offset, state->section_orientation_index,
        state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *BEAM SECTION 的截面尺寸行或方向向量行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_beam_section_data(CcxParserState *state, char *fields[],
                                   int count)
{
    if (!state->beam_dims_read) {
        int required;
        int i;

        if (state->beam_shape == 1 || state->beam_shape == 2) {
            required = (count == 1) ? 1 : 2;
        } else if (state->beam_shape == 3) {
            required = 2;
        } else {
            required = 6;
        }
        if (count < required ||
            (state->beam_shape >= 3 && count != required) ||
            count > required) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BEAM SECTION SECTION=%s 需要 %d 个截面参数",
                          state->beam_shape == 3 ? "PIPE" :
                          state->beam_shape == 4 ? "BOX" : "RECT/CIRC",
                          required);
            return state->error->code;
        }
        for (i = 0; i < count; ++i) {
            if (!ccx_parse_double(fields[i], &state->beam_params[i]) ||
                !(state->beam_params[i] > 0.0) ||
                !isfinite(state->beam_params[i])) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*BEAM SECTION 截面参数必须为正的有限数");
                return state->error->code;
            }
        }
        if (count == 1) {
            state->beam_params[1] = state->beam_params[0];
        }
        state->beam_dim1 = state->beam_params[0];
        state->beam_dim2 = state->beam_params[1];
        state->beam_dims_read = 1;
        return CCX_OK;
    }
    if (count != 3 ||
        !ccx_parse_double(fields[0], &state->beam_axis[0]) ||
        !ccx_parse_double(fields[1], &state->beam_axis[1]) ||
        !ccx_parse_double(fields[2], &state->beam_axis[2])) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BEAM SECTION 方向行需要三个有限数");
        return state->error->code;
    }
    return CCX_OK;
}

/*
 * 解析 *SHELL SECTION 的厚度行并立即建立壳截面。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_shell_section_data(CcxParserState *state, char *fields[],
                                    int count)
{
    double thickness;
    int status;

    if (count != 1 || !ccx_parse_double(fields[0], &thickness) ||
        !(thickness > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SHELL SECTION 需要且只能给出正的厚度");
        return state->error->code;
    }
    status = ccx_model_add_shell_section_nodal_offset(
        state->model, state->section_elset, state->section_material,
        thickness, state->shell_nodal_thickness, state->section_offset,
        state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *NODAL THICKNESS 数据行：节点号或节点集、壳厚度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 仅支持壳使用的单厚度形式；多于一个厚度值按未支持的梁节点厚度格式报错。
 */
int parse_nodal_thickness_data(CcxParserState *state, char *fields[],
                                      int count)
{
    ccx_int token_id;
    ccx_int node_index;
    ccx_int set_index;
    double thickness;
    int status;
    size_t i;

    if (count < 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODAL THICKNESS 数据行需要 节点或集合,厚度");
        return state->error->code;
    }
    if (count > 2) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*NODAL THICKNESS 只支持壳的单厚度形式；"
                      "梁节点厚度多值格式未支持");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[1], &thickness) ||
        !(thickness > 0.0) || !isfinite(thickness)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODAL THICKNESS 厚度必须为正的有限数");
        return state->error->code;
    }
    if (ccx_parse_int64(fields[0], &token_id)) {
        node_index = ccx_model_find_node(state->model, token_id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*NODAL THICKNESS 引用了不存在的节点：%" PRId64,
                          token_id);
            return state->error->code;
        }
        return ccx_model_set_nodal_thickness(state->model, node_index,
                                             thickness, state->error);
    }
    set_index = ccx_model_find_node_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODAL THICKNESS 引用了不存在的节点集合：%s",
                      fields[0]);
        return state->error->code;
    }
    if (state->model->node_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODAL THICKNESS 引用的节点集合为空：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->node_sets[set_index].count; ++i) {
        node_index = ccx_model_find_node(
            state->model, state->model->node_sets[set_index].ids[i]);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "*NODAL THICKNESS 节点集合引用了不存在的节点");
            return state->error->code;
        }
        status = ccx_model_set_nodal_thickness(state->model, node_index,
                                               thickness, state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 返回一个单元集合首元素的单元类型信息，用于区分线性弹簧/阻尼器的数据格式。
 * state：解析器状态；elset：单元集合名。
 * 返回值：找到返回类型信息指针，失败返回 NULL 并记录错误。
 */
static const CcxElementTypeInfo *property_element_info(CcxParserState *state,
                                                       const char *elset)
{
    ccx_int set_index;
    ccx_int element_index;
    const CcxElement *element;

    set_index = ccx_model_find_element_set(state->model, elset);
    if (set_index == CCX_INDEX_NONE ||
        state->model->element_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "属性定义引用了不存在或为空的单元集合：%s", elset);
        return NULL;
    }
    element_index = ccx_model_find_element(
        state->model, state->model->element_sets[set_index].ids[0]);
    element = &state->model->elements[element_index];
    return ccx_element_type_info(element->type);
}

/*
 * 解析 *SPRING 的自由度行和刚度行，完成后写入对应弹簧单元。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_spring_data(CcxParserState *state, char *fields[], int count)
{
    const CcxElementTypeInfo *info;
    ccx_int dof_value;
    double stiffness;
    int status;
    int needs_dofs;

    info = property_element_info(state, state->property_elset);
    if (info == NULL) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (info->category != CCX_CATEGORY_SPRING) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPRING 只能赋予弹簧单元");
        return state->error->code;
    }
    needs_dofs = (info->type == CCX_ELEMENT_SPRING1 ||
                  info->type == CCX_ELEMENT_SPRING2);
    if (needs_dofs && !state->connection_has_dofs) {
        if (count < 1 || count > 2 ||
            !ccx_parse_int64(fields[0], &dof_value)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SPRING 的 SPRING1/2 需要整数自由度行");
            return state->error->code;
        }
        if (dof_value < 1 || dof_value > 6) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SPRING 自由度必须为 1 到 6");
            return state->error->code;
        }
        state->connection_dof1 = (int)dof_value;
        if (info->type == CCX_ELEMENT_SPRING2) {
            if (count != 2 || !ccx_parse_int64(fields[1], &dof_value) ||
                dof_value < 1 || dof_value > 6) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "SPRING2 需要两个 1 到 6 的自由度");
                return state->error->code;
            }
            state->connection_dof2 = (int)dof_value;
        } else {
            state->connection_dof2 = 0;
        }
        state->connection_has_dofs = 1;
        return CCX_OK;
    }
    if (count != 1 || !ccx_parse_double(fields[0], &stiffness)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPRING 需要且只能给出一个线性刚度");
        return state->error->code;
    }
    status = ccx_model_set_spring(state->model, state->property_elset,
                                  state->connection_dof1,
                                  state->connection_dof2, stiffness,
                                  state->error);
    stamp_error_line(state);
    if (status == CCX_OK) {
        state->connection_completed = 1;
    }
    return status;
}

/*
 * 解析 *DASHPOT 的自由度行和阻尼系数行，完成后写入对应阻尼器单元。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_dashpot_data(CcxParserState *state, char *fields[], int count)
{
    const CcxElementTypeInfo *info;
    ccx_int dof_value;
    double coefficient;
    int status;
    int needs_dofs;

    info = property_element_info(state, state->property_elset);
    if (info == NULL) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (info->category != CCX_CATEGORY_DASHPOT) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 只能赋予阻尼器单元");
        return state->error->code;
    }
    needs_dofs = (info->type == CCX_ELEMENT_DASHPOT1 ||
                  info->type == CCX_ELEMENT_DASHPOT2);
    if (needs_dofs && !state->connection_has_dofs) {
        if (count < 1 || count > 2 ||
            !ccx_parse_int64(fields[0], &dof_value) ||
            dof_value < 1 || dof_value > 6) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DASHPOT 自由度行无效");
            return state->error->code;
        }
        state->connection_dof1 = (int)dof_value;
        if (info->type == CCX_ELEMENT_DASHPOT2) {
            if (count != 2 || !ccx_parse_int64(fields[1], &dof_value) ||
                dof_value < 1 || dof_value > 6) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "DASHPOT2 需要两个 1 到 6 的自由度");
                return state->error->code;
            }
            state->connection_dof2 = (int)dof_value;
        } else {
            state->connection_dof2 = 0;
        }
        state->connection_has_dofs = 1;
        return CCX_OK;
    }
    if (count != 1 || !ccx_parse_double(fields[0], &coefficient)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 需要且只能给出一个常阻尼系数");
        return state->error->code;
    }
    status = ccx_model_set_dashpot(state->model, state->property_elset,
                                   state->connection_dof1,
                                   state->connection_dof2, coefficient,
                                   state->error);
    stamp_error_line(state);
    if (status == CCX_OK) {
        state->connection_completed = 1;
    }
    return status;
}

/*
 * 处理 *SOLID SECTION 关键字，按单元维数决定是否需要厚度或面积数据行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_solid_section(CcxParserState *state,
                                const CcxKeyword *keyword)
{
    static const char *const allowed[] = {
        "ELSET", "MATERIAL", "OFFSET", "ORIENTATION"
    };
    const char *elset;
    const char *material;
    const char *offset;
    const char *orientation_option;
    ccx_int orientation_index = CCX_INDEX_NONE;
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    double offset_value = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    material = find_option(keyword, "MATERIAL");
    if (elset == NULL || material == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 需要 ELSET 和 MATERIAL 选项");
        return state->error->code;
    }
    orientation_option = find_option(keyword, "ORIENTATION");
    if (orientation_option != NULL) {
        orientation_index =
            ccx_model_find_orientation(state->model, orientation_option);
        if (orientation_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SOLID SECTION 引用了不存在的材料方向：%s",
                          orientation_option);
            return state->error->code;
        }
    }
    state->section_orientation_index = orientation_index;
    offset = find_option(keyword, "OFFSET");
    if (offset != NULL && !ccx_parse_double(offset, &offset_value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "OFFSET 必须为有限数");
        return state->error->code;
    }
    if (strlen(elset) >= sizeof(state->section_elset) ||
        strlen(material) >= sizeof(state->section_material)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 选项名称过长");
        return state->error->code;
    }
    set_index = ccx_model_find_element_set(state->model, elset);
    if (set_index == CCX_INDEX_NONE || state->model->element_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 引用了不存在或为空的单元集合：%s", elset);
        return state->error->code;
    }
    element_index = ccx_model_find_element(
        state->model, state->model->element_sets[set_index].ids[0]);
    info = ccx_element_type_info(state->model->elements[element_index].type);
    if (info == NULL) {
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line, "单元类型无效");
        return state->error->code;
    }
    if (info->category == CCX_CATEGORY_MASS) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "MASS 点质量单元不需要也不接受 *SOLID SECTION");
        return state->error->code;
    }
    if (info->category != CCX_CATEGORY_SOLID &&
        info->category != CCX_CATEGORY_TRUSS) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "梁、壳和连接单元需要使用对应的截面或属性关键字");
        return state->error->code;
    }
    snprintf(state->section_elset, sizeof(state->section_elset), "%s", elset);
    snprintf(state->section_material, sizeof(state->section_material), "%s",
             material);
    state->section_offset = offset_value;
    state->section_needs_data = (info->dimension != 3);
    state->section_data_optional =
        (info->category == CCX_CATEGORY_SOLID &&
         ccx_element_type_is_axisymmetric(info->type))
            ? 1
            : 0;
    if (!state->section_needs_data) {
        status = ccx_model_add_section_oriented(
            state->model, elset, material, 1.0, offset_value,
            orientation_index, state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    begin_block(state, BLOCK_SOLID_SECTION);
    return CCX_OK;
}

/*
 * 解析 *ORIENTATION 数据行：第一行六个方向数，可选第二行旋转轴和角度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量或数值无效返回相应错误码。
 * 六个数的前三个为局部 1 轴方向向量，后三个为确定局部 1-2 平面的向量；
 * 第二行两字段为整数旋转轴 1 到 3 和角度（度）。
 */
int parse_orientation_data(CcxParserState *state, char *fields[],
                           int count)
{
    ccx_int axis;
    double angle;
    int i;

    if (!state->orientation_has_data) {
        if (count != 6) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*ORIENTATION 第一行需要六个有限数");
            return state->error->code;
        }
        for (i = 0; i < 6; ++i) {
            if (!ccx_parse_double(fields[i], &state->orientation_raw[i]) ||
                !isfinite(state->orientation_raw[i])) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*ORIENTATION 方向数据必须为有限数");
                return state->error->code;
            }
        }
        state->orientation_has_data = 1;
        return CCX_OK;
    }
    if (!state->orientation_has_rotation) {
        if (count != 2 || !ccx_parse_int64(fields[0], &axis) ||
            !ccx_parse_double(fields[1], &angle) || !isfinite(angle)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*ORIENTATION 额外旋转行需要整数轴 1-3 和有限角度");
            return state->error->code;
        }
        if (axis < 1 || axis > 3) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*ORIENTATION 额外旋转轴必须为 1、2 或 3");
            return state->error->code;
        }
        state->orientation_rotation_axis = (int)axis;
        state->orientation_rotation_angle = angle;
        state->orientation_has_rotation = 1;
        return CCX_OK;
    }
    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                  "*ORIENTATION 最多两行数据");
    return state->error->code;
}

/*
 * 处理 *ORIENTATION 关键字：支持 NAME 和 SYSTEM=RECTANGULAR。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、名称或坐标系无效返回相应错误码。
 * *ORIENTATION 必须位于所有分析步之前；SYSTEM=CYLINDRICAL 明确报未支持。
 */
int handle_orientation(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME", "SYSTEM"};
    const char *name;
    const char *system;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ORIENTATION 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    name = find_option(keyword, "NAME");
    if (name == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*ORIENTATION 需要 NAME 选项");
        return state->error->code;
    }
    system = find_option(keyword, "SYSTEM");
    if (system != NULL) {
        if (ccx_names_equal(system, "RECTANGULAR")) {
            state->orientation_system = 1;
        } else if (ccx_names_equal(system, "CYLINDRICAL")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "圆柱坐标系 *ORIENTATION 暂不支持");
            return state->error->code;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "不支持的 *ORIENTATION,SYSTEM 选项：%s", system);
            return state->error->code;
        }
    } else {
        state->orientation_system = 1;
    }
    if (strlen(name) >= sizeof(state->orientation_name)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "材料方向名称过长");
        return state->error->code;
    }
    snprintf(state->orientation_name, sizeof(state->orientation_name), "%s",
             name);
    state->orientation_has_data = 0;
    state->orientation_has_rotation = 0;
    state->orientation_rotation_axis = 0;
    state->orientation_rotation_angle = 0.0;
    memset(state->orientation_raw, 0, sizeof(state->orientation_raw));
    begin_block(state, BLOCK_ORIENTATION);
    return CCX_OK;
}

/*
 * 处理 *BEAM SECTION 关键字：支持 RECT/CIRC/PIPE/BOX 截面和 OFFSET1/OFFSET2
 * 截面偏移选项，并开始尺寸/方向数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_beam_section(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {
        "ELSET", "MATERIAL", "SECTION", "OFFSET1", "OFFSET2"
    };
    const char *elset;
    const char *material;
    const char *section;
    const char *offset1_option;
    const char *offset2_option;
    double offset1 = 0.0;
    double offset2 = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BEAM SECTION 必须位于 *STEP 之前");
        return state->error->code;
    }
    if (find_option(keyword, "NODAL THICKNESS") != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*BEAM SECTION 的 NODAL THICKNESS 节点厚度未支持");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    material = find_option(keyword, "MATERIAL");
    section = find_option(keyword, "SECTION");
    if (elset == NULL || material == NULL || section == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BEAM SECTION 需要 ELSET、MATERIAL 和 SECTION 选项");
        return state->error->code;
    }
    offset1_option = find_option(keyword, "OFFSET1");
    if (offset1_option != NULL &&
        !ccx_parse_double(offset1_option, &offset1)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "梁截面 OFFSET1 必须为有限数值");
        return state->error->code;
    }
    offset2_option = find_option(keyword, "OFFSET2");
    if (offset2_option != NULL &&
        !ccx_parse_double(offset2_option, &offset2)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "梁截面 OFFSET2 必须为有限数值");
        return state->error->code;
    }
    if (ccx_names_equal(section, "RECT")) {
        state->beam_shape = 1;
    } else if (ccx_names_equal(section, "CIRC")) {
        state->beam_shape = 2;
    } else if (ccx_names_equal(section, "PIPE")) {
        state->beam_shape = 3;
    } else if (ccx_names_equal(section, "BOX")) {
        state->beam_shape = 4;
    } else {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "不支持梁截面 SECTION=%s；支持 RECT、CIRC、PIPE 或 BOX",
                      section);
        return state->error->code;
    }
    if (strlen(elset) >= sizeof(state->section_elset) ||
        strlen(material) >= sizeof(state->section_material)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BEAM SECTION 名称过长");
        return state->error->code;
    }
    snprintf(state->section_elset, sizeof(state->section_elset), "%s", elset);
    snprintf(state->section_material, sizeof(state->section_material), "%s",
             material);
    state->beam_dims_read = 0;
    state->beam_dim1 = 0.0;
    state->beam_dim2 = 0.0;
    state->beam_offset1 = offset1;
    state->beam_offset2 = offset2;
    memset(state->beam_params, 0, sizeof(state->beam_params));
    state->beam_axis[0] = 0.0;
    state->beam_axis[1] = 0.0;
    state->beam_axis[2] = -1.0;
    begin_block(state, BLOCK_BEAM_SECTION);
    return CCX_OK;
}

/*
 * 处理 *SHELL SECTION 关键字：支持等厚度各向同性壳截面和厚度分数 OFFSET。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 * OFFSET 必须为有限数，默认 0；非零 OFFSET 可与 NODAL THICKNESS 组合。
 */
int handle_shell_section(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {
        "ELSET", "MATERIAL", "OFFSET", "NODAL THICKNESS"
    };
    const char *elset;
    const char *material;
    const char *offset;
    const char *nodal_thickness;
    double offset_value = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SHELL SECTION 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    material = find_option(keyword, "MATERIAL");
    if (elset == NULL || material == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SHELL SECTION 需要 ELSET 和 MATERIAL 选项");
        return state->error->code;
    }
    offset = find_option(keyword, "OFFSET");
    if (offset != NULL && !ccx_parse_double(offset, &offset_value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "壳截面 OFFSET 必须为有限数值");
        return state->error->code;
    }
    nodal_thickness = find_option(keyword, "NODAL THICKNESS");
    if (nodal_thickness != NULL && *nodal_thickness != '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SHELL SECTION 的 NODAL THICKNESS 是无值选项");
        return state->error->code;
    }
    if (strlen(elset) >= sizeof(state->section_elset) ||
        strlen(material) >= sizeof(state->section_material)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SHELL SECTION 名称过长");
        return state->error->code;
    }
    snprintf(state->section_elset, sizeof(state->section_elset), "%s", elset);
    snprintf(state->section_material, sizeof(state->section_material), "%s",
             material);
    state->shell_nodal_thickness = (nodal_thickness != NULL) ? 1 : 0;
    state->section_offset = offset_value;
    begin_block(state, BLOCK_SHELL_SECTION);
    return CCX_OK;
}

/*
 * 处理 *NODAL THICKNESS 关键字：定义壳节点厚度表。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_nodal_thickness(CcxParserState *state,
                                  const CcxKeyword *keyword)
{
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*NODAL THICKNESS 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_NODAL_THICKNESS);
    return CCX_OK;
}

/*
 * 处理 *SPRING 关键字：保存弹簧单元集合并开始读取刚度和方向数据。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_spring(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET"};
    const char *elset;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPRING 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    if (elset == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPRING 缺少 ELSET 选项");
        return state->error->code;
    }
    snprintf(state->property_elset, sizeof(state->property_elset), "%s", elset);
    state->connection_has_dofs = 0;
    state->connection_dof1 = 0;
    state->connection_dof2 = 0;
    state->connection_completed = 0;
    begin_block(state, BLOCK_SPRING);
    return CCX_OK;
}

/*
 * 处理 *DASHPOT 关键字：保存阻尼器单元集合并开始读取阻尼系数行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_dashpot(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET"};
    const char *elset;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    if (elset == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 缺少 ELSET 选项");
        return state->error->code;
    }
    snprintf(state->property_elset, sizeof(state->property_elset), "%s", elset);
    state->connection_has_dofs = 0;
    state->connection_dof1 = 0;
    state->connection_dof2 = 0;
    state->connection_completed = 0;
    begin_block(state, BLOCK_DASHPOT);
    return CCX_OK;
}

/*
 * 解析 *MASS 的质量数据行并写入点质量单元。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_mass_data(CcxParserState *state, char *fields[], int count)
{
    double mass;
    int status;

    if (state->mass_completed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MASS 需要且只能有一行质量数据");
        return state->error->code;
    }
    if (count != 1 || !ccx_parse_double(fields[0], &mass) ||
        !(mass > 0.0) || !isfinite(mass)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MASS 需要且只能给出一个正有限质量值");
        return state->error->code;
    }
    status = ccx_model_set_mass(state->model, state->property_elset, mass,
                                state->error);
    stamp_error_line(state);
    if (status == CCX_OK) {
        state->mass_completed = 1;
    }
    return status;
}

/*
 * 处理 *MASS 关键字：保存点质量单元集合并开始读取质量数据行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_mass(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET"};
    const char *elset;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MASS 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    if (elset == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MASS 缺少 ELSET 选项");
        return state->error->code;
    }
    snprintf(state->property_elset, sizeof(state->property_elset), "%s", elset);
    state->mass_completed = 0;
    begin_block(state, BLOCK_MASS);
    return CCX_OK;
}
