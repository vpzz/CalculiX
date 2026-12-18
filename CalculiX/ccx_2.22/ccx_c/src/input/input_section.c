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
    status = ccx_model_add_shell_section_oriented(
        state->model, state->section_elset, state->section_material,
        thickness, state->shell_nodal_thickness, state->section_offset,
        state->section_orientation_index, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 去除复合壳层数据行单个逗号字段的首尾空白。
 * text：字段文本，函数就地修改。
 * 返回值：指向第一个非空白字符的指针。
 */
static char *trim_composite_field(char *text)
{
    char *end;

    while (*text != '\0' && isspace((unsigned char)*text)) {
        ++text;
    }
    end = text + strlen(text);
    while (end > text && isspace((unsigned char)end[-1])) {
        --end;
    }
    *end = '\0';
    return text;
}

/*
 * 解析复合壳截面一层数据行：厚度,积分点数(可空),材料名,方向名(可空)。
 * state：解析器状态；line：原始数据行文本，函数会就地拆分修改。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 数据行按逗号保留空字段拆分，必须为 3 或 4 个字段；厚度为正有限数；
 * 第二字段为空或正整数（1 到 100），0 表示未指定；第三字段材料名必须
 * 已定义；第四字段为空表示无方向，非空时必须引用已定义材料方向。
 * 解析成功的层记录暂存到解析器状态，整块结束时写入模型。
 */
int parse_shell_composite_data(CcxParserState *state, char *line)
{
    char *pieces[5];
    int piece_count = 0;
    char *cursor = line;
    char *comma;
    double thickness;
    ccx_int integration_points = 0;
    ccx_int material_index;
    ccx_int orientation_index = CCX_INDEX_NONE;
    CcxShellLayer *layer;
    char *first;
    char *second;
    char *third;
    char *fourth = NULL;

    for (;;) {
        if (piece_count >= 5) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "复合壳层数据字段过多");
            return state->error->code;
        }
        comma = strchr(cursor, ',');
        if (comma != NULL) {
            *comma = '\0';
        }
        pieces[piece_count++] = trim_composite_field(cursor);
        if (comma == NULL) {
            break;
        }
        cursor = comma + 1;
    }
    if (piece_count < 3 || piece_count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "复合壳层数据行需要 3 或 4 个字段");
        return state->error->code;
    }
    first = pieces[0];
    second = pieces[1];
    third = pieces[2];
    if (piece_count == 4) {
        fourth = pieces[3];
    }
    if (!ccx_parse_double(first, &thickness) || !(thickness > 0.0) ||
        !isfinite(thickness)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "复合壳层厚度必须为正的有限数");
        return state->error->code;
    }
    if (*second != '\0') {
        if (!ccx_parse_int64(second, &integration_points) ||
            integration_points <= 0 || integration_points > 100) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "复合壳层积分点数必须为 1 到 100 的整数");
            return state->error->code;
        }
    }
    if (*third == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "复合壳层缺少材料名称");
        return state->error->code;
    }
    material_index = ccx_model_find_material(state->model, third);
    if (material_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "复合壳层引用了不存在的材料：%s", third);
        return state->error->code;
    }
    if (fourth != NULL && *fourth != '\0') {
        orientation_index = ccx_model_find_orientation(state->model, fourth);
        if (orientation_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "复合壳层引用了不存在的材料方向：%s", fourth);
            return state->error->code;
        }
    }
    if (state->shell_layer_count >= CCX_SHELL_MAX_LAYERS) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "复合壳层数超过上限 %d", CCX_SHELL_MAX_LAYERS);
        return state->error->code;
    }
    layer = &state->shell_layers[state->shell_layer_count];
    layer->thickness = thickness;
    layer->material_index = material_index;
    layer->orientation_index = orientation_index;
    layer->integration_points = (int)integration_points;
    ++state->shell_layer_count;
    return CCX_OK;
}

/*
 * 解析 *NODAL THICKNESS 数据行：节点号或节点集、节点厚度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 仅支持壳和二维平面实体使用的单厚度形式；多于一个厚度值按未支持的梁节点
 * 厚度格式报错。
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
                      "*NODAL THICKNESS 只支持单厚度形式；"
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
const CcxElementTypeInfo *property_element_info(CcxParserState *state,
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
 * 释放当前 *SPRING,NONLINEAR 的暂存曲线数据并清零计数。
 * state：解析器状态；释放常值点数组、每个温度组的点数组和温度组数组，
 * 并把列模式、点数和温度组计数复位。无返回值。
 */
void spring_parser_reset(CcxParserState *state)
{
    size_t g;

    if (state == NULL) {
        return;
    }
    for (g = 0; g < state->spring_group_count; ++g) {
        free(state->spring_groups[g].points);
    }
    free(state->spring_groups);
    state->spring_groups = NULL;
    state->spring_group_count = 0;
    state->spring_group_capacity = 0;
    free(state->spring_points);
    state->spring_points = NULL;
    state->spring_point_count = 0;
    state->spring_point_capacity = 0;
    state->spring_columns = 0;
}

/*
 * 向暂存温度相关曲线追加一个 (力,位移,温度) 数据点。
 * state：解析器状态；force：弹簧力；displacement：相对位移；temperature：温度。
 * 温度与当前温度组相同则追加到当前组；温度大于当前组则新建下一个温度组；
 * 温度小于当前组温度明确报错。同一温度组内位移必须严格递增。所有数值有限性
 * 由调用方先行检查；分配失败不破坏既有数据。
 * 返回值：成功返回 CCX_OK，温度不递增、位移不递增或内存不足返回相应错误码。
 */
static int spring_group_append_point(CcxParserState *state, double force,
                                     double displacement, double temperature)
{
    CcxSpringCurveGroup *group;
    CcxSpringCurvePoint *new_points;
    size_t new_capacity;

    if (state->spring_group_count == 0) {
        if (state->spring_group_capacity == 0) {
            size_t capacity = 4;
            CcxSpringCurveGroup *groups = (CcxSpringCurveGroup *)calloc(
                capacity, sizeof(*groups));

            if (groups == NULL) {
                ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                              "分配非线性弹簧温度组暂存数组失败");
                return state->error->code;
            }
            state->spring_groups = groups;
            state->spring_group_capacity = capacity;
        }
        group = &state->spring_groups[0];
        group->temperature = temperature;
        group->points = NULL;
        group->count = 0;
        group->capacity = 0;
        state->spring_group_count = 1;
    } else {
        group = &state->spring_groups[state->spring_group_count - 1];
        if (temperature > group->temperature) {
            if (state->spring_group_count == state->spring_group_capacity) {
                size_t capacity = state->spring_group_capacity * 2;
                CcxSpringCurveGroup *groups;

                if (capacity < state->spring_group_capacity ||
                    capacity > SIZE_MAX / sizeof(*groups)) {
                    ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                                  "非线性弹簧温度组数量过大");
                    return state->error->code;
                }
                groups = (CcxSpringCurveGroup *)realloc(
                    state->spring_groups, capacity * sizeof(*groups));
                if (groups == NULL) {
                    ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                                  "分配非线性弹簧温度组暂存数组失败");
                    return state->error->code;
                }
                state->spring_groups = groups;
                state->spring_group_capacity = capacity;
            }
            group = &state->spring_groups[state->spring_group_count];
            group->temperature = temperature;
            group->points = NULL;
            group->count = 0;
            group->capacity = 0;
            ++state->spring_group_count;
        } else if (temperature < group->temperature) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "非线性弹簧温度组温度必须严格递增（不允许回退温度）");
            return state->error->code;
        }
    }
    if (group->count > 0 &&
        !(displacement > group->points[group->count - 1].displacement)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "非线性弹簧曲线位移必须严格递增（不允许重复或递减）");
        return state->error->code;
    }
    if (group->count == group->capacity) {
        new_capacity = (group->capacity == 0) ? 8 : group->capacity * 2;
        if (new_capacity < group->capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_points)) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "非线性弹簧温度组点数过大");
            return state->error->code;
        }
        new_points = (CcxSpringCurvePoint *)realloc(
            group->points, new_capacity * sizeof(*new_points));
        if (new_points == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配非线性弹簧温度组数据点失败");
            return state->error->code;
        }
        group->points = new_points;
        group->capacity = new_capacity;
    }
    group->points[group->count].force = force;
    group->points[group->count].displacement = displacement;
    ++group->count;
    return CCX_OK;
}

/*
 * 解析 *SPRING 的自由度行、线性刚度行或非线性力-位移曲线数据行。
 * 线性弹簧在刚度行写入模型；非线性弹簧暂存多行曲线点并在块结束时写入模型。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_spring_data(CcxParserState *state, char *fields[], int count)
{
    const CcxElementTypeInfo *info;
    ccx_int dof_value;
    double stiffness;
    double force;
    double displacement;
    double temperature;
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
    if (state->connection_nonlinear) {
        if (needs_dofs && !state->connection_has_dofs) {
            if (info->type == CCX_ELEMENT_SPRING1) {
                if (count != 1 || !ccx_parse_int64(fields[0], &dof_value) ||
                    dof_value < 1 || dof_value > 6) {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "SPRING1 非线性弹簧需要且只能给出一个 "
                                  "1 到 6 的自由度");
                    return state->error->code;
                }
                state->connection_dof1 = (int)dof_value;
                state->connection_dof2 = 0;
            } else {
                if (count != 2 || !ccx_parse_int64(fields[0], &dof_value) ||
                    dof_value < 1 || dof_value > 6) {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "SPRING2 非线性弹簧需要两个 1 到 6 的自由度");
                    return state->error->code;
                }
                state->connection_dof1 = (int)dof_value;
                if (!ccx_parse_int64(fields[1], &dof_value) ||
                    dof_value < 1 || dof_value > 6) {
                    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                                  "SPRING2 非线性弹簧需要两个 1 到 6 的自由度");
                    return state->error->code;
                }
                state->connection_dof2 = (int)dof_value;
            }
            state->connection_has_dofs = 1;
            return CCX_OK;
        }
        if (count != 2 && count != 3) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "非线性弹簧数据行需要力和位移两个字段，或力和位移、"
                          "温度三个字段");
            return state->error->code;
        }
        if (state->spring_columns == 0) {
            state->spring_columns = count;
        } else if (state->spring_columns != count) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "同一 *SPRING,NONLINEAR 块内不能混用两列常值曲线行和"
                          "三列温度相关曲线行");
            return state->error->code;
        }
        if (!ccx_parse_double(fields[0], &force) ||
            !ccx_parse_double(fields[1], &displacement)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "非线性弹簧力和位移必须为有限数");
            return state->error->code;
        }
        if (count == 3) {
            if (!ccx_parse_double(fields[2], &temperature)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "非线性弹簧温度必须为有限数");
                return state->error->code;
            }
            status = spring_group_append_point(state, force, displacement,
                                               temperature);
            if (status != CCX_OK) {
                return status;
            }
            return CCX_OK;
        }
        if (state->spring_point_count > 0 &&
            !(displacement >
              state->spring_points[state->spring_point_count - 1].displacement)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "非线性弹簧曲线位移必须严格递增（不允许重复或递减）");
            return state->error->code;
        }
        if (state->spring_point_count == state->spring_point_capacity) {
            size_t new_capacity = (state->spring_point_capacity == 0)
                                      ? 8
                                      : state->spring_point_capacity * 2;
            CcxSpringCurvePoint *new_points;

            if (new_capacity < state->spring_point_capacity ||
                new_capacity > SIZE_MAX / sizeof(*new_points)) {
                ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                              "非线性弹簧曲线点数过大");
                return state->error->code;
            }
            new_points = (CcxSpringCurvePoint *)realloc(
                state->spring_points, new_capacity * sizeof(*new_points));
            if (new_points == NULL) {
                ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                              "分配非线性弹簧曲线暂存数据失败");
                return state->error->code;
            }
            state->spring_points = new_points;
            state->spring_point_capacity = new_capacity;
        }
        state->spring_points[state->spring_point_count].force = force;
        state->spring_points[state->spring_point_count].displacement =
            displacement;
        ++state->spring_point_count;
        return CCX_OK;
    }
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
 * 结束 *SPRING 数据块：线性弹簧检查是否已完成，非线性弹簧校验点数与
 * 自由度行后把暂存曲线写入模型弹簧单元。
 * state：解析器状态；line：关键字所在行号。
 * 返回值：成功返回 CCX_OK，数据不完整或模型校验失败返回相应错误码。
 */
int finish_spring_block(CcxParserState *state, size_t line)
{
    const CcxElementTypeInfo *info;
    size_t g;
    int status;
    int needs_dofs;

    if (!state->connection_nonlinear) {
        if (!state->connection_completed) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "关键字 %s 缺少完整的属性数据",
                          state->last_keyword);
            return state->error->code;
        }
        return CCX_OK;
    }
    info = property_element_info(state, state->property_elset);
    if (info == NULL) {
        stamp_error_line(state);
        return state->error->code;
    }
    needs_dofs = (info->type == CCX_ELEMENT_SPRING1 ||
                  info->type == CCX_ELEMENT_SPRING2);
    if (needs_dofs && !state->connection_has_dofs) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "非线性弹簧 SPRING1/2 缺少整数自由度行");
        return state->error->code;
    }
    if (state->spring_columns == 3) {
        if (state->spring_group_count < 2) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "非线性弹簧温度相关曲线至少需要 2 个温度组");
            return state->error->code;
        }
        for (g = 0; g < state->spring_group_count; ++g) {
            if (state->spring_groups[g].count < 2) {
                ccx_error_set(state->error, CCX_ERR_INPUT, line,
                              "非线性弹簧每个温度组至少需要 2 个数据点");
                return state->error->code;
            }
        }
        status = ccx_model_set_spring_nonlinear_temperature(
            state->model, state->property_elset, state->connection_dof1,
            state->connection_dof2, state->spring_groups,
            state->spring_group_count, state->error);
    } else {
        if (state->spring_point_count < 2) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "非线性弹簧曲线至少需要 2 个数据点");
            return state->error->code;
        }
        status = ccx_model_set_spring_nonlinear(
            state->model, state->property_elset, state->connection_dof1,
            state->connection_dof2, state->spring_points,
            state->spring_point_count, state->error);
    }
    stamp_error_line(state);
    if (status == CCX_OK) {
        state->connection_completed = 1;
        spring_parser_reset(state);
    }
    return status;
}

/*
 * 记录一个因单元集合尚未定义而延迟创建的 *SOLID SECTION。
 * state：解析器状态；elset：单元集合名称；material：材料名称；
 * offset：截面偏移；orientation_index：材料方向索引；nodal_thickness：非零
 * 表示二维平面实体 *NODAL THICKNESS 截面；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存分配失败返回 CCX_ERR_MEMORY。
 */
static int append_pending_section(CcxParserState *state, const char *elset,
                                  const char *material, double offset,
                                  ccx_int orientation_index,
                                  int nodal_thickness, CcxError *error)
{
    size_t new_capacity;
    CcxPendingSection *new_entries;

    if (state->pending_section_count == state->pending_section_capacity) {
        new_capacity = (state->pending_section_capacity == 0)
                           ? 4
                           : state->pending_section_capacity * 2;
        if (new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "延迟截面数组过大");
            return error->code;
        }
        new_entries = (CcxPendingSection *)realloc(
            state->pending_sections, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配延迟截面数组失败");
            return error->code;
        }
        state->pending_sections = new_entries;
        state->pending_section_capacity = new_capacity;
    }
    memset(&state->pending_sections[state->pending_section_count], 0,
           sizeof(CcxPendingSection));
    state->pending_sections[state->pending_section_count].kind = 1;
    snprintf(state->pending_sections[state->pending_section_count].elset,
             CCX_NAME_MAX, "%s", elset);
    snprintf(state->pending_sections[state->pending_section_count].material,
             CCX_NAME_MAX, "%s", material);
    state->pending_sections[state->pending_section_count].offset = offset;
    state->pending_sections[state->pending_section_count].orientation_index =
        orientation_index;
    state->pending_sections[state->pending_section_count].nodal_thickness =
        (nodal_thickness != 0) ? 1 : 0;
    state->pending_sections[state->pending_section_count].line = state->line;
    ++state->pending_section_count;
    return CCX_OK;
}

/*
 * 记录一个因材料尚未定义而延迟创建的 *BEAM SECTION。
 * state：解析器状态；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存分配失败返回 CCX_ERR_MEMORY。
 * 截面集合、材料、形状、尺寸、方向、偏移取自当前解析器状态；在输入结束时
 * 由 resolve_pending_sections 解析材料前向引用并创建梁截面。
 */
int append_pending_beam_section(CcxParserState *state, CcxError *error)
{
    size_t new_capacity;
    CcxPendingSection *new_entries;
    CcxPendingSection *pending;

    if (state->pending_section_count == state->pending_section_capacity) {
        new_capacity = (state->pending_section_capacity == 0)
                           ? 4
                           : state->pending_section_capacity * 2;
        if (new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "延迟截面数组过大");
            return error->code;
        }
        new_entries = (CcxPendingSection *)realloc(
            state->pending_sections, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配延迟截面数组失败");
            return error->code;
        }
        state->pending_sections = new_entries;
        state->pending_section_capacity = new_capacity;
    }
    pending = &state->pending_sections[state->pending_section_count];
    memset(pending, 0, sizeof(*pending));
    pending->kind = 2;
    snprintf(pending->elset, CCX_NAME_MAX, "%s", state->section_elset);
    snprintf(pending->material, CCX_NAME_MAX, "%s", state->section_material);
    pending->beam_shape = state->beam_shape;
    memcpy(pending->beam_params, state->beam_params,
           sizeof(pending->beam_params));
    memcpy(pending->beam_axis, state->beam_axis, sizeof(pending->beam_axis));
    pending->beam_offset1 = state->beam_offset1;
    pending->beam_offset2 = state->beam_offset2;
    pending->line = (state->block_line != 0) ? state->block_line : state->line;
    ++state->pending_section_count;
    return CCX_OK;
}

/*
 * 处理 *SOLID SECTION 关键字，按单元维数和 NODAL THICKNESS 选项决定是否
 * 需要厚度或面积数据行。NODAL THICKNESS 仅允许用于二维平面应力/应变实体
 * （CPS/CPE），不接受厚度数据行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 * 单元集合尚未定义时先记录延迟截面，在输入结束时解析，以支持官方
 * beampo5 一类单元集定义位于 *SOLID SECTION 之后的输入。
 */
int handle_solid_section(CcxParserState *state,
                                const CcxKeyword *keyword)
{
    static const char *const allowed[] = {
        "ELSET", "MATERIAL", "OFFSET", "ORIENTATION", "NODAL THICKNESS"
    };
    const char *elset;
    const char *material;
    const char *offset;
    const char *orientation_option;
    const char *nodal_option;
    ccx_int orientation_index = CCX_INDEX_NONE;
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    double offset_value = 0.0;
    int nodal_thickness = 0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 必须位于 *STEP 之前");
        return state->error->code;
    }
    state->section_nodal_thickness = 0;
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
    nodal_option = find_option(keyword, "NODAL THICKNESS");
    if (nodal_option != NULL && *nodal_option != '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SOLID SECTION 的 NODAL THICKNESS 是无值选项");
        return state->error->code;
    }
    nodal_thickness = (nodal_option != NULL) ? 1 : 0;
    state->section_nodal_thickness = nodal_thickness;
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
    state->section_pending = 0;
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
    if (set_index == CCX_INDEX_NONE ||
        state->model->element_sets[set_index].count == 0) {
        int has_pending_element = 0;

        if (set_index != CCX_INDEX_NONE) {
            size_t pending_i;

            for (pending_i = 0;
                 pending_i < state->pending_element_count; ++pending_i) {
                if (state->pending_elements[pending_i].elset_index ==
                    set_index) {
                    has_pending_element = 1;
                    break;
                }
            }
        }
        if (set_index == CCX_INDEX_NONE || has_pending_element) {
            snprintf(state->section_elset, sizeof(state->section_elset),
                     "%s", elset);
            snprintf(state->section_material, sizeof(state->section_material),
                     "%s", material);
            state->section_offset = offset_value;
            state->section_needs_data = 0;
            state->section_data_optional = 0;
            state->section_pending = 1;
            status = append_pending_section(state, elset, material,
                                            offset_value, orientation_index,
                                            nodal_thickness,
                                            state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
                return status;
            }
            begin_block(state, BLOCK_SOLID_SECTION);
            return CCX_OK;
        }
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
    if (nodal_thickness &&
        (info->category != CCX_CATEGORY_SOLID ||
         info->dimension != 2 ||
         ccx_element_type_is_axisymmetric(info->type))) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*SOLID SECTION 的 NODAL THICKNESS 仅支持二维平面"
                      "应力/平面应变实体（CPS/CPE）");
        return state->error->code;
    }
    if (info->category == CCX_CATEGORY_MASS) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "MASS 点质量单元不需要也不接受 *SOLID SECTION");
        return state->error->code;
    }
    if (info->category == CCX_CATEGORY_GAP) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "GAPUNI 间隙单元不接受 *SOLID SECTION，请使用 *GAP 定义参数");
        return state->error->code;
    }
    if (info->category != CCX_CATEGORY_SOLID &&
        info->category != CCX_CATEGORY_TRUSS &&
        info->category != CCX_CATEGORY_DCOUP) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "梁、壳和连接单元需要使用对应的截面或属性关键字");
        return state->error->code;
    }
    snprintf(state->section_elset, sizeof(state->section_elset), "%s", elset);
    snprintf(state->section_material, sizeof(state->section_material), "%s",
             material);
    state->section_offset = offset_value;
    if (nodal_thickness) {
        state->section_needs_data = 0;
        state->section_data_optional = 0;
        if (ccx_model_find_material(state->model, material) ==
            CCX_INDEX_NONE) {
            state->section_pending = 1;
            status = append_pending_section(state, elset, material,
                                            offset_value, orientation_index,
                                            1, state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
                return status;
            }
        }
        begin_block(state, BLOCK_SOLID_SECTION);
        return CCX_OK;
    }
    state->section_needs_data = (info->dimension != 3) ||
                                (info->category == CCX_CATEGORY_TRUSS);
    state->section_data_optional =
        (info->category == CCX_CATEGORY_SOLID && info->dimension == 2)
            ? 1
            : 0;
    if (!state->section_needs_data) {
        if (ccx_model_find_material(state->model, material) ==
            CCX_INDEX_NONE) {
            state->section_pending = 1;
            status = append_pending_section(state, elset, material,
                                            offset_value, orientation_index,
                                            0, state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
                return status;
            }
        } else {
            status = ccx_model_add_section_oriented(
                state->model, elset, material, 1.0, offset_value,
                orientation_index, state->error);
            stamp_error_line(state);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    begin_block(state, BLOCK_SOLID_SECTION);
    return CCX_OK;
}

/*
 * 解析 *ORIENTATION 数据行：第一行六个方向数或单个分布名称，可选第二行
 * 旋转轴和角度。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量或数值无效返回相应错误码。
 * 六个数的前三个为局部 1 轴方向向量，后三个为确定局部 1-2 平面的向量；
 * 单字段非数值文本为 *DISTRIBUTION 分布名称；第二行两字段为整数旋转轴
 * 1 到 3 和角度（度），分布名称同样允许追加该旋转行。
 */
int parse_orientation_data(CcxParserState *state, char *fields[],
                           int count)
{
    ccx_int axis;
    double angle;
    double probe;
    int i;

    if (!state->orientation_has_data) {
        if (count == 1 && !ccx_parse_double(fields[0], &probe)) {
            if (strlen(fields[0]) >=
                sizeof(state->orientation_distribution)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*ORIENTATION 分布名称过长");
                return state->error->code;
            }
            snprintf(state->orientation_distribution,
                     sizeof(state->orientation_distribution), "%s",
                     fields[0]);
            state->orientation_is_distribution = 1;
            state->orientation_has_data = 1;
            return CCX_OK;
        }
        if (count != 6) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*ORIENTATION 第一行需要六个有限数或一个分布名称");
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
 * 处理 *ORIENTATION 关键字：支持 NAME 和 SYSTEM=RECTANGULAR/CYLINDRICAL。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、名称或坐标系无效返回相应错误码。
 * *ORIENTATION 必须位于所有分析步之前；SYSTEM 缺省为矩形，圆柱坐标系的
 * 轴定义与额外旋转校验在模型方向添加接口中完成。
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
            state->orientation_system = 2;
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
    state->orientation_is_distribution = 0;
    state->orientation_distribution[0] = '\0';
    state->orientation_has_rotation = 0;
    state->orientation_rotation_axis = 0;
    state->orientation_rotation_angle = 0.0;
    memset(state->orientation_raw, 0, sizeof(state->orientation_raw));
    begin_block(state, BLOCK_ORIENTATION);
    return CCX_OK;
}

/*
 * 解析 *DISTRIBUTION 数据行：首行默认方向行给六个方向数，后续行
 * “ELSET,六个方向数”为指定单元集的覆盖方向。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量、数值或方向无效返回相应错误码。
 * 默认方向行必须为首行且只能出现一次；覆盖方向的单元集名称允许稍后定义，
 * 在输入结束时统一校验存在性和非空性。
 */
int parse_distribution_data(CcxParserState *state, char *fields[], int count)
{
    double raw[6];
    int i;
    int status;

    if (state->active_distribution < 0 ||
        state->active_distribution >= state->model->distribution_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "内部 *DISTRIBUTION 状态无效");
        return state->error->code;
    }
    if (count != 6 && count != 7) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTION 数据行需要 6 个方向数或"
                      "“ELSET,6 个方向数”");
        return state->error->code;
    }
    if (count == 6 && state->block_data_count == 0) {
        for (i = 0; i < 6; ++i) {
            if (!ccx_parse_double(fields[i], &raw[i]) ||
                !isfinite(raw[i])) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*DISTRIBUTION 方向数据必须为有限数");
                return state->error->code;
            }
        }
        status = ccx_model_add_distribution_default(
            state->model, state->active_distribution, raw, state->error);
        stamp_error_line(state);
        if (status == CCX_OK) {
            state->distribution_has_default = 1;
        }
        return status;
    }
    if (count == 6) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTION 默认方向行必须位于首行且只能出现一次");
        return state->error->code;
    }
    if (state->block_data_count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTION 缺少默认方向行");
        return state->error->code;
    }
    for (i = 0; i < 6; ++i) {
        if (!ccx_parse_double(fields[i + 1], &raw[i]) ||
            !isfinite(raw[i])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DISTRIBUTION 方向数据必须为有限数");
            return state->error->code;
        }
    }
    status = ccx_model_add_distribution_override(
        state->model, state->active_distribution, fields[0], raw,
        state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 处理 *DISTRIBUTION 关键字：支持 NAME 选项并要求定义位于所有分析步之前。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK；位置、选项、名称重复或缺失返回相应错误码。
 */
int handle_distribution(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME"};
    const char *name;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTION 必须位于 *STEP 之前");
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
                      "*DISTRIBUTION 需要 NAME 选项");
        return state->error->code;
    }
    if (strlen(name) >= CCX_NAME_MAX) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "分布方向名称过长");
        return state->error->code;
    }
    status = ccx_model_add_distribution(state->model, name, state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    state->active_distribution = state->model->distribution_count - 1;
    state->distribution_has_default = 0;
    begin_block(state, BLOCK_DISTRIBUTION);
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
 * 处理 *SHELL SECTION 关键字：支持厚度分数 OFFSET、NODAL THICKNESS 和
 * 材料方向 ORIENTATION=名称。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 * OFFSET 必须为有限数，默认 0；非零 OFFSET 可与 NODAL THICKNESS 组合；
 * ORIENTATION 必须引用已定义的材料方向（矩形常量、分布或圆柱方向）。
 */
int handle_shell_section(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {
        "ELSET", "MATERIAL", "OFFSET", "NODAL THICKNESS", "ORIENTATION",
        "COMPOSITE"
    };
    const char *elset;
    const char *material;
    const char *offset;
    const char *nodal_thickness;
    const char *orientation_option;
    const char *composite_option;
    ccx_int orientation_index = CCX_INDEX_NONE;
    double offset_value = 0.0;
    int composite = 0;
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
    composite_option = find_option(keyword, "COMPOSITE");
    if (composite_option != NULL) {
        if (*composite_option != '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SHELL SECTION 的 COMPOSITE 是无值选项");
            return state->error->code;
        }
        composite = 1;
    }
    if (composite) {
        if (elset == NULL) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "复合壳截面需要 ELSET 选项");
            return state->error->code;
        }
        if (material != NULL) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SHELL SECTION,COMPOSITE 与 MATERIAL 互斥");
            return state->error->code;
        }
        if (find_option(keyword, "OFFSET") != NULL) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "复合壳截面暂不支持 OFFSET 选项");
            return state->error->code;
        }
        if (find_option(keyword, "NODAL THICKNESS") != NULL) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "复合壳截面暂不支持 NODAL THICKNESS 选项");
            return state->error->code;
        }
    } else if (elset == NULL || material == NULL) {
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
    orientation_option = find_option(keyword, "ORIENTATION");
    if (orientation_option != NULL) {
        if (*orientation_option == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SHELL SECTION 的 ORIENTATION 需要材料方向名称");
            return state->error->code;
        }
        orientation_index = ccx_model_find_orientation(state->model,
                                                       orientation_option);
        if (orientation_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SHELL SECTION 引用了不存在的材料方向：%s",
                          orientation_option);
            return state->error->code;
        }
    }
    if (strlen(elset) >= sizeof(state->section_elset) ||
        (material != NULL &&
         strlen(material) >= sizeof(state->section_material))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SHELL SECTION 名称过长");
        return state->error->code;
    }
    snprintf(state->section_elset, sizeof(state->section_elset), "%s", elset);
    if (material != NULL) {
        snprintf(state->section_material, sizeof(state->section_material),
                 "%s", material);
    } else {
        state->section_material[0] = '\0';
    }
    state->shell_nodal_thickness = (nodal_thickness != NULL) ? 1 : 0;
    state->shell_composite = composite;
    state->shell_layer_count = 0;
    state->section_offset = offset_value;
    state->section_orientation_index = orientation_index;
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
 * 处理 *SPRING 关键字：保存弹簧单元集合和 NONLINEAR 标志，
 * 并开始读取既有的线性刚度/方向数据或非线性曲线数据。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_spring(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET", "NONLINEAR"};
    const char *elset;
    const char *nonlinear_text;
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
    nonlinear_text = find_option(keyword, "NONLINEAR");
    if (nonlinear_text != NULL && *nonlinear_text != '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SPRING 的 NONLINEAR 是无值选项");
        return state->error->code;
    }
    state->connection_nonlinear = (nonlinear_text != NULL) ? 1 : 0;
    state->connection_has_dofs = 0;
    state->connection_dof1 = 0;
    state->connection_dof2 = 0;
    state->connection_completed = 0;
    spring_parser_reset(state);
    begin_block(state, BLOCK_SPRING);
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

/*
 * 在全部输入读完后解析延迟创建的 *SOLID SECTION 和 *BEAM SECTION。
 * state：解析器状态。
 * 返回值：成功返回 CCX_OK；引用的单元集合仍不存在/为空、集合含与截面类型
 * 不兼容的单元、材料仍不存在或模型创建截面失败返回相应错误码。
 * 延迟实体截面只支持无需数据行的三维实体截面和二维平面实体 NODAL THICKNESS
 * 截面；梁截面保留形状、尺寸、方向和偏移；解析时使用原关键字行号记录错误
 * 位置。
 */
int resolve_pending_sections(CcxParserState *state)
{
    size_t i;

    for (i = 0; i < state->pending_section_count; ++i) {
        CcxPendingSection *pending = &state->pending_sections[i];
        ccx_int set_index =
            ccx_model_find_element_set(state->model, pending->elset);
        int status;
        ccx_int k;

        state->line = pending->line;
        if (pending->kind == 2) {
            if (set_index == CCX_INDEX_NONE ||
                state->model->element_sets[set_index].count == 0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                              "*BEAM SECTION 引用了不存在或为空的单元集合：%s",
                              pending->elset);
                return state->error->code;
            }
            if (ccx_model_find_material(state->model, pending->material) ==
                CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                              "截面引用了不存在的材料：%s",
                              pending->material);
                return state->error->code;
            }
            status = ccx_model_add_beam_section_offset(
                state->model, pending->elset, pending->material,
                pending->beam_shape, pending->beam_params, pending->beam_axis,
                pending->beam_offset1, pending->beam_offset2, state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
                return status;
            }
            continue;
        }
        if (set_index == CCX_INDEX_NONE ||
            state->model->element_sets[set_index].count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                          "*SOLID SECTION 引用了不存在或为空的单元集合：%s",
                          pending->elset);
            return state->error->code;
        }
        for (k = 0; k < state->model->element_sets[set_index].count; ++k) {
            ccx_int element_index = ccx_model_find_element(
                state->model, state->model->element_sets[set_index].ids[k]);
            const CcxElementTypeInfo *info;

            if (element_index == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_MODEL, pending->line,
                              "单元集合引用了不存在的单元");
                return state->error->code;
            }
            info = ccx_element_type_info(
                state->model->elements[element_index].type);
            if (pending->nodal_thickness) {
                if (info == NULL ||
                    info->category != CCX_CATEGORY_SOLID ||
                    info->dimension != 2 ||
                    ccx_element_type_is_axisymmetric(info->type)) {
                    ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                                  pending->line,
                                  "*SOLID SECTION 的 NODAL THICKNESS 仅支持"
                                  "二维平面应力/平面应变实体（CPS/CPE）：%s",
                                  pending->elset);
                    return state->error->code;
                }
            } else if (info == NULL ||
                       (info->category != CCX_CATEGORY_SOLID &&
                        info->category != CCX_CATEGORY_DCOUP) ||
                       info->dimension != 3 ||
                       ccx_element_type_is_axisymmetric(info->type)) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              pending->line,
                              "单元集合尚未定义时的 *SOLID SECTION 仅支持"
                              "三维实体单元：%s", pending->elset);
                return state->error->code;
            }
        }
        if (pending->nodal_thickness) {
            status = ccx_model_add_section_nodal_oriented(
                state->model, pending->elset, pending->material,
                pending->offset, pending->orientation_index, state->error);
        } else {
            status = ccx_model_add_section_oriented(
                state->model, pending->elset, pending->material, 1.0,
                pending->offset, pending->orientation_index, state->error);
        }
        if (status != CCX_OK) {
            stamp_error_line(state);
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 处理 *MEMBRANE SECTION 关键字：读取薄膜截面的单元集合、材料和零偏移选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 * 仅支持 ELSET、MATERIAL 与 OFFSET=0；NODAL THICKNESS、COMPOSITE、ORIENTATION
 * 等未支持选项通过 allowed 列表明确拒绝；关键字必须位于 *STEP 之前。
 */
int handle_membrane_section(CcxParserState *state,
                                  const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET", "MATERIAL", "OFFSET"};
    const char *elset;
    const char *material;
    const char *offset;
    double offset_value = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MEMBRANE SECTION 必须位于 *STEP 之前");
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
                      "*MEMBRANE SECTION 需要 ELSET 和 MATERIAL 选项");
        return state->error->code;
    }
    offset = find_option(keyword, "OFFSET");
    if (offset != NULL && !ccx_parse_double(offset, &offset_value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "薄膜截面 OFFSET 必须为有限数");
        return state->error->code;
    }
    if (offset_value != 0.0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "薄膜截面暂只支持 OFFSET=0（非零偏移未实现）");
        return state->error->code;
    }
    if (strlen(elset) >= sizeof(state->section_elset) ||
        strlen(material) >= sizeof(state->section_material)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MEMBRANE SECTION 名称过长");
        return state->error->code;
    }
    snprintf(state->section_elset, sizeof(state->section_elset), "%s", elset);
    snprintf(state->section_material, sizeof(state->section_material), "%s",
             material);
    state->section_offset = 0.0;
    begin_block(state, BLOCK_MEMBRANE_SECTION);
    return CCX_OK;
}

/*
 * 解析 *MEMBRANE SECTION 的厚度数据行并立即建立薄膜截面。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，厚度非正/非有限或字段数不符返回相应错误码。
 */
int parse_membrane_section_data(CcxParserState *state, char *fields[],
                                      int count)
{
    double thickness;
    int status;

    if (count != 1 || !ccx_parse_double(fields[0], &thickness) ||
        !isfinite(thickness) || !(thickness > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MEMBRANE SECTION 需要且只能给出一个正的有限厚度");
        return state->error->code;
    }
    status = ccx_model_add_membrane_section(
        state->model, state->section_elset, state->section_material,
        thickness, state->error);
    stamp_error_line(state);
    return status;
}
