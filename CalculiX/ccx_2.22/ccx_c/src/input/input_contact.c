/*
 * 输入解析：input_contact 源文件。
 */

#include "input_internal.h"

/*
 * 解析 *SURFACE 的单元面或节点面数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 单元面数据行为“单元或集合,面标签”；节点面数据行为节点号或节点集合名。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_surface_data(CcxParserState *state, char *fields[], int count)
{
    CcxSurface *surface = &state->model->surfaces[state->active_surface];
    ccx_int token_id;
    ccx_int element_index;
    ccx_int set_index;
    ccx_int face_value;
    ccx_int node_indices[CCX_MAX_ELEMENT_NODES];
    int face;
    int face_node_count;
    int status;
    size_t i;
    const char *label;
    const CcxElement *element;

    if (surface->type == CCX_SURFACE_NODE) {
        if (count != 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "节点面每行需要一个节点号或节点集合名");
            return state->error->code;
        }
        if (ccx_parse_int64(fields[0], &token_id)) {
            ccx_int node_index = ccx_model_find_node(state->model, token_id);
            if (node_index == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "节点面引用了不存在的节点：%" PRId64,
                              token_id);
                return state->error->code;
            }
            status = ccx_model_add_surface_node(
                state->model, state->active_surface, node_index,
                state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
            }
            return status;
        }
        set_index = ccx_model_find_node_set(state->model, fields[0]);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "节点面引用了不存在的节点集合：%s", fields[0]);
            return state->error->code;
        }
        for (i = 0;
             i < (size_t)state->model->node_sets[set_index].count; ++i) {
            ccx_int node_index = ccx_model_find_node(
                state->model, state->model->node_sets[set_index].ids[i]);
            if (node_index == CCX_INDEX_NONE) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "节点集合引用了不存在的节点：%" PRId64,
                              state->model->node_sets[set_index].ids[i]);
                return state->error->code;
            }
            status = ccx_model_add_surface_node(
                state->model, state->active_surface, node_index,
                state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
                return status;
            }
        }
        return CCX_OK;
    }
    if (count != 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE 需要 单元或集合,面标签");
        return state->error->code;
    }
    label = fields[1];
    if ((label[0] != 'S' && label[0] != 's') ||
        !ccx_parse_int64(label + 1, &face_value) ||
        face_value < 1 || face_value > 100) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE 面标签必须为 S1、S2 等格式");
        return state->error->code;
    }
    face = (int)face_value;
    if (ccx_parse_int64(fields[0], &token_id)) {
        element_index = ccx_model_find_element(state->model, token_id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE 引用了不存在的单元：%" PRId64, token_id);
            return state->error->code;
        }
        element = &state->model->elements[element_index];
        status = ccx_model_element_face_nodes(state->model, element, face,
                                              node_indices, &face_node_count,
                                              state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_model_add_surface_face(
            state->model, state->active_surface, element_index, face,
            node_indices, face_node_count, state->error);
        if (status != CCX_OK) {
            stamp_error_line(state);
        }
        return status;
    }
    set_index = ccx_model_find_element_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE 引用了不存在的单元集合：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            state->model, state->model->element_sets[set_index].ids[i]);
        element = &state->model->elements[element_index];
        status = ccx_model_element_face_nodes(state->model, element, face,
                                              node_indices, &face_node_count,
                                              state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_model_add_surface_face(
            state->model, state->active_surface, element_index, face,
            node_indices, face_node_count, state->error);
        if (status != CCX_OK) {
            stamp_error_line(state);
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *CHANGE SURFACE BEHAVIOR 后续 *SURFACE BEHAVIOR 的数据行并写入
 * 解析器暂存接触变更记录。参数规则与首次定义 *SURFACE BEHAVIOR 完全一致。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int parse_surface_behavior_change_data(CcxParserState *state,
                                              char *fields[], int count)
{
    CcxContactBehaviorChange *change = &state->contact_change_scratch;
    double c0;
    double p0;
    double stiffness;
    double tension;
    double c0_value;
    double pressure;
    double overclosure;

    if (state->surface_behavior_mode == 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD "
                      "不接受数据行");
        return state->error->code;
    }
    if (state->surface_behavior_mode == 4) {
        if (count < 1 || count > 3 ||
            !ccx_parse_double(fields[0], &stiffness) ||
            !isfinite(stiffness) || !(stiffness > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED "
                          "需要正法向刚度及可选大间隙张拉值和 c0 系数");
            return state->error->code;
        }
        if (count >= 2 &&
            (!ccx_parse_double(fields[1], &tension) ||
             !isfinite(tension) || !(tension > 0.0))) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED "
                          "第二字段大间隙张拉值必须为正的有限数");
            return state->error->code;
        }
        if (count == 3 &&
            (!ccx_parse_double(fields[2], &c0_value) ||
             !isfinite(c0_value) || !(c0_value > 0.0))) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED "
                          "第三字段 c0 系数必须为正的有限数");
            return state->error->code;
        }
        change->normal_stiffness = stiffness;
        return CCX_OK;
    }
    if (state->surface_behavior_mode == 5) {
        CcxContactTabularPoint *points;
        size_t new_capacity;
        double previous = 0.0;

        if (count != 2 || !ccx_parse_double(fields[0], &pressure) ||
            !ccx_parse_double(fields[1], &overclosure) ||
            !isfinite(pressure) || !isfinite(overclosure)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR "
                          "每行需要且只能给出压力和过盈量两个有限数");
            return state->error->code;
        }
        if (change->tabular_count > 0) {
            previous = change->tabular_points[
                change->tabular_count - 1].overclosure;
            if (!(overclosure > previous + 1.0e-10)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "表格接触过盈量必须严格递增且相邻间隔大于"
                              " 1e-10");
                return state->error->code;
            }
        }
        if ((size_t)change->tabular_count ==
            state->contact_change_tabular_capacity) {
            new_capacity = (state->contact_change_tabular_capacity == 0)
                               ? 8
                               : state->contact_change_tabular_capacity * 2;
            points = (CcxContactTabularPoint *)realloc(
                change->tabular_points,
                new_capacity * sizeof(*points));
            if (points == NULL) {
                ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                              "分配接触变更表格点失败");
                return state->error->code;
            }
            change->tabular_points = points;
            state->contact_change_tabular_capacity = new_capacity;
        }
        change->tabular_points[change->tabular_count].overclosure =
            overclosure;
        change->tabular_points[change->tabular_count].pressure = pressure;
        ++change->tabular_count;
        return CCX_OK;
    }
    if (state->surface_behavior_mode == 3) {
        if (count != 2 || !ccx_parse_double(fields[0], &c0) ||
            !ccx_parse_double(fields[1], &p0) ||
            !(c0 > 0.0) || !(p0 > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL "
                          "需要正的 c0 和 p0");
            return state->error->code;
        }
        change->exponential_c0 = c0;
        change->exponential_p0 = p0;
        return CCX_OK;
    }
    if (count < 1 || count > 3 ||
        !ccx_parse_double(fields[0], &stiffness) ||
        !isfinite(stiffness) || !(stiffness > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR "
                      "需要正法向刚度及可选的大间隙张拉值和 c0 系数");
        return state->error->code;
    }
    change->normal_stiffness = stiffness;
    change->linear_tension = 0.0;
    change->linear_c0 = 0.0;
    change->linear_extended = 0;
    if (count >= 2) {
        if (!ccx_parse_double(fields[1], &tension) ||
            !isfinite(tension) || !(tension > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR "
                          "第二字段大间隙张拉值必须为正的有限数");
            return state->error->code;
        }
        c0_value = 1.0e-3;
        if (count == 3 &&
            (!ccx_parse_double(fields[2], &c0_value) ||
             !isfinite(c0_value) || !(c0_value > 0.0))) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR "
                          "第三字段 c0 系数必须为正的有限数");
            return state->error->code;
        }
        change->linear_tension = tension;
        change->linear_c0 = c0_value;
        change->linear_extended = 1;
    }
    return CCX_OK;
}

/*
 * 解析 *SURFACE BEHAVIOR 的数据行：LINEAR 读取正法向刚度及可选张拉值和
 * c0 系数，EXPONENTIAL 读取正的 c0 和 p0，TABULAR 每行读取压力和过盈量，
 * TIED 读取可选的正法向刚度，HARD 不接受数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回错误码。
 */
int parse_surface_behavior_data(CcxParserState *state, char *fields[],
                                       int count)
{
    double c0;
    double p0;
    double stiffness;
    double tension;
    double c0_value;
    double pressure;
    double overclosure;
    int status;

    if (state->contact_change_kind == CCX_CONTACT_CHANGE_BEHAVIOR &&
        state->contact_change_stage == 1) {
        return parse_surface_behavior_change_data(state, fields, count);
    }

    if (state->surface_behavior_mode == 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD "
                      "不接受数据行");
        return state->error->code;
    }
    if (state->surface_behavior_mode == 4) {
        if (count < 1 || count > 3 ||
            !ccx_parse_double(fields[0], &stiffness) ||
            !isfinite(stiffness) || !(stiffness > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED "
                          "需要正法向刚度及可选大间隙张拉值和 c0 系数");
            return state->error->code;
        }
        if (count >= 2 &&
            (!ccx_parse_double(fields[1], &tension) ||
             !isfinite(tension) || !(tension > 0.0))) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED "
                          "第二字段大间隙张拉值必须为正的有限数");
            return state->error->code;
        }
        if (count == 3 &&
            (!ccx_parse_double(fields[2], &c0_value) ||
             !isfinite(c0_value) || !(c0_value > 0.0))) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED "
                          "第三字段 c0 系数必须为正的有限数");
            return state->error->code;
        }
        status = ccx_model_set_surface_behavior_tied_stiffness(
            state->model, state->active_interaction, stiffness,
            state->error);
        stamp_error_line(state);
        return status;
    }
    if (state->surface_behavior_mode == 5) {
        if (count != 2 || !ccx_parse_double(fields[0], &pressure) ||
            !ccx_parse_double(fields[1], &overclosure)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR "
                          "每行需要且只能给出压力和过盈量两个有限数");
            return state->error->code;
        }
        status = ccx_model_add_surface_tabular_point(
            state->model, state->active_interaction, pressure, overclosure,
            state->error);
        stamp_error_line(state);
        return status;
    }
    if (state->surface_behavior_mode == 3) {
        if (count != 2 || !ccx_parse_double(fields[0], &c0) ||
            !ccx_parse_double(fields[1], &p0) ||
            !(c0 > 0.0) || !(p0 > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL "
                          "需要正的 c0 和 p0");
            return state->error->code;
        }
        status = ccx_model_set_surface_behavior_exponential(
            state->model, state->active_interaction, c0, p0, state->error);
        stamp_error_line(state);
        return status;
    }
    if (count < 1 || count > 3 ||
        !ccx_parse_double(fields[0], &stiffness) ||
        !(stiffness > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR "
                      "需要正法向刚度及可选的大间隙张拉值和 c0 系数");
        return state->error->code;
    }
    if (count == 1) {
        status = ccx_model_set_surface_behavior_linear(
            state->model, state->active_interaction, stiffness,
            state->error);
        stamp_error_line(state);
        return status;
    }
    if (!ccx_parse_double(fields[1], &tension) || !(tension > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR "
                      "第二字段大间隙张拉值必须为正的有限数");
        return state->error->code;
    }
    c0_value = 1.0e-3;
    if (count == 3 &&
        (!ccx_parse_double(fields[2], &c0_value) || !(c0_value > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR "
                      "第三字段 c0 系数必须为正的有限数");
        return state->error->code;
    }
    status = ccx_model_set_surface_behavior_linear_fields(
        state->model, state->active_interaction, stiffness, tension, 1,
        c0_value, count == 3, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *FRICTION 的摩擦系数与可选切向罚刚度数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 数据行为“摩擦系数[,切向罚刚度]”。返回值：成功返回 CCX_OK，否则返回错误码。
 */
int parse_friction_data(CcxParserState *state, char *fields[], int count)
{
    double coefficient;
    double stiffness = 0.0;
    int status;

    if (state->contact_change_kind == CCX_CONTACT_CHANGE_FRICTION &&
        state->contact_change_stage == 1) {
        if (count < 1 || count > 2 ||
            !ccx_parse_double(fields[0], &coefficient) ||
            !(coefficient > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*FRICTION 需要摩擦系数和可选切向罚刚度");
            return state->error->code;
        }
        if (count == 2 &&
            (!ccx_parse_double(fields[1], &stiffness) || stiffness < 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*FRICTION 切向罚刚度必须为非负数");
            return state->error->code;
        }
        state->contact_change_scratch.friction_defined = 1;
        state->contact_change_scratch.friction_coefficient = coefficient;
        state->contact_change_scratch.friction_stiffness = stiffness;
        return CCX_OK;
    }

    if (count < 1 || count > 2 ||
        !ccx_parse_double(fields[0], &coefficient) ||
        !(coefficient > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FRICTION 需要摩擦系数和可选切向罚刚度");
        return state->error->code;
    }
    if (count == 2 &&
        (!ccx_parse_double(fields[1], &stiffness) || stiffness < 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FRICTION 切向罚刚度必须为非负数");
        return state->error->code;
    }
    status = ccx_model_set_friction(state->model, state->active_interaction,
                                    coefficient, stiffness, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *CONTACT DAMPING 的唯一数据行，要求恰好一个非负有限法向阻尼系数。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量或数值非法返回错误码；成功时把阻尼系数
 * 与处理关键字时保存的 TANGENTFRACTION 写入当前相互作用。
 */
int parse_contact_damping_data(CcxParserState *state, char *fields[],
                               int count)
{
    double damping;
    int status;

    if (state->active_interaction == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT DAMPING 前缺少 *SURFACE INTERACTION");
        return state->error->code;
    }
    if (count != 1 || !ccx_parse_double(fields[0], &damping) ||
        damping < 0.0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT DAMPING 需要且只能给出一个非负有限"
                      "法向阻尼系数");
        return state->error->code;
    }
    status = ccx_model_set_contact_damping(
        state->model, state->active_interaction, damping,
        state->contact_damping_tangent_fraction, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 处理 *CONTACT DAMPING 关键字：要求位于所有 *STEP 之前且紧跟当前
 * *SURFACE INTERACTION 作用域，仅支持 TANGENTFRACTION=非负实数选项，
 * 拒绝同一相互作用重复定义和未知选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项或重复定义非法返回相应错误码。
 */
int handle_contact_damping(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"TANGENTFRACTION"};
    const char *fraction_text;
    double fraction = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT DAMPING 必须位于 *STEP 之前");
        return state->error->code;
    }
    if (state->active_interaction == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT DAMPING 前缺少 *SURFACE INTERACTION");
        return state->error->code;
    }
    if (state->model->interactions[state->active_interaction]
            .contact_damping_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "相互作用重复定义 *CONTACT DAMPING：%s",
                      state->model->interactions[state->active_interaction]
                          .name);
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    fraction_text = find_option(keyword, "TANGENTFRACTION");
    if (fraction_text != NULL &&
        (!ccx_parse_double(fraction_text, &fraction) ||
         fraction < 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT DAMPING 的 TANGENTFRACTION 必须为非负有限数");
        return state->error->code;
    }
    state->contact_damping_tangent_fraction = fraction;
    begin_block(state, BLOCK_CONTACT_DAMPING);
    return CCX_OK;
}

/*
 * 比较两个文本在忽略空白字符后是否相同（大小写不敏感）。
 * left、right：待比较文本。两者都只含字母、空格时可作为接触类型名称的
 * 宽松比较，返回 1 表示相同，否则返回 0。
 */
static int contact_token_equal(const char *left, const char *right)
{
    const unsigned char *a = (const unsigned char *)left;
    const unsigned char *b = (const unsigned char *)right;

    if (left == NULL || right == NULL) {
        return 0;
    }
    for (;;) {
        while (*a != '\0' && isspace(*a)) {
            ++a;
        }
        while (*b != '\0' && isspace(*b)) {
            ++b;
        }
        if (*a == '\0' || *b == '\0') {
            return *a == *b;
        }
        if (tolower(*a) != tolower(*b)) {
            return 0;
        }
        ++a;
        ++b;
    }
}

/*
 * 校验 MORTAR 接触面是否为三维实体单元面。
 * model：模型；surface：待校验表面；role：面角色名称（用于错误信息）；
 * error：错误对象。
 * 返回值：全部面来自三维实体单元返回 CCX_OK，否则设置含 MORTAR 的明确
 * 错误返回相应错误码。二维平面/轴对称或节点面在此被拒绝。
 */
static int validate_mortar_surface_3d(const CcxModel *model,
                                      const CcxSurface *surface,
                                      const char *role, CcxError *error)
{
    int face_index;

    if (surface->type != CCX_SURFACE_ELEMENT) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "MORTAR 接触%s必须为 TYPE=ELEMENT 三维实体单元面：%s",
                      role, surface->name);
        return error->code;
    }
    if (surface->face_count <= 0 || surface->faces == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "MORTAR 接触%s没有单元面：%s", role, surface->name);
        return error->code;
    }
    for (face_index = 0; face_index < (int)surface->face_count;
         ++face_index) {
        const CcxSurfaceFace *face = &surface->faces[face_index];
        const CcxElement *element;
        const CcxElementTypeInfo *info;

        if (face->element_index < 0 ||
            (size_t)face->element_index >= (size_t)model->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "MORTAR 接触%s引用了不存在的单元：%s",
                          role, surface->name);
            return error->code;
        }
        element = &model->elements[face->element_index];
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "MORTAR 接触%s仅支持三维实体单元面：%s",
                          role, surface->name);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *CONTACT PAIR 的从面和主面名称数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 数据行为“从面,主面”。返回值：成功返回 CCX_OK，否则返回错误码。
 */
int parse_contact_pair_data(CcxParserState *state, char *fields[],
                                   int count)
{
    ccx_int slave_surface;
    ccx_int master_surface;
    int status;

    if (count != 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PAIR 需要 从面,主面");
        return state->error->code;
    }
    slave_surface = ccx_model_find_surface(state->model, fields[0]);
    master_surface = ccx_model_find_surface(state->model, fields[1]);
    if (slave_surface == CCX_INDEX_NONE ||
        master_surface == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PAIR 引用了不存在的面");
        return state->error->code;
    }
    if (state->model->surfaces[master_surface].type !=
        CCX_SURFACE_ELEMENT) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CONTACT PAIR 主面必须为 TYPE=ELEMENT 单元面");
        return state->error->code;
    }
    if (state->contact_pair_type == 2 &&
        state->model->surfaces[slave_surface].type !=
            CCX_SURFACE_ELEMENT) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "SURFACE TO SURFACE 从面必须为 TYPE=ELEMENT 单元面");
        return state->error->code;
    }
    if (state->contact_pair_type == 4) {
        status = validate_mortar_surface_3d(
            state->model, &state->model->surfaces[slave_surface], "从面",
            state->error);
        if (status != CCX_OK) {
            state->error->line = state->line;
            return status;
        }
        status = validate_mortar_surface_3d(
            state->model, &state->model->surfaces[master_surface], "主面",
            state->error);
        if (status != CCX_OK) {
            state->error->line = state->line;
            return status;
        }
    }
    status = ccx_model_add_contact_pair_typed(
        state->model, slave_surface, master_surface,
        state->contact_interaction, state->contact_pair_type,
        state->contact_adjust_mode, state->contact_adjust_value,
        state->contact_adjust_nset, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 解析 *TIE 的从面和主面名称数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 数据行为“从面,主面”。返回值：成功返回 CCX_OK，否则返回错误码。
 */
int parse_tie_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int slave_surface;
    ccx_int master_surface;
    int status;

    if (count != 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIE 需要 从面,主面");
        return state->error->code;
    }
    slave_surface = ccx_model_find_surface(state->model, fields[0]);
    master_surface = ccx_model_find_surface(state->model, fields[1]);
    if (slave_surface == CCX_INDEX_NONE ||
        master_surface == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIE 引用了不存在的面");
        return state->error->code;
    }
    if (state->model->surfaces[master_surface].type !=
        CCX_SURFACE_ELEMENT) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*TIE 主面必须为 TYPE=ELEMENT 单元面");
        return state->error->code;
    }
    if (state->tie_name[0] != '\0' &&
        ccx_model_find_tie(state->model, state->tie_name) !=
            CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "绑定名称重复：%s", state->tie_name);
        return state->error->code;
    }
    status = ccx_model_add_tie(state->model, state->tie_name, slave_surface,
                               master_surface, state->tie_tolerance,
                               state->tie_adjust, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 处理 *SURFACE 关键字：支持 TYPE=ELEMENT 的单元面和 TYPE=NODE 的节点面。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_surface(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME", "TYPE"};
    const char *name;
    const char *type;
    ccx_int surface_index;
    CcxSurfaceType surface_type = CCX_SURFACE_ELEMENT;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE 必须位于 *STEP 之前");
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
                      "*SURFACE 缺少 NAME 选项");
        return state->error->code;
    }
    type = find_option(keyword, "TYPE");
    if (type != NULL) {
        if (ccx_names_equal(type, "NODE")) {
            surface_type = CCX_SURFACE_NODE;
        } else if (!ccx_names_equal(type, "ELEMENT")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*SURFACE 只支持 TYPE=ELEMENT 或 TYPE=NODE");
            return state->error->code;
        }
    }
    status = ccx_model_add_surface(state->model, name, &surface_index,
                                   state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_model_set_surface_type(state->model, surface_index,
                                        surface_type, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    state->active_surface = surface_index;
    begin_block(state, BLOCK_SURFACE);
    return CCX_OK;
}

/*
 * 处理 *SURFACE INTERACTION 关键字：创建接触相互作用并设为当前对象。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_surface_interaction(CcxParserState *state,
                                      const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME"};
    const char *name;
    ccx_int interaction_index;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE INTERACTION 必须位于 *STEP 之前");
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
                      "*SURFACE INTERACTION 缺少 NAME 选项");
        return state->error->code;
    }
    status = ccx_model_add_interaction(state->model, name,
                                       &interaction_index, state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    state->active_interaction = interaction_index;
    begin_block(state, BLOCK_SURFACE_INTERACTION);
    return CCX_OK;
}

/*
 * 处理 *SURFACE BEHAVIOR 关键字：接受 LINEAR、HARD、EXPONENTIAL、TIED 和
 * TABULAR 压力-过盈关系，并拒绝同一相互作用重复定义。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_surface_behavior(CcxParserState *state,
                                   const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"PRESSURE-OVERCLOSURE"};
    const char *behavior;
    int status;

    if (state->contact_change_kind == CCX_CONTACT_CHANGE_BEHAVIOR &&
        state->contact_change_stage == 0) {
        CcxContactBehaviorChange *change =
            &state->contact_change_scratch;

        if (!state->spec->has_step || state->spec->step_closed) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*SURFACE BEHAVIOR 必须位于未结束的 *STEP 内");
            return state->error->code;
        }
        status = validate_options(keyword, allowed,
                                  sizeof(allowed) / sizeof(allowed[0]),
                                  state);
        if (status != CCX_OK) {
            return status;
        }
        behavior = find_option(keyword, "PRESSURE-OVERCLOSURE");
        if (behavior == NULL ||
            (!ccx_names_equal(behavior, "LINEAR") &&
             !ccx_names_equal(behavior, "HARD") &&
             !ccx_names_equal(behavior, "EXPONENTIAL") &&
             !ccx_names_equal(behavior, "TIED") &&
             !ccx_names_equal(behavior, "TABULAR"))) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*SURFACE BEHAVIOR 只支持 "
                          "PRESSURE-OVERCLOSURE=LINEAR、HARD、EXPONENTIAL、"
                          "TIED 或 TABULAR");
            return state->error->code;
        }
        memset(change, 0, sizeof(*change));
        change->kind = CCX_CONTACT_CHANGE_BEHAVIOR;
        change->step_number = state->contact_change_step;
        change->interaction_index = state->contact_change_interaction;
        change->behavior_defined = 1;
        if (ccx_names_equal(behavior, "LINEAR")) {
            state->surface_behavior_mode = 1;
            change->behavior_linear = 1;
        } else if (ccx_names_equal(behavior, "HARD")) {
            state->surface_behavior_mode = 2;
            change->behavior_hard = 1;
        } else if (ccx_names_equal(behavior, "EXPONENTIAL")) {
            state->surface_behavior_mode = 3;
            change->behavior_exponential = 1;
        } else if (ccx_names_equal(behavior, "TABULAR")) {
            state->surface_behavior_mode = 5;
            change->behavior_tabular = 1;
        } else {
            state->surface_behavior_mode = 4;
            change->behavior_tied = 1;
        }
        state->contact_change_stage = 1;
        begin_block(state, BLOCK_SURFACE_BEHAVIOR);
        return CCX_OK;
    }

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR 必须位于 *STEP 之前");
        return state->error->code;
    }
    if (state->active_interaction == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*SURFACE BEHAVIOR 前缺少 *SURFACE INTERACTION");
        return state->error->code;
    }
    if (state->model->interactions[state->active_interaction]
            .behavior_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "相互作用重复定义 *SURFACE BEHAVIOR：%s",
                      state->model->interactions[state->active_interaction]
                          .name);
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    behavior = find_option(keyword, "PRESSURE-OVERCLOSURE");
    if (behavior == NULL ||
        (!ccx_names_equal(behavior, "LINEAR") &&
         !ccx_names_equal(behavior, "HARD") &&
         !ccx_names_equal(behavior, "EXPONENTIAL") &&
         !ccx_names_equal(behavior, "TIED") &&
         !ccx_names_equal(behavior, "TABULAR"))) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*SURFACE BEHAVIOR 只支持 "
                      "PRESSURE-OVERCLOSURE=LINEAR、HARD、EXPONENTIAL、"
                      "TIED 或 TABULAR");
        return state->error->code;
    }
    if (ccx_names_equal(behavior, "LINEAR")) {
        state->surface_behavior_mode = 1;
    } else if (ccx_names_equal(behavior, "HARD")) {
        state->surface_behavior_mode = 2;
    } else if (ccx_names_equal(behavior, "EXPONENTIAL")) {
        state->surface_behavior_mode = 3;
    } else if (ccx_names_equal(behavior, "TABULAR")) {
        state->surface_behavior_mode = 5;
        status = ccx_model_set_surface_behavior_tabular(
            state->model, state->active_interaction, state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    } else {
        state->surface_behavior_mode = 4;
        status = ccx_model_set_surface_behavior_tied(
            state->model, state->active_interaction, state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (state->surface_behavior_mode == 2) {
        int hard_status;

        hard_status = ccx_model_set_surface_behavior_hard(
            state->model, state->active_interaction, state->error);
        stamp_error_line(state);
        if (hard_status != CCX_OK) {
            return hard_status;
        }
    }
    begin_block(state, BLOCK_SURFACE_BEHAVIOR);
    return CCX_OK;
}

/*
 * 处理 *FRICTION 关键字：为当前接触相互作用读取摩擦参数。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_friction(CcxParserState *state,
                           const CcxKeyword *keyword)
{
    int status;

    if (state->contact_change_kind == CCX_CONTACT_CHANGE_FRICTION &&
        state->contact_change_stage == 0) {
        if (!state->spec->has_step || state->spec->step_closed) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*FRICTION 必须位于未结束的 *STEP 内");
            return state->error->code;
        }
        status = validate_options(keyword, NULL, 0, state);
        if (status != CCX_OK) {
            return status;
        }
        state->contact_change_scratch.kind =
            CCX_CONTACT_CHANGE_FRICTION;
        state->contact_change_scratch.friction_defined = 0;
        state->contact_change_scratch.friction_coefficient = 0.0;
        state->contact_change_scratch.friction_stiffness = 0.0;
        state->contact_change_stage = 1;
        begin_block(state, BLOCK_FRICTION);
        return CCX_OK;
    }

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FRICTION 必须位于 *STEP 之前");
        return state->error->code;
    }
    if (state->active_interaction == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FRICTION 前缺少 *SURFACE INTERACTION");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_FRICTION);
    return CCX_OK;
}

/*
 * 处理 *CONTACT PAIR 关键字：保存相互作用名和接触类型并读取从主面行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_contact_pair(CcxParserState *state,
                               const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"INTERACTION", "TYPE", "ADJUST",
                                          "SMALL SLIDING", "SMALLSLIDING"};
    const char *interaction;
    const char *type;
    const char *adjust;
    double adjust_value = 0.0;
    int pair_type = 1;
    int adjust_mode = 0;
    int small_sliding = 0;
    char adjust_nset[CCX_NAME_MAX];
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PAIR 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    interaction = find_option(keyword, "INTERACTION");
    if (interaction == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTACT PAIR 缺少 INTERACTION 选项");
        return state->error->code;
    }
    if (strlen(interaction) >= CCX_NAME_MAX) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "接触相互作用名称过长");
        return state->error->code;
    }
    type = find_option(keyword, "TYPE");
    if (type != NULL) {
        if (contact_token_equal(type, "NODE TO SURFACE")) {
            pair_type = 1;
        } else if (contact_token_equal(type, "SURFACE TO SURFACE")) {
            pair_type = 2;
        } else if (contact_token_equal(type, "MORTAR")) {
            pair_type = 4;
        } else if (contact_token_equal(type, "MASSLESS")) {
            pair_type = 3;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*CONTACT PAIR 只支持 TYPE=NODE TO SURFACE、"
                          "TYPE=SURFACE TO SURFACE、TYPE=MORTAR 或 "
                          "TYPE=MASSLESS");
            return state->error->code;
        }
    }
    if (find_option(keyword, "SMALL SLIDING") != NULL ||
        find_option(keyword, "SMALLSLIDING") != NULL) {
        small_sliding = 1;
    }
    if (small_sliding && pair_type != 2) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CONTACT PAIR 的 SMALL SLIDING 仅支持 "
                      "TYPE=SURFACE TO SURFACE（节点从面小滑动接触暂未实现）");
        return state->error->code;
    }
    adjust_nset[0] = '\0';
    adjust = find_option(keyword, "ADJUST");
    if (adjust != NULL) {
        if (ccx_names_equal(adjust, "NO")) {
            adjust_mode = 0;
        } else if (ccx_parse_double(adjust, &adjust_value) &&
                   isfinite(adjust_value) && adjust_value >= 0.0) {
            adjust_mode = 1;
        } else if (adjust[0] != '\0' &&
                   ccx_model_find_node_set(state->model, adjust) !=
                       CCX_INDEX_NONE) {
            if (strlen(adjust) >= CCX_NAME_MAX) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "接触对 ADJUST 节点集名称过长");
                return state->error->code;
            }
            adjust_mode = 2;
            snprintf(adjust_nset, sizeof(adjust_nset), "%s", adjust);
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*CONTACT PAIR 的 ADJUST 仅支持非负实数、"
                          "已定义节点集名称或 NO");
            return state->error->code;
        }
    }
    state->contact_pair_type = pair_type;
    state->contact_adjust_mode = adjust_mode;
    state->contact_adjust_value = adjust_value;
    snprintf(state->contact_adjust_nset,
             sizeof(state->contact_adjust_nset), "%s", adjust_nset);
    snprintf(state->contact_interaction,
             sizeof(state->contact_interaction), "%s", interaction);
    begin_block(state, BLOCK_CONTACT_PAIR);
    return CCX_OK;
}

/*
 * 处理 *CLEARANCE 关键字：为已有接触对指定初始间隙调整目标。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、面名称、接触对或数值无效返回错误码。
 * 需要 MASTER、SLAVE 和 VALUE 三个选项，且接触对必须已由 *CONTACT PAIR 定义。
 * 该关键字不读取数据行。
 */
int handle_clearance(CcxParserState *state,
                            const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"MASTER", "SLAVE", "VALUE"};
    const char *master;
    const char *slave;
    const char *value_text;
    ccx_int slave_index;
    ccx_int master_index;
    double value;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLEARANCE 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    master = find_option(keyword, "MASTER");
    slave = find_option(keyword, "SLAVE");
    value_text = find_option(keyword, "VALUE");
    if (master == NULL || *master == '\0' || slave == NULL || *slave == '\0' ||
        value_text == NULL || *value_text == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLEARANCE 需要 MASTER、SLAVE 和 VALUE 选项");
        return state->error->code;
    }
    if (!ccx_parse_double(value_text, &value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLEARANCE 的 VALUE 必须为有限数");
        return state->error->code;
    }
    slave_index = ccx_model_find_surface(state->model, slave);
    master_index = ccx_model_find_surface(state->model, master);
    if (slave_index == CCX_INDEX_NONE || master_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLEARANCE 引用了不存在的面");
        return state->error->code;
    }
    status = ccx_model_set_contact_clearance(
        state->model, slave_index, master_index, value, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 处理 *TIE 关键字：校验绑定选项并读取从主面行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_tie(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME", "POSITION TOLERANCE",
                                          "ADJUST"};
    const char *name;
    const char *tolerance;
    const char *adjust;
    double tolerance_value = 0.0;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIE 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    name = find_option(keyword, "NAME");
    if (name == NULL) {
        name = "";
    }
    if (strlen(name) >= CCX_NAME_MAX) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "绑定名称过长");
        return state->error->code;
    }
    tolerance = find_option(keyword, "POSITION TOLERANCE");
    if (tolerance != NULL &&
        (!ccx_parse_double(tolerance, &tolerance_value) ||
         !(tolerance_value > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIE 的 POSITION TOLERANCE 必须为正数");
        return state->error->code;
    }
    adjust = find_option(keyword, "ADJUST");
    if (adjust != NULL && !ccx_names_equal(adjust, "NO") &&
        !ccx_names_equal(adjust, "YES")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*TIE 的 ADJUST 只支持 YES 或 NO");
        return state->error->code;
    }
    snprintf(state->tie_name, sizeof(state->tie_name), "%s", name);
    state->tie_tolerance = tolerance_value;
    state->tie_adjust = (adjust != NULL && ccx_names_equal(adjust, "YES")) ? 1 : 0;
    begin_block(state, BLOCK_TIE);
    return CCX_OK;
}

/*
 * 处理 *COUPLING 关键字：保存参考节点和表面，等待紧随的 *KINEMATIC。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_coupling(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"REF NODE", "SURFACE",
                                          "CONSTRAINT NAME", "ORIENTATION"};
    const char *ref;
    const char *surface;
    const char *name;
    const char *orientation;
    ccx_int orientation_index = CCX_INDEX_NONE;
    ccx_int ref_id;
    ccx_int ref_index;
    ccx_int surface_index;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    ref = find_option(keyword, "REF NODE");
    surface = find_option(keyword, "SURFACE");
    if (ref == NULL || surface == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 需要 REF NODE 和 SURFACE 选项");
        return state->error->code;
    }
    if (!ccx_parse_int64(ref, &ref_id)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 参考节点号无效");
        return state->error->code;
    }
    ref_index = ccx_model_find_node(state->model, ref_id);
    if (ref_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 引用了不存在的参考节点：%" PRId64, ref_id);
        return state->error->code;
    }
    surface_index = ccx_model_find_surface(state->model, surface);
    if (surface_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*COUPLING 引用了不存在的面：%s", surface);
        return state->error->code;
    }
    state->coupling_ref_node = ref_index;
    state->coupling_surface = surface_index;
    orientation = find_option(keyword, "ORIENTATION");
    if (orientation != NULL) {
        if (*orientation == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*COUPLING 的 ORIENTATION 不能为空");
            return state->error->code;
        }
        orientation_index =
            ccx_model_find_orientation(state->model, orientation);
        if (orientation_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*COUPLING 引用了不存在的方向：%s", orientation);
            return state->error->code;
        }
        if (state->model->orientations[orientation_index]
                .distribution_index != CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*COUPLING 的 ORIENTATION 不支持引用 *DISTRIBUTION "
                          "的方向：%s", orientation);
            return state->error->code;
        }
    }
    state->coupling_orientation_index = orientation_index;
    name = find_option(keyword, "CONSTRAINT NAME");
    if (name != NULL) {
        snprintf(state->coupling_name, sizeof(state->coupling_name), "%s", name);
    } else {
        state->coupling_name[0] = '\0';
    }
    state->coupling_pending = 1;
    begin_block(state, BLOCK_COUPLING);
    return CCX_OK;
}
