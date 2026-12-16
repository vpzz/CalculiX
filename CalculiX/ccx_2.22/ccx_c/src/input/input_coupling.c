/*
 * 输入解析：input_coupling 源文件。
 * 处理 *COUPLING 后的 *DISTRIBUTING 关键字与数据行。
 */

#include "input_internal.h"

/*
 * 处理 *DISTRIBUTING 关键字：校验其紧跟 *COUPLING、位于 *STEP 前且
 * 不带不支持的选项，并开始读取参考节点转动自由度数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_distributing(CcxParserState *state, const CcxKeyword *keyword)
{
    int i;
    int status;

    if (!state->coupling_pending) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING 必须紧跟在 *COUPLING 之后");
        return state->error->code;
    }
    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DISTRIBUTING 必须位于 *STEP 之前");
        return state->error->code;
    }
    for (i = 0; i < keyword->option_count; ++i) {
        const char *name = keyword->option_name[i];

        if (ccx_names_equal(name, "CYCLIC SYMMETRY") ||
            ccx_names_equal(name, "CYCLICSYMMETRY")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*DISTRIBUTING 的 CYCLIC SYMMETRY 选项尚未支持");
            return state->error->code;
        }
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "关键字 *DISTRIBUTING 不支持选项 %s", name);
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    state->coupling_pending = 0;
    state->distributing_rotational_mask = 0;
    begin_block(state, BLOCK_DISTRIBUTING);
    return CCX_OK;
}

/*
 * 解析一行 *DISTRIBUTING 数据：选择参考节点转动自由度 4～6 的范围。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；非整数、越界、范围逆序或重复自由度报错。
 */
int parse_distributing_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int first;
    ccx_int last;
    int d;

    if (count < 1 || count > 2 ||
        !ccx_parse_int64(fields[0], &first) ||
        (count == 2 && !ccx_parse_int64(fields[1], &last))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING 数据行需要 起始自由度[,终止自由度]");
        return state->error->code;
    }
    if (count == 1) {
        last = first;
    }
    if (first < 4 || first > 6 || last < 4 || last > 6) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING 自由度范围必须位于 4 到 6");
        return state->error->code;
    }
    if (last < first) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING 自由度范围逆序");
        return state->error->code;
    }
    for (d = (int)first; d <= (int)last; ++d) {
        if ((state->distributing_rotational_mask & (1 << (d - 4))) != 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DISTRIBUTING 自由度重复定义：%d", d);
            return state->error->code;
        }
    }
    for (d = (int)first; d <= (int)last; ++d) {
        state->distributing_rotational_mask |= 1 << (d - 4);
    }
    return CCX_OK;
}

/*
 * 在 *DISTRIBUTING 数据块结束时计算并提交分布耦合定义。
 * state：解析器状态；line：数据块起始行号。
 * 返回值：成功返回 CCX_OK，几何、冲突或内存错误返回相应错误码。
 */
int finish_distributing_block(CcxParserState *state, size_t line)
{
    int status;

    status = ccx_model_add_distributing_coupling_oriented(
        state->model, state->coupling_name, state->coupling_ref_node,
        state->coupling_surface, state->distributing_rotational_mask,
        state->coupling_orientation_index, state->error);
    if (status != CCX_OK && state->error->line == 0) {
        state->error->line = line;
    }
    return status;
}

/*
 * 校验分析请求中的温度、初始条件、预载与指定位移覆盖没有作用在
 * 分布耦合参考节点上。
 * state：解析器状态。
 * 返回值：有效返回 CCX_OK，否则返回明确错误码。
 */
int validate_distributing_spec_uses(CcxParserState *state)
{
    size_t i;

    for (i = 0; i < (size_t)state->spec->temperature_count; ++i) {
        ccx_int node = state->spec->temperatures[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TEMPERATURE 不能作用于分布耦合参考节点：节点 %"
                          PRId64, state->model->nodes[node].id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->spec->preload_temperature_count; ++i) {
        ccx_int node = state->spec->preload_temperatures[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TEMPERATURE 不能作用于分布耦合参考节点：节点 %"
                          PRId64, state->model->nodes[node].id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->spec->initial_displacement_count; ++i) {
        ccx_int node = state->spec->initial_displacements[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "初始位移不能作用于分布耦合参考节点：节点 %" PRId64,
                          state->model->nodes[node].id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->spec->initial_velocity_count; ++i) {
        ccx_int node = state->spec->initial_velocities[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "初始速度不能作用于分布耦合参考节点：节点 %" PRId64,
                          state->model->nodes[node].id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->spec->preload_load_count; ++i) {
        ccx_int node = state->spec->preload_loads[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "分布耦合参考节点上存在未转换的预载集中载荷：节点 %"
                          PRId64, state->model->nodes[node].id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->spec->steady_boundary_override_count;
         ++i) {
        ccx_int node = state->spec->steady_boundary_overrides[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "指定位移覆盖不能作用于分布耦合参考节点：节点 %"
                          PRId64, state->model->nodes[node].id);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 处理独立 *DISTRIBUTING COUPLING 关键字：要求位于 *STEP 前、ELSET 必填，
 * 并开始读取“节点或节点集,权重”数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK；位置、选项或内存错误返回相应错误码。
 */
int handle_distributing_coupling(CcxParserState *state,
                                 const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET"};
    const char *elset;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING COUPLING 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    if (elset == NULL || *elset == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING COUPLING 需要非空 ELSET 选项");
        return state->error->code;
    }
    if (strlen(elset) >= sizeof(state->distributing_coupling_elset)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING COUPLING 的 ELSET 名称过长");
        return state->error->code;
    }
    snprintf(state->distributing_coupling_elset,
             sizeof(state->distributing_coupling_elset), "%s", elset);
    state->distributing_coupling_line = state->line;
    state->distributing_coupling_count = 0;
    begin_block(state, BLOCK_DISTRIBUTING_COUPLING);
    return CCX_OK;
}

/*
 * 向当前 *DISTRIBUTING COUPLING 数据块追加一个节点号或节点集名称和权重。
 * state：解析器状态；target：节点号或集合名称文本；weight：权重；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；字段为空/过长、权重非有限或内存不足返回相应
 * 错误码。节点与集合在解析结束时统一解析，以支持稍后定义的节点集。
 */
static int append_distributing_coupling_term(CcxParserState *state,
                                             const char *target,
                                             double weight,
                                             CcxError *error)
{
    size_t new_capacity;
    CcxDistributingTermInput *new_terms;

    if (target == NULL || *target == '\0' ||
        strlen(target) >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布耦合节点或节点集名称无效");
        return error->code;
    }
    if (!isfinite(weight)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布耦合权重必须为有限数");
        return error->code;
    }
    if ((size_t)state->distributing_coupling_count ==
        state->distributing_coupling_capacity) {
        new_capacity = (state->distributing_coupling_capacity == 0)
                           ? 8
                           : state->distributing_coupling_capacity * 2;
        if (new_capacity > SIZE_MAX / sizeof(*new_terms)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分布耦合数据数组过大");
            return error->code;
        }
        new_terms = (CcxDistributingTermInput *)realloc(
            state->distributing_coupling_terms,
            new_capacity * sizeof(*new_terms));
        if (new_terms == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配分布耦合数据数组失败");
            return error->code;
        }
        state->distributing_coupling_terms = new_terms;
        state->distributing_coupling_capacity = new_capacity;
    }
    {
        CcxDistributingTermInput *term =
            &state->distributing_coupling_terms[
                state->distributing_coupling_count];

        snprintf(term->target, sizeof(term->target), "%s", target);
        term->weight = weight;
    }
    ++state->distributing_coupling_count;
    return CCX_OK;
}

/*
 * 解析 *DISTRIBUTING COUPLING 数据行“节点号或节点集,权重”。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；字段数、权重或内存错误返回相应错误码。
 * 第一字段保留文本，节点号或节点集的解析与展开在全部输入结束后执行。
 */
int parse_distributing_coupling_data(CcxParserState *state, char *fields[],
                                     int count)
{
    double weight;
    int status;

    if (count != 2 || !ccx_parse_double(fields[1], &weight) ||
        !isfinite(weight)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING COUPLING 数据行需要 节点或节点集,有限权重");
        return state->error->code;
    }
    status = append_distributing_coupling_term(state, fields[0], weight,
                                               state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 结束当前 *DISTRIBUTING COUPLING 数据块并保存为待解析定义。
 * state：解析器状态；line：块起始行号。
 * 返回值：成功返回 CCX_OK；缺少数据行或内存不足返回相应错误码。
 */
int finish_distributing_coupling_block(CcxParserState *state, size_t line)
{
    CcxPendingDistributingCoupling *record;
    size_t new_capacity;

    state->line = line;
    if (state->distributing_coupling_count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*DISTRIBUTING COUPLING 缺少节点权重数据行");
        return state->error->code;
    }
    if (state->pending_distributing_coupling_count ==
        state->pending_distributing_coupling_capacity) {
        CcxPendingDistributingCoupling *new_entries;

        new_capacity =
            (state->pending_distributing_coupling_capacity == 0)
                ? 4
                : state->pending_distributing_coupling_capacity * 2;
        if (new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, 0,
                          "分布耦合定义数组过大");
            return state->error->code;
        }
        new_entries = (CcxPendingDistributingCoupling *)realloc(
            state->pending_distributing_couplings,
            new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, 0,
                          "分配分布耦合定义数组失败");
            return state->error->code;
        }
        state->pending_distributing_couplings = new_entries;
        state->pending_distributing_coupling_capacity = new_capacity;
    }
    record = &state->pending_distributing_couplings[
        state->pending_distributing_coupling_count++];
    memset(record, 0, sizeof(*record));
    snprintf(record->elset, sizeof(record->elset), "%s",
             state->distributing_coupling_elset);
    record->terms = state->distributing_coupling_terms;
    record->count = state->distributing_coupling_count;
    record->line = line;
    state->distributing_coupling_terms = NULL;
    state->distributing_coupling_count = 0;
    state->distributing_coupling_capacity = 0;
    return CCX_OK;
}

/*
 * 向临时展开数组追加一个节点索引和权重，并检查同一耦合中的节点重复。
 * model：模型，用于错误信息；nodes：节点索引数组指针；weights：权重数组
 * 指针；count、capacity：当前数量与容量；node_index：节点索引；
 * weight：权重；error：错误对象。
 * 返回值：成功返回 CCX_OK；节点重复或内存不足返回相应错误码。
 */
static int append_expanded_term(const CcxModel *model, ccx_int **nodes,
                                double **weights, ccx_int *count,
                                size_t *capacity, ccx_int node_index,
                                double weight, CcxError *error)
{
    ccx_int i;
    size_t new_capacity;

    for (i = 0; i < *count; ++i) {
        if ((*nodes)[i] == node_index) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "分布耦合节点重复：%" PRId64,
                          model->nodes[node_index].id);
            return error->code;
        }
    }
    if ((size_t)*count == *capacity) {
        ccx_int *new_nodes;
        double *new_weights;

        new_capacity = (*capacity == 0) ? 8 : *capacity * 2;
        if (new_capacity > SIZE_MAX / sizeof(*new_nodes) ||
            new_capacity > SIZE_MAX / sizeof(*new_weights)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分布耦合展开数组过大");
            return error->code;
        }
        new_nodes = (ccx_int *)realloc(*nodes,
                                       new_capacity * sizeof(*new_nodes));
        if (new_nodes == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配分布耦合节点数组失败");
            return error->code;
        }
        *nodes = new_nodes;
        new_weights = (double *)realloc(*weights,
                                        new_capacity * sizeof(*new_weights));
        if (new_weights == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配分布耦合权重数组失败");
            return error->code;
        }
        *weights = new_weights;
        *capacity = new_capacity;
    }
    (*nodes)[*count] = node_index;
    (*weights)[*count] = weight;
    ++*count;
    return CCX_OK;
}

/*
 * 解析结束后为全部独立 *DISTRIBUTING COUPLING 定义生成平移 1～3 自由度
 * 齐次多点约束方程并检查冲突。
 * state：解析器状态。
 * 返回值：成功返回 CCX_OK；集合、单元、节点、节点集、权重、重复依赖
 * 自由度或方程加入失败返回相应错误码，并按记录行号报告错误。
 * 方程形式为 Σ w_i u_i - W u_ref = 0，首个非零权重节点为依赖自由度，
 * 参考节点为独立项；三个平移自由度各生成一条方程。
 */
int resolve_pending_distributing_couplings(CcxParserState *state)
{
    ccx_int *used_elements = NULL;
    size_t used_count = 0;
    size_t p;

    if (state->pending_distributing_coupling_count == 0) {
        return CCX_OK;
    }
    used_elements = (ccx_int *)malloc(
        state->pending_distributing_coupling_count *
        sizeof(*used_elements));
    if (used_elements == NULL) {
        ccx_error_set(state->error, CCX_ERR_MEMORY, 0,
                      "分配分布耦合单元检查数组失败");
        return state->error->code;
    }
    for (p = 0; p < state->pending_distributing_coupling_count; ++p) {
        CcxPendingDistributingCoupling *pending =
            &state->pending_distributing_couplings[p];
        ccx_int set_index;
        ccx_int element_id;
        ccx_int element_index;
        ccx_int ref_node;
        const CcxElement *element;
        const CcxElementTypeInfo *info;
        ccx_int *node_indices = NULL;
        double *weights = NULL;
        ccx_int node_count = 0;
        size_t node_capacity = 0;
        double total_weight = 0.0;
        ccx_int dependent = -1;
        ccx_int i;
        size_t q;
        int d;
        int status = CCX_OK;

        state->line = pending->line;
        set_index = ccx_model_find_element_set(state->model,
                                               pending->elset);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                          "*DISTRIBUTING COUPLING 引用了不存在的单元集合：%s",
                          pending->elset);
            status = state->error->code;
            goto done;
        }
        if (state->model->element_sets[set_index].count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                          "*DISTRIBUTING COUPLING 的单元集合为空：%s",
                          pending->elset);
            status = state->error->code;
            goto done;
        }
        if (state->model->element_sets[set_index].count > 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                          "*DISTRIBUTING COUPLING 的单元集合必须恰好包含一个"
                          "元素：%s", pending->elset);
            status = state->error->code;
            goto done;
        }
        element_id = state->model->element_sets[set_index].ids[0];
        element_index = ccx_model_find_element(state->model, element_id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_MODEL, pending->line,
                          "单元集合引用了不存在的单元：%" PRId64,
                          element_id);
            status = state->error->code;
            goto done;
        }
        element = &state->model->elements[element_index];
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_DCOUP ||
            element->type != CCX_ELEMENT_DCOUP3D) {
            ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                          "*DISTRIBUTING COUPLING 的单元 %" PRId64
                          " 不是 DCOUP3D 单元", element_id);
            status = state->error->code;
            goto done;
        }
        for (q = 0; q < used_count; ++q) {
            if (used_elements[q] == element_id) {
                ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                              "DCOUP3D 单元的 *DISTRIBUTING COUPLING "
                              "重复定义：%" PRId64, element_id);
                status = state->error->code;
                goto done;
            }
        }
        ref_node = element->node_index[0];
        for (i = 0; i < pending->count; ++i) {
            const CcxDistributingTermInput *term = &pending->terms[i];
            ccx_int node_id;
            ccx_int node_index;

            if (ccx_parse_int64(term->target, &node_id)) {
                node_index = ccx_model_find_node(state->model, node_id);
                if (node_index == CCX_INDEX_NONE) {
                    ccx_error_set(state->error, CCX_ERR_INPUT,
                                  pending->line,
                                  "*DISTRIBUTING COUPLING 引用了不存在的节点：%"
                                  PRId64, node_id);
                    status = state->error->code;
                    goto done;
                }
                status = append_expanded_term(
                    state->model, &node_indices, &weights, &node_count,
                    &node_capacity, node_index, term->weight,
                    state->error);
                if (status != CCX_OK) {
                    state->error->line = pending->line;
                    goto done;
                }
            } else {
                ccx_int nset_index = ccx_model_find_node_set(
                    state->model, term->target);
                ccx_int k;

                if (nset_index == CCX_INDEX_NONE) {
                    ccx_error_set(state->error, CCX_ERR_INPUT,
                                  pending->line,
                                  "*DISTRIBUTING COUPLING 引用了不存在的节点"
                                  "集合：%s", term->target);
                    status = state->error->code;
                    goto done;
                }
                if (state->model->node_sets[nset_index].count == 0) {
                    ccx_error_set(state->error, CCX_ERR_INPUT,
                                  pending->line,
                                  "*DISTRIBUTING COUPLING 引用了为空的节点集合："
                                  "%s", term->target);
                    status = state->error->code;
                    goto done;
                }
                for (k = 0;
                     k < state->model->node_sets[nset_index].count; ++k) {
                    node_id = state->model->node_sets[nset_index].ids[k];
                    node_index = ccx_model_find_node(state->model, node_id);
                    if (node_index == CCX_INDEX_NONE) {
                        ccx_error_set(state->error, CCX_ERR_INPUT,
                                      pending->line,
                                      "节点集合引用了不存在的节点：%" PRId64,
                                      node_id);
                        status = state->error->code;
                        goto done;
                    }
                    status = append_expanded_term(
                        state->model, &node_indices, &weights, &node_count,
                        &node_capacity, node_index, term->weight,
                        state->error);
                    if (status != CCX_OK) {
                        state->error->line = pending->line;
                        goto done;
                    }
                }
            }
        }
        if (node_count == 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                          "分布耦合没有有效节点项");
            status = state->error->code;
            goto done;
        }
        for (i = 0; i < node_count; ++i) {
            if (node_indices[i] == ref_node) {
                ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                              "分布耦合节点列表不能包含参考节点：%" PRId64,
                              state->model->nodes[ref_node].id);
                status = state->error->code;
                goto done;
            }
            if (!isfinite(weights[i])) {
                ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                              "分布耦合权重必须为有限数");
                status = state->error->code;
                goto done;
            }
            total_weight += weights[i];
            if (dependent == -1 && fabs(weights[i]) > 1.0e-300) {
                dependent = i;
            }
        }
        if (dependent == -1 || !isfinite(total_weight) ||
            fabs(total_weight) <= 1.0e-300) {
            ccx_error_set(state->error, CCX_ERR_INPUT, pending->line,
                          "分布耦合总权重为零或权重全为零");
            status = state->error->code;
            goto done;
        }
        for (d = 1; d <= 3 && status == CCX_OK; ++d) {
            CcxMpcTerm *terms = (CcxMpcTerm *)malloc(
                (size_t)(node_count + 1) * sizeof(*terms));
            int term_count = 0;
            ccx_int dep_node = node_indices[dependent];
            size_t e;

            if (terms == NULL) {
                ccx_error_set(state->error, CCX_ERR_MEMORY, 0,
                              "分配分布耦合方程项数组失败");
                status = state->error->code;
                goto done;
            }
            for (e = 0; e < (size_t)state->model->equation_count; ++e) {
                const CcxMpcEquation *eq = &state->model->equations[e];

                if (eq->term_count > 0 &&
                    eq->terms[0].node_index == dep_node &&
                    eq->terms[0].dof == d) {
                    ccx_error_set(state->error, CCX_ERR_INPUT,
                                  pending->line,
                                  "分布耦合依赖自由度重复定义：节点 %" PRId64
                                  " 自由度 %d",
                                  state->model->nodes[dep_node].id, d);
                    free(terms);
                    status = state->error->code;
                    goto done;
                }
            }
            terms[term_count].node_index = dep_node;
            terms[term_count].dof = d;
            terms[term_count].coefficient = weights[dependent];
            ++term_count;
            for (i = 0; i < node_count; ++i) {
                if (i == dependent) {
                    continue;
                }
                terms[term_count].node_index = node_indices[i];
                terms[term_count].dof = d;
                terms[term_count].coefficient = weights[i];
                ++term_count;
            }
            terms[term_count].node_index = ref_node;
            terms[term_count].dof = d;
            terms[term_count].coefficient = -total_weight;
            ++term_count;
            status = ccx_model_add_equation(state->model, terms,
                                            term_count, state->error);
            free(terms);
            if (status != CCX_OK) {
                stamp_error_line(state);
                goto done;
            }
        }
        used_elements[used_count++] = element_id;
done:
        free(node_indices);
        free(weights);
        if (status != CCX_OK) {
            free(used_elements);
            return status;
        }
    }
    free(used_elements);
    return CCX_OK;
}
