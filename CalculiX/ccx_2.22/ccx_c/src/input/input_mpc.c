/*
 * 输入解析：*MPC 几何约束（BEAM、STRAIGHT、PLANE）源文件。
 * 解析位置、标签、节点或 NSET 展开并生成几何约束定义与初始线性化方程。
 */

#include "input_internal.h"

/*
 * 释放当前解析中的 *MPC 临时节点数组并清除标签状态。
 * state：解析器状态。
 */
void mpc_parser_reset(CcxParserState *state)
{
    if (state == NULL) {
        return;
    }
    free(state->mpc_nodes);
    state->mpc_nodes = NULL;
    state->mpc_node_count = 0;
    state->mpc_node_capacity = 0;
    state->mpc_has_label = 0;
    state->mpc_label[0] = '\0';
    state->mpc_line = 0;
}

/*
 * 把节点数组索引追加到当前 *MPC 节点列表并检查重复。
 * state：解析器状态；node_index：节点数组索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，重复节点或内存不足返回相应错误码。
 */
static int mpc_append_node(CcxParserState *state, ccx_int node_index,
                           CcxError *error)
{
    size_t i;
    ccx_int *new_nodes;
    size_t new_capacity;

    if (node_index < 0 || node_index >= state->model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "*MPC 引用了不存在的节点");
        return error->code;
    }
    for (i = 0; i < state->mpc_node_count; ++i) {
        if (state->mpc_nodes[i] == node_index) {
            ccx_error_set(error, CCX_ERR_INPUT, state->line,
                          "*MPC 节点重复：节点 %" PRId64,
                          state->model->nodes[node_index].id);
            return error->code;
        }
    }
    if (state->mpc_node_count == state->mpc_node_capacity) {
        new_capacity = (state->mpc_node_capacity == 0)
                           ? 8
                           : state->mpc_node_capacity * 2;
        if (new_capacity < state->mpc_node_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_nodes)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "*MPC 节点数量过多");
            return error->code;
        }
        new_nodes = (ccx_int *)realloc(
            state->mpc_nodes, new_capacity * sizeof(*new_nodes));
        if (new_nodes == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 *MPC 节点数组失败");
            return error->code;
        }
        state->mpc_nodes = new_nodes;
        state->mpc_node_capacity = new_capacity;
    }
    state->mpc_nodes[state->mpc_node_count++] = node_index;
    return CCX_OK;
}

/*
 * 解析 *MPC 数据行中的一个节点号或节点集合名称并展开追加。
 * state：解析器状态；token：字段文本；error：错误对象。
 * 数值字段按节点号处理；非数值字段按节点集合名称展开，集合必须已定义且非空。
 * 返回值：成功返回 CCX_OK，未知节点/集合、空集合、重复节点或格式错误返回
 * 相应错误码。
 */
static int mpc_add_token(CcxParserState *state, const char *token,
                         CcxError *error)
{
    ccx_int id;
    ccx_int node_index;

    if (token == NULL || token[0] == '\0') {
        ccx_error_set(error, CCX_ERR_INPUT, state->line,
                      "*MPC 数据字段为空");
        return error->code;
    }
    if (ccx_parse_int64(token, &id)) {
        if (id <= 0) {
            ccx_error_set(error, CCX_ERR_INPUT, state->line,
                          "*MPC 节点号必须为正整数：%" PRId64, id);
            return error->code;
        }
        node_index = ccx_model_find_node(state->model, id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, state->line,
                          "*MPC 引用了不存在的节点：%" PRId64, id);
            return error->code;
        }
        return mpc_append_node(state, node_index, error);
    } else {
        ccx_int set_index = ccx_model_find_node_set(state->model, token);
        const CcxIdSet *set;
        ccx_int k;

        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, state->line,
                          "*MPC 引用了不存在的节点集合：%s", token);
            return error->code;
        }
        set = &state->model->node_sets[set_index];
        if (set->count <= 0 || set->ids == NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, state->line,
                          "*MPC 引用的节点集合为空：%s", token);
            return error->code;
        }
        for (k = 0; k < set->count; ++k) {
            node_index = ccx_model_find_node(state->model, set->ids[k]);
            if (node_index == CCX_INDEX_NONE) {
                ccx_error_set(error, CCX_ERR_INPUT, state->line,
                              "*MPC 节点集合引用了不存在的节点：%" PRId64,
                              set->ids[k]);
                return error->code;
            }
            if (mpc_append_node(state, node_index, error) != CCX_OK) {
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 解析一行 *MPC 数据。首行第一字段为标签，其余字段及后续行字段为节点号
 * 或节点集合名称。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，数据为空、标签或节点字段错误返回相应错误码。
 */
int parse_mpc_data(CcxParserState *state, char *fields[], int count)
{
    int start;
    int i;
    int status;

    if (count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MPC 数据行为空");
        return state->error->code;
    }
    if (!state->mpc_has_label) {
        size_t length = strlen(fields[0]);
        size_t k;
        ccx_int numeric_label = 0;

        if (length == 0 || length >= sizeof(state->mpc_label)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MPC 标签为空或过长");
            return state->error->code;
        }
        if (ccx_parse_int64(fields[0], &numeric_label)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MPC 首行首字段必须为类型标签，不能为数值：%s",
                          fields[0]);
            return state->error->code;
        }
        for (k = 0; k < length; ++k) {
            state->mpc_label[k] =
                (char)toupper((unsigned char)fields[0][k]);
        }
        state->mpc_label[length] = '\0';
        state->mpc_has_label = 1;
        start = 1;
    } else {
        start = 0;
    }
    for (i = start; i < count; ++i) {
        status = mpc_add_token(state, fields[i], state->error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 在登记新几何 MPC 方程前检查依赖自由度是否已被其他方程占用。
 * model：模型；node_index：依赖节点数组索引；dof：1 到 3 的依赖自由度；
 * error：错误对象。
 * 返回值：无冲突返回 CCX_OK，冲突返回 CCX_ERR_INPUT。
 */
static int mpc_check_dependent_conflict(const CcxModel *model,
                                        ccx_int node_index, int dof,
                                        CcxError *error)
{
    ccx_int i;

    for (i = 0; i < model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];

        if (equation->terms != NULL && equation->term_count >= 1 &&
            equation->terms[0].node_index == node_index &&
            equation->terms[0].dof == dof) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "节点已有依赖自由度约束冲突：节点 %" PRId64
                          " 自由度 %d 已被其他多点约束占用",
                          model->nodes[node_index].id, dof);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 计算三点坐标的叉乘积。
 * a、b：输入向量；out：输出 a 叉乘 b。
 */
static void mpc_cross(const double a[3], const double b[3], double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

/*
 * 计算坐标向量长度。
 * v：三维向量；返回值：欧几里得长度。
 */
static double mpc_norm3(const double v[3])
{
    return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/*
 * 向局部项数组追加一项（系数为零时忽略）。
 * terms：项数组；term_count：当前项数地址；max_terms：数组容量；
 * node_index、dof、coefficient：节点索引、自由度与系数。
 */
static void mpc_add_term(CcxMpcTerm terms[], int *term_count, int max_terms,
                         ccx_int node_index, int dof, double coefficient)
{
    if (coefficient == 0.0 || *term_count >= max_terms) {
        return;
    }
    terms[*term_count].node_index = node_index;
    terms[*term_count].dof = dof;
    terms[*term_count].coefficient = coefficient;
    ++*term_count;
}

/*
 * 完成 BEAM *MPC：检查恰为两个节点、非零距离，生成一个距离约束方程。
 * state：解析器状态；error：错误对象。
 * 返回值：成功返回 CCX_OK，节点数量、距离或依赖冲突错误返回相应错误码。
 */
static int finish_mpc_beam(CcxParserState *state, CcxError *error)
{
    const CcxModel *model = state->model;
    ccx_int node_a;
    ccx_int node_b;
    const double *xa;
    const double *xb;
    double delta[3];
    double length;
    double scale;
    int jmax;
    int j;
    CcxMpcTerm terms[8];
    int term_count = 0;
    ccx_int group;
    int status;

    if (state->mpc_node_count != 2) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,BEAM 定义必须恰为 2 个节点，当前为 %zu 个",
                      state->mpc_node_count);
        return error->code;
    }
    node_a = state->mpc_nodes[0];
    node_b = state->mpc_nodes[1];
    xa = model->nodes[node_a].xyz;
    xb = model->nodes[node_b].xyz;
    for (j = 0; j < 3; ++j) {
        delta[j] = xa[j] - xb[j];
    }
    length = mpc_norm3(delta);
    scale = fmax(1.0, fmax(mpc_norm3(xa), mpc_norm3(xb)));
    if (!(length > 1.0e-12 * scale)) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,BEAM 两节点初始距离为零或退化");
        return error->code;
    }
    jmax = 0;
    for (j = 1; j < 3; ++j) {
        if (fabs(delta[j]) > fabs(delta[jmax])) {
            jmax = j;
        }
    }
    status = mpc_check_dependent_conflict(model, node_a, jmax + 1, error);
    if (status != CCX_OK) {
        return status;
    }
    mpc_add_term(terms, &term_count, 8, node_a, jmax + 1,
                 2.0 * delta[jmax]);
    for (j = 0; j < 3; ++j) {
        if (j != jmax) {
            mpc_add_term(terms, &term_count, 8, node_a, j + 1,
                         2.0 * delta[j]);
        }
    }
    mpc_add_term(terms, &term_count, 8, node_b, jmax + 1,
                 -2.0 * delta[jmax]);
    for (j = 0; j < 3; ++j) {
        if (j != jmax) {
            mpc_add_term(terms, &term_count, 8, node_b, j + 1,
                         -2.0 * delta[j]);
        }
    }
    status = ccx_model_add_mpc_definition(
        state->model, CCX_MPC_CONSTRAINT_BEAM, state->mpc_label,
        state->mpc_nodes, 2, length, jmax, &group, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_model_add_mpc_equation(state->model, terms, term_count,
                                      CCX_MPC_CONSTRAINT_BEAM, group,
                                      node_a, error);
}

/*
 * 完成 STRAIGHT *MPC：前两个节点定义直线，后续每个节点生成两个横向
 * 共线约束方程。
 * state：解析器状态；error：错误对象。
 * 返回值：成功返回 CCX_OK，节点数量、端点退化或依赖冲突错误返回错误码。
 */
static int finish_mpc_straight(CcxParserState *state, CcxError *error)
{
    const CcxModel *model = state->model;
    ccx_int node_a;
    ccx_int node_b;
    const double *xa;
    const double *xb;
    double dvec[3];
    double length;
    double scale;
    int jmax;
    ccx_int p_index;
    ccx_int group;
    CcxMpcTerm terms[10];
    int j;
    int status;

    if (state->mpc_node_count < 3) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,STRAIGHT 至少需要 3 个节点，当前为 %zu 个",
                      state->mpc_node_count);
        return error->code;
    }
    node_a = state->mpc_nodes[0];
    node_b = state->mpc_nodes[1];
    xa = model->nodes[node_a].xyz;
    xb = model->nodes[node_b].xyz;
    for (j = 0; j < 3; ++j) {
        dvec[j] = xb[j] - xa[j];
    }
    length = mpc_norm3(dvec);
    scale = fmax(1.0, fmax(mpc_norm3(xa), mpc_norm3(xb)));
    if (!(length > 1.0e-12 * scale)) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,STRAIGHT 前两个节点重合，直线退化");
        return error->code;
    }
    jmax = 0;
    for (j = 1; j < 3; ++j) {
        if (fabs(dvec[j]) > fabs(dvec[jmax])) {
            jmax = j;
        }
    }
    for (p_index = 2; p_index < (ccx_int)state->mpc_node_count; ++p_index) {
        ccx_int node_p = state->mpc_nodes[p_index];
        const double *xp = model->nodes[node_p].xyz;
        double da[3];
        double db[3];
        int j;

        for (j = 0; j < 3; ++j) {
            da[j] = xp[j] - xa[j];
            db[j] = xp[j] - xb[j];
        }
        if (!(mpc_norm3(da) > 1.0e-12 * scale) ||
            !(mpc_norm3(db) > 1.0e-12 * scale)) {
            ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                          "*MPC,STRAIGHT 约束节点与端点重合导致退化：节点 %"
                          PRId64, model->nodes[node_p].id);
            return error->code;
        }
    }
    for (p_index = 2; p_index < (ccx_int)state->mpc_node_count; ++p_index) {
        int deps[2];
        int dep_count = 0;

        for (j = 0; j < 3; ++j) {
            if (j != jmax) {
                deps[dep_count++] = j;
            }
        }
        for (j = 0; j < dep_count; ++j) {
            status = mpc_check_dependent_conflict(
                model, state->mpc_nodes[p_index], deps[j] + 1, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    status = ccx_model_add_mpc_definition(
        state->model, CCX_MPC_CONSTRAINT_STRAIGHT, state->mpc_label,
        state->mpc_nodes, (ccx_int)state->mpc_node_count, 0.0, jmax,
        &group, error);
    if (status != CCX_OK) {
        return status;
    }
    for (p_index = 2; p_index < (ccx_int)state->mpc_node_count; ++p_index) {
        ccx_int node_p = state->mpc_nodes[p_index];
        const double *xp = model->nodes[node_p].xyz;
        int dep_dir;

        for (dep_dir = 0; dep_dir < 3; ++dep_dir) {
            int other_dir;
            double di;
            double dj;
            double pj_aj;
            double pi_ai;
            int term_count = 0;

            if (dep_dir == jmax) {
                continue;
            }
            other_dir = 0;
            for (j = 0; j < 3; ++j) {
                if (j != jmax && j != dep_dir) {
                    other_dir = j;
                    break;
                }
            }
            (void)other_dir;
            di = xb[jmax] - xa[jmax];
            dj = xb[dep_dir] - xa[dep_dir];
            pj_aj = xp[dep_dir] - xa[dep_dir];
            pi_ai = xp[jmax] - xa[jmax];
            mpc_add_term(terms, &term_count, 10, node_p, dep_dir + 1, di);
            mpc_add_term(terms, &term_count, 10, node_p, jmax + 1, -dj);
            mpc_add_term(terms, &term_count, 10, node_a, dep_dir + 1, -di);
            mpc_add_term(terms, &term_count, 10, node_a, jmax + 1,
                         dj - pj_aj);
            mpc_add_term(terms, &term_count, 10, node_b, jmax + 1, pj_aj);
            mpc_add_term(terms, &term_count, 10, node_b, dep_dir + 1,
                         -pi_ai);
            status = ccx_model_add_mpc_equation(
                state->model, terms, term_count,
                CCX_MPC_CONSTRAINT_STRAIGHT, group, node_p, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    return CCX_OK;
}

/*
 * 完成 PLANE *MPC：前三个节点定义平面，后续每个节点生成一个法向共面约束。
 * state：解析器状态；error：错误对象。
 * 返回值：成功返回 CCX_OK，节点数量、前三点共线或依赖冲突错误返回错误码。
 */
static int finish_mpc_plane(CcxParserState *state, CcxError *error)
{
    const CcxModel *model = state->model;
    ccx_int node_a;
    ccx_int node_b;
    ccx_int node_c;
    const double *xa;
    const double *xb;
    const double *xc;
    double u[3];
    double v[3];
    double nvec[3];
    double scale;
    int jmax;
    ccx_int p_index;
    ccx_int group;
    CcxMpcTerm terms[20];
    int j;
    int d;
    int status;

    if (state->mpc_node_count < 4) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,PLANE 至少需要 4 个节点，当前为 %zu 个",
                      state->mpc_node_count);
        return error->code;
    }
    node_a = state->mpc_nodes[0];
    node_b = state->mpc_nodes[1];
    node_c = state->mpc_nodes[2];
    xa = model->nodes[node_a].xyz;
    xb = model->nodes[node_b].xyz;
    xc = model->nodes[node_c].xyz;
    for (j = 0; j < 3; ++j) {
        u[j] = xa[j] - xc[j];
        v[j] = xb[j] - xc[j];
    }
    mpc_cross(u, v, nvec);
    scale = fmax(1.0, fmax(mpc_norm3(u), mpc_norm3(v)));
    if (!(mpc_norm3(nvec) > 1.0e-12 * scale * scale)) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,PLANE 前三个节点共线或平面退化");
        return error->code;
    }
    jmax = 0;
    for (j = 1; j < 3; ++j) {
        if (fabs(nvec[j]) > fabs(nvec[jmax])) {
            jmax = j;
        }
    }
    for (p_index = 3; p_index < (ccx_int)state->mpc_node_count; ++p_index) {
        status = mpc_check_dependent_conflict(
            model, state->mpc_nodes[p_index], jmax + 1, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    status = ccx_model_add_mpc_definition(
        state->model, CCX_MPC_CONSTRAINT_PLANE, state->mpc_label,
        state->mpc_nodes, (ccx_int)state->mpc_node_count, 0.0, jmax,
        &group, error);
    if (status != CCX_OK) {
        return status;
    }
    for (p_index = 3; p_index < (ccx_int)state->mpc_node_count; ++p_index) {
        ccx_int node_p = state->mpc_nodes[p_index];
        const double *xp = model->nodes[node_p].xyz;
        double rp[3];
        int term_count = 0;

        for (j = 0; j < 3; ++j) {
            rp[j] = xp[j] - xc[j];
        }
        mpc_add_term(terms, &term_count, 20, node_p, jmax + 1,
                     nvec[jmax]);
        for (j = 0; j < 3; ++j) {
            if (j != jmax) {
                mpc_add_term(terms, &term_count, 20, node_p, j + 1,
                             nvec[j]);
            }
        }
        for (d = 0; d < 3; ++d) {
            double e[3] = {0.0, 0.0, 0.0};
            double da[3];
            double db[3];
            double dc[3];
            double coeff;

            e[d] = 1.0;
            mpc_cross(e, v, da);
            mpc_cross(u, e, db);
            dc[0] = -(da[0] + db[0]);
            dc[1] = -(da[1] + db[1]);
            dc[2] = -(da[2] + db[2]);
            coeff = rp[0] * da[0] + rp[1] * da[1] + rp[2] * da[2];
            mpc_add_term(terms, &term_count, 20, node_a, d + 1, coeff);
            coeff = rp[0] * db[0] + rp[1] * db[1] + rp[2] * db[2];
            mpc_add_term(terms, &term_count, 20, node_b, d + 1, coeff);
            coeff = -nvec[d] +
                    rp[0] * dc[0] + rp[1] * dc[1] + rp[2] * dc[2];
            mpc_add_term(terms, &term_count, 20, node_c, d + 1, coeff);
        }
        if (term_count < 2) {
            ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                          "*MPC,PLANE 约束系数退化，无法建立方程");
            return error->code;
        }
        status = ccx_model_add_mpc_equation(
            state->model, terms, term_count, CCX_MPC_CONSTRAINT_PLANE,
            group, node_p, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 处理 *MPC 关键字：校验必须位于所有分析步之前、无选项并开始数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、扰动步或选项错误返回相应错误码。
 */
int handle_mpc(CcxParserState *state, const CcxKeyword *keyword)
{
    if (state->spec->has_step || state->spec->step_count > 0 ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MPC 必须位于所有 *STEP 定义之前");
        return state->error->code;
    }
    if (state->spec->perturbation) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*MPC 不能用于 PERTURBATION 分析步");
        return state->error->code;
    }
    if (keyword->option_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*MPC 不支持选项 %s", keyword->option_name[0]);
        return state->error->code;
    }
    mpc_parser_reset(state);
    state->mpc_line = state->line;
    begin_block(state, BLOCK_MPC);
    return CCX_OK;
}

/*
 * 结束 *MPC 数据块：检查标签与节点数量并分派 BEAM/STRAIGHT/PLANE。
 * state：解析器状态；line：块起始行号。
 * 返回值：成功返回 CCX_OK，空块、未知标签或不支持标签、节点错误返回
 * 相应错误码。
 */
int finish_mpc_block(CcxParserState *state, size_t line)
{
    int status;

    if (state->block_data_count == 0 || !state->mpc_has_label ||
        state->mpc_label[0] == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT,
                      (state->mpc_line != 0) ? state->mpc_line : line,
                      "*MPC 缺少数据行或首行标签");
        mpc_parser_reset(state);
        return state->error->code;
    }
    if (ccx_names_equal(state->mpc_label, "BEAM")) {
        status = finish_mpc_beam(state, state->error);
    } else if (ccx_names_equal(state->mpc_label, "STRAIGHT")) {
        status = finish_mpc_straight(state, state->error);
    } else if (ccx_names_equal(state->mpc_label, "PLANE")) {
        status = finish_mpc_plane(state, state->error);
    } else if (ccx_names_equal(state->mpc_label, "MEANROT") ||
               ccx_names_equal(state->mpc_label, "DIST") ||
               ccx_names_equal(state->mpc_label, "USER") ||
               ccx_names_equal(state->mpc_label, "CYCLIC")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->mpc_line,
                      "*MPC 标签 %s 尚未支持", state->mpc_label);
        status = state->error->code;
    } else {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->mpc_line,
                      "未知 *MPC 标签（尚未支持）：%s", state->mpc_label);
        status = state->error->code;
    }
    mpc_parser_reset(state);
    return status;
}
