/*
 * 输入解析：*MPC 几何约束（BEAM、STRAIGHT、PLANE、MEANROT）源文件。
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
    if (!ccx_names_equal(state->mpc_label, "MEANROT") &&
        !ccx_names_equal(state->mpc_label, "DIST")) {
        for (i = 0; i < state->mpc_node_count; ++i) {
            if (state->mpc_nodes[i] == node_index) {
                ccx_error_set(error, CCX_ERR_INPUT, state->line,
                              "*MPC 节点重复：节点 %" PRId64,
                              state->model->nodes[node_index].id);
                return error->code;
            }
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
 * 检查自由度的节点/方向是否已被已有约束或方程占用（不写错误信息）。
 * model：模型；node_index：节点数组索引；dof：1 到 6 自由度。
 * 返回值：已被 *BOUNDARY 固定或已有方程依赖占用返回 1，否则返回 0。
 */
static int mpc_dof_in_use(const CcxModel *model, ccx_int node_index,
                          int dof)
{
    ccx_int i;

    for (i = 0; i < model->constraint_count; ++i) {
        const CcxConstraint *constraint = &model->constraints[i];

        if (constraint->node_index == node_index &&
            dof >= 1 && dof <= 6 &&
            (constraint->dof_mask &
             (1U << (unsigned int)(dof - 1))) != 0) {
            return 1;
        }
    }
    for (i = 0; i < model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];

        if (equation->terms != NULL && equation->term_count >= 1 &&
            equation->terms[0].node_index == node_index &&
            equation->terms[0].dof == dof) {
            return 1;
        }
    }
    return 0;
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
 * 完成 MEANROT *MPC：节点云每个节点连续重复 3 次，最后一节点坐标定义
 * 转轴方向；按旧程序线性化公式生成节点云平均转动约束方程并选择依赖
 * 自由度。
 * state：解析器状态；error：错误对象。
 * 返回值：成功返回 CCX_OK，节点模式、重复、零轴或退化错误返回错误码。
 */
static int finish_mpc_meanrot(CcxParserState *state, CcxError *error)
{
    const CcxModel *model = state->model;
    size_t total = state->mpc_node_count;
    size_t nkn;
    size_t k;
    size_t i;
    int j;
    ccx_int *cloud_nodes = NULL;
    ccx_int axis_node;
    double aa[3];
    double cgx[3];
    double norm;
    double stdev;
    double sumsq;
    double *coeff = NULL;
    CcxMpcTerm *terms = NULL;
    int term_count = 0;
    ccx_int dep_node = -1;
    int dep_dof = -1;
    size_t dep_index = 0;
    ccx_int group;
    int status;

    if (total < 4 || ((total - 1) % 3) != 0) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,MEANROT 节点数量非法：需要 3*n+1 个节点字段"
                      "（n>=1，节点云每个节点重复 3 次），当前为 %zu 个",
                      total);
        return error->code;
    }
    nkn = (total - 1) / 3;
    cloud_nodes = (ccx_int *)malloc(nkn * sizeof(*cloud_nodes));
    coeff = (double *)calloc(nkn * 3, sizeof(*coeff));
    if (cloud_nodes == NULL || coeff == NULL) {
        free(cloud_nodes);
        free(coeff);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配 MEANROT 节点云数据失败");
        return error->code;
    }
    for (k = 0; k < nkn; ++k) {
        ccx_int a = state->mpc_nodes[3 * k];
        ccx_int b = state->mpc_nodes[3 * k + 1];
        ccx_int c = state->mpc_nodes[3 * k + 2];

        if (a != b || b != c) {
            ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                          "*MPC,MEANROT 节点云每个节点必须连续重复 3 次："
                          "节点 %" PRId64 " 的重复模式无效",
                          model->nodes[a].id);
            free(cloud_nodes);
            free(coeff);
            return error->code;
        }
        cloud_nodes[k] = a;
        for (i = 0; i < k; ++i) {
            if (cloud_nodes[i] == a) {
                ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                              "*MPC,MEANROT 节点云存在重复节点：节点 %" PRId64,
                              model->nodes[a].id);
                free(cloud_nodes);
                free(coeff);
                return error->code;
            }
        }
    }
    axis_node = state->mpc_nodes[total - 1];
    for (k = 0; k < nkn; ++k) {
        if (cloud_nodes[k] == axis_node) {
            ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                          "*MPC,MEANROT 转轴节点不能同时属于节点云：节点 %"
                          PRId64, model->nodes[axis_node].id);
            free(cloud_nodes);
            free(coeff);
            return error->code;
        }
    }
    for (j = 0; j < 3; ++j) {
        aa[j] = model->nodes[axis_node].xyz[j];
    }
    norm = sqrt(aa[0] * aa[0] + aa[1] * aa[1] + aa[2] * aa[2]);
    if (!(norm >= 1.0e-10)) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,MEANROT 转轴向量长度为零或退化（节点 %" PRId64
                      "）", model->nodes[axis_node].id);
        free(cloud_nodes);
        free(coeff);
        return error->code;
    }
    for (j = 0; j < 3; ++j) {
        aa[j] /= norm;
        cgx[j] = 0.0;
    }
    for (k = 0; k < nkn; ++k) {
        for (j = 0; j < 3; ++j) {
            cgx[j] += model->nodes[cloud_nodes[k]].xyz[j];
        }
    }
    for (j = 0; j < 3; ++j) {
        cgx[j] /= (double)nkn;
    }
    sumsq = 0.0;
    for (k = 0; k < nkn; ++k) {
        for (j = 0; j < 3; ++j) {
            double diff = model->nodes[cloud_nodes[k]].xyz[j] - cgx[j];

            sumsq += diff * diff;
        }
    }
    stdev = sqrt(sumsq / (double)nkn);
    for (i = 0; i < nkn; ++i) {
        double pi[3];
        double c1dot;
        double c1;

        for (j = 0; j < 3; ++j) {
            pi[j] = model->nodes[cloud_nodes[i]].xyz[j] - cgx[j];
        }
        c1dot = pi[0] * aa[0] + pi[1] * aa[1] + pi[2] * aa[2];
        for (j = 0; j < 3; ++j) {
            pi[j] -= c1dot * aa[j];
        }
        c1 = pi[0] * pi[0] + pi[1] * pi[1] + pi[2] * pi[2];
        if (c1 < stdev * 1.0e-10) {
            continue;
        }
        for (j = 0; j < 3; ++j) {
            double c4;
            double c9;
            size_t other;

            if (j == 0) {
                c4 = aa[1] * pi[2] - aa[2] * pi[1];
            } else if (j == 1) {
                c4 = aa[2] * pi[0] - aa[0] * pi[2];
            } else {
                c4 = aa[0] * pi[1] - aa[1] * pi[0];
            }
            c9 = c4 / c1;
            for (other = 0; other < nkn; ++other) {
                double c10 = (other == i)
                                 ? c9 * (1.0 - 1.0 / (double)nkn)
                                 : -c9 / (double)nkn;
                coeff[other * 3 + (size_t)j] += c10;
            }
        }
    }
    for (k = 0; k < nkn && dep_node < 0; ++k) {
        for (j = 0; j < 3; ++j) {
            double value = coeff[k * 3 + (size_t)j];

            if (fabs(value) > 1.0e-5 &&
                !mpc_dof_in_use(model, cloud_nodes[k], j + 1)) {
                dep_node = cloud_nodes[k];
                dep_dof = j + 1;
                dep_index = k;
                break;
            }
        }
    }
    if (dep_node < 0) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,MEANROT 无法选择依赖自由度：约束系数全部退化或"
                      "候选自由度均已被固定/占用");
        free(cloud_nodes);
        free(coeff);
        return error->code;
    }
    terms = (CcxMpcTerm *)calloc(nkn * 3 + 1, sizeof(*terms));
    if (terms == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配 MEANROT 方程项失败");
        free(cloud_nodes);
        free(coeff);
        return error->code;
    }
    terms[term_count].node_index = dep_node;
    terms[term_count].dof = dep_dof;
    terms[term_count].coefficient = coeff[dep_index * 3 + (size_t)(dep_dof - 1)];
    ++term_count;
    for (k = 0; k < nkn; ++k) {
        for (j = 0; j < 3; ++j) {
            double value = coeff[k * 3 + (size_t)j];

            if (value == 0.0 || (cloud_nodes[k] == dep_node && j + 1 == dep_dof)) {
                continue;
            }
            terms[term_count].node_index = cloud_nodes[k];
            terms[term_count].dof = j + 1;
            terms[term_count].coefficient = value;
            ++term_count;
        }
    }
    terms[term_count].node_index = axis_node;
    terms[term_count].dof = 1;
    terms[term_count].coefficient = -(double)nkn;
    ++term_count;
    status = ccx_model_add_mpc_meanrot_definition(
        state->model, state->mpc_label, cloud_nodes, (ccx_int)nkn,
        axis_node, &group, error);
    if (status == CCX_OK) {
        status = ccx_model_add_mpc_equation(
            state->model, terms, term_count, CCX_MPC_CONSTRAINT_MEANROT,
            group, dep_node, error);
    }
    free(cloud_nodes);
    free(coeff);
    free(terms);
    return status;
}

/*
 * 完成 DIST *MPC：校验前三个字段为重复节点 A、随后三个为重复节点 B、
 * 最后为虚拟节点 C，按节点 C 的第一坐标绝对值确定距离上限 d，并以
 * 节点 A 沿初始距离主导方向的分量作为依赖自由度生成初始线性化方程。
 * state：解析器状态；error：错误对象。
 * 返回值：成功返回 CCX_OK；节点重复模式、虚拟节点、距离上限或已有 MPC
 * 组合错误返回相应错误码。
 */
static int finish_mpc_dist(CcxParserState *state, CcxError *error)
{
    const CcxModel *model = state->model;
    ccx_int node_a;
    ccx_int node_b;
    ccx_int node_c;
    const double *xa;
    const double *xb;
    double delta[3];
    double length;
    double scale;
    double limit;
    int jmax = 0;
    int j;
    ccx_int definition_index;
    ccx_int group;
    CcxMpcTerm terms[6];
    int term_index = 0;
    int status;

    if (state->mpc_node_count != 7) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,DIST 需要 7 个节点字段"
                      "（A,A,A,B,B,B,C），当前为 %zu 个",
                      state->mpc_node_count);
        return error->code;
    }
    if (state->mpc_nodes[0] != state->mpc_nodes[1] ||
        state->mpc_nodes[0] != state->mpc_nodes[2] ||
        state->mpc_nodes[3] != state->mpc_nodes[4] ||
        state->mpc_nodes[3] != state->mpc_nodes[5]) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,DIST 节点重复模式非法：需要 A,A,A,B,B,B,C");
        return error->code;
    }
    node_a = state->mpc_nodes[0];
    node_b = state->mpc_nodes[3];
    node_c = state->mpc_nodes[6];
    if (node_a == node_b) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,DIST 节点 A 与节点 B 不能相同");
        return error->code;
    }
    if (node_c == node_a || node_c == node_b) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,DIST 虚拟节点 C 不能与 A 或 B 相同");
        return error->code;
    }
    xa = model->nodes[node_a].xyz;
    xb = model->nodes[node_b].xyz;
    for (j = 0; j < 3; ++j) {
        delta[j] = xa[j] - xb[j];
    }
    length = mpc_norm3(delta);
    scale = fmax(1.0, fmax(mpc_norm3(xa), mpc_norm3(xb)));
    if (!(length > 1.0e-12 * scale)) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,DIST 两节点初始距离为零或退化");
        return error->code;
    }
    limit = fabs(model->nodes[node_c].xyz[0]);
    if (!(limit > 0.0) || !isfinite(limit)) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,DIST 虚拟节点 C 的第一坐标必须为非零距离上限");
        return error->code;
    }
    for (j = 1; j < 3; ++j) {
        if (fabs(delta[j]) > fabs(delta[jmax])) {
            jmax = j;
        }
    }
    if (!(fabs(delta[jmax]) > 1.0e-12 * scale)) {
        ccx_error_set(error, CCX_ERR_INPUT, state->mpc_line,
                      "*MPC,DIST 初始距离主导分量退化");
        return error->code;
    }
    if (model->mpc_definition_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, state->mpc_line,
                      "*MPC,DIST 仅支持单一定义且不能与其他 *MPC 组合");
        return error->code;
    }
    terms[term_index].node_index = node_a;
    terms[term_index].dof = jmax + 1;
    terms[term_index].coefficient = 2.0 * delta[jmax];
    ++term_index;
    for (j = 0; j < 3; ++j) {
        if (j == jmax) {
            continue;
        }
        terms[term_index].node_index = node_a;
        terms[term_index].dof = j + 1;
        terms[term_index].coefficient = 2.0 * delta[j];
        ++term_index;
    }
    for (j = 0; j < 3; ++j) {
        terms[term_index].node_index = node_b;
        terms[term_index].dof = j + 1;
        terms[term_index].coefficient = -2.0 * delta[j];
        ++term_index;
    }
    status = ccx_model_add_mpc_definition(
        state->model, CCX_MPC_CONSTRAINT_DIST, state->mpc_label,
        (const ccx_int[]){node_a, node_b, node_c}, 3, limit, jmax,
        &group, error);
    if (status != CCX_OK) {
        return status;
    }
    definition_index = group;
    state->model->mpc_definitions[definition_index].axis_node_index = node_c;
    return ccx_model_add_mpc_equation(
        state->model, terms, term_index, CCX_MPC_CONSTRAINT_DIST, group,
        node_a, error);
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
    ccx_int definition_index;

    if (state->block_data_count == 0 || !state->mpc_has_label ||
        state->mpc_label[0] == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT,
                      (state->mpc_line != 0) ? state->mpc_line : line,
                      "*MPC 缺少数据行或首行标签");
        mpc_parser_reset(state);
        return state->error->code;
    }
    if (!ccx_names_equal(state->mpc_label, "DIST")) {
        for (definition_index = 0;
             definition_index < state->model->mpc_definition_count;
             ++definition_index) {
            if (state->model->mpc_definitions[definition_index].kind ==
                CCX_MPC_CONSTRAINT_DIST) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->mpc_line,
                              "DIST *MPC 不支持与其他 *MPC 组合");
                mpc_parser_reset(state);
                return state->error->code;
            }
        }
    }
    if (ccx_names_equal(state->mpc_label, "BEAM")) {
        status = finish_mpc_beam(state, state->error);
    } else if (ccx_names_equal(state->mpc_label, "STRAIGHT")) {
        status = finish_mpc_straight(state, state->error);
    } else if (ccx_names_equal(state->mpc_label, "PLANE")) {
        status = finish_mpc_plane(state, state->error);
    } else if (ccx_names_equal(state->mpc_label, "MEANROT")) {
        status = finish_mpc_meanrot(state, state->error);
    } else if (ccx_names_equal(state->mpc_label, "DIST")) {
        status = finish_mpc_dist(state, state->error);
    } else if (ccx_names_equal(state->mpc_label, "USER") ||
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
