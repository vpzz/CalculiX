/*
 * 几何非线性静力分析：*MPC 几何约束 BEAM/STRAIGHT/PLANE 更新源文件。
 * 在当前总位移构型下精确求解依赖平移自由度，并重建其对自由方程的切线展开。
 */

#include "nlgeom_internal.h"

/*
 * 向非线性依赖自由度展开式累加一个自由方程系数。
 * expansion：目标展开式；index：自由方程索引；coefficient：系数；
 * error：错误对象。返回值：成功返回 CCX_OK，内存不足返回错误码。
 */
static int mpc_expansion_add(NlDofExpansion *expansion, ccx_int index,
                             double coefficient, CcxError *error)
{
    int i;
    NlDofTerm *new_terms;
    int new_capacity;

    if (coefficient == 0.0) {
        return CCX_OK;
    }
    for (i = 0; i < expansion->count; ++i) {
        if (expansion->terms[i].index == index) {
            expansion->terms[i].coefficient += coefficient;
            return CCX_OK;
        }
    }
    if (expansion->count == expansion->capacity) {
        new_capacity = (expansion->capacity == 0)
                           ? 4
                           : expansion->capacity * 2;
        new_terms = (NlDofTerm *)realloc(
            expansion->terms, (size_t)new_capacity * sizeof(*new_terms));
        if (new_terms == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配几何 MPC 切线展开项失败");
            return error->code;
        }
        expansion->terms = new_terms;
        expansion->capacity = new_capacity;
    }
    expansion->terms[expansion->count].index = index;
    expansion->terms[expansion->count].coefficient = coefficient;
    ++expansion->count;
    return CCX_OK;
}

/*
 * 把依赖自由度对某个整体自由度的偏导经该自由度的展开映射累加到目标
 * 依赖自由度的自由方程展开式中。固定自由度偏导不进入自由方程；若变量
 * 本身是其他方程依赖自由度则沿其当前自由方程展开系数传递。
 * workspace：求解工作区；target_dof：被更新的依赖自由度；var_dof：偏导
 * 对应的整体自由度；coefficient：偏导系数；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int mpc_add_sensitivity(CcxNlWorkspace *workspace, ccx_int target_dof,
                               ccx_int var_dof, double coefficient,
                               CcxError *error)
{
    NlDofExpansion *target;
    const NlDofExpansion *source;
    int i;

    if (coefficient == 0.0 || var_dof == target_dof) {
        return CCX_OK;
    }
    if (var_dof < 0 ||
        (size_t)var_dof >= workspace->global_dof_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "几何 MPC 切线引用无效自由度");
        return error->code;
    }
    target = &workspace->expansions[target_dof];
    if (workspace->free_index[var_dof] != CCX_INDEX_NONE) {
        return mpc_expansion_add(target, workspace->free_index[var_dof],
                                 coefficient, error);
    }
    if (workspace->fixed[var_dof] || !workspace->active[var_dof]) {
        return CCX_OK;
    }
    source = &workspace->expansions[var_dof];
    for (i = 0; i < source->count; ++i) {
        int status = mpc_expansion_add(
            target, source->terms[i].index,
            coefficient * source->terms[i].coefficient, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 读取节点某整体坐标分量的当前位置 X+u。
 * workspace：求解工作区；node：节点数组索引；dir：0 到 2 的坐标方向。
 * 返回值：当前坐标值。
 */
static double mpc_current_coordinate(const CcxNlWorkspace *workspace,
                                     ccx_int node, int dir)
{
    return workspace->model->nodes[node].xyz[dir] +
           workspace->u_global[(size_t)node * 6 + (size_t)dir];
}

/*
 * 计算三点叉乘积。
 * a、b：输入向量；out：输出 a 叉乘 b。
 */
static void mpc_cross3(const double a[3], const double b[3], double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

/*
 * 计算 BEAM 依赖自由度新位移及切线系数。
 * workspace：求解工作区；equation：几何 MPC 方程；update_expansion：非零时
 * 重建依赖自由度展开式；value_out：输出依赖自由度新总位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，距离不可满足、依赖方向变化或退化返回错误码。
 */
static int mpc_eval_beam(CcxNlWorkspace *workspace,
                         const CcxMpcEquation *equation,
                         int update_expansion, double *value_out,
                         CcxError *error)
{
    const CcxModel *model = workspace->model;
    const CcxMpcDefinition *group =
        &model->mpc_definitions[equation->mpc_group];
    ccx_int node_a = group->node_indices[0];
    ccx_int node_b = group->node_indices[1];
    int j = group->jmax;
    int dirs[2];
    int count = 0;
    double xa[3];
    double xb[3];
    double dx[3];
    double length0 = group->reference_length;
    double scale;
    double r2;
    double sqrt_r;
    double sign;
    double dep_value;
    double dep_delta;
    ccx_int dep_dof;
    int d;
    int status;

    (void)equation;
    for (d = 0; d < 3; ++d) {
        xa[d] = mpc_current_coordinate(workspace, node_a, d);
        xb[d] = mpc_current_coordinate(workspace, node_b, d);
        dx[d] = xa[d] - xb[d];
    }
    for (d = 0; d < 3; ++d) {
        if (d != j) {
            dirs[count++] = d;
        }
    }
    {
        int max_dir = 0;

        for (d = 1; d < 3; ++d) {
            if (fabs(dx[d]) > fabs(dx[max_dir])) {
                max_dir = d;
            }
        }
        if (max_dir != j) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "BEAM *MPC 依赖方向需由 %d 切换为 %d，本实现不支持"
                          "动态切换依赖自由度", j + 1, max_dir + 1);
            return error->code;
        }
    }
    scale = fmax(1.0, length0);
    r2 = length0 * length0 - dx[dirs[0]] * dx[dirs[0]] -
         dx[dirs[1]] * dx[dirs[1]];
    if (r2 < -1.0e-12 * scale * scale) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "BEAM *MPC 在当前构型下无法满足初始距离");
        return error->code;
    }
    if (r2 < 0.0) {
        r2 = 0.0;
    }
    sqrt_r = sqrt(r2);
    if (!(sqrt_r > 1.0e-12 * scale)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "BEAM *MPC 依赖方向坐标差退化");
        return error->code;
    }
    sign = (model->nodes[node_a].xyz[j] -
            model->nodes[node_b].xyz[j] >= 0.0)
               ? 1.0
               : -1.0;
    dep_delta = sign * sqrt_r;
    dep_value = xb[j] + dep_delta -
                model->nodes[node_a].xyz[j];
    dep_dof = node_a * 6 + j;
    *value_out = dep_value;
    if (!update_expansion) {
        return CCX_OK;
    }
    workspace->expansions[dep_dof].count = 0;
    workspace->expansions[dep_dof].fixed_count = 0;
    status = mpc_add_sensitivity(workspace, dep_dof, node_b * 6 + j, 1.0,
                                 error);
    if (status != CCX_OK) {
        return status;
    }
    for (d = 0; d < 2; ++d) {
        int k = dirs[d];
        double derivative = -dx[k] / dep_delta;

        status = mpc_add_sensitivity(
            workspace, dep_dof, node_a * 6 + k, derivative, error);
        if (status != CCX_OK) {
            return status;
        }
        status = mpc_add_sensitivity(
            workspace, dep_dof, node_b * 6 + k, -derivative, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 计算 STRAIGHT 单个依赖自由度新位移及切线系数。
 * workspace：求解工作区；equation：几何 MPC 方程；update_expansion：非零时
 * 重建依赖自由度展开式；value_out：输出依赖自由度新总位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，直线方向退化或内存错误返回相应错误码。
 */
static int mpc_eval_straight(CcxNlWorkspace *workspace,
                             const CcxMpcEquation *equation,
                             int update_expansion, double *value_out,
                             CcxError *error)
{
    const CcxModel *model = workspace->model;
    const CcxMpcDefinition *group =
        &model->mpc_definitions[equation->mpc_group];
    ccx_int node_a = group->node_indices[0];
    ccx_int node_b = group->node_indices[1];
    ccx_int node_p = equation->mpc_target_node;
    int i = group->jmax;
    int j = equation->terms[0].dof - 1;
    double xa[3];
    double xb[3];
    double xp[3];
    double denom;
    double t;
    double delta_j;
    double new_pj;
    double scale;
    ccx_int dep_dof;
    int d;
    int status;

    for (d = 0; d < 3; ++d) {
        xa[d] = mpc_current_coordinate(workspace, node_a, d);
        xb[d] = mpc_current_coordinate(workspace, node_b, d);
        xp[d] = mpc_current_coordinate(workspace, node_p, d);
    }
    scale = fmax(1.0, fmax(fabs(xa[i]), fabs(xb[i])));
    denom = xb[i] - xa[i];
    if (!(fabs(denom) > 1.0e-12 * scale)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "STRAIGHT *MPC 直线主导方向坐标差退化");
        return error->code;
    }
    t = (xp[i] - xa[i]) / denom;
    delta_j = xb[j] - xa[j];
    new_pj = xa[j] + t * delta_j;
    dep_dof = node_p * 6 + j;
    *value_out = new_pj - model->nodes[node_p].xyz[j];
    if (!update_expansion) {
        return CCX_OK;
    }
    workspace->expansions[dep_dof].count = 0;
    workspace->expansions[dep_dof].fixed_count = 0;
    status = mpc_add_sensitivity(
        workspace, dep_dof, node_p * 6 + i, delta_j / denom, error);
    if (status != CCX_OK) {
        return status;
    }
    status = mpc_add_sensitivity(
        workspace, dep_dof, node_a * 6 + i,
        ((xp[i] - xb[i]) / (denom * denom)) * delta_j, error);
    if (status != CCX_OK) {
        return status;
    }
    status = mpc_add_sensitivity(
        workspace, dep_dof, node_b * 6 + i,
        (-t / denom) * delta_j, error);
    if (status != CCX_OK) {
        return status;
    }
    status = mpc_add_sensitivity(
        workspace, dep_dof, node_b * 6 + j, t, error);
    if (status != CCX_OK) {
        return status;
    }
    status = mpc_add_sensitivity(
        workspace, dep_dof, node_a * 6 + j, 1.0 - t, error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;
}

/*
 * 计算 PLANE 依赖自由度新位移及切线系数。
 * workspace：求解工作区；equation：几何 MPC 方程；update_expansion：非零时
 * 重建依赖自由度展开式；value_out：输出依赖自由度新总位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，平面法向退化或内存错误返回相应错误码。
 */
static int mpc_eval_plane(CcxNlWorkspace *workspace,
                          const CcxMpcEquation *equation,
                          int update_expansion, double *value_out,
                          CcxError *error)
{
    const CcxModel *model = workspace->model;
    const CcxMpcDefinition *group =
        &model->mpc_definitions[equation->mpc_group];
    ccx_int node_a = group->node_indices[0];
    ccx_int node_b = group->node_indices[1];
    ccx_int node_c = group->node_indices[2];
    ccx_int node_p = equation->mpc_target_node;
    int jmax = group->jmax;
    int dirs[2];
    double xa[3];
    double xb[3];
    double xc[3];
    double xp[3];
    double uvec[3];
    double vvec[3];
    double nvec[3];
    double rp[3];
    double s_val;
    double scale;
    double max_n;
    double new_pj;
    ccx_int dep_dof;
    int d;
    int k;
    int status;

    for (d = 0; d < 3; ++d) {
        xa[d] = mpc_current_coordinate(workspace, node_a, d);
        xb[d] = mpc_current_coordinate(workspace, node_b, d);
        xc[d] = mpc_current_coordinate(workspace, node_c, d);
        xp[d] = mpc_current_coordinate(workspace, node_p, d);
        uvec[d] = xa[d] - xc[d];
        vvec[d] = xb[d] - xc[d];
        rp[d] = xp[d] - xc[d];
    }
    mpc_cross3(uvec, vvec, nvec);
    scale = fmax(1.0, fmax(sqrt(uvec[0] * uvec[0] + uvec[1] * uvec[1] +
                               uvec[2] * uvec[2]),
                           sqrt(vvec[0] * vvec[0] + vvec[1] * vvec[1] +
                                vvec[2] * vvec[2])));
    max_n = fmax(fabs(nvec[0]), fmax(fabs(nvec[1]), fabs(nvec[2])));
    if (!(max_n > 1.0e-12 * scale * scale)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "PLANE *MPC 平面三点共线或法向退化");
        return error->code;
    }
    if (!(fabs(nvec[jmax]) > 1.0e-10 * max_n)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "PLANE *MPC 依赖法向分量退化，需要切换依赖自由度");
        return error->code;
    }
    {
        int count = 0;
        for (d = 0; d < 3; ++d) {
            if (d != jmax) {
                dirs[count++] = d;
            }
        }
    }
    s_val = rp[dirs[0]] * nvec[dirs[0]] + rp[dirs[1]] * nvec[dirs[1]];
    new_pj = xc[jmax] - s_val / nvec[jmax];
    dep_dof = node_p * 6 + jmax;
    *value_out = new_pj - model->nodes[node_p].xyz[jmax];
    if (!update_expansion) {
        return CCX_OK;
    }
    workspace->expansions[dep_dof].count = 0;
    workspace->expansions[dep_dof].fixed_count = 0;
    for (d = 0; d < 2; ++d) {
        int dir = dirs[d];
        status = mpc_add_sensitivity(
            workspace, dep_dof, node_p * 6 + dir,
            -nvec[dir] / nvec[jmax], error);
        if (status != CCX_OK) {
            return status;
        }
    }
    for (d = 0; d < 3; ++d) {
        ccx_int nodes[3];
        int nidx;
        double e[3] = {0.0, 0.0, 0.0};

        nodes[0] = node_a;
        nodes[1] = node_b;
        nodes[2] = node_c;
        e[d] = 1.0;
        for (nidx = 0; nidx < 3; ++nidx) {
            double dn[3];
            double da[3];
            double db[3];
            double drs[2];
            double ds;
            double direct;
            double derivative;
            int q;

            if (nidx == 0) {
                mpc_cross3(e, vvec, dn);
            } else if (nidx == 1) {
                mpc_cross3(uvec, e, dn);
            } else {
                mpc_cross3(e, vvec, da);
                mpc_cross3(uvec, e, db);
                for (q = 0; q < 3; ++q) {
                    dn[q] = -(da[q] + db[q]);
                }
            }
            drs[0] = 0.0;
            drs[1] = 0.0;
            if (nidx == 2) {
                if (d == dirs[0]) {
                    drs[0] = -1.0;
                } else if (d == dirs[1]) {
                    drs[1] = -1.0;
                }
            }
            ds = drs[0] * nvec[dirs[0]] + drs[1] * nvec[dirs[1]] +
                 rp[dirs[0]] * dn[dirs[0]] + rp[dirs[1]] * dn[dirs[1]];
            direct = (nidx == 2 && d == jmax) ? 1.0 : 0.0;
            derivative =
                direct - (ds * nvec[jmax] - s_val * dn[jmax]) /
                             (nvec[jmax] * nvec[jmax]);
            status = mpc_add_sensitivity(
                workspace, dep_dof, nodes[nidx] * 6 + d,
                derivative, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    (void)k;
    return CCX_OK;
}

/*
 * 计算一条几何 MPC 方程在当前位置的依赖值和可选切线展开。
 * workspace：求解工作区；equation：几何 MPC 方程；update_expansion：非零时
 * 重建依赖自由度展开式；value_out：输出依赖自由度新总位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，未知类型或几何退化返回相应错误码。
 */
static int mpc_eval_equation(CcxNlWorkspace *workspace,
                             const CcxMpcEquation *equation,
                             int update_expansion, double *value_out,
                             CcxError *error)
{
    if (equation->mpc_kind == CCX_MPC_CONSTRAINT_BEAM) {
        return mpc_eval_beam(workspace, equation, update_expansion,
                             value_out, error);
    }
    if (equation->mpc_kind == CCX_MPC_CONSTRAINT_STRAIGHT) {
        return mpc_eval_straight(workspace, equation, update_expansion,
                                 value_out, error);
    }
    if (equation->mpc_kind == CCX_MPC_CONSTRAINT_PLANE) {
        return mpc_eval_plane(workspace, equation, update_expansion,
                              value_out, error);
    }
    ccx_error_set(error, CCX_ERR_MODEL, 0,
                  "几何 *MPC 方程类型无效");
    return error->code;
}

/*
 * 在当前构型下更新全部 BEAM/STRAIGHT/PLANE 几何 MPC 依赖自由度值，
 * 并重建其相对于自由方程的切线展开系数。
 * workspace：求解工作区；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何退化、依赖方向变化或未收敛返回错误码。
 */
int nl_mpc_update_dependents(CcxNlWorkspace *workspace, CcxError *error)
{
    const CcxModel *model = workspace->model;
    ccx_int pass;
    size_t i;
    int status;

    if (model->mpc_definition_count <= 0) {
        return CCX_OK;
    }
    for (pass = 0; pass < 20; ++pass) {
        double max_change = 0.0;
        double max_value = 1.0;

        for (i = 0; i < (size_t)model->equation_count; ++i) {
            const CcxMpcEquation *equation = &model->equations[i];
            double value;
            ccx_int dep_dof;
            double old_value;
            double change;

            if (equation->mpc_kind == CCX_MPC_CONSTRAINT_NONE) {
                continue;
            }
            status = mpc_eval_equation(workspace, equation, 0, &value,
                                       error);
            if (status != CCX_OK) {
                return status;
            }
            dep_dof = equation->terms[0].node_index * 6 +
                      (equation->terms[0].dof - 1);
            old_value = workspace->u_global[dep_dof];
            change = fabs(value - old_value);
            if (change > max_change) {
                max_change = change;
            }
            if (fabs(value) > max_value) {
                max_value = fabs(value);
            }
            workspace->u_global[dep_dof] = value;
        }
        if (pass > 0 && max_change <= 1.0e-13 * max_value) {
            break;
        }
        if (pass == 19) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "几何 *MPC 依赖更新未收敛");
            return error->code;
        }
    }
    for (pass = 0; pass < 3; ++pass) {
        for (i = 0; i < (size_t)model->equation_count; ++i) {
            const CcxMpcEquation *equation = &model->equations[i];
            double value;

            if (equation->mpc_kind == CCX_MPC_CONSTRAINT_NONE) {
                continue;
            }
            status = mpc_eval_equation(workspace, equation, 1, &value,
                                       error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    return CCX_OK;
}
