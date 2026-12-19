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
 * 计算 MEANROT 平均转角约束在当前节点云位移下的残差与解析梯度。
 * model：模型；cloud_nodes：节点云唯一节点索引数组；nkn：节点云节点数；
 * axis_node：转轴节点索引；u_cloud：长度 3*nkn 的节点云当前总位移；
 * theta：转轴节点自由度 1 当前值；grad：输出长度 3*nkn+1 的梯度（节点云
 * 各节点平移自由度后接转轴自由度）；residual：输出残差；error：错误对象。
 * 返回值：成功返回 CCX_OK，退化、非有限或奇异返回相应错误码。
 */
int nl_mpc_meanrot_eval(const CcxModel *model, const ccx_int *cloud_nodes,
                        ccx_int nkn, ccx_int axis_node,
                        const double *u_cloud, double theta, double *grad,
                        double *residual, CcxError *error)
{
    double aa[3];
    double cgx[3] = {0.0, 0.0, 0.0};
    double cgu[3] = {0.0, 0.0, 0.0};
    double sum_c9[3] = {0.0, 0.0, 0.0};
    double norm;
    double sumsq;
    double stdev_sq;
    double *c9;
    ccx_int i;
    int j;

    if (model == NULL || error == NULL || cloud_nodes == NULL ||
        nkn <= 0 || axis_node < 0 || axis_node >= model->node_count ||
        u_cloud == NULL || grad == NULL || residual == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "MEANROT 约束求值参数无效");
        return error->code;
    }
    for (j = 0; j < 3; ++j) {
        aa[j] = model->nodes[axis_node].xyz[j];
    }
    norm = sqrt(aa[0] * aa[0] + aa[1] * aa[1] + aa[2] * aa[2]);
    if (!(norm >= 1.0e-10)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "MEANROT 转轴向量长度为零或退化");
        return error->code;
    }
    for (j = 0; j < 3; ++j) {
        aa[j] /= norm;
    }
    for (i = 0; i < nkn; ++i) {
        ccx_int node = cloud_nodes[i];

        if (node < 0 || node >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "MEANROT 节点云引用了不存在的节点");
            return error->code;
        }
        for (j = 0; j < 3; ++j) {
            cgx[j] += model->nodes[node].xyz[j];
            cgu[j] += u_cloud[i * 3 + (size_t)j];
        }
    }
    for (j = 0; j < 3; ++j) {
        cgx[j] /= (double)nkn;
        cgu[j] /= (double)nkn;
    }
    sumsq = 0.0;
    for (i = 0; i < nkn; ++i) {
        ccx_int node = cloud_nodes[i];

        for (j = 0; j < 3; ++j) {
            double diff = model->nodes[node].xyz[j] - cgx[j];

            sumsq += diff * diff;
        }
    }
    stdev_sq = sumsq / (double)nkn;
    c9 = (double *)calloc((size_t)nkn * 3, sizeof(*c9));
    if (c9 == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配 MEANROT 梯度工作数组失败");
        return error->code;
    }
    memset(grad, 0, ((size_t)nkn * 3 + 1) * sizeof(*grad));
    *residual = 0.0;
    for (i = 0; i < nkn; ++i) {
        ccx_int node = cloud_nodes[i];
        double pi[3];
        double xi[3];
        double c1dot;
        double c1;
        double c3;
        double c2;
        double cross_px[3];
        double al;
        double one_minus;
        double root;

        for (j = 0; j < 3; ++j) {
            pi[j] = model->nodes[node].xyz[j] - cgx[j];
            xi[j] = u_cloud[i * 3 + (size_t)j] - cgu[j] + pi[j];
        }
        c1dot = pi[0] * aa[0] + pi[1] * aa[1] + pi[2] * aa[2];
        for (j = 0; j < 3; ++j) {
            pi[j] -= c1dot * aa[j];
        }
        c1dot = xi[0] * aa[0] + xi[1] * aa[1] + xi[2] * aa[2];
        for (j = 0; j < 3; ++j) {
            xi[j] -= c1dot * aa[j];
        }
        c1 = pi[0] * pi[0] + pi[1] * pi[1] + pi[2] * pi[2];
        if (c1 < stdev_sq * 1.0e-10) {
            continue;
        }
        c3 = xi[0] * xi[0] + xi[1] * xi[1] + xi[2] * xi[2];
        if (!(c3 > 1.0e-20 * (stdev_sq + 1.0e-30))) {
            free(c9);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "MEANROT 节点云当前投影位置退化");
            return error->code;
        }
        c2 = sqrt(c1 * c3);
        mpc_cross3(pi, xi, cross_px);
        al = (aa[0] * cross_px[0] + aa[1] * cross_px[1] +
              aa[2] * cross_px[2]) / c2;
        if (!isfinite(al) || fabs(al) > 1.0 + 1.0e-12) {
            free(c9);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "MEANROT 平均转角正弦值超出范围");
            return error->code;
        }
        one_minus = 1.0 - al * al;
        if (!(one_minus > 1.0e-20)) {
            free(c9);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "MEANROT 平均转角导数奇异");
            return error->code;
        }
        root = sqrt(one_minus);
        *residual += asin(al);
        for (j = 0; j < 3; ++j) {
            double c4;
            double value;

            if (j == 0) {
                c4 = aa[1] * pi[2] - aa[2] * pi[1];
            } else if (j == 1) {
                c4 = aa[2] * pi[0] - aa[0] * pi[2];
            } else {
                c4 = aa[0] * pi[1] - aa[1] * pi[0];
            }
            value = (c4 / c2 - al * xi[j] / c3) / root;
            c9[i * 3 + (size_t)j] = value;
            sum_c9[j] += value;
        }
    }
    *residual -= (double)nkn * theta;
    for (i = 0; i < nkn; ++i) {
        for (j = 0; j < 3; ++j) {
            grad[i * 3 + (size_t)j] =
                c9[i * 3 + (size_t)j] - sum_c9[j] / (double)nkn;
        }
    }
    grad[(size_t)nkn * 3] = -(double)nkn;
    free(c9);
    return CCX_OK;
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
 * 计算 DIST 单边距离上限约束激活状态下的依赖自由度新位移及切线展开。
 * 约束保持两节点 A、B 当前距离 L 等于上限 d（w = |xA-xB|^2 - d^2 = 0），
 * 以初始距离主导分量方向 j 的节点 A 位移为依赖自由度，按当前构型求
 * 精确分支值并重建对自由方程的切线敏感系数。
 * workspace：求解工作区；equation：DIST 方程；update_expansion：非零时重建
 * 依赖自由度展开式；value_out：输出依赖自由度新总位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，距离上限不可达、主导分量退化或定义无效返回
 * 相应错误码。
 */
static int mpc_eval_dist(CcxNlWorkspace *workspace,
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
    double dx[3];
    double d = group->reference_length;
    double scale;
    double r2;
    double sqrt_r;
    double sign;
    double dep_delta;
    double dep_value;
    double xb_j;
    ccx_int dep_dof;
    int dir;
    int k;
    int status;

    if (group->kind != CCX_MPC_CONSTRAINT_DIST ||
        group->node_indices == NULL || j < 0 || j > 2 ||
        !(d > 0.0) || !isfinite(d)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "DIST *MPC 定义或方程无效");
        return error->code;
    }
    for (dir = 0; dir < 3; ++dir) {
        dx[dir] = mpc_current_coordinate(workspace, node_a, dir) -
                  mpc_current_coordinate(workspace, node_b, dir);
        if (dir != j) {
            dirs[count++] = dir;
        }
    }
    scale = fmax(1.0, d);
    r2 = d * d - dx[dirs[0]] * dx[dirs[0]] -
         dx[dirs[1]] * dx[dirs[1]];
    if (r2 < -1.0e-12 * scale * scale) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "DIST *MPC 当前横向距离超过距离上限，约束不可满足");
        return error->code;
    }
    if (r2 < 0.0) {
        r2 = 0.0;
    }
    sqrt_r = sqrt(r2);
    if (!(sqrt_r > 1.0e-12 * scale)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "DIST *MPC 距离约束主导分量退化");
        return error->code;
    }
    sign = (model->nodes[node_a].xyz[j] -
            model->nodes[node_b].xyz[j] >= 0.0)
               ? 1.0
               : -1.0;
    dep_delta = sign * sqrt_r;
    xb_j = mpc_current_coordinate(workspace, node_b, j);
    dep_value = xb_j + dep_delta - model->nodes[node_a].xyz[j];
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
    for (k = 0; k < 2; ++k) {
        double derivative = -dx[dirs[k]] / dep_delta;

        status = mpc_add_sensitivity(
            workspace, dep_dof, node_a * 6 + dirs[k], derivative, error);
        if (status != CCX_OK) {
            return status;
        }
        status = mpc_add_sensitivity(
            workspace, dep_dof, node_b * 6 + dirs[k], -derivative, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 在当前构型下精确求解 MEANROT 依赖自由度并重建自由方程切线展开。
 * workspace：求解工作区；equation：MEANROT 方程；update_expansion：非零时
 * 重建依赖自由度展开；value_out：输出依赖自由度当前总位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，退化、奇异或内部迭代未收敛返回相应错误码。
 */
static int mpc_eval_meanrot(CcxNlWorkspace *workspace,
                            const CcxMpcEquation *equation,
                            int update_expansion, double *value_out,
                            CcxError *error)
{
    const CcxModel *model = workspace->model;
    const CcxMpcDefinition *definition =
        &model->mpc_definitions[equation->mpc_group];
    ccx_int nkn = definition->node_count;
    const ccx_int *cloud = definition->node_indices;
    ccx_int axis_node = definition->axis_node_index;
    ccx_int dep_node = equation->terms[0].node_index;
    int dep_dof = equation->terms[0].dof - 1;
    ccx_int dep_k = -1;
    double *u_cloud;
    double *grad;
    double theta;
    double trial;
    double residual = 0.0;
    double dep_grad;
    double tol;
    int iteration;
    ccx_int k;
    int d;
    int status;

    if (definition->kind != CCX_MPC_CONSTRAINT_MEANROT ||
        cloud == NULL || nkn <= 0 || dep_dof < 0 || dep_dof > 2 ||
        axis_node < 0 || axis_node >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "MEANROT *MPC 定义或方程无效");
        return error->code;
    }
    for (k = 0; k < nkn; ++k) {
        if (cloud[k] == dep_node) {
            dep_k = k;
            break;
        }
    }
    if (dep_k < 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "MEANROT *MPC 依赖自由度不在节点云中");
        return error->code;
    }
    u_cloud = (double *)malloc((size_t)nkn * 3 * sizeof(*u_cloud));
    grad = (double *)malloc(((size_t)nkn * 3 + 1) * sizeof(*grad));
    if (u_cloud == NULL || grad == NULL) {
        free(u_cloud);
        free(grad);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配 MEANROT 求值数组失败");
        return error->code;
    }
    for (k = 0; k < nkn; ++k) {
        for (d = 0; d < 3; ++d) {
            u_cloud[k * 3 + (ccx_int)d] =
                workspace->u_global[cloud[k] * 6 + (ccx_int)d];
        }
    }
    theta = workspace->u_global[axis_node * 6];
    trial = u_cloud[dep_k * 3 + (ccx_int)dep_dof];
    tol = 1.0e-13 * ((double)nkn * (fabs(theta) + 1.0) + 1.0);
    for (iteration = 0; iteration < 60; ++iteration) {
        u_cloud[dep_k * 3 + (ccx_int)dep_dof] = trial;
        status = nl_mpc_meanrot_eval(model, cloud, nkn, axis_node,
                                     u_cloud, theta, grad, &residual,
                                     error);
        if (status != CCX_OK) {
            free(u_cloud);
            free(grad);
            return status;
        }
        dep_grad = grad[dep_k * 3 + (ccx_int)dep_dof];
        if (!isfinite(dep_grad) || fabs(dep_grad) <= 1.0e-12) {
            free(u_cloud);
            free(grad);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "MEANROT 依赖自由度切线系数退化，无法更新");
            return error->code;
        }
        if (fabs(residual) <= tol) {
            break;
        }
        if (iteration == 59) {
            free(u_cloud);
            free(grad);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "MEANROT 内部平均转角约束迭代未收敛");
            return error->code;
        }
        {
            double delta = -residual / dep_grad;

            if (!isfinite(delta)) {
                free(u_cloud);
                free(grad);
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "MEANROT 内部迭代修正非有限");
                return error->code;
            }
            trial += delta;
        }
    }
    {
        ccx_int dep_global = dep_node * 6 + (ccx_int)dep_dof;

        workspace->u_global[dep_global] = trial;
        *value_out = trial;
        if (update_expansion) {
            workspace->expansions[dep_global].count = 0;
            workspace->expansions[dep_global].fixed_count = 0;
            for (k = 0; k < nkn; ++k) {
                for (d = 0; d < 3; ++d) {
                    ccx_int var = cloud[k] * 6 + (ccx_int)d;

                    if (var == dep_global) {
                        continue;
                    }
                    status = mpc_add_sensitivity(
                        workspace, dep_global, var,
                        -grad[k * 3 + (ccx_int)d] / dep_grad, error);
                    if (status != CCX_OK) {
                        free(u_cloud);
                        free(grad);
                        return status;
                    }
                }
            }
            status = mpc_add_sensitivity(
                workspace, dep_global, axis_node * 6,
                -grad[(size_t)nkn * 3] / dep_grad, error);
            if (status != CCX_OK) {
                free(u_cloud);
                free(grad);
                return status;
            }
        }
    }
    free(u_cloud);
    free(grad);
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
    if (equation->mpc_kind == CCX_MPC_CONSTRAINT_MEANROT) {
        return mpc_eval_meanrot(workspace, equation, update_expansion,
                                value_out, error);
    }
    if (equation->mpc_kind == CCX_MPC_CONSTRAINT_DIST) {
        return mpc_eval_dist(workspace, equation, update_expansion,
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
