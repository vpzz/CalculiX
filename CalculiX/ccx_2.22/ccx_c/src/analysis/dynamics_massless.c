/*
 * 显式动力学质量less接触（*CONTACT PAIR,TYPE=MASSLESS）求解模块。
 * 按旧程序 massless 显式算法：接触从/主节点自由度由当前切线刚度
 * 静力凝聚，其余自由度采用一致质量矩阵与速度更新，接触力由速度级
 * 互补问题（含库仑摩擦）求解。
 */

#include "dynamics_internal.h"
#include "nlgeom_internal.h"

/*
 * 单条从节点接触记录。
 * node_index 为从节点数组索引；pair_index 为所属接触对缓存索引。
 */
typedef struct MasslessSlave {
    ccx_int node_index;
    int pair_index;
    double clearance;
} MasslessSlave;

/*
 * 质量less接触对缓存。
 * 保存从面、主面与相互作用的只读引用。
 */
typedef struct MasslessPair {
    const CcxSurface *slave_surface;
    const CcxSurface *master_surface;
    const CcxSurfaceInteraction *interaction;
} MasslessPair;

/*
 * 显式质量less接触求解上下文。
 * 保存接触自由度映射、Wb 矩阵、一致质量约化矩阵、单元缓存与工作数组。
 */
typedef struct MasslessContext {
    const CcxModel *model;
    const CcxAnalysisSpec *spec;
    CcxDynamicSystem *system;
    int pair_count;
    MasslessPair *pairs;
    ccx_int slave_count;
    MasslessSlave *slaves;
    ccx_int b_count;
    ccx_int *b_free;
    ccx_int *b_global;
    int *b_pos;
    ccx_int i_count;
    ccx_int *i_free;
    int *i_pos;
    int nloc;
    double *wb;
    double *aloc;
    double *kbb;
    double *kbb_lu;
    int *kbb_piv;
    double *mii;
    double *mii_lu;
    int *mii_piv;
    double *wcol;
    double *ub_free;
    double *ub_old;
    double *qb;
    double *rhs_b;
    double *alg;
    double *gmat;
    double *cvec;
    double *lam;
    double *lam_new;
    double *rvec;
    double *d_free;
    double *u_global;
    double *u_work;
    double *v_work;
    double *f_free;
    double *ku;
    double *kd;
    double *vec_sol;
    double *i_rhs;
    double *v_new;
    double *a_new;
    CcxSolverEntry *tangent;
    size_t tangent_count;
    size_t tangent_capacity;
    CcxNlElementCache *caches;
    size_t cache_count;
    int has_nlgeom;
    double *local_u;
    double *local_f;
    double *local_k;
    double *ref_load;
    double *fol_load;
    ccx_int *global_dof;
} MasslessContext;

/*
 * 稠密矩阵 LU 分解（部分选主元）。
 * a：按行主序存储的 n*n 矩阵，原地被分解；n：阶数；piv：长度 n 的主元行记录。
 * 返回值：成功返回 CCX_OK；奇异或非有限返回 CCX_ERR_SOLVER。
 */
static int massless_dense_factor(double *a, int n, int *piv, CcxError *error)
{
    int k;
    int i;
    int j;

    for (k = 0; k < n; ++k) {
        int p = k;
        double best = fabs(a[(size_t)k * (size_t)n + (size_t)k]);
        double pivot;

        for (i = k + 1; i < n; ++i) {
            double value = fabs(a[(size_t)i * (size_t)n + (size_t)k]);

            if (value > best) {
                best = value;
                p = i;
            }
        }
        if (!(best > 0.0) || !isfinite(best)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "显式质量less接触矩阵奇异或无效");
            return error->code;
        }
        piv[k] = p;
        if (p != k) {
            for (j = 0; j < n; ++j) {
                double tmp = a[(size_t)k * (size_t)n + (size_t)j];

                a[(size_t)k * (size_t)n + (size_t)j] =
                    a[(size_t)p * (size_t)n + (size_t)j];
                a[(size_t)p * (size_t)n + (size_t)j] = tmp;
            }
        }
        pivot = a[(size_t)k * (size_t)n + (size_t)k];
        if (!isfinite(pivot) || pivot == 0.0) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "显式质量less接触矩阵主元无效");
            return error->code;
        }
        for (i = k + 1; i < n; ++i) {
            double factor = a[(size_t)i * (size_t)n + (size_t)k] / pivot;

            a[(size_t)i * (size_t)n + (size_t)k] = factor;
            for (j = k + 1; j < n; ++j) {
                a[(size_t)i * (size_t)n + (size_t)j] -=
                    factor * a[(size_t)k * (size_t)n + (size_t)j];
            }
        }
    }
    return CCX_OK;
}

/*
 * 利用已分解 LU 矩阵求解线性方程组。
 * lu：factor 输出矩阵；piv：主元记录；n：阶数；rhs：右端向量；
 * x：输出解向量，允许与 rhs 相同但内部先复制到 x。
 */
static void massless_dense_solve(const double *lu, const int *piv, int n,
                                 const double *rhs, double *x)
{
    int i;
    int j;

    for (i = 0; i < n; ++i) {
        x[i] = rhs[i];
    }
    for (i = 0; i < n; ++i) {
        if (piv[i] != i) {
            double tmp = x[i];

            x[i] = x[piv[i]];
            x[piv[i]] = tmp;
        }
    }
    for (i = 1; i < n; ++i) {
        double sum = x[i];

        for (j = 0; j < i; ++j) {
            sum -= lu[(size_t)i * (size_t)n + (size_t)j] * x[j];
        }
        x[i] = sum;
    }
    for (i = n - 1; i >= 0; --i) {
        double sum = x[i];

        for (j = i + 1; j < n; ++j) {
            sum -= lu[(size_t)i * (size_t)n + (size_t)j] * x[j];
        }
        x[i] = sum / lu[(size_t)i * (size_t)n + (size_t)i];
    }
}

/*
 * 释放质量less接触上下文拥有的数组。
 * context：求解上下文。
 */
static void massless_context_free(MasslessContext *context)
{
    size_t i;

    if (context == NULL) {
        return;
    }
    if (context->caches != NULL) {
        for (i = 0; i < context->cache_count; ++i) {
            free(context->caches[i].local_stiffness);
        }
        free(context->caches);
    }
    free(context->global_dof);
    free(context->fol_load);
    free(context->ref_load);
    free(context->local_k);
    free(context->local_f);
    free(context->local_u);
    free(context->tangent);
    free(context->a_new);
    free(context->v_new);
    free(context->i_rhs);
    free(context->vec_sol);
    free(context->kd);
    free(context->ku);
    free(context->f_free);
    free(context->v_work);
    free(context->u_work);
    free(context->u_global);
    free(context->d_free);
    free(context->rvec);
    free(context->lam_new);
    free(context->lam);
    free(context->cvec);
    free(context->gmat);
    free(context->alg);
    free(context->rhs_b);
    free(context->qb);
    free(context->ub_old);
    free(context->ub_free);
    free(context->wcol);
    free(context->mii_piv);
    free(context->mii_lu);
    free(context->mii);
    free(context->kbb_piv);
    free(context->kbb_lu);
    free(context->kbb);
    free(context->aloc);
    free(context->wb);
    free(context->i_pos);
    free(context->i_free);
    free(context->b_pos);
    free(context->b_global);
    free(context->b_free);
    free(context->slaves);
    free(context->pairs);
    memset(context, 0, sizeof(*context));
}

/*
 * 构造质量less接触自由度集合与一致质量约化块，并缓存接触几何基础数据。
 * context：已设置 model/spec/system 与 pair 数组的上下文；error：错误对象。
 * 返回值：成功返回 CCX_OK，自由度约束冲突、分配失败或质量不足返回相应错误。
 */
static int massless_context_build(MasslessContext *context, CcxError *error)
{
    const CcxModel *model = context->model;
    CcxDynamicSystem *system = context->system;
    ccx_int free_count = system->free_count;
    ccx_int node_count = model->node_count;
    ccx_int total_nodes = 0;
    ccx_int total_slaves = 0;
    ccx_int pair_index;
    int status = CCX_OK;
    ccx_int n;
    int i;

    context->b_pos = (int *)malloc((size_t)(free_count > 0 ? free_count : 1) *
                                   sizeof(*context->b_pos));
    context->i_pos = (int *)malloc((size_t)(free_count > 0 ? free_count : 1) *
                                   sizeof(*context->i_pos));
    if (context->b_pos == NULL || context->i_pos == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配质量less接触自由度映射失败");
        return error->code;
    }
    for (n = 0; n < free_count; ++n) {
        context->b_pos[n] = -1;
        context->i_pos[n] = -1;
    }
    /* 统计从节点与接触节点。 */
    for (pair_index = 0; pair_index < context->pair_count; ++pair_index) {
        const CcxSurface *slave = context->pairs[pair_index].slave_surface;

        total_slaves += slave->node_count;
    }
    context->slaves = (MasslessSlave *)calloc(
        (size_t)(total_slaves > 0 ? total_slaves : 1),
        sizeof(*context->slaves));
    if (context->slaves == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配质量less接触从节点数组失败");
        return error->code;
    }
    /* 收集唯一接触节点：从面节点与主面节点。 */
    {
        unsigned char *mark = (unsigned char *)calloc(
            (size_t)(node_count > 0 ? node_count : 1), sizeof(*mark));
        ccx_int b_count = 0;
        ccx_int slave_count = 0;

        if (mark == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配质量less接触节点标记失败");
            return error->code;
        }
        for (pair_index = 0; pair_index < context->pair_count; ++pair_index) {
            const CcxSurface *slave =
                context->pairs[pair_index].slave_surface;
            const CcxSurface *master =
                context->pairs[pair_index].master_surface;

            for (n = 0; n < slave->node_count; ++n) {
                ccx_int node = slave->node_indices[n];

                context->slaves[slave_count].node_index = node;
                context->slaves[slave_count].pair_index = pair_index;
                context->slaves[slave_count].clearance = 0.0;
                ++slave_count;
                if (node < 0 || node >= node_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "质量less接触从节点索引无效");
                    free(mark);
                    return error->code;
                }
                if (!mark[node]) {
                    mark[node] = 1;
                    b_count += 3;
                }
            }
            for (n = 0; n < master->node_count; ++n) {
                ccx_int node = master->node_indices[n];

                if (node < 0 || node >= node_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "质量less接触主节点索引无效");
                    free(mark);
                    return error->code;
                }
                if (!mark[node]) {
                    mark[node] = 1;
                    b_count += 3;
                }
            }
        }
        context->b_free = (ccx_int *)calloc(
            (size_t)(b_count > 0 ? b_count : 1), sizeof(*context->b_free));
        context->b_global = (ccx_int *)calloc(
            (size_t)(b_count > 0 ? b_count : 1), sizeof(*context->b_global));
        if (context->b_free == NULL || context->b_global == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配质量less接触自由度数组失败");
            free(mark);
            return error->code;
        }
        context->slave_count = slave_count;
        context->b_count = 0;
        for (n = 0; n < node_count; ++n) {
            ccx_int a;

            if (!mark[n]) {
                continue;
            }
            for (a = 0; a < 3; ++a) {
                ccx_int global = n * 6 + a;
                ccx_int free_index = system->free_index[global];

                if (global < 0 || global >= system->global_dof_count ||
                    free_index == CCX_INDEX_NONE ||
                    system->expansions[global].count != 0) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "质量less接触从/主节点 %" PRId64
                                  " 存在固定或约束自由度，旧程序不支持",
                                  model->nodes[n].id);
                    free(mark);
                    return error->code;
                }
                context->b_free[context->b_count] = free_index;
                context->b_global[context->b_count] = global;
                context->b_pos[free_index] = (int)context->b_count;
                ++context->b_count;
            }
        }
        free(mark);
        (void)total_nodes;
    }
    /* 非接触自由方程列表。 */
    context->i_free = (ccx_int *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->i_free));
    if (context->i_free == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配质量less接触非接触自由度数组失败");
        return error->code;
    }
    context->i_count = 0;
    for (n = 0; n < free_count; ++n) {
        if (context->b_pos[n] >= 0) {
            continue;
        }
        context->i_pos[n] = (int)context->i_count;
        context->i_free[context->i_count] = n;
        ++context->i_count;
    }
    context->nloc = (int)(3 * context->slave_count);
    context->wb = (double *)calloc(
        (size_t)(context->b_count * (ccx_int)context->nloc > 0
                     ? context->b_count * (ccx_int)context->nloc
                     : 1),
        sizeof(*context->wb));
    context->aloc = (double *)calloc(
        (size_t)(context->nloc > 0 ? context->nloc : 1),
        sizeof(*context->aloc));
    context->kbb = (double *)calloc(
        (size_t)(context->b_count * context->b_count > 0
                     ? context->b_count * context->b_count
                     : 1),
        sizeof(*context->kbb));
    context->kbb_lu = (double *)calloc(
        (size_t)(context->b_count * context->b_count > 0
                     ? context->b_count * context->b_count
                     : 1),
        sizeof(*context->kbb_lu));
    context->kbb_piv = (int *)calloc(
        (size_t)(context->b_count > 0 ? context->b_count : 1),
        sizeof(*context->kbb_piv));
    context->mii = (double *)calloc(
        (size_t)(context->i_count * context->i_count > 0
                     ? context->i_count * context->i_count
                     : 1),
        sizeof(*context->mii));
    context->mii_lu = (double *)calloc(
        (size_t)(context->i_count * context->i_count > 0
                     ? context->i_count * context->i_count
                     : 1),
        sizeof(*context->mii_lu));
    context->mii_piv = (int *)calloc(
        (size_t)(context->i_count > 0 ? context->i_count : 1),
        sizeof(*context->mii_piv));
    context->wcol = (double *)calloc(
        (size_t)(context->b_count > 0 ? context->b_count : 1),
        sizeof(*context->wcol));
    context->ub_free = (double *)calloc(
        (size_t)(context->b_count > 0 ? context->b_count : 1),
        sizeof(*context->ub_free));
    context->ub_old = (double *)calloc(
        (size_t)(context->b_count > 0 ? context->b_count : 1),
        sizeof(*context->ub_old));
    context->qb = (double *)calloc(
        (size_t)(context->b_count > 0 ? context->b_count : 1),
        sizeof(*context->qb));
    context->rhs_b = (double *)calloc(
        (size_t)(context->b_count > 0 ? context->b_count : 1),
        sizeof(*context->rhs_b));
    context->alg = (double *)calloc(
        (size_t)(context->b_count > 0 ? context->b_count : 1),
        sizeof(*context->alg));
    context->gmat = (double *)calloc(
        (size_t)(context->nloc * context->nloc > 0
                     ? context->nloc * context->nloc
                     : 1),
        sizeof(*context->gmat));
    context->cvec = (double *)calloc(
        (size_t)(context->nloc > 0 ? context->nloc : 1),
        sizeof(*context->cvec));
    context->lam = (double *)calloc(
        (size_t)(context->nloc > 0 ? context->nloc : 1),
        sizeof(*context->lam));
    context->lam_new = (double *)calloc(
        (size_t)(context->nloc > 0 ? context->nloc : 1),
        sizeof(*context->lam_new));
    context->rvec = (double *)calloc(
        (size_t)(context->nloc > 0 ? context->nloc : 1),
        sizeof(*context->rvec));
    context->d_free = (double *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->d_free));
    context->u_global = (double *)calloc(
        (size_t)(system->global_dof_count > 0 ? system->global_dof_count : 1),
        sizeof(*context->u_global));
    context->u_work = (double *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->u_work));
    context->v_work = (double *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->v_work));
    context->f_free = (double *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->f_free));
    context->ku = (double *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->ku));
    context->kd = (double *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->kd));
    context->vec_sol = (double *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->vec_sol));
    context->i_rhs = (double *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->i_rhs));
    context->v_new = (double *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->v_new));
    context->a_new = (double *)calloc(
        (size_t)(free_count > 0 ? free_count : 1), sizeof(*context->a_new));
    context->local_u = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context->local_u));
    context->local_f = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context->local_f));
    context->local_k = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS * (size_t)CCX_MAX_ELEMENT_DOFS,
        sizeof(*context->local_k));
    context->ref_load = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context->ref_load));
    context->fol_load = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context->fol_load));
    context->global_dof = (ccx_int *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context->global_dof));
    if (context->wb == NULL || context->aloc == NULL ||
        context->kbb == NULL || context->kbb_lu == NULL ||
        context->kbb_piv == NULL || context->mii == NULL ||
        context->mii_lu == NULL || context->mii_piv == NULL ||
        context->wcol == NULL || context->ub_free == NULL ||
        context->ub_old == NULL || context->qb == NULL ||
        context->rhs_b == NULL || context->alg == NULL ||
        context->gmat == NULL || context->cvec == NULL ||
        context->lam == NULL || context->lam_new == NULL ||
        context->rvec == NULL || context->d_free == NULL ||
        context->u_global == NULL || context->u_work == NULL ||
        context->v_work == NULL || context->f_free == NULL ||
        context->ku == NULL || context->kd == NULL ||
        context->vec_sol == NULL || context->i_rhs == NULL ||
        context->v_new == NULL || context->a_new == NULL ||
        context->local_u == NULL ||
        context->local_f == NULL || context->local_k == NULL ||
        context->ref_load == NULL || context->fol_load == NULL ||
        context->global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配质量less接触工作数组失败");
        return error->code;
    }
    /* 一致质量矩阵的自由方程约化块 Mii。 */
    {
        size_t entry_index;

        for (entry_index = 0; entry_index < system->mass_count;
             ++entry_index) {
            const CcxSolverEntry *entry = &system->mass[entry_index];
            int r = context->i_pos[entry->row];
            int c = context->i_pos[entry->col];

            if (r >= 0 && c >= 0) {
                context->mii[(size_t)r * (size_t)context->i_count +
                             (size_t)c] += entry->value;
            }
        }
        memcpy(context->mii_lu, context->mii,
               (size_t)context->i_count * (size_t)context->i_count *
                   sizeof(*context->mii_lu));
        status = massless_dense_factor(context->mii_lu, (int)context->i_count,
                                       context->mii_piv, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < context->i_count; ++i) {
            if (!(context->mii[(size_t)i * (size_t)context->i_count +
                               (size_t)i] > 0.0)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "质量less接触非接触自由度质量非正");
                return error->code;
            }
        }
    }
    /* 计算每个从节点的初始法向间隙。 */
    for (n = 0; n < context->slave_count; ++n) {
        MasslessSlave *slave = &context->slaves[n];
        const MasslessPair *pair = &context->pairs[slave->pair_index];
        CcxContactProjection projection;
        double gap = 0.0;
        int a;

        status = ccx_contact_project_point(
            pair->master_surface, model, NULL,
            model->nodes[slave->node_index].xyz, &projection, error);
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < 3; ++a) {
            gap += (model->nodes[slave->node_index].xyz[a] -
                    projection.point[a]) * projection.normal[a];
        }
        slave->clearance = gap;
    }
    return CCX_OK;
}

/*
 * 按给定整体位移（或参考构型）重建质量less接触插值矩阵 Wb。
 * context：求解上下文；u_free：当前自由方程位移，允许为 NULL 表示参考构型；
 * error：错误对象。返回值：成功返回 CCX_OK，主面投影失败返回错误。
 */
static int massless_build_wb(MasslessContext *context, const double *u_free,
                             CcxError *error)
{
    const CcxModel *model = context->model;
    double *u_global = NULL;
    ccx_int j;
    int a;
    int m;
    int status = CCX_OK;

    memset(context->wb, 0,
           (size_t)context->b_count * (size_t)context->nloc *
               sizeof(*context->wb));
    if (u_free != NULL) {
        dyn_expand_free_vector(context->system, u_free,
                               context->u_global);
        u_global = context->u_global;
    }
    for (j = 0; j < context->slave_count; ++j) {
        const MasslessSlave *slave = &context->slaves[j];
        const MasslessPair *pair = &context->pairs[slave->pair_index];
        CcxContactProjection projection;
        double point[3];
        double basis[3][3];
        ccx_int slave_node = slave->node_index;
        int k;

        for (a = 0; a < 3; ++a) {
            point[a] = model->nodes[slave_node].xyz[a];
            if (u_global != NULL) {
                point[a] += u_global[(size_t)slave_node * 6 + (size_t)a];
            }
        }
        status = ccx_contact_project_point(pair->master_surface, model,
                                           u_global, point, &projection,
                                           error);
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < 3; ++a) {
            basis[0][a] = projection.normal[a];
            basis[1][a] = projection.tangent1[a];
            basis[2][a] = projection.tangent2[a];
        }
        for (m = 0; m < 3; ++m) {
            int col = (int)j * 3 + m;

            for (a = 0; a < 3; ++a) {
                ccx_int slave_global = slave_node * 6 + a;
                ccx_int slave_free =
                    context->system->free_index[slave_global];
                int row = (slave_free != CCX_INDEX_NONE)
                              ? context->b_pos[slave_free]
                              : -1;

                if (row >= 0) {
                    context->wb[(size_t)row * (size_t)context->nloc +
                                (size_t)col] += basis[m][a];
                }
            }
            for (k = 0; k < projection.master_node_count; ++k) {
                ccx_int master_node = projection.master_nodes[k];
                double weight = projection.weights[k];

                for (a = 0; a < 3; ++a) {
                    ccx_int master_global = master_node * 6 + a;
                    ccx_int master_free =
                        context->system->free_index[master_global];
                    int row = (master_free != CCX_INDEX_NONE)
                                  ? context->b_pos[master_free]
                                  : -1;

                    if (row >= 0) {
                        context->wb[(size_t)row * (size_t)context->nloc +
                                    (size_t)col] -=
                            weight * basis[m][a];
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算当前位移与时间下外载荷自由方程向量（含 NLGEOM 随动面压力）。
 * context：求解上下文；u_free：当前位移；time：分析步时间；
 * f_out：输出自由方程外载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，载荷计算失败返回相应错误。
 */
static int massless_external_force(MasslessContext *context,
                                   const double *u_free, double time,
                                   double *f_out, CcxError *error)
{
    const CcxModel *model = context->model;
    CcxDynamicSystem *system = context->system;
    size_t dload_index;

    dyn_evaluate_load_vector(model, &system->loads, time,
                             system->free_count, system->global_dof_count,
                             f_out, NULL);
    if (!context->has_nlgeom || model->dload_count <= 0) {
        return CCX_OK;
    }
    dyn_expand_free_vector(system, u_free, context->u_global);
    for (dload_index = 0; dload_index < (size_t)model->dload_count;
         ++dload_index) {
        const CcxDistributedLoad *dload = &model->dloads[dload_index];
        const CcxElement *element = &model->elements[dload->element_index];
        const CcxNlElementCache *cache =
            &context->caches[dload->element_index];
        const CcxElementTypeInfo *info = cache->info;
        int local_count = element->node_count * info->dof_per_node;
        double factor = 1.0;
        int a;
        int c;
        int p;
        int status;

        if (dload->kind != CCX_DLOAD_PRESSURE) {
            continue;
        }
        if (dload->amplitude_index >= 0) {
            factor = ccx_model_amplitude_value_time(
                model, dload->amplitude_index, time,
                system->loads.total_time_offset);
        }
        if (factor == 0.0) {
            continue;
        }
        status = ccx_solid_pressure_load(&cache->solid, dload->face,
                                         dload->magnitude,
                                         context->ref_load, error);
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < element->node_count; ++a) {
            ccx_int node = element->node_index[a];

            for (c = 0; c < 3; ++c) {
                context->local_u[a * 3 + c] =
                    context->u_global[node * 6 + (size_t)c];
            }
        }
        status = ccx_solid_pressure_load_follower(
            &cache->solid, context->local_u, dload->face, dload->magnitude,
            context->fol_load, NULL, 0, error);
        if (status != CCX_OK) {
            return status;
        }
        dyn_element_global_dofs(element, context->global_dof);
        for (p = 0; p < local_count; ++p) {
            double delta = factor *
                           (context->fol_load[p] - context->ref_load[p]);
            ccx_int g = context->global_dof[p];

            if (delta == 0.0) {
                continue;
            }
            if (system->free_index[g] != CCX_INDEX_NONE) {
                f_out[system->free_index[g]] += delta;
            } else if (system->expansions[g].count > 0) {
                const CcxDofExpansion *expansion = &system->expansions[g];
                int k;

                for (k = 0; k < expansion->count; ++k) {
                    f_out[expansion->terms[k].index] +=
                        expansion->terms[k].coefficient * delta;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 在 NLGEOM 下按当前位移装配切线刚度矩阵条目。
 * context：求解上下文；u_free：当前自由方程位移；time：分析步时间；
 * error：错误对象。返回值：成功返回 CCX_OK，单元切线求值失败返回错误。
 * 结果写入 context->tangent/tangent_count（覆盖旧条目）。
 */
static int massless_build_tangent(MasslessContext *context,
                                  const double *u_free, double time,
                                  CcxError *error)
{
    const CcxModel *model = context->model;
    CcxDynamicSystem *system = context->system;
    size_t element_index;
    int status;

    context->tangent_count = 0;
    dyn_expand_free_vector(system, u_free, context->u_global);
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxNlElementCache *cache =
            &context->caches[element_index];
        int node_count = element->node_count;
        int local_count = node_count * 3;
        int a;
        int c;

        if (element->removed) {
            continue;
        }
        for (a = 0; a < node_count; ++a) {
            ccx_int node = element->node_index[a];

            for (c = 0; c < 3; ++c) {
                context->local_u[a * 3 + c] =
                    context->u_global[node * 6 + (size_t)c];
            }
        }
        status = nl_solid_internal(
            cache, context->local_u, context->local_f, context->local_k,
            NULL, NULL, NULL, NULL, NULL, NULL, 0.0, time, error);
        if (status != CCX_OK) {
            return status;
        }
        dyn_element_global_dofs(element, context->global_dof);
        status = dyn_assemble_element_matrix(
            context->local_k, local_count, context->global_dof, system,
            &context->tangent, &context->tangent_count,
            &context->tangent_capacity, NULL, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 求解质量less接触的闭包互补问题并更新接触自由度位移。
 * context：求解上下文；k_entries/k_count：当前切线或线性刚度条目；
 * f_free：当前外载荷自由向量；u_old_free：当前自由方程位移；
 * dt：时间增量；error：错误对象。
 * 返回值：成功返回 CCX_OK，矩阵求解或几何失败返回相应错误。
 */
static int massless_contact_step(MasslessContext *context,
                                 const CcxSolverEntry *k_entries,
                                 size_t k_count, const double *f_free,
                                 const double *u_old_free, double dt,
                                 CcxError *error)
{
    CcxDynamicSystem *system = context->system;
    ccx_int nB = context->b_count;
    ccx_int nI = context->i_count;
    int nloc = context->nloc;
    size_t entry_index;
    ccx_int p;
    int status = CCX_OK;
    int j;
    int nact;
    int *act = NULL;
    int *act_pos = NULL;
    double *gact = NULL;

    /* 从稀疏刚度条目提取 Kbb 并分解。 */
    memset(context->kbb, 0,
           (size_t)nB * (size_t)nB * sizeof(*context->kbb));
    for (entry_index = 0; entry_index < k_count; ++entry_index) {
        const CcxSolverEntry *entry = &k_entries[entry_index];
        int r = context->b_pos[entry->row];
        int c = context->b_pos[entry->col];

        if (r >= 0 && c >= 0) {
            context->kbb[(size_t)r * (size_t)nB + (size_t)c] +=
                entry->value;
        }
    }
    memcpy(context->kbb_lu, context->kbb,
           (size_t)nB * (size_t)nB * sizeof(*context->kbb_lu));
    status = massless_dense_factor(context->kbb_lu, (int)nB,
                                   context->kbb_piv, error);
    if (status != CCX_OK) {
        return status;
    }
    /* K * u_old。 */
    dyn_matvec(k_entries, k_count, system->free_count, u_old_free,
               context->ku);
    /* 接触自由度旧位移。 */
    for (p = 0; p < nB; ++p) {
        context->ub_old[p] = u_old_free[context->b_free[p]];
    }
    /* rhs_b = F_b - K_bi u_i = F_b - (K u_old)_b + Kbb u_b。 */
    for (p = 0; p < nB; ++p) {
        double kbb_ub = 0.0;
        ccx_int q;

        for (q = 0; q < nB; ++q) {
            kbb_ub += context->kbb[(size_t)p * (size_t)nB + (size_t)q] *
                      context->ub_old[q];
        }
        context->rhs_b[p] = f_free[context->b_free[p]] -
                            (context->ku[context->b_free[p]] - kbb_ub);
    }
    /* ub_free = Kbb^{-1} rhs_b。 */
    massless_dense_solve(context->kbb_lu, context->kbb_piv, (int)nB,
                         context->rhs_b, context->ub_free);
    /* 活动节点：Wb 法向自由间隙 + 初始间隙 <= 0。 */
    act = (int *)malloc((size_t)(nloc > 0 ? nloc : 1) * sizeof(*act));
    act_pos = (int *)malloc((size_t)(nloc > 0 ? nloc : 1) *
                            sizeof(*act_pos));
    if (act == NULL || act_pos == NULL) {
        free(act);
        free(act_pos);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配质量less接触活动集数组失败");
        return error->code;
    }
    for (j = 0; j < nloc; ++j) {
        act_pos[j] = -1;
    }
    nact = 0;
    for (j = 0; j < context->slave_count; ++j) {
        int col = j * 3;
        double gap = context->slaves[j].clearance;
        ccx_int q;

        for (q = 0; q < nB; ++q) {
            gap += context->wb[(size_t)q * (size_t)nloc + (size_t)col] *
                   context->ub_free[q];
        }
        if (gap <= 0.0) {
            int m;

            for (m = 0; m < 3; ++m) {
                act[nact] = j * 3 + m;
                act_pos[act[nact]] = nact;
                ++nact;
            }
        }
    }
    /* cvec 与 G 仅对活动局部自由度。 */
    for (p = 0; p < nact; ++p) {
        int col = act[p];
        double sum = 0.0;
        ccx_int q;

        for (q = 0; q < nB; ++q) {
            sum += context->wb[(size_t)q * (size_t)nloc + (size_t)col] *
                   (context->ub_free[q] - context->ub_old[q]);
        }
        context->cvec[p] = sum / dt;
    }
    gact = (double *)calloc(
        (size_t)(nact * nact > 0 ? nact * nact : 1), sizeof(*gact));
    if (gact == NULL) {
        free(act);
        free(act_pos);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配质量less接触影响矩阵失败");
        return error->code;
    }
    for (p = 0; p < nact; ++p) {
        int col = act[p];
        ccx_int q;
        double *y = context->vec_sol;
        int c;

        for (q = 0; q < nB; ++q) {
            context->wcol[q] =
                context->wb[(size_t)q * (size_t)nloc + (size_t)col];
        }
        massless_dense_solve(context->kbb_lu, context->kbb_piv, (int)nB,
                             context->wcol, y);
        for (c = 0; c < nact; ++c) {
            int col2 = act[c];
            double dot = 0.0;

            for (q = 0; q < nB; ++q) {
                dot += context->wb[(size_t)q * (size_t)nloc +
                                   (size_t)col2] * y[q];
            }
            gact[(size_t)c * (size_t)nact + (size_t)p] = dot / dt;
        }
    }
    /* 松弛因子：与旧程序 relaxval_al 一致，按三自由度节点分组。 */
    {
        int diag_dom = 1;
        int c;

        for (c = 0; c < nact; ++c) {
            double sumabs = 0.0;
            int r;

            for (r = 0; r < nact; ++r) {
                sumabs += fabs(gact[(size_t)r * (size_t)nact + (size_t)c]);
            }
            if (2.0 * fabs(gact[(size_t)c * (size_t)nact + (size_t)c]) <
                sumabs) {
                diag_dom = 0;
                break;
            }
        }
        for (j = 0; j < nact; j += 3) {
            double vmax = 0.0;
            int m;

            for (m = 0; m < 3 && j + m < nact; ++m) {
                int c = j + m;
                double value = 0.0;

                if (diag_dom) {
                    value = fabs(gact[(size_t)c * (size_t)nact +
                                      (size_t)c]);
                } else {
                    int r;

                    for (r = 0; r < nact; ++r) {
                        value += fabs(gact[(size_t)r * (size_t)nact +
                                           (size_t)c]);
                    }
                }
                if (value > vmax) {
                    vmax = value;
                }
            }
            for (m = 0; m < 3 && j + m < nact; ++m) {
                context->rvec[j + m] = (vmax > 0.0) ? 1.0 / vmax : 0.0;
            }
        }
    }
    /* 初始猜测来自上一增量的接触力。 */
    for (p = 0; p < nact; ++p) {
        context->lam[p] = context->aloc[act[p]];
    }
    if (nact > 0) {
        int iteration;
        int converged = 0;

        for (iteration = 0; iteration < 5000; ++iteration) {
            double error = 0.0;
            double norm = 0.0;
            int r;

            for (r = 0; r < nact; ++r) {
                double gal = 0.0;
                int c;

                for (c = 0; c < nact; ++c) {
                    gal += gact[(size_t)r * (size_t)nact + (size_t)c] *
                           context->lam[c];
                }
                context->lam_new[r] =
                    context->lam[r] -
                    context->rvec[r] * (gal + context->cvec[r]);
            }
            /* 法向非负与库仑摩擦圆投影。 */
            for (j = 0; j + 2 < nact; j += 3) {
                double normal = context->lam_new[j];
                double t1;
                double t2;
                double altan;
                double altanmax;
                double mu = context->pairs[
                    context->slaves[act[j] / 3].pair_index]
                    .interaction->friction_defined
                    ? context->pairs[
                        context->slaves[act[j] / 3].pair_index]
                        .interaction->friction_coefficient
                    : 0.0;

                if (normal < 0.0) {
                    normal = 0.0;
                    context->lam_new[j] = 0.0;
                }
                t1 = context->lam_new[j + 1];
                t2 = context->lam_new[j + 2];
                altan = sqrt(t1 * t1 + t2 * t2);
                altanmax = mu * normal;
                if (altan > altanmax && altan > 0.0) {
                    double ratio = altanmax / altan;

                    context->lam_new[j + 1] = t1 * ratio;
                    context->lam_new[j + 2] = t2 * ratio;
                }
            }
            for (r = 0; r < nact; ++r) {
                double diff = context->lam_new[r] - context->lam[r];
                double value = context->lam[r];

                error += diff * diff;
                norm += value * value;
            }
            error = sqrt(error);
            norm = sqrt(norm);
            for (r = 0; r < nact; ++r) {
                context->lam[r] = context->lam_new[r];
            }
            if (error <= norm * 1.0e-6 + 1.0e-8) {
                converged = 1;
                break;
            }
        }
        if (!converged) {
            /* 旧程序在此仅警告并继续使用当前迭代值。 */
        }
    }
    /* 保存接触力初值并计算全局接触力向量。 */
    for (p = 0; p < nact; ++p) {
        context->aloc[act[p]] = context->lam[p];
    }
    memset(context->alg, 0,
           (size_t)nB * sizeof(*context->alg));
    for (p = 0; p < nact; ++p) {
        int col = act[p];
        ccx_int q;

        for (q = 0; q < nB; ++q) {
            context->alg[q] +=
                context->wb[(size_t)q * (size_t)nloc + (size_t)col] *
                context->lam[p];
        }
    }
    /* qb = Kbb^{-1}(rhs_b + Wb lambda)。 */
    for (p = 0; p < nB; ++p) {
        context->wcol[p] = context->rhs_b[p] + context->alg[p];
    }
    massless_dense_solve(context->kbb_lu, context->kbb_piv, (int)nB,
                         context->wcol, context->qb);
    free(gact);
    free(act_pos);
    free(act);
    (void)nI;
    return CCX_OK;
}

/*
 * 按显式质量less接触算法执行整个分析步。
 * model：模型；spec：分析请求；system：动力系统；result：结果；u_free、
 * v_free、a_free：初始自由方程位移/速度/加速度；time_period：分析步总时间；
 * stride：快照间隔；store_energy：是否保存能量；error：错误对象。
 * 返回值：成功返回 CCX_OK，求解或输入失败返回相应错误码。
 */
int dyn_run_explicit_massless(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              CcxDynamicSystem *system,
                              CcxStaticResult *result, double *u_free,
                              double *v_free, double *a_free,
                              double time_period, ccx_int stride,
                              int store_energy, CcxError *error)
{
    MasslessContext context;
    ccx_int pair_index;
    size_t element_index;
    double step;
    double dtvol;
    double critom;
    double alpha_check;
    double aa;
    double time = 0.0;
    double min_time_step = 0.0;
    double max_time_step = 0.0;
    ccx_int increment = 0;
    ccx_int max_increments = spec->step_max_increments > 0
                                 ? spec->step_max_increments
                                 : 1000000;
    ccx_int free_count = system->free_count;
    int status = CCX_OK;
    const CcxSolverEntry *k_entries;
    size_t k_count;

    memset(&context, 0, sizeof(context));
    context.model = model;
    context.spec = spec;
    context.system = system;
    context.pair_count = (int)model->contact_pair_count;
    context.has_nlgeom = spec->nlgeom ? 1 : 0;
    context.pairs = (MasslessPair *)calloc(
        (size_t)(context.pair_count > 0 ? context.pair_count : 1),
        sizeof(*context.pairs));
    if (context.pairs == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配质量less接触对数组失败");
        return error->code;
    }
    for (pair_index = 0; pair_index < model->contact_pair_count;
         ++pair_index) {
        const CcxContactPair *pair = &model->contact_pairs[pair_index];
        ccx_int interaction_index =
            ccx_model_find_interaction(model, pair->interaction);

        if (interaction_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "接触对引用了未定义的相互作用：%s",
                          pair->interaction);
            status = error->code;
            goto cleanup;
        }
        context.pairs[pair_index].slave_surface =
            &model->surfaces[pair->slave_surface];
        context.pairs[pair_index].master_surface =
            &model->surfaces[pair->master_surface];
        context.pairs[pair_index].interaction =
            &model->interactions[interaction_index];
    }
    context.cache_count = (size_t)model->element_count;
    context.caches = (CcxNlElementCache *)calloc(
        context.cache_count > 0 ? context.cache_count : 1,
        sizeof(*context.caches));
    if (context.caches == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配质量less接触单元缓存失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < context.cache_count;
         ++element_index) {
        if (model->elements[element_index].removed) {
            continue;
        }
        status = nl_build_element_cache(model, (ccx_int)element_index,
                                        &context.caches[element_index],
                                        error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        context.caches[element_index].small_strain =
            context.has_nlgeom ? 0 : 1;
    }
    status = massless_context_build(&context, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    /* 线性质量less：Wb 与切线刚度在参考构型/初始步固定。 */
    if (!context.has_nlgeom) {
        status = massless_build_wb(&context, NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    /* 按旧程序质量less显式计算稳定时间步（安全系数 0.5）。 */
    alpha_check = spec->dynamic_alpha;
    aa = 1.0 - alpha_check *
                   (1.0 + alpha_check * (2.0 + alpha_check));
    critom = 0.98 * sqrt(4.0 * aa) / aa;
    if (!(aa > 0.0)) {
        critom = 1.96;
    }
    dtvol = 1.0e30;
    for (element_index = 0; element_index < context.cache_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxNlElementCache *cache =
            &context.caches[element_index];
        double volume = 0.0;
        double hmin = 0.0;
        double wavespeed = 0.0;
        double elemfac;
        double crit;

        if (element->removed) {
            continue;
        }
        status = nl_explicit_material_wave_speed(cache->material,
                                                 &wavespeed, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = nl_explicit_element_hmin(cache, &volume, &hmin, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        elemfac = nl_explicit_element_factor(element->type);
        crit = critom * hmin * elemfac / (2.0 * wavespeed);
        if (crit < dtvol) {
            dtvol = crit;
        }
        (void)volume;
    }
    if (!(dtvol > 0.0) || !isfinite(dtvol)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "显式质量less接触稳定时间步无效");
        status = error->code;
        goto cleanup;
    }
    dtvol *= 0.5;
    step = dtvol;
    if (spec->dynamic_max_increment > 0.0 &&
        step > spec->dynamic_max_increment) {
        step = spec->dynamic_max_increment;
    }
    if (step > time_period) {
        step = time_period;
    }
    if (!(step > 0.0) || !isfinite(step)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "显式质量less接触选定时间步无效");
        status = error->code;
        goto cleanup;
    }
    result->dynamic_critical_time_step = dtvol;
    while (time < time_period - 1.0e-12 * time_period) {
        double h = step;
        double remaining = time_period - time;
        double time_new;
        ccx_int p;

        if (remaining < h) {
            h = remaining;
        }
        if (!(h > 0.0)) {
            break;
        }
        if (increment >= max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "显式质量less接触达到 *STEP,INC 增量上限");
            status = error->code;
            goto cleanup;
        }
        time_new = time + h;
        if (increment == 0 || h < min_time_step) {
            min_time_step = h;
        }
        if (h > max_time_step) {
            max_time_step = h;
        }
        if (context.has_nlgeom) {
            status = massless_build_wb(&context, u_free, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = massless_build_tangent(&context, u_free, time_new,
                                            error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            k_entries = context.tangent;
            k_count = context.tangent_count;
        } else {
            k_entries = system->stiffness;
            k_count = system->stiffness_count;
        }
        status = massless_external_force(&context, u_free, time_new,
                                         context.f_free, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = massless_contact_step(&context, k_entries, k_count,
                                       context.f_free, u_free, h, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        /* 非接触自由方程：K_ii u_i + K_ib qb 更新速度与位移。 */
        for (p = 0; p < free_count; ++p) {
            context.d_free[p] = 0.0;
        }
        for (p = 0; p < context.b_count; ++p) {
            context.d_free[context.b_free[p]] =
                context.qb[p] - context.ub_old[p];
        }
        dyn_matvec(k_entries, k_count, free_count, context.d_free,
                   context.kd);
        for (p = 0; p < context.i_count; ++p) {
            ccx_int fi = context.i_free[p];
            double internal = context.ku[fi] + context.kd[fi];
            double rhs = 0.0;
            ccx_int q;

            for (q = 0; q < context.i_count; ++q) {
                rhs += context.mii[(size_t)p * (size_t)context.i_count +
                                   (size_t)q] *
                       v_free[context.i_free[q]];
            }
            rhs += step * (context.f_free[fi] - internal);
            context.i_rhs[p] = rhs;
        }
        massless_dense_solve(context.mii_lu, context.mii_piv,
                             (int)context.i_count, context.i_rhs,
                             context.vec_sol);
        {
            for (p = 0; p < context.i_count; ++p) {
                ccx_int fi = context.i_free[p];
                double vnew = context.vec_sol[p];

                context.v_new[fi] = vnew;
                u_free[fi] += h * vnew;
            }
            for (p = 0; p < context.b_count; ++p) {
                ccx_int fi = context.b_free[p];
                double vnew = (context.qb[p] - context.ub_old[p]) / h;

                u_free[fi] = context.qb[p];
                context.v_new[fi] = vnew;
            }
            for (p = 0; p < free_count; ++p) {
                context.a_new[p] =
                    (context.v_new[p] - v_free[p]) / h;
                v_free[p] = context.v_new[p];
                a_free[p] = context.a_new[p];
            }
        }
        time = time_new;
        if (remaining <= h) {
            time = time_period;
        }
        ++increment;
        if ((stride > 0 && (increment % stride) == 0) ||
            time >= time_period - 1.0e-12 * time_period) {
            status = dyn_store_snapshot(model, system, result, u_free,
                                        v_free, a_free, time, increment,
                                        store_energy, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    result->dynamic_increment_count = increment;
    result->dynamic_min_time_step = min_time_step;
    result->dynamic_max_time_step = max_time_step;
    status = CCX_OK;

cleanup:
    massless_context_free(&context);
    return status;
}
