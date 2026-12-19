/*
 * 几何非线性静力分析：nlgeom_assembly 源文件。
 */

#include "nlgeom_internal.h"

/*
 * 向多点约束展开式加入一项，已有同一自由方程索引时累加系数。
 * expansion：目标展开式；index：自由方程索引；coefficient：系数；
 * error：错误对象。返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int nl_expansion_add(NlDofExpansion *expansion, ccx_int index,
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
        new_capacity = (expansion->capacity == 0) ? 4 : expansion->capacity * 2;
        new_terms = (NlDofTerm *)realloc(
            expansion->terms, (size_t)new_capacity * sizeof(*new_terms));
        if (new_terms == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配非线性多点约束展开项失败");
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
 * 递归消去依赖自由度，生成其相对于基本自由方程的展开式。
 * model：模型；dof：当前全局自由度；dep_equation：自由度到方程索引映射；
 * free_index：基本自由方程映射；active、fixed：活动与固定掩码；
 * expansions：全部依赖自由度展开式；state：递归状态数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，循环依赖或内存不足返回相应错误码。
 */
int nl_resolve_dependent_dof(const CcxModel *model, ccx_int dof,
                                    const ccx_int *dep_equation,
                                    const ccx_int *free_index,
                                    const unsigned char *active,
                                    const unsigned char *fixed,
                                    NlDofExpansion *expansions,
                                    unsigned char *state, CcxError *error)
{
    ccx_int equation_index;
    const CcxMpcEquation *equation;
    double dependent_coefficient;
    int i;
    int j;
    int status;

    if (state[dof] == 2) {
        return CCX_OK;
    }
    if (state[dof] == 1) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束形成循环依赖");
        return error->code;
    }
    state[dof] = 1;
    equation_index = dep_equation[dof];
    if (equation_index < 0 || equation_index >= model->equation_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束方程索引无效");
        return error->code;
    }
    equation = &model->equations[equation_index];
    dependent_coefficient = equation->terms[0].coefficient;
    for (i = 1; i < equation->term_count; ++i) {
        ccx_int other = equation->terms[i].node_index * 6 +
                        (equation->terms[i].dof - 1);
        double coefficient = -equation->terms[i].coefficient /
                             dependent_coefficient;
        if (coefficient == 0.0 || fixed[other]) {
            continue;
        }
        if (!active[other]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束引用了不活动的自由度");
            return error->code;
        }
        if (dep_equation[other] == -1) {
            status = nl_expansion_add(&expansions[dof], free_index[other],
                                      coefficient, error);
            if (status != CCX_OK) {
                return status;
            }
        } else {
            status = nl_resolve_dependent_dof(model, other, dep_equation,
                                              free_index, active, fixed,
                                              expansions, state, error);
            if (status != CCX_OK) {
                return status;
            }
            for (j = 0; j < expansions[other].count; ++j) {
                status = nl_expansion_add(
                    &expansions[dof], expansions[other].terms[j].index,
                    coefficient * expansions[other].terms[j].coefficient,
                    error);
                if (status != CCX_OK) {
                    return status;
                }
            }
        }
    }
    state[dof] = 2;
    return CCX_OK;
}

/*
 * 向多点约束固定自由度系数列表加入一项，已有同一固定自由度时累加。
 * expansion：目标展开式；fixed_dof：固定自由度的整体索引；
 * coefficient：系数；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int nl_expansion_add_fixed(NlDofExpansion *expansion,
                                  ccx_int fixed_dof, double coefficient,
                                  CcxError *error)
{
    int i;
    NlDofTerm *new_terms;
    int new_capacity;

    if (coefficient == 0.0) {
        return CCX_OK;
    }
    for (i = 0; i < expansion->fixed_count; ++i) {
        if (expansion->fixed_terms[i].index == fixed_dof) {
            expansion->fixed_terms[i].coefficient += coefficient;
            return CCX_OK;
        }
    }
    if (expansion->fixed_count == expansion->fixed_capacity) {
        new_capacity = (expansion->fixed_capacity == 0)
                           ? 4
                           : expansion->fixed_capacity * 2;
        new_terms = (NlDofTerm *)realloc(
            expansion->fixed_terms,
            (size_t)new_capacity * sizeof(*new_terms));
        if (new_terms == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配非线性多点约束固定项失败");
            return error->code;
        }
        expansion->fixed_terms = new_terms;
        expansion->fixed_capacity = new_capacity;
    }
    expansion->fixed_terms[expansion->fixed_count].index = fixed_dof;
    expansion->fixed_terms[expansion->fixed_count].coefficient = coefficient;
    ++expansion->fixed_count;
    return CCX_OK;
}

/*
 * 对含预紧截面的模型用整体依赖方程块求解自由度展开：预紧切向、法向
 * 平行与参考节点控制方程及用户 *EQUATION 可能形成相互引用的小型耦合块，
 * 通过带主元选取的 Gauss-Jordan 消元求得依赖自由度相对基本自由方程与
 * 固定指定值的展开系数；固定自由度系数单独保存，供每个增量按当前
 * 指定位移（含时间 ramp 与振幅）重新组合常数偏移。
 * model：模型；dep_equation：自由度到方程索引映射；free_index：基本自由
 * 方程映射；active、fixed：活动与固定掩码；expansions：输出依赖自由度
 * 展开式；error：错误对象。
 * 返回值：成功返回 CCX_OK，矩阵奇异、内存不足或方程非法返回错误码。
 */
int nl_resolve_pretension_dependencies(const CcxModel *model,
                                       const ccx_int *dep_equation,
                                       const ccx_int *free_index,
                                       const unsigned char *active,
                                       const unsigned char *fixed,
                                       NlDofExpansion *expansions,
                                       CcxError *error)
{
    ccx_int equation_count = model->equation_count;
    size_t n;
    size_t columns;
    double *aug = NULL;
    double *row_scale = NULL;
    ccx_int *dependent_dofs = NULL;
    size_t i;
    size_t j;
    int status = CCX_OK;

    if (equation_count <= 0) {
        return CCX_OK;
    }
    n = (size_t)equation_count;
    if (n > SIZE_MAX / (2 * n) / sizeof(*aug) ||
        n > SIZE_MAX / sizeof(*row_scale) ||
        n > SIZE_MAX / sizeof(*dependent_dofs)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "非线性多点约束方程过多");
        return error->code;
    }
    columns = 2 * n;
    aug = (double *)calloc(n * columns, sizeof(*aug));
    row_scale = (double *)calloc(n, sizeof(*row_scale));
    dependent_dofs = (ccx_int *)calloc(n, sizeof(*dependent_dofs));
    if (aug == NULL || row_scale == NULL || dependent_dofs == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配非线性多点约束消元矩阵失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < n; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        double scale = 0.0;
        int term_index;

        if (equation->terms == NULL || equation->term_count < 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束方程项数无效");
            status = error->code;
            goto cleanup;
        }
        for (term_index = 0; term_index < equation->term_count;
             ++term_index) {
            double coefficient =
                fabs(equation->terms[term_index].coefficient);

            if (coefficient > scale) {
                scale = coefficient;
            }
        }
        if (!(scale > 0.0) || !isfinite(scale)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束方程系数为零或非有限");
            status = error->code;
            goto cleanup;
        }
        row_scale[i] = scale;
        dependent_dofs[i] =
            equation->terms[0].node_index * 6 +
            (equation->terms[0].dof - 1);
        if (dep_equation[dependent_dofs[i]] != (ccx_int)i) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度映射不一致");
            status = error->code;
            goto cleanup;
        }
        for (term_index = 0; term_index < equation->term_count;
             ++term_index) {
            const CcxMpcTerm *term = &equation->terms[term_index];
            ccx_int other = term->node_index * 6 + (term->dof - 1);
            double coefficient = term->coefficient / scale;

            if (coefficient == 0.0) {
                continue;
            }
            if (dep_equation[other] != -1) {
                ccx_int column = dep_equation[other];

                if (column < 0 || column >= equation_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "多点约束依赖方程索引无效");
                    status = error->code;
                    goto cleanup;
                }
                aug[i * columns + (size_t)column] += coefficient;
            } else if (fixed[other]) {
                continue;
            } else if (!active[other] ||
                       free_index[other] == CCX_INDEX_NONE) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "多点约束引用了不活动的自由度");
                status = error->code;
                goto cleanup;
            }
        }
        aug[i * columns + n + i] = 1.0;
    }
    for (j = 0; j < n; ++j) {
        size_t pivot = j;
        double pivot_abs = fabs(aug[j * columns + j]);
        size_t row;
        double inv_pivot;

        for (row = j + 1; row < n; ++row) {
            double candidate = fabs(aug[row * columns + j]);

            if (candidate > pivot_abs) {
                pivot_abs = candidate;
                pivot = row;
            }
        }
        if (!(pivot_abs > 1.0e-12) || !isfinite(pivot_abs)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖矩阵奇异或形成不可解循环耦合");
            status = error->code;
            goto cleanup;
        }
        if (pivot != j) {
            size_t column;

            for (column = 0; column < columns; ++column) {
                double swap = aug[j * columns + column];
                aug[j * columns + column] =
                    aug[pivot * columns + column];
                aug[pivot * columns + column] = swap;
            }
        }
        inv_pivot = 1.0 / aug[j * columns + j];
        for (size_t column = 0; column < columns; ++column) {
            aug[j * columns + column] *= inv_pivot;
        }
        for (row = 0; row < n; ++row) {
            double factor;

            if (row == j) {
                continue;
            }
            factor = aug[row * columns + j];
            if (factor == 0.0) {
                continue;
            }
            for (size_t column = 0; column < columns; ++column) {
                aug[row * columns + column] -=
                    factor * aug[j * columns + column];
            }
        }
    }
    for (j = 0; j < n; ++j) {
        const CcxMpcEquation *equation = &model->equations[j];
        int term_index;

        for (term_index = 0; term_index < equation->term_count;
             ++term_index) {
            const CcxMpcTerm *term = &equation->terms[term_index];
            ccx_int other = term->node_index * 6 + (term->dof - 1);
            double coefficient = term->coefficient / row_scale[j];

            if (coefficient == 0.0 || dep_equation[other] != -1) {
                continue;
            }
            if (free_index[other] == CCX_INDEX_NONE && !fixed[other]) {
                continue;
            }
            for (i = 0; i < n; ++i) {
                double expansion_coefficient =
                    -aug[i * columns + n + j] * coefficient;

                if (expansion_coefficient == 0.0) {
                    continue;
                }
                if (fixed[other]) {
                    status = nl_expansion_add_fixed(
                        &expansions[dependent_dofs[i]], other,
                        expansion_coefficient, error);
                } else {
                    status = nl_expansion_add(
                        &expansions[dependent_dofs[i]],
                        free_index[other], expansion_coefficient, error);
                }
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        }
    }

cleanup:
    free(dependent_dofs);
    free(row_scale);
    free(aug);
    return status;
}

/*
 * 取一个全局自由度在基本自由方程上的展开项。
 * free_index：基本自由方程映射；expansions：依赖展开式；dof：全局自由度；
 * single：用于直接自由度的单元素存储；terms：输出展开项指针；count：输出项数。
 * 返回值：无。固定、不活动或无依赖自由度返回 0 项。
 */
static void nl_dof_terms(const ccx_int *free_index,
                         const NlDofExpansion *expansions, ccx_int dof,
                         NlDofTerm *single, const NlDofTerm **terms, int *count)
{
    if (free_index[dof] != CCX_INDEX_NONE) {
        single->index = free_index[dof];
        single->coefficient = 1.0;
        *terms = single;
        *count = 1;
    } else if (expansions[dof].count > 0) {
        *terms = expansions[dof].terms;
        *count = expansions[dof].count;
    } else {
        *terms = NULL;
        *count = 0;
    }
}

/*
 * 在稀疏矩阵条目数组中追加一个非零条目并按需扩容。
 * workspace：求解工作区；row、col：方程行列索引；value：条目值；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int nl_append_entry(CcxNlWorkspace *workspace, ccx_int row, ccx_int col,
                           double value, CcxError *error)
{
    CcxSolverEntry *new_entries;
    size_t new_capacity;

    if (value == 0.0) {
        return CCX_OK;
    }
    if (workspace->entry_count == workspace->entry_capacity) {
        new_capacity = (workspace->entry_capacity == 0)
                           ? 256
                           : workspace->entry_capacity * 2;
        if (new_capacity < workspace->entry_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "几何非线性稀疏矩阵条目过多");
            return error->code;
        }
        new_entries = (CcxSolverEntry *)realloc(
            workspace->entries, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配几何非线性稀疏矩阵条目失败");
            return error->code;
        }
        workspace->entries = new_entries;
        workspace->entry_capacity = new_capacity;
    }
    workspace->entries[workspace->entry_count].row = row;
    workspace->entries[workspace->entry_count].col = col;
    workspace->entries[workspace->entry_count].value = value;
    ++workspace->entry_count;
    return CCX_OK;
}

/*
 * 把接触或绑定的整体平移节点力累加到整体与自由方程内力向量。
 * context：CcxNlContactSink 上下文；global_dof：整体平移自由度索引；
 * value：残差内力增量。函数修改工作区的 internal_global 和 internal_free。
 */
static void nl_contact_force_sink(void *context, ccx_int global_dof,
                                  double value)
{
    CcxNlContactSink *sink = (CcxNlContactSink *)context;
    CcxNlWorkspace *workspace = sink->workspace;

    if (global_dof < 0 ||
        (size_t)global_dof >= workspace->global_dof_count) {
        return;
    }
    workspace->internal_global[global_dof] += value;
}

/*
 * 把接触或绑定的整体平动切线条目映射到自由方程并追加到稀疏矩阵。
 * context：CcxNlContactSink 上下文；row_dof、col_dof：整体平移自由度索引；
 * value：切线刚度增量。函数修改工作区稀疏条目数组、对角线和失败标志。
 */
static void nl_contact_entry_sink(void *context, ccx_int row_dof,
                                  ccx_int col_dof, double value)
{
    CcxNlContactSink *sink = (CcxNlContactSink *)context;
    CcxNlWorkspace *workspace = sink->workspace;
    NlDofTerm single_row;
    NlDofTerm single_col;
    const NlDofTerm *row_terms;
    const NlDofTerm *col_terms;
    int row_count;
    int col_count;
    int i;
    int j;

    if (sink->failed || value == 0.0 ||
        row_dof < 0 || (size_t)row_dof >= workspace->global_dof_count ||
        col_dof < 0 || (size_t)col_dof >= workspace->global_dof_count) {
        return;
    }
    nl_dof_terms(workspace->free_index, workspace->expansions, row_dof,
                 &single_row, &row_terms, &row_count);
    nl_dof_terms(workspace->free_index, workspace->expansions, col_dof,
                 &single_col, &col_terms, &col_count);
    if (row_count == 0 || col_count == 0) {
        return;
    }
    for (i = 0; i < row_count; ++i) {
        for (j = 0; j < col_count; ++j) {
            ccx_int row = row_terms[i].index;
            ccx_int col = col_terms[j].index;
            double transformed = value * row_terms[i].coefficient *
                                 col_terms[j].coefficient;
            if (transformed == 0.0) {
                continue;
            }
            if (nl_append_entry(workspace, row, col, transformed,
                                sink->error) != CCX_OK) {
                sink->failed = 1;
                return;
            }
            if (row == col) {
                workspace->diagonal[row] += transformed;
            }
        }
    }
}

/*
 * 计算单元局部自由度对应的整体 6 自由度节点索引。
 * element：单元；global_dof：输出映射数组。
 */
void nl_element_global_dofs(const CcxElement *element, ccx_int *global_dof)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    int i;
    int j;

    for (i = 0; i < element->node_count; ++i) {
        for (j = 0; j < info->dof_per_node; ++j) {
            global_dof[i * info->dof_per_node + j] =
                element->node_index[i] * 6 + j;
        }
    }
}

/*
 * 把一组单元局部载荷按比例散射到整体外载荷向量。
 * workspace：求解工作区；local_load：局部载荷；global_dof：局部到整体映射；
 * local_dof_count：局部自由度数；scale：当前时间的载荷比例。
 */
static void nl_scatter_external_load(CcxNlWorkspace *workspace,
                                     const double *local_load,
                                     const ccx_int *global_dof,
                                     int local_dof_count, double scale)
{
    int i;

    for (i = 0; i < local_dof_count; ++i) {
        workspace->external_global[global_dof[i]] += scale * local_load[i];
    }
}

/*
 * 求压力类分布载荷在当前分析步时间下的压力值与时间缩放因子。
 * workspace：求解工作区；dload：分布载荷记录；time：当前分析步时间；
 * pressure_value：输出未乘时间缩放的压力值；scale：输出时间缩放因子；
 * error：错误对象。P?NP 节点驱动压力已包含指定位移与时间因子，缩放因子为 1；
 * 普通压力返回原始幅值并按振幅或时间比例给出缩放因子。
 * 返回值：成功返回 CCX_OK，P?NP 约束无效返回相应错误码。
 */
static int nl_pressure_and_scale(CcxNlWorkspace *workspace,
                                 const CcxDistributedLoad *dload,
                                 double time, double *pressure_value,
                                 double *scale, CcxError *error)
{
    const CcxModel *model = workspace->model;
    double period = workspace->spec->static_time_period;

    if (dload->pressure_node_index >= 0) {
        ccx_int pnode = dload->pressure_node_index;
        double prescribed;
        ccx_int amplitude;
        double factor;

        if (pnode < 0 || pnode >= model->node_count ||
            !ccx_model_constraint_value(model, pnode, 2, NULL, NULL)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*DLOAD P?NP 引用的节点缺少第 2 自由度约束");
            return error->code;
        }
        prescribed = workspace->prescribed_global[pnode * 6 + 1];
        amplitude = workspace->prescribed_amplitude[pnode * 6 + 1];
        if (amplitude >= 0) {
            factor = ccx_model_amplitude_value_time(
                model, amplitude, time,
                workspace->spec->amplitude_time_offset);
        } else {
            factor = time / period;
        }
        *pressure_value = prescribed * factor;
        *scale = 1.0;
    } else {
        *pressure_value = dload->magnitude;
        if (dload->amplitude_index >= 0) {
            *scale = ccx_model_amplitude_value_time(
                model, dload->amplitude_index, time,
                workspace->spec->amplitude_time_offset);
        } else if (workspace->dload_baseline != NULL) {
            size_t index = (size_t)(dload - model->dloads);
            double baseline =
                (index < (size_t)model->dload_count)
                    ? workspace->dload_baseline[index]
                    : 0.0;
            double factor = time / period;

            *pressure_value =
                baseline + (dload->magnitude - baseline) * factor;
            *scale = 1.0;
        } else {
            *scale = time / period;
        }
    }
    return CCX_OK;
}

/*
 * 按给定分析步时间装配当前步全部机械外载荷。
 * workspace：已初始化工作区；time：当前分析步时间；
 * error：错误对象。无振幅载荷按时间占分析步总时间的比例线性加载，
 * 带振幅载荷按振幅曲线在 time 处的值缩放。NLGEOM 下实体面压力和壳中面压力在当前
 * 变形构型上计算，使用 workspace->u_global 的当前节点位移。
 * 返回值：成功返回 CCX_OK，载荷或内存错误返回相应错误码。
 */
int nl_assemble_external_loads(CcxNlWorkspace *workspace,
                                      double time, CcxError *error)
{
    const CcxModel *model = workspace->model;
    double period = workspace->spec->static_time_period;
    ccx_int i;
    int a;
    int status;
    double scale;
    double local_load[CCX_MAX_ELEMENT_DOFS];
    double local_u[CCX_MAX_ELEMENT_DOFS];
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];

    memset(workspace->external_global, 0,
           (workspace->global_dof_count > 0 ? workspace->global_dof_count : 1) *
               sizeof(*workspace->external_global));
    for (i = 0; i < model->load_count; ++i) {
        ccx_int g = model->loads[i].node_index * 6 +
                    (ccx_int)(model->loads[i].dof - 1);
        if (g < 0 || (size_t)g >= workspace->global_dof_count ||
            !workspace->active[g]) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "集中载荷作用在非活动的自由度上");
            return error->code;
        }
        if (workspace->load_baseline != NULL) {
            double baseline = workspace->load_baseline[i];
            double target = model->loads[i].value;
            if (model->loads[i].amplitude_index >= 0) {
                scale = ccx_model_amplitude_value_time(
                    model, model->loads[i].amplitude_index, time,
                    workspace->spec->amplitude_time_offset);
                workspace->external_global[g] += target * scale;
            } else {
                scale = time / period;
                workspace->external_global[g] +=
                    baseline + (target - baseline) * scale;
            }
        } else {
            if (model->loads[i].amplitude_index >= 0) {
                scale = ccx_model_amplitude_value_time(
                    model, model->loads[i].amplitude_index, time,
                    workspace->spec->amplitude_time_offset);
            } else {
                scale = time / period;
            }
            workspace->external_global[g] += scale * model->loads[i].value;
        }
    }
    for (i = 0; i < model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];
        const CcxNlElementCache *cache;
        const CcxElement *element;
        int local_dof_count;
        double pressure_value = dload->magnitude;
        int is_pressure_kind =
            (dload->kind == CCX_DLOAD_PRESSURE ||
             dload->kind == CCX_DLOAD_SHELL_PRESSURE ||
             dload->kind == CCX_DLOAD_BEAM_PRESSURE);

        if (dload->element_index < 0 ||
            (size_t)dload->element_index >=
                (size_t)workspace->element_count) {
            continue;
        }
        cache = &workspace->elements[dload->element_index];
        if (cache->info == NULL) {
            continue;
        }
        element = cache->element;
        local_dof_count = cache->local_dof_count;
        if (is_pressure_kind) {
            status = nl_pressure_and_scale(workspace, dload, time,
                                           &pressure_value, &scale, error);
            if (status != CCX_OK) {
                return status;
            }
        }

        memset(local_load, 0, (size_t)local_dof_count * sizeof(*local_load));
        nl_element_global_dofs(element, global_dof);
        status = CCX_OK;
        if (dload->kind == CCX_DLOAD_PRESSURE) {
            if (workspace->spec->nlgeom) {
                for (a = 0; a < local_dof_count; ++a) {
                    local_u[a] =
                        workspace->u_global[global_dof[a]];
                }
                status = ccx_solid_pressure_load_follower(
                    &cache->solid, local_u, dload->face, pressure_value,
                    local_load, NULL, 0, error);
            } else {
                status = ccx_solid_pressure_load(
                    &cache->solid, dload->face, pressure_value, local_load,
                    error);
            }
        } else if (dload->kind == CCX_DLOAD_SHELL_PRESSURE) {
            if (workspace->spec->nlgeom) {
                for (a = 0; a < local_dof_count; ++a) {
                    local_u[a] =
                        workspace->u_global[global_dof[a]];
                }
                status = ccx_shell_pressure_load_follower(
                    &cache->shell, local_u, pressure_value, local_load,
                    NULL, 0, error);
            } else {
                status = ccx_shell_pressure_load(
                    &cache->shell, pressure_value, local_load, error);
            }
        } else if (dload->kind == CCX_DLOAD_BEAM_PRESSURE) {
            status = ccx_beam_distributed_load_section(
                element->type, &cache->beam, cache->section, dload->face,
                pressure_value, local_load, error);
        } else if (dload->kind == CCX_DLOAD_CENTRIF) {
            if (cache->info->category == CCX_CATEGORY_TRUSS) {
                if (element->type == CCX_ELEMENT_T2D2 ||
                    element->type == CCX_ELEMENT_T3D3) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "T2D2/T3D3 桁架不支持离心载荷：%" PRId64,
                                  element->id);
                    status = error->code;
                } else {
                    status = ccx_truss_centrifugal_load(
                        (const double (*)[3])cache->reference_coordinates,
                        &cache->truss, cache->material, cache->section->area,
                        dload->omega_squared, dload->center, dload->axis,
                        local_load, error);
                }
            } else if (cache->info->category == CCX_CATEGORY_BEAM) {
                status = ccx_beam_centrifugal_load(
                    element->type, &cache->beam, cache->section,
                    (const double (*)[3])cache->reference_coordinates,
                    cache->material->density, dload->omega_squared,
                    dload->center, dload->axis, local_load, error);
            } else if (cache->info->category == CCX_CATEGORY_SHELL) {
                status = ccx_shell_centrifugal_load(
                    &cache->shell, cache->material->density,
                    dload->omega_squared, dload->center, dload->axis,
                    local_load, error);
            } else if (cache->info->category == CCX_CATEGORY_MEMBRANE) {
                status = ccx_membrane_centrifugal_load(
                    &cache->membrane, cache->material->density,
                    dload->omega_squared, dload->center, dload->axis,
                    local_load, error);
            } else {
                status = ccx_solid_centrifugal_load(
                    &cache->solid, cache->material->density,
                    dload->omega_squared, dload->center, dload->axis,
                    local_load, error);
            }
        } else if (dload->kind == CCX_DLOAD_GRAVITY) {
            double acceleration[3];
            for (a = 0; a < 3; ++a) {
                acceleration[a] =
                    dload->magnitude * dload->direction[a];
            }
            if (cache->info->category == CCX_CATEGORY_TRUSS) {
                if (element->type == CCX_ELEMENT_T3D3) {
                    status = ccx_truss_3d_body_load(
                        (const double (*)[3])cache->reference_coordinates,
                        cache->material->density, acceleration,
                        cache->section->area, local_load, error);
                } else {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "该桁架单元不支持重力体力载荷：%" PRId64,
                                  element->id);
                    status = error->code;
                }
            } else if (cache->info->category == CCX_CATEGORY_BEAM) {
                status = ccx_beam_gravity_load(
                    element->type, &cache->beam, cache->section,
                    cache->material->density, acceleration, local_load, error);
            } else if (cache->info->category == CCX_CATEGORY_SHELL) {
                status = ccx_shell_gravity_load(
                    &cache->shell, cache->material->density, acceleration,
                    local_load, error);
            } else if (cache->info->category == CCX_CATEGORY_MEMBRANE) {
                status = ccx_membrane_gravity_load(
                    &cache->membrane, cache->material->density, acceleration,
                    local_load, error);
            } else {
                status = ccx_solid_body_load(
                    &cache->solid, cache->material->density, acceleration,
                    local_load, error);
            }
        } else {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷类型无效");
            status = error->code;
        }
        if (status != CCX_OK) {
            return status;
        }
        if (!is_pressure_kind && dload->amplitude_index >= 0) {
            scale = ccx_model_amplitude_value_time(
                model, dload->amplitude_index, time,
                workspace->spec->amplitude_time_offset);
        } else if (!is_pressure_kind) {
            scale = time / period;
        }
        nl_scatter_external_load(workspace, local_load, global_dof,
                                 local_dof_count, scale);
    }
    memset(workspace->external_free, 0,
           (workspace->free_count > 0 ? workspace->free_count : 1) *
               sizeof(*workspace->external_free));
    for (size_t g = 0; g < workspace->global_dof_count; ++g) {
        NlDofTerm single;
        const NlDofTerm *terms;
        int count;
        int term;
        nl_dof_terms(workspace->free_index, workspace->expansions,
                     (ccx_int)g, &single, &terms, &count);
        for (term = 0; term < count; ++term) {
            workspace->external_free[terms[term].index] +=
                terms[term].coefficient * workspace->external_global[g];
        }
    }
    return CCX_OK;
}

/*
 * 把一个单元局部切线矩阵经多点约束展开散射到自由方程稀疏矩阵。
 * workspace：求解工作区；global_dof：局部自由度到整体自由度映射；
 * local_dof_count：局部自由度数；local_k：行主序局部切线矩阵；
 * error：错误对象。函数追加稀疏条目并累加对角线。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int nl_scatter_local_tangent(CcxNlWorkspace *workspace,
                                    const ccx_int *global_dof,
                                    int local_dof_count,
                                    const double *local_k,
                                    CcxError *error)
{
    int a;
    int b;
    int ia;
    int ib;
    int count_a;
    int count_b;
    NlDofTerm single_a;
    NlDofTerm single_b;
    const NlDofTerm *terms_a;
    const NlDofTerm *terms_b;
    int status;

    for (a = 0; a < local_dof_count; ++a) {
        nl_dof_terms(workspace->free_index, workspace->expansions,
                     global_dof[a], &single_a, &terms_a, &count_a);
        if (count_a == 0) {
            continue;
        }
        for (b = 0; b < local_dof_count; ++b) {
            double local_value = local_k[
                (size_t)a * (size_t)local_dof_count + (size_t)b];
            if (local_value == 0.0) {
                continue;
            }
            nl_dof_terms(workspace->free_index, workspace->expansions,
                         global_dof[b], &single_b, &terms_b, &count_b);
            if (count_b == 0) {
                continue;
            }
            for (ia = 0; ia < count_a; ++ia) {
                for (ib = 0; ib < count_b; ++ib) {
                    double value = local_value *
                                   terms_a[ia].coefficient *
                                   terms_b[ib].coefficient;
                    ccx_int fa = terms_a[ia].index;
                    ccx_int fb = terms_b[ib].index;
                    if (value == 0.0) {
                        continue;
                    }
                    status = nl_append_entry(workspace, fa, fb, value,
                                             error);
                    if (status != CCX_OK) {
                        return status;
                    }
                    if (fa == fb) {
                        workspace->diagonal[fa] += value;
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 按当前 REF 平移与 ROT 节点有限转动向量更新刚性体从节点的当前位置，
 * 并把多点约束展开系数更新为当前有限转动运动学的解析切线。
 * workspace：已由自由方程与固定指定位移展开独立自由度的求解工作区；
 * error：错误对象。函数修改 u_global 中从节点平移自由度、expansions 中
 * 从节点依赖自由度的自由方程系数；固定 REF/ROT 自由度通过 u_global 中的
 * 当前指定位移进入非线性约束，不产生自由方程切线项。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int nl_rigid_update_dependents(CcxNlWorkspace *workspace,
                                      CcxError *error)
{
    const CcxModel *model = workspace->model;
    size_t b;

    if (!workspace->has_rigid_body) {
        return CCX_OK;
    }
    for (b = 0; b < (size_t)model->rigid_body_count; ++b) {
        const CcxRigidBody *body = &model->rigid_bodies[b];
        ccx_int ref = body->ref_node_index;
        ccx_int rot = body->rot_node_index;
        double w[3];
        double R[3][3];
        double dR[3][3][3];
        double u_ref[3];
        ccx_int n;
        int j;
        int k;
        int m;

        for (j = 0; j < 3; ++j) {
            w[j] = workspace->u_global[(size_t)rot * 6 + (size_t)j];
            u_ref[j] = workspace->u_global[(size_t)ref * 6 + (size_t)j];
        }
        nl_rigid_rotation_derivative(w, R, dR);
        for (n = 0; n < body->node_count; ++n) {
            ccx_int node = body->node_indices[n];
            double r[3];

            for (j = 0; j < 3; ++j) {
                r[j] = model->nodes[node].xyz[j] -
                       model->nodes[ref].xyz[j];
            }
            for (j = 0; j < 3; ++j) {
                double value = u_ref[j];
                NlDofExpansion *expansion =
                    &workspace->expansions[(size_t)node * 6 + (size_t)j];
                int status;

                for (m = 0; m < 3; ++m) {
                    value += (R[j][m] - ((j == m) ? 1.0 : 0.0)) * r[m];
                }
                workspace->u_global[(size_t)node * 6 + (size_t)j] = value;
                expansion->count = 0;
                expansion->fixed_count = 0;
                if (workspace->free_index[(size_t)ref * 6 + (size_t)j] !=
                    CCX_INDEX_NONE) {
                    status = nl_expansion_add(
                        expansion,
                        workspace->free_index[(size_t)ref * 6 + (size_t)j],
                        1.0, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                }
                for (k = 0; k < 3; ++k) {
                    double coefficient = 0.0;

                    for (m = 0; m < 3; ++m) {
                        coefficient += dR[j][m][k] * r[m];
                    }
                    if (workspace->free_index[
                            (size_t)rot * 6 + (size_t)k] ==
                        CCX_INDEX_NONE) {
                        continue;
                    }
                    status = nl_expansion_add(
                        expansion,
                        workspace->free_index[
                            (size_t)rot * 6 + (size_t)k],
                        coefficient, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 由自由方程位移展开整体自由度向量，按给定时间装配当前位置内力与可选切线。
 * workspace：工作区；u_free：自由方程位移；time：当前分析步时间；
 * tangent_needed：是否装配切线；residual_norm：输出自由方程最大残差；
 * error：错误对象。所有积分点试验历史都由已提交历史重新计算，不修改已提交状态。
 * 返回值：成功返回 CCX_OK，单元或矩阵装配失败返回相应错误码。
 */
int nl_assemble_system(CcxNlWorkspace *workspace,
                              const double *u_free, double time,
                              int tangent_needed, double *residual_norm,
                              CcxError *error)
{
    const CcxModel *model = workspace->model;
    size_t i;
    int a;
    int status;
    double norm = 0.0;
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    double local_temperature[CCX_MAX_ELEMENT_NODES];
    double local_total_temperature[CCX_MAX_ELEMENT_NODES];
    double time_increment;

    time_increment = time - workspace->committed_time;
    if (time_increment < 0.0) {
        time_increment = 0.0;
    }

    memset(workspace->u_global, 0,
           workspace->global_dof_count * sizeof(*workspace->u_global));
    for (i = 0; i < workspace->global_dof_count; ++i) {
        if (workspace->free_index[i] != CCX_INDEX_NONE) {
            workspace->u_global[i] =
                u_free[workspace->free_index[i]];
        }
    }
    {
        double period = workspace->spec->static_time_period;
        double ramp = (period > 0.0) ? (time / period) : 0.0;

        workspace->contact.contact_ramp_fraction = ramp;
        for (i = 0; i < (size_t)model->node_count; ++i) {
            if (workspace->temperature_direct) {
                workspace->temperature_change[i] =
                    workspace->temperature_total[i] -
                    model->nodes[i].initial_temperature;
            } else if (workspace->has_temperature) {
                double start = workspace->temperature_start[i];

                workspace->temperature_total[i] =
                    start + (workspace->temperature_target[i] - start) *
                                ramp;
                workspace->temperature_change[i] =
                    workspace->temperature_total[i] -
                    model->nodes[i].initial_temperature;
            } else {
                workspace->temperature_change[i] = 0.0;
                workspace->temperature_total[i] =
                    model->nodes[i].initial_temperature;
            }
        }
        for (i = 0; i < workspace->global_dof_count; ++i) {
            ccx_int amplitude = workspace->prescribed_amplitude[i];
            double factor;
            if (!workspace->fixed[i]) {
                continue;
            }
            if (workspace->prescribed_global[i] == 0.0 &&
                (workspace->prescribed_start == NULL ||
                 workspace->prescribed_start[i] == 0.0)) {
                continue;
            }
            if (amplitude >= 0) {
                factor = ccx_model_amplitude_value_time(
                    model, amplitude, time,
                    workspace->spec->amplitude_time_offset);
            } else if (workspace->prescribed_step) {
                factor = 1.0;
            } else {
                factor = ramp;
            }
            if (amplitude >= 0) {
                workspace->u_global[i] =
                    workspace->prescribed_global[i] * factor;
            } else if (workspace->prescribed_start != NULL) {
                workspace->u_global[i] =
                    workspace->prescribed_start[i] +
                    (workspace->prescribed_global[i] -
                     workspace->prescribed_start[i]) *
                        factor;
            } else {
                workspace->u_global[i] =
                    workspace->prescribed_global[i] * factor;
            }
        }
        /*
         * 多点约束依赖自由度按自由方程位移与当前固定指定位移（含时间
         * ramp/振幅）组合，预紧参考节点指定位移通过固定自由度系数进入
         * 常数偏移；非预紧模型固定项为空，行为与既有齐次消元一致。
         */
        for (i = 0; i < workspace->global_dof_count; ++i) {
            const NlDofExpansion *expansion = &workspace->expansions[i];
            double value = 0.0;
            int term;

            if (expansion->count == 0 &&
                expansion->fixed_count == 0) {
                continue;
            }
            for (term = 0; term < expansion->count; ++term) {
                value += expansion->terms[term].coefficient *
                         u_free[expansion->terms[term].index];
            }
            for (term = 0; term < expansion->fixed_count; ++term) {
                value += expansion->fixed_terms[term].coefficient *
                         workspace->u_global[
                             expansion->fixed_terms[term].index];
            }
            workspace->u_global[i] = value;
        }
    }
    status = nl_rigid_update_dependents(workspace, error);
    if (status != CCX_OK) {
        return status;
    }
    status = nl_mpc_update_dependents(workspace, error);
    if (status != CCX_OK) {
        return status;
    }
    status = nl_assemble_external_loads(workspace, time, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(workspace->internal_global, 0,
           workspace->global_dof_count * sizeof(*workspace->internal_global));
    memset(workspace->internal_free, 0,
           workspace->free_count * sizeof(*workspace->internal_free));
    if (tangent_needed) {
        workspace->entry_count = 0;
        memset(workspace->diagonal, 0,
               workspace->free_count * sizeof(*workspace->diagonal));
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        CcxNlElementCache *cache = &workspace->elements[i];
        int local_dof_count = cache->local_dof_count;
        const CcxMaterialHistory *history = NULL;
        CcxMaterialHistory *trial_history = NULL;
        if (cache->info == NULL) {
            continue;
        }
        if (cache->integration_point_count > 0) {
            history = &workspace->history[cache->state_offset];
            trial_history = &workspace->trial_history[cache->state_offset];
        }
        nl_element_global_dofs(cache->element, global_dof);
        for (a = 0; a < local_dof_count; ++a) {
            workspace->local_u[a] = workspace->u_global[global_dof[a]];
        }
        for (a = 0; a < cache->node_count; ++a) {
            local_temperature[a] =
                workspace->temperature_change[cache->element->node_index[a]];
            local_total_temperature[a] =
                workspace->temperature_total[cache->element->node_index[a]];
        }
        if (cache->info->category == CCX_CATEGORY_TRUSS ||
            cache->info->category == CCX_CATEGORY_BEAM ||
            cache->info->category == CCX_CATEGORY_SHELL ||
            cache->info->category == CCX_CATEGORY_MEMBRANE) {
            status = nl_update_element_temperature_material(
                cache, workspace->temperature_total, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        status = nl_element_internal(
            cache, workspace->local_u, workspace->local_f,
            tangent_needed ? workspace->local_k : NULL, history,
            trial_history, local_temperature, local_total_temperature,
            time_increment, time, error);
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < local_dof_count; ++a) {
            ccx_int gd = global_dof[a];
            workspace->internal_global[gd] += workspace->local_f[a];
        }
        if (tangent_needed) {
            status = nl_scatter_local_tangent(
                workspace, global_dof, local_dof_count,
                workspace->local_k, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    if (tangent_needed) {
        for (i = 0; i < (size_t)model->dload_count; ++i) {
            const CcxDistributedLoad *dload = &model->dloads[i];
            CcxNlElementCache *cache;
            int local_dof_count;
            double pressure_value;
            double scale;
            double effective_pressure;

            if (dload->element_index < 0 ||
                (size_t)dload->element_index >=
                    (size_t)workspace->element_count) {
                continue;
            }
            cache = &workspace->elements[dload->element_index];
            if (cache->info == NULL) {
                continue;
            }
            local_dof_count = cache->local_dof_count;
            if (dload->kind != CCX_DLOAD_PRESSURE &&
                dload->kind != CCX_DLOAD_SHELL_PRESSURE) {
                continue;
            }
            if (!workspace->spec->nlgeom) {
                continue;
            }
            status = nl_pressure_and_scale(workspace, dload, time,
                                           &pressure_value, &scale, error);
            if (status != CCX_OK) {
                return status;
            }
            effective_pressure = pressure_value * scale;
            if (effective_pressure == 0.0) {
                continue;
            }
            nl_element_global_dofs(cache->element, global_dof);
            for (a = 0; a < local_dof_count; ++a) {
                workspace->local_u[a] = workspace->u_global[global_dof[a]];
            }
            if (dload->kind == CCX_DLOAD_PRESSURE) {
                status = ccx_solid_pressure_load_follower(
                    &cache->solid, workspace->local_u, dload->face,
                    effective_pressure, workspace->local_f,
                    workspace->local_k, !workspace->use_dense, error);
            } else {
                status = ccx_shell_pressure_load_follower(
                    &cache->shell, workspace->local_u, effective_pressure,
                    workspace->local_f, workspace->local_k,
                    !workspace->use_dense, error);
            }
            if (status != CCX_OK) {
                return status;
            }
            status = nl_scatter_local_tangent(
                workspace, global_dof, local_dof_count,
                workspace->local_k, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    {
        CcxNlContactSink sink;
        sink.workspace = workspace;
        sink.error = error;
        sink.failed = 0;
        status = ccx_contact_assemble(
            &workspace->contact, workspace->u_global, tangent_needed,
            nl_contact_force_sink,
            tangent_needed ? nl_contact_entry_sink : NULL, &sink, error);
        if (status != CCX_OK) {
            return status;
        }
        if (sink.failed) {
            return error->code;
        }
    }
    for (i = 0; i < workspace->global_dof_count; ++i) {
        NlDofTerm single;
        const NlDofTerm *terms;
        int count;
        int term;
        nl_dof_terms(workspace->free_index, workspace->expansions,
                     (ccx_int)i, &single, &terms, &count);
        for (term = 0; term < count; ++term) {
            workspace->internal_free[terms[term].index] +=
                terms[term].coefficient * workspace->internal_global[i];
        }
    }
    for (i = 0; i < workspace->free_count; ++i) {
        double value = workspace->internal_free[i] -
                       workspace->external_free[i];
        workspace->residual[i] = value;
        if (fabs(value) > norm) {
            norm = fabs(value);
        }
    }
    if (residual_norm != NULL) {
        *residual_norm = norm;
    }
    return CCX_OK;
}

/*
 * 计算自由方程向量的最大绝对值范数。
 * vector：向量；count：长度。
 * 返回值：最大绝对值。
 */
double nl_vector_norm(const double *vector, size_t count)
{
    size_t i;
    double norm = 0.0;

    for (i = 0; i < count; ++i) {
        if (fabs(vector[i]) > norm) {
            norm = fabs(vector[i]);
        }
    }
    return norm;
}

/*
 * 用带部分主元的高斯消元求解小规模非对称线性方程组。
 * equation_count：方程数；entries、entry_count：稀疏条目；rhs：右端向量；
 * solution：输出解向量；diagonal_shift：仅在求解时叠加到矩阵对角线的
 * 数值正则化量（不改变物理残差）；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足或矩阵奇异返回相应错误码。
 */
static int nl_dense_solve_impl(size_t equation_count,
                               const CcxSolverEntry *entries,
                               size_t entry_count, const double *rhs,
                               double *solution, double diagonal_shift,
                               CcxError *error)
{
    double *matrix;
    double *rhs_copy;
    double *work_solution;
    double max_value = 0.0;
    size_t i;
    size_t j;
    size_t k;
    size_t entry;
    int status = CCX_OK;

    matrix = (double *)calloc(equation_count * equation_count,
                              sizeof(*matrix));
    rhs_copy = (double *)calloc(equation_count, sizeof(*rhs_copy));
    work_solution = (double *)calloc(equation_count, sizeof(*work_solution));
    if (matrix == NULL || rhs_copy == NULL || work_solution == NULL) {
        free(matrix);
        free(rhs_copy);
        free(work_solution);
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配稠密线性求解数组失败");
        return error->code;
    }
    for (entry = 0; entry < entry_count; ++entry) {
        if (entries[entry].row >= 0 && entries[entry].col >= 0 &&
            (size_t)entries[entry].row < equation_count &&
            (size_t)entries[entry].col < equation_count) {
            matrix[(size_t)entries[entry].row * equation_count +
                   (size_t)entries[entry].col] += entries[entry].value;
        }
    }
    if (diagonal_shift != 0.0) {
        for (i = 0; i < equation_count; ++i) {
            matrix[i * equation_count + i] += diagonal_shift;
        }
    }
    for (i = 0; i < equation_count; ++i) {
        rhs_copy[i] = rhs[i];
        for (j = 0; j < equation_count; ++j) {
            if (fabs(matrix[i * equation_count + j]) > max_value) {
                max_value = fabs(matrix[i * equation_count + j]);
            }
        }
    }
    if (!(max_value > 0.0)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "几何非线性切线矩阵为零");
        status = error->code;
        goto cleanup;
    }
    for (k = 0; k < equation_count; ++k) {
        size_t pivot = k;
        double pivot_value = fabs(matrix[k * equation_count + k]);
        for (i = k + 1; i < equation_count; ++i) {
            double value = fabs(matrix[i * equation_count + k]);
            if (value > pivot_value) {
                pivot_value = value;
                pivot = i;
            }
        }
        if (!(pivot_value > max_value * 1.0e-14)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "几何非线性切线矩阵奇异或病态");
            status = error->code;
            goto cleanup;
        }
        if (pivot != k) {
            for (j = k; j < equation_count; ++j) {
                double swap = matrix[k * equation_count + j];
                matrix[k * equation_count + j] =
                    matrix[pivot * equation_count + j];
                matrix[pivot * equation_count + j] = swap;
            }
            {
                double swap = rhs_copy[k];
                rhs_copy[k] = rhs_copy[pivot];
                rhs_copy[pivot] = swap;
            }
        }
        for (i = k + 1; i < equation_count; ++i) {
            double factor = matrix[i * equation_count + k] /
                            matrix[k * equation_count + k];
            if (factor == 0.0) {
                continue;
            }
            matrix[i * equation_count + k] = 0.0;
            for (j = k + 1; j < equation_count; ++j) {
                matrix[i * equation_count + j] -=
                    factor * matrix[k * equation_count + j];
            }
            rhs_copy[i] -= factor * rhs_copy[k];
        }
    }
    for (i = equation_count; i > 0; --i) {
        size_t row = i - 1;
        double value = rhs_copy[row];
        for (j = row + 1; j < equation_count; ++j) {
            value -= matrix[row * equation_count + j] *
                     work_solution[j];
        }
        work_solution[row] = value / matrix[row * equation_count + row];
        if (!isfinite(work_solution[row])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "几何非线性线性方程组解包含非有限数");
            status = error->code;
            goto cleanup;
        }
    }
    memcpy(solution, work_solution, equation_count * sizeof(*solution));

cleanup:
    free(matrix);
    free(rhs_copy);
    free(work_solution);
    return status;
}

/*
 * 用带部分主元的高斯消元求解小规模非对称线性方程组。
 * equation_count：方程数；entries、entry_count：稀疏条目；rhs：右端向量；
 * solution：输出解向量；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足或矩阵奇异返回相应错误码。
 */
int nl_dense_solve(size_t equation_count,
                   const CcxSolverEntry *entries, size_t entry_count,
                   const double *rhs, double *solution, CcxError *error)
{
    return nl_dense_solve_impl(equation_count, entries, entry_count, rhs,
                               solution, 0.0, error);
}

/*
 * 在切线矩阵对角线叠加数值正则化后求解小规模非对称线性方程组。
 * equation_count：方程数；entries、entry_count：稀疏条目；rhs：右端向量；
 * solution：输出解向量；diagonal_shift：对角线正则化量；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足或矩阵奇异返回相应错误码。
 * 正则化仅用于奇异初始切线的数值启动；平衡残差和收敛解不包含该项。
 */
int nl_dense_solve_shifted(size_t equation_count,
                           const CcxSolverEntry *entries,
                           size_t entry_count, const double *rhs,
                           double *solution, double diagonal_shift,
                           CcxError *error)
{
    return nl_dense_solve_impl(equation_count, entries, entry_count, rhs,
                               solution, diagonal_shift, error);
}
