/*
 * 线性静力预紧模型依赖多点约束的整体块消元源文件。
 */

#include "analysis_internal.h"

/*
 * 对预紧模型使用整体依赖方程块求解自由度展开：允许预紧切向/法向 MPC
 * 之间形成相互引用的小型耦合块，通过带主元选取的 Gauss-Jordan 消元
 * 求得依赖自由度相对基本自由方程与固定指定值的展开。
 * model：模型；dep_equation：自由度到方程索引映射；free_index：基本自由
 * 方程映射；active、fixed：活动与固定掩码；prescribed_value：固定指定值；
 * expansions：输出依赖自由度展开式；constant：输出常数位移偏移；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，矩阵奇异、内存不足或方程非法返回错误码。
 */
int analysis_resolve_dependency_system_general(
    const CcxModel *model, const ccx_int *dep_equation,
    const ccx_int *free_index, const unsigned char *active,
    const unsigned char *fixed, const double *prescribed_value,
    CcxDofExpansion *expansions, double *constant, CcxError *error)
{
    ccx_int equation_count = model->equation_count;
    size_t n;
    size_t columns;
    double *aug = NULL;
    double *row_scale = NULL;
    double *rhs_constant = NULL;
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
        n > SIZE_MAX / sizeof(*rhs_constant) ||
        n > SIZE_MAX / sizeof(*dependent_dofs)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "预紧多点约束方程过多");
        return error->code;
    }
    columns = 2 * n;
    aug = (double *)calloc(n * columns, sizeof(*aug));
    row_scale = (double *)calloc(n, sizeof(*row_scale));
    rhs_constant = (double *)calloc(n, sizeof(*rhs_constant));
    dependent_dofs = (ccx_int *)calloc(n, sizeof(*dependent_dofs));
    if (aug == NULL || row_scale == NULL || rhs_constant == NULL ||
        dependent_dofs == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配预紧多点约束消元矩阵失败");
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
                rhs_constant[i] += coefficient * prescribed_value[other];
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
            for (size_t column = 0; column < columns; ++column) {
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
    for (i = 0; i < n; ++i) {
        double value = 0.0;

        for (j = 0; j < n; ++j) {
            value -= aug[i * columns + n + j] * rhs_constant[j];
        }
        constant[dependent_dofs[i]] += value;
    }
    for (j = 0; j < n; ++j) {
        const CcxMpcEquation *equation = &model->equations[j];
        int term_index;

        for (term_index = 0; term_index < equation->term_count;
             ++term_index) {
            const CcxMpcTerm *term = &equation->terms[term_index];
            ccx_int other = term->node_index * 6 + (term->dof - 1);
            double coefficient;

            if (free_index[other] == CCX_INDEX_NONE) {
                continue;
            }
            coefficient = term->coefficient / row_scale[j];
            if (coefficient == 0.0) {
                continue;
            }
            for (i = 0; i < n; ++i) {
                double expansion_coefficient =
                    -aug[i * columns + n + j] * coefficient;

                if (expansion_coefficient == 0.0) {
                    continue;
                }
                status = analysis_expansion_add(
                    &expansions[dependent_dofs[i]], free_index[other],
                    expansion_coefficient, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        }
    }

cleanup:
    free(dependent_dofs);
    free(rhs_constant);
    free(row_scale);
    free(aug);
    return status;
}
