#include "solver.h"

#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/*
 * ARPACK 2.1 对称广义特征值例程的 Fortran 接口声明。
 * 所有整型和逻辑量按 ARPACK 静态库的 32 位接口传递。
 */
extern void dsaupd_(int *ido, char *bmat, int *n, char *which, int *nev,
                    double *tol, double *resid, int *ncv, double *v, int *ldv,
                    int *iparam, int *ipntr, double *workd, double *workl,
                    int *lworkl, int *info);
extern void dseupd_(int *rvec, char *howmny, int *select, double *d,
                    double *z, int *ldz, double *sigma, char *bmat, int *n,
                    char *which, int *nev, double *tol, double *resid,
                    int *ncv, double *v, int *ldv, int *iparam, int *ipntr,
                    double *workd, double *workl, int *lworkl, int *info);

/*
 * 用稀疏条目计算对称矩阵与向量的乘积。
 * n：方程数；entries：完整对称稀疏条目；entry_count：条目数；
 * x：输入向量；y：输出向量，长度 n。
 */
static void sparse_matvec(ccx_int n, const CcxSolverEntry *entries,
                          size_t entry_count, const double *x, double *y)
{
    size_t i;

    memset(y, 0, (size_t)n * sizeof(*y));
    for (i = 0; i < entry_count; ++i) {
        y[entries[i].row] += entries[i].value * x[entries[i].col];
    }
}

/*
 * 求单个标量广义特征值 A*x=lambda*B*x，用于一方程模型。
 * entries：稀疏条目；count：条目数；返回值：满足行列均为 0 的条目和。
 */
static double scalar_entry(const CcxSolverEntry *entries, size_t count)
{
    double value = 0.0;
    size_t i;

    for (i = 0; i < count; ++i) {
        if (entries[i].row == 0 && entries[i].col == 0) {
            value += entries[i].value;
        }
    }
    return value;
}

/*
 * 把稀疏对称条目累加为 n*n 稠密对称矩阵并对称化。
 * n：阶数；entries：稀疏条目；entry_count：条目数量；matrix：输出稠密矩阵。
 */
static void dense_accumulate_symmetric(int n, const CcxSolverEntry *entries,
                                       size_t entry_count, double *matrix)
{
    size_t i;
    int row;
    int col;

    memset(matrix, 0, (size_t)n * (size_t)n * sizeof(*matrix));
    for (i = 0; i < entry_count; ++i) {
        matrix[(size_t)entries[i].row * (size_t)n + (size_t)entries[i].col] +=
            entries[i].value;
    }
    for (row = 0; row < n; ++row) {
        for (col = row + 1; col < n; ++col) {
            double average =
                0.5 * (matrix[(size_t)row * (size_t)n + (size_t)col] +
                       matrix[(size_t)col * (size_t)n + (size_t)row]);
            matrix[(size_t)row * (size_t)n + (size_t)col] = average;
            matrix[(size_t)col * (size_t)n + (size_t)row] = average;
        }
    }
}

/*
 * 稠密对称正定矩阵 Cholesky 分解 B=L*L^T（下三角存储）。
 * n：阶数；matrix：输入矩阵；lower：输出下三角因子。
 * 返回值：成功返回 CCX_OK，非正定返回 CCX_ERR_SOLVER。
 */
static int dense_cholesky(int n, const double *matrix, double *lower,
                          CcxError *error)
{
    int i;
    int j;
    int k;

    memset(lower, 0, (size_t)n * (size_t)n * sizeof(*lower));
    for (i = 0; i < n; ++i) {
        for (j = 0; j <= i; ++j) {
            double sum = matrix[(size_t)i * (size_t)n + (size_t)j];
            for (k = 0; k < j; ++k) {
                sum -= lower[(size_t)i * (size_t)n + (size_t)k] *
                       lower[(size_t)j * (size_t)n + (size_t)k];
            }
            if (i == j) {
                if (!isfinite(sum) || !(sum > 0.0)) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "广义特征问题质量矩阵不正定");
                    return error->code;
                }
                lower[(size_t)i * (size_t)n + (size_t)i] = sqrt(sum);
            } else {
                lower[(size_t)i * (size_t)n + (size_t)j] =
                    sum / lower[(size_t)j * (size_t)n + (size_t)j];
            }
        }
    }
    return CCX_OK;
}

/*
 * 用 Cholesky 下三角因子求解 L*x=b。
 * n：阶数；lower：下三角因子；rhs：右端向量；solution：输出向量。
 */
static void dense_forward_solve(int n, const double *lower, const double *rhs,
                                double *solution)
{
    int i;
    int k;

    for (i = 0; i < n; ++i) {
        double sum = rhs[i];
        for (k = 0; k < i; ++k) {
            sum -= lower[(size_t)i * (size_t)n + (size_t)k] * solution[k];
        }
        solution[i] = sum / lower[(size_t)i * (size_t)n + (size_t)i];
    }
}

/*
 * 用 Cholesky 下三角因子求解 L^T*x=b。
 * n：阶数；lower：下三角因子；rhs：右端向量；solution：输出向量。
 */
static void dense_backward_solve_lt(int n, const double *lower,
                                    const double *rhs, double *solution)
{
    int i;
    int k;

    for (i = n - 1; i >= 0; --i) {
        double sum = rhs[i];
        for (k = i + 1; k < n; ++k) {
            sum -= lower[(size_t)k * (size_t)n + (size_t)i] * solution[k];
        }
        solution[i] = sum / lower[(size_t)i * (size_t)n + (size_t)i];
    }
}

/*
 * 对小规模广义对称特征问题使用稠密 Cholesky 化与 Jacobi 旋转求全部特征对。
 * n：方程数（不超过 64）；a_entries、a_entry_count：矩阵 A 稀疏条目；
 * b_entries、b_entry_count：正定矩阵 B 稀疏条目；requested_count：请求数量
 * （调用条件保证不小于 n）；eigenvalues：输出按升序排列的特征值；
 * eigenvectors：按列输出满足 x^T*B*x=1 的特征向量；mode_count：输出模态数；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int dense_generalized_eigen(ccx_int n, const CcxSolverEntry *a_entries,
                                   size_t a_entry_count,
                                   const CcxSolverEntry *b_entries,
                                   size_t b_entry_count, ccx_int requested_count,
                                   double *eigenvalues, double *eigenvectors,
                                   ccx_int *mode_count, CcxError *error)
{
    int size = (int)n;
    size_t count = (size_t)size * (size_t)size;
    double *a = NULL;
    double *b = NULL;
    double *lower = NULL;
    double *m = NULL;
    double *c = NULL;
    double *v = NULL;
    double *rhs = NULL;
    double *solution = NULL;
    double *diagonal = NULL;
    int p;
    int q;
    int r;
    int sweep;
    int converged = 0;
    int status = CCX_OK;

    a = (double *)malloc(count * sizeof(*a));
    b = (double *)malloc(count * sizeof(*b));
    lower = (double *)malloc(count * sizeof(*lower));
    m = (double *)malloc(count * sizeof(*m));
    c = (double *)malloc(count * sizeof(*c));
    v = (double *)malloc(count * sizeof(*v));
    rhs = (double *)malloc((size_t)size * sizeof(*rhs));
    solution = (double *)malloc((size_t)size * sizeof(*solution));
    diagonal = (double *)malloc((size_t)size * sizeof(*diagonal));
    if (a == NULL || b == NULL || lower == NULL || m == NULL || c == NULL ||
        v == NULL || rhs == NULL || solution == NULL || diagonal == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配密集特征值求解数组失败");
        status = error->code;
        goto cleanup;
    }
    dense_accumulate_symmetric(size, a_entries, a_entry_count, a);
    dense_accumulate_symmetric(size, b_entries, b_entry_count, b);
    status = dense_cholesky(size, b, lower, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (q = 0; q < size; ++q) {
        for (p = 0; p < size; ++p) {
            rhs[p] = a[(size_t)p * (size_t)size + (size_t)q];
        }
        dense_forward_solve(size, lower, rhs, solution);
        for (p = 0; p < size; ++p) {
            m[(size_t)p * (size_t)size + (size_t)q] = solution[p];
        }
    }
    for (p = 0; p < size; ++p) {
        for (q = 0; q < size; ++q) {
            rhs[q] = m[(size_t)p * (size_t)size + (size_t)q];
        }
        dense_forward_solve(size, lower, rhs, solution);
        for (q = 0; q < size; ++q) {
            c[(size_t)p * (size_t)size + (size_t)q] = solution[q];
        }
    }
    for (p = 0; p < size; ++p) {
        for (q = p + 1; q < size; ++q) {
            double average =
                0.5 * (c[(size_t)p * (size_t)size + (size_t)q] +
                       c[(size_t)q * (size_t)size + (size_t)p]);
            c[(size_t)p * (size_t)size + (size_t)q] = average;
            c[(size_t)q * (size_t)size + (size_t)p] = average;
        }
    }
    memset(v, 0, count * sizeof(*v));
    for (p = 0; p < size; ++p) {
        v[(size_t)p * (size_t)size + (size_t)p] = 1.0;
    }
    for (sweep = 0; sweep < 100; ++sweep) {
        double max_off = 0.0;
        double max_diag = 0.0;

        for (p = 0; p < size; ++p) {
            if (fabs(c[(size_t)p * (size_t)size + (size_t)p]) > max_diag) {
                max_diag = fabs(c[(size_t)p * (size_t)size + (size_t)p]);
            }
            for (q = p + 1; q < size; ++q) {
                double value = fabs(c[(size_t)p * (size_t)size + (size_t)q]);
                if (value > max_off) {
                    max_off = value;
                }
            }
        }
        if (max_off <= 1.0e-14 * (max_diag > 1.0 ? max_diag : 1.0)) {
            converged = 1;
            break;
        }
        for (p = 0; p < size - 1; ++p) {
            for (q = p + 1; q < size; ++q) {
                double apq = c[(size_t)p * (size_t)size + (size_t)q];
                double theta;
                double t;
                double cos_value;
                double sin_value;
                double app;
                double aqq;

                if (fabs(apq) <= 1.0e-300) {
                    continue;
                }
                theta = (c[(size_t)q * (size_t)size + (size_t)q] -
                         c[(size_t)p * (size_t)size + (size_t)p]) /
                        (2.0 * apq);
                if (fabs(theta) > 1.0e100) {
                    t = 1.0 / (2.0 * theta);
                } else {
                    t = ((theta >= 0.0) ? -1.0 : 1.0) /
                        (fabs(theta) + sqrt(1.0 + theta * theta));
                }
                cos_value = 1.0 / sqrt(1.0 + t * t);
                sin_value = t * cos_value;
                app = c[(size_t)p * (size_t)size + (size_t)p];
                aqq = c[(size_t)q * (size_t)size + (size_t)q];
                c[(size_t)p * (size_t)size + (size_t)p] =
                    app * cos_value * cos_value +
                    2.0 * apq * cos_value * sin_value +
                    aqq * sin_value * sin_value;
                c[(size_t)q * (size_t)size + (size_t)q] =
                    app * sin_value * sin_value -
                    2.0 * apq * cos_value * sin_value +
                    aqq * cos_value * cos_value;
                c[(size_t)p * (size_t)size + (size_t)q] = 0.0;
                c[(size_t)q * (size_t)size + (size_t)p] = 0.0;
                for (r = 0; r < size; ++r) {
                    double arp;
                    double arq;
                    double new_p;
                    double new_q;
                    double vrp;
                    double vrq;

                    if (r != p && r != q) {
                        arp = c[(size_t)r * (size_t)size + (size_t)p];
                        arq = c[(size_t)r * (size_t)size + (size_t)q];
                        new_p = cos_value * arp + sin_value * arq;
                        new_q = -sin_value * arp + cos_value * arq;
                        c[(size_t)r * (size_t)size + (size_t)p] = new_p;
                        c[(size_t)p * (size_t)size + (size_t)r] = new_p;
                        c[(size_t)r * (size_t)size + (size_t)q] = new_q;
                        c[(size_t)q * (size_t)size + (size_t)r] = new_q;
                    }
                    vrp = v[(size_t)r * (size_t)size + (size_t)p];
                    vrq = v[(size_t)r * (size_t)size + (size_t)q];
                    v[(size_t)r * (size_t)size + (size_t)p] =
                        cos_value * vrp + sin_value * vrq;
                    v[(size_t)r * (size_t)size + (size_t)q] =
                        -sin_value * vrp + cos_value * vrq;
                }
            }
        }
    }
    if (!converged) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "稠密特征值 Jacobi 迭代未收敛");
        status = error->code;
        goto cleanup;
    }
    for (p = 0; p < size; ++p) {
        diagonal[p] = c[(size_t)p * (size_t)size + (size_t)p];
    }
    for (p = 0; p < size - 1; ++p) {
        int best = p;
        for (q = p + 1; q < size; ++q) {
            if (diagonal[q] < diagonal[best]) {
                best = q;
            }
        }
        if (best != p) {
            double value = diagonal[p];
            diagonal[p] = diagonal[best];
            diagonal[best] = value;
            for (r = 0; r < size; ++r) {
                double tmp = v[(size_t)r * (size_t)size + (size_t)p];
                v[(size_t)r * (size_t)size + (size_t)p] =
                    v[(size_t)r * (size_t)size + (size_t)best];
                v[(size_t)r * (size_t)size + (size_t)best] = tmp;
            }
        }
    }
    for (p = 0; p < size && p < (int)requested_count; ++p) {
        double norm = 0.0;

        for (q = 0; q < size; ++q) {
            rhs[q] = v[(size_t)q * (size_t)size + (size_t)p];
        }
        dense_backward_solve_lt(size, lower, rhs, solution);
        for (q = 0; q < size; ++q) {
            norm += solution[q] * solution[q];
        }
        if (!isfinite(diagonal[p]) || !isfinite(norm) || !(norm > 0.0)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0, "密集特征向量求解出现非有限值");
            status = error->code;
            goto cleanup;
        }
        eigenvalues[p] = diagonal[p];
        for (q = 0; q < size; ++q) {
            eigenvectors[(size_t)p * (size_t)size + (size_t)q] = solution[q];
        }
    }
    *mode_count = (ccx_int)(size < (int)requested_count
                                ? size
                                : (int)requested_count);
    status = CCX_OK;

cleanup:
    free(diagonal);
    free(solution);
    free(rhs);
    free(v);
    free(c);
    free(m);
    free(lower);
    free(b);
    free(a);
    return status;
}

/*
 * 使用 ARPACK 对称位移反迭代模式求解 A*x=lambda*B*x。
 * equation_count：方程数；a_entries、a_entry_count：系数矩阵 A；
 * b_entries、b_entry_count：对称半正定矩阵 B；
 * requested_count：请求的最小代数特征值数量；tolerance：ARPACK 容差；
 * eigenvalues：输出特征值；eigenvectors：输出按列存放的特征向量；
 * mode_count：输出实际特征值数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，求解失败返回相应错误码。
 * 采用 OP=A^{-1}B 和零位移，输出按升序排列的原始广义特征值。
 */
int ccx_solver_arpack_generalized(
    ccx_int equation_count, const CcxSolverEntry *a_entries, size_t a_entry_count,
    const CcxSolverEntry *b_entries, size_t b_entry_count, ccx_int requested_count,
    double tolerance, double *eigenvalues, double *eigenvectors,
    ccx_int *mode_count, CcxError *error)
{
    int n;
    int nev;
    int ncv;
    int ldv;
    int lworkl;
    int ido = 0;
    int info = 0;
    int rvec = 1;
    int iparam[11];
    int ipntr[11];
    int *select = NULL;
    double *resid = NULL;
    double *v = NULL;
    double *workd = NULL;
    double *workl = NULL;
    double *z = NULL;
    double *d = NULL;
    double *rhs = NULL;
    double *solution = NULL;
    double sigma = 0.0;
    double tol;
    char bmat = 'G';
    char which[2] = {'L', 'A'};
    char howmny = 'A';
    CcxSolverInfo solver_info;
    int status;
    int i;
    int j;

    if (mode_count == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "ARPACK 输出数量指针为空");
        return error->code;
    }
    *mode_count = 0;
    if (equation_count <= 0 || requested_count <= 0 ||
        a_entries == NULL || b_entries == NULL ||
        eigenvalues == NULL || eigenvectors == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "ARPACK 输入参数无效");
        return error->code;
    }
    if (equation_count > INT_MAX) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "方程数超出 ARPACK 可表示的 32 位范围");
        return error->code;
    }
    tol = (tolerance > 0.0) ? tolerance : 1.0e-10;
    if (!(tol < 1.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "ARPACK 容差必须小于 1");
        return error->code;
    }
    if (equation_count == 1) {
        double a = scalar_entry(a_entries, a_entry_count);
        double b = scalar_entry(b_entries, b_entry_count);
        if (b == 0.0 || !isfinite(a) || !isfinite(b)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "广义特征问题在单方程情况下退化");
            return error->code;
        }
        eigenvalues[0] = a / b;
        eigenvectors[0] = 1.0;
        *mode_count = 1;
        return CCX_OK;
    }
    if (equation_count <= 64 && requested_count >= equation_count) {
        return dense_generalized_eigen(
            equation_count, a_entries, a_entry_count, b_entries, b_entry_count,
            requested_count, eigenvalues, eigenvectors, mode_count, error);
    }
    n = (int)equation_count;
    nev = (int)requested_count;
    if (nev >= n) {
        nev = n - 1;
    }
    if (nev <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "请求的特征值数量无效");
        return error->code;
    }
    ncv = 2 * nev + 1;
    if (ncv > n) {
        ncv = n;
    }
    if (ncv <= nev) {
        ncv = nev + 1;
    }
    if (ncv > n) {
        ncv = n;
    }
    if ((size_t)ncv > SIZE_MAX / (size_t)n) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "ARPACK 基向量数组过大");
        return error->code;
    }
    lworkl = ncv * (ncv + 8);
    if (lworkl <= 0) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "ARPACK 工作区大小无效");
        return error->code;
    }
    resid = (double *)malloc((size_t)n * sizeof(*resid));
    v = (double *)malloc((size_t)n * (size_t)ncv * sizeof(*v));
    workd = (double *)malloc((size_t)3 * (size_t)n * sizeof(*workd));
    workl = (double *)malloc((size_t)lworkl * sizeof(*workl));
    select = (int *)malloc((size_t)ncv * sizeof(*select));
    z = (double *)malloc((size_t)n * (size_t)nev * sizeof(*z));
    d = (double *)malloc((size_t)nev * sizeof(*d));
    rhs = (double *)malloc((size_t)n * sizeof(*rhs));
    solution = (double *)malloc((size_t)n * sizeof(*solution));
    if (resid == NULL || v == NULL || workd == NULL || workl == NULL ||
        select == NULL || z == NULL || d == NULL || rhs == NULL ||
        solution == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配 ARPACK 工作数组失败");
        status = error->code;
        goto cleanup;
    }
    memset(resid, 0, (size_t)n * sizeof(*resid));
    memset(iparam, 0, sizeof(iparam));
    memset(ipntr, 0, sizeof(ipntr));
    iparam[0] = 1;
    iparam[2] = 300;
    iparam[3] = 1;
    iparam[6] = 3;
    ldv = n;
    for (;;) {
        dsaupd_(&ido, &bmat, &n, which, &nev, &tol, resid, &ncv, v, &ldv,
                iparam, ipntr, workd, workl, &lworkl, &info);
        if (ido == -1 || ido == 1) {
            const double *rhs_pointer;
            if (ido == -1) {
                sparse_matvec(equation_count, b_entries, b_entry_count,
                              &workd[ipntr[0] - 1], rhs);
                rhs_pointer = rhs;
            } else {
                rhs_pointer = &workd[ipntr[2] - 1];
            }
            memset(&solver_info, 0, sizeof(solver_info));
            status = ccx_solver_spooles_solve(equation_count, a_entries,
                                              a_entry_count, rhs_pointer,
                                              solution, &solver_info, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            memcpy(&workd[ipntr[1] - 1], solution,
                   (size_t)n * sizeof(*solution));
        } else if (ido == 2) {
            sparse_matvec(equation_count, b_entries, b_entry_count,
                          &workd[ipntr[0] - 1], &workd[ipntr[1] - 1]);
        } else if (ido == 3) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "ARPACK 请求了当前接口未提供的用户位移");
            status = error->code;
            goto cleanup;
        } else if (ido == 99) {
            break;
        } else {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "ARPACK 返回未知的反向通信状态：%d", ido);
            status = error->code;
            goto cleanup;
        }
    }
    if (info != 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "ARPACK 特征值迭代未收敛，信息码：%d", info);
        status = error->code;
        goto cleanup;
    }
    memset(&solver_info, 0, sizeof(solver_info));
    info = 0;
    dseupd_(&rvec, &howmny, select, d, z, &ldv, &sigma, &bmat, &n, which,
            &nev, &tol, resid, &ncv, v, &ldv, iparam, ipntr, workd, workl,
            &lworkl, &info);
    if (info != 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "ARPACK 特征向量提取失败，信息码：%d", info);
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < nev; ++i) {
        if (!isfinite(d[i])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "ARPACK 返回非有限特征值");
            status = error->code;
            goto cleanup;
        }
        for (j = 0; j < n; ++j) {
            if (!isfinite(z[(size_t)i * (size_t)n + (size_t)j])) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "ARPACK 返回非有限特征向量");
                status = error->code;
                goto cleanup;
            }
        }
    }
    for (i = 0; i < nev; ++i) {
        eigenvalues[i] = d[i];
        memcpy(&eigenvectors[(size_t)i * (size_t)n],
               &z[(size_t)i * (size_t)n],
               (size_t)n * sizeof(*eigenvectors));
    }
    *mode_count = nev;
    status = CCX_OK;

cleanup:
    free(solution);
    free(rhs);
    free(d);
    free(z);
    free(select);
    free(workl);
    free(workd);
    free(v);
    free(resid);
    return status;
}

/*
 * 用反幂迭代估计屈曲广义特征问题 K*x=lambda*KG*x 的最小正因子。
 * equation_count：方程数；stiffness_entries/stiffness_entry_count：刚度 K；
 * geometric_entries/geometric_entry_count：几何刚度 KG；
 * smallest：输出最小正屈曲因子估计值；error：错误对象。
 * 返回值：成功返回 CCX_OK，求解失败返回相应错误码。
 */
static int estimate_smallest_buckling_factor(
    ccx_int equation_count, const CcxSolverEntry *stiffness_entries,
    size_t stiffness_entry_count, const CcxSolverEntry *geometric_entries,
    size_t geometric_entry_count, double *smallest, CcxError *error)
{
    double *vector = NULL;
    double *next = NULL;
    double *rhs = NULL;
    double *solution = NULL;
    double *stiffness_vector = NULL;
    double *geometric_vector = NULL;
    double norm;
    double numerator;
    double denominator;
    double value;
    unsigned long long state = 0x9e3779b97f4a7c15ULL;
    int iteration;
    int i;
    int status = CCX_OK;

    *smallest = 0.0;
    vector = (double *)malloc((size_t)equation_count * sizeof(*vector));
    next = (double *)malloc((size_t)equation_count * sizeof(*next));
    rhs = (double *)malloc((size_t)equation_count * sizeof(*rhs));
    solution = (double *)malloc((size_t)equation_count * sizeof(*solution));
    stiffness_vector =
        (double *)malloc((size_t)equation_count * sizeof(*stiffness_vector));
    geometric_vector =
        (double *)malloc((size_t)equation_count * sizeof(*geometric_vector));
    if (vector == NULL || next == NULL || rhs == NULL || solution == NULL ||
        stiffness_vector == NULL || geometric_vector == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配屈曲移位估计数组失败");
        status = error->code;
        goto cleanup;
    }
    /* 固定线性同余序列产生确定性非零初值，避免刚体平移型全 1 向量。 */
    norm = 0.0;
    for (i = 0; i < (int)equation_count; ++i) {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        value = ((double)((state >> 11) & 0x1fffffULL) / 1048576.0) - 1.0;
        vector[i] = value;
        norm += value * value;
    }
    if (!(norm > 0.0)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "屈曲移位估计初值为零");
        status = error->code;
        goto cleanup;
    }
    norm = sqrt(norm);
    for (i = 0; i < (int)equation_count; ++i) {
        vector[i] /= norm;
    }
    for (iteration = 0; iteration < 12; ++iteration) {
        sparse_matvec(equation_count, geometric_entries, geometric_entry_count,
                      vector, rhs);
        status = ccx_solver_spooles_solve(
            equation_count, stiffness_entries, stiffness_entry_count, rhs,
            solution, NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        norm = 0.0;
        for (i = 0; i < (int)equation_count; ++i) {
            norm += solution[i] * solution[i];
        }
        if (!(norm > 0.0) || !isfinite(norm)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "屈曲移位估计迭代出现零或非有限向量");
            status = error->code;
            goto cleanup;
        }
        norm = sqrt(norm);
        for (i = 0; i < (int)equation_count; ++i) {
            next[i] = solution[i] / norm;
        }
        memcpy(vector, next, (size_t)equation_count * sizeof(*vector));
    }
    sparse_matvec(equation_count, stiffness_entries, stiffness_entry_count,
                  vector, stiffness_vector);
    sparse_matvec(equation_count, geometric_entries, geometric_entry_count,
                  vector, geometric_vector);
    numerator = 0.0;
    denominator = 0.0;
    for (i = 0; i < (int)equation_count; ++i) {
        numerator += vector[i] * stiffness_vector[i];
        denominator += vector[i] * geometric_vector[i];
    }
    if (!isfinite(numerator) || !isfinite(denominator) || denominator == 0.0) {
        *smallest = 0.0;
    } else {
        *smallest = numerator / denominator;
    }

cleanup:
    free(geometric_vector);
    free(stiffness_vector);
    free(solution);
    free(rhs);
    free(next);
    free(vector);
    return status;
}

/*
 * 使用 ARPACK 屈曲模式（MODE=4，OP=(K-sigma*KG)^{-1}*K，内积矩阵 B=K）
 * 求解对称广义特征问题 K*x=lambda*KG*x。
 * equation_count：方程数；stiffness_entries/stiffness_entry_count：刚度 K；
 * geometric_entries/geometric_entry_count：几何刚度 KG；
 * requested_count：请求的屈曲因子数量；tolerance：ARPACK 相对容差；
 * eigenvalues：输出屈曲因子；eigenvectors：按列输出屈曲模态；
 * mode_count：输出实际模态数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solver_arpack_buckling(
    ccx_int equation_count, const CcxSolverEntry *stiffness_entries,
    size_t stiffness_entry_count, const CcxSolverEntry *geometric_entries,
    size_t geometric_entry_count, ccx_int requested_count, double tolerance,
    double *eigenvalues, double *eigenvectors, ccx_int *mode_count,
    CcxError *error)
{
    int n;
    int nev;
    int ncv;
    int ldv;
    int lworkl;
    int ido = 0;
    int info = 0;
    int rvec = 1;
    int iparam[11];
    int ipntr[11];
    int *select = NULL;
    double *resid = NULL;
    double *v = NULL;
    double *workd = NULL;
    double *workl = NULL;
    double *z = NULL;
    double *d = NULL;
    double *rhs = NULL;
    double *solution = NULL;
    CcxSolverEntry *shifted = NULL;
    size_t shifted_count;
    double sigma = 1.0;
    double tol;
    char bmat = 'G';
    char which[2] = {'L', 'M'};
    char howmny = 'A';
    int status;
    int i;
    int j;

    if (mode_count == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "ARPACK 输出数量指针为空");
        return error->code;
    }
    *mode_count = 0;
    if (equation_count <= 0 || requested_count <= 0 ||
        stiffness_entries == NULL || geometric_entries == NULL ||
        eigenvalues == NULL || eigenvectors == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "ARPACK 屈曲输入参数无效");
        return error->code;
    }
    if (equation_count > INT_MAX) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "方程数超出 ARPACK 可表示的 32 位范围");
        return error->code;
    }
    tol = (tolerance > 0.0) ? tolerance : 1.0e-10;
    if (!(tol < 1.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "ARPACK 容差必须小于 1");
        return error->code;
    }
    if (equation_count == 1) {
        double k = scalar_entry(stiffness_entries, stiffness_entry_count);
        double kg = scalar_entry(geometric_entries, geometric_entry_count);
        if (kg == 0.0 || !isfinite(k) || !isfinite(kg)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "屈曲特征问题在单方程情况下退化");
            return error->code;
        }
        eigenvalues[0] = k / kg;
        eigenvectors[0] = 1.0;
        *mode_count = 1;
        return CCX_OK;
    }
    if (equation_count <= 64 && requested_count >= equation_count) {
        return dense_generalized_eigen(
            equation_count, stiffness_entries, stiffness_entry_count,
            geometric_entries, geometric_entry_count, requested_count,
            eigenvalues, eigenvectors, mode_count, error);
    }
    {
        double estimate = 0.0;

        status = estimate_smallest_buckling_factor(
            equation_count, stiffness_entries, stiffness_entry_count,
            geometric_entries, geometric_entry_count, &estimate, error);
        if (status != CCX_OK) {
            return status;
        }
        if (estimate > 0.0 && isfinite(estimate)) {
            sigma = 0.1 * estimate;
            if (sigma > 1.0) {
                sigma = 1.0;
            }
        }
    }
    n = (int)equation_count;
    nev = (int)requested_count;
    if (nev >= n) {
        nev = n - 1;
    }
    if (nev <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "请求的屈曲因子数量无效");
        return error->code;
    }
    ncv = 5 * nev;
    if (ncv > n) {
        ncv = n;
    }
    if (ncv <= nev) {
        ncv = nev + 1;
    }
    if (ncv > n) {
        ncv = n;
    }
    if ((size_t)ncv > SIZE_MAX / (size_t)n) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "ARPACK 基向量数组过大");
        return error->code;
    }
    lworkl = ncv * (ncv + 8);
    if (lworkl <= 0) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "ARPACK 工作区大小无效");
        return error->code;
    }
    if (stiffness_entry_count > SIZE_MAX - geometric_entry_count ||
        stiffness_entry_count + geometric_entry_count >
            SIZE_MAX / sizeof(*shifted)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "ARPACK 屈曲移位矩阵条目过多");
        return error->code;
    }
    shifted_count = stiffness_entry_count + geometric_entry_count;
    shifted = (CcxSolverEntry *)malloc(shifted_count * sizeof(*shifted));
    resid = (double *)malloc((size_t)n * sizeof(*resid));
    v = (double *)malloc((size_t)n * (size_t)ncv * sizeof(*v));
    workd = (double *)malloc((size_t)3 * (size_t)n * sizeof(*workd));
    workl = (double *)malloc((size_t)lworkl * sizeof(*workl));
    select = (int *)malloc((size_t)ncv * sizeof(*select));
    z = (double *)malloc((size_t)n * (size_t)nev * sizeof(*z));
    d = (double *)malloc((size_t)nev * sizeof(*d));
    rhs = (double *)malloc((size_t)n * sizeof(*rhs));
    solution = (double *)malloc((size_t)n * sizeof(*solution));
    if (shifted == NULL || resid == NULL || v == NULL || workd == NULL ||
        workl == NULL || select == NULL || z == NULL || d == NULL ||
        rhs == NULL || solution == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配 ARPACK 屈曲工作数组失败");
        status = error->code;
        goto cleanup;
    }
    {
        size_t entry_index;

        for (entry_index = 0; entry_index < stiffness_entry_count;
             ++entry_index) {
            shifted[entry_index] = stiffness_entries[entry_index];
        }
        for (entry_index = 0; entry_index < geometric_entry_count;
             ++entry_index) {
            shifted[entry_index + stiffness_entry_count] =
                geometric_entries[entry_index];
            shifted[entry_index + stiffness_entry_count].value *= -sigma;
        }
    }
    memset(resid, 0, (size_t)n * sizeof(*resid));
    memset(iparam, 0, sizeof(iparam));
    memset(ipntr, 0, sizeof(ipntr));
    iparam[0] = 1;
    iparam[2] = 1000;
    iparam[3] = 1;
    iparam[6] = 4;
    ldv = n;
    for (;;) {
        dsaupd_(&ido, &bmat, &n, which, &nev, &tol, resid, &ncv, v, &ldv,
                iparam, ipntr, workd, workl, &lworkl, &info);
        if (ido == -1 || ido == 1) {
            const double *rhs_pointer;
            if (ido == -1) {
                sparse_matvec(equation_count, stiffness_entries,
                              stiffness_entry_count, &workd[ipntr[0] - 1],
                              rhs);
                rhs_pointer = rhs;
            } else {
                rhs_pointer = &workd[ipntr[2] - 1];
            }
            status = ccx_solver_spooles_solve(
                equation_count, shifted, shifted_count, rhs_pointer, solution,
                NULL, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            memcpy(&workd[ipntr[1] - 1], solution,
                   (size_t)n * sizeof(*solution));
        } else if (ido == 2) {
            sparse_matvec(equation_count, stiffness_entries,
                          stiffness_entry_count, &workd[ipntr[0] - 1],
                          &workd[ipntr[1] - 1]);
        } else if (ido == 3) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "ARPACK 请求了当前接口未提供的用户位移");
            status = error->code;
            goto cleanup;
        } else if (ido == 99) {
            break;
        } else {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "ARPACK 返回未知的反向通信状态：%d", ido);
            status = error->code;
            goto cleanup;
        }
    }
    if (info != 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "ARPACK 屈曲迭代未收敛，信息码：%d", info);
        status = error->code;
        goto cleanup;
    }
    info = 0;
    dseupd_(&rvec, &howmny, select, d, z, &ldv, &sigma, &bmat, &n, which,
            &nev, &tol, resid, &ncv, v, &ldv, iparam, ipntr, workd, workl,
            &lworkl, &info);
    if (info != 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "ARPACK 屈曲特征向量提取失败，信息码：%d", info);
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < nev; ++i) {
        if (!isfinite(d[i])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "ARPACK 返回非有限屈曲因子");
            status = error->code;
            goto cleanup;
        }
        for (j = 0; j < n; ++j) {
            if (!isfinite(z[(size_t)i * (size_t)n + (size_t)j])) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "ARPACK 返回非有限屈曲模态");
                status = error->code;
                goto cleanup;
            }
        }
    }
    for (i = 0; i < nev; ++i) {
        eigenvalues[i] = d[i];
        memcpy(&eigenvectors[(size_t)i * (size_t)n],
               &z[(size_t)i * (size_t)n],
               (size_t)n * sizeof(*eigenvectors));
    }
    *mode_count = nev;
    status = CCX_OK;

cleanup:
    free(solution);
    free(rhs);
    free(d);
    free(z);
    free(select);
    free(workl);
    free(workd);
    free(v);
    free(resid);
    free(shifted);
    return status;
}
