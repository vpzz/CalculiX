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
