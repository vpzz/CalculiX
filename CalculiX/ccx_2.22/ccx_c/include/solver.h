#ifndef CCX_C_SOLVER_H
#define CCX_C_SOLVER_H

#include "ccx_types.h"

/*
 * 稀疏矩阵条目，使用从 0 开始的行列索引。
 * value 为该位置的刚度贡献。
 */
typedef struct CcxSolverEntry {
    ccx_int row;              /* 方程行索引。 */
    ccx_int col;              /* 方程列索引。 */
    double value;             /* 刚度条目值。 */
} CcxSolverEntry;

/*
 * 求解规模信息。
 * equation_count 为方程数，两个条目数量分别记录输入和压缩后的数量。
 */
typedef struct CcxSolverInfo {
    ccx_int equation_count;           /* 线性方程组方程数。 */
    size_t input_entry_count;         /* 调用方输入的稀疏条目数。 */
    size_t assembled_entry_count;     /* 合并重复项并保留上三角后的条目数。 */
} CcxSolverInfo;

int ccx_solver_spooles_solve(ccx_int equation_count, const CcxSolverEntry *entries,
                             size_t entry_count, const double *rhs, double *solution,
                             CcxSolverInfo *info, CcxError *error);

int ccx_solver_arpack_generalized(
    ccx_int equation_count, const CcxSolverEntry *a_entries, size_t a_entry_count,
    const CcxSolverEntry *b_entries, size_t b_entry_count, ccx_int requested_count,
    double tolerance, double *eigenvalues, double *eigenvectors,
    ccx_int *mode_count, CcxError *error);

/*
 * 使用 ARPACK 屈曲模式求解 K*x=lambda*KG*x。
 * equation_count：方程数；stiffness_entries/stiffness_entry_count：正定刚度 K；
 * geometric_entries/geometric_entry_count：几何刚度 KG；
 * requested_count：请求的最小正屈曲因子数量；tolerance：ARPACK 容差；
 * eigenvalues：输出屈曲因子；eigenvectors：按列输出屈曲模态；
 * mode_count：输出模态数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solver_arpack_buckling(
    ccx_int equation_count, const CcxSolverEntry *stiffness_entries,
    size_t stiffness_entry_count, const CcxSolverEntry *geometric_entries,
    size_t geometric_entry_count, ccx_int requested_count, double tolerance,
    double *eigenvalues, double *eigenvectors, ccx_int *mode_count,
    CcxError *error);

#endif
