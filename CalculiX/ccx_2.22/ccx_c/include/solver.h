#ifndef CCX_C_SOLVER_H
#define CCX_C_SOLVER_H

#include "ccx_types.h"

typedef struct CcxSolverEntry {
    ccx_int row;
    ccx_int col;
    double value;
} CcxSolverEntry;

typedef struct CcxSolverInfo {
    ccx_int equation_count;
    size_t input_entry_count;
    size_t assembled_entry_count;
} CcxSolverInfo;

int ccx_solver_spooles_solve(ccx_int equation_count, const CcxSolverEntry *entries,
                             size_t entry_count, const double *rhs, double *solution,
                             CcxSolverInfo *info, CcxError *error);

#endif
