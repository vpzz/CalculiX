/*
 * 耦合温度-位移内部接口：线性条目工具、热方程装配与求解。
 * 供 coupled.c 与 coupled_thermal.c 共享；不属于对外头文件。
 */
#ifndef CCX_COUPLED_INTERNAL_H
#define CCX_COUPLED_INTERNAL_H

#include "analysis_internal.h"
#include "heat_internal.h"
#include "solver.h"
#include "nlgeom_internal.h"

/* 单个间隙导热局部节点列表容量（从面 8 节点加主面 8 节点）。 */
#define COUPLED_CONTACT_LOCAL_MAX 16

/*
 * 热自由方程映射：固定温度边界节点与自由温度节点索引。
 * fixed：长度 node_count 的固定掩码；fixed_value：固定温度值；
 * free_index：节点到自由温度方程索引，固定节点为 -1；free_count：自由数。
 */
typedef struct CcxCoupledThermalMap {
    unsigned char *fixed;
    double *fixed_value;
    ccx_int *free_index;
    ccx_int free_count;
} CcxCoupledThermalMap;

int coupled_add_entry(CcxSolverEntry **entries, size_t *count,
                      size_t *capacity, ccx_int row, ccx_int col,
                      double value, CcxError *error);
void coupled_matvec(const CcxSolverEntry *entries, size_t count,
                    size_t size, const double *x, double *y);
int coupled_solve_linear(size_t size, CcxSolverEntry *entries,
                         size_t count, const double *rhs, double *solution,
                         CcxError *error);
int coupled_build_thermal_map(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              CcxCoupledThermalMap *map, CcxError *error);
void coupled_free_thermal_map(CcxCoupledThermalMap *map);
int coupled_solve_thermal(const CcxModel *model,
                          const CcxAnalysisSpec *spec,
                          CcxNlWorkspace *workspace, double dt,
                          const CcxCoupledThermalMap *map,
                          const double *T_old, const double *T_trial,
                          double *T_new, double *flux_residual,
                          double *mean_flux, CcxError *error);

#endif /* CCX_COUPLED_INTERNAL_H */
