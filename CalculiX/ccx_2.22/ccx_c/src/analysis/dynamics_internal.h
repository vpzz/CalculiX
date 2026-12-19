/*
 * 结构动力学模块内部头文件。
 * 声明拆分后的模块内部共享类型、常量和跨源文件辅助函数，不对外公开。
 */

#ifndef DYNAMICS_INTERNAL_H
#define DYNAMICS_INTERNAL_H

#include "dynamics.h"
#include "beam.h"
#include "connection.h"
#include "element.h"
#include "element_types.h"
#include "material.h"
#include "material_nl.h"
#include "mass.h"
#include "shell.h"
#include "solver.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 自由方程展开式中的单项。
 * index 为基本自由方程索引，coefficient 为展开系数。
 */
typedef struct CcxDofTerm {
    ccx_int index;                    /* 基本自由方程索引。 */
    double coefficient;               /* 展开系数。 */
} CcxDofTerm;

/*
 * 一个依赖自由度相对于基本自由方程的展开式。
 */
typedef struct CcxDofExpansion {
    int count;                        /* 非零项数量。 */
    int capacity;                     /* 已分配容量。 */
    CcxDofTerm *terms;                /* 展开项数组。 */
} CcxDofExpansion;

/*
 * NEWTON 单元间引力源记录。
 * element_index 为源单元数组索引；centroid 为参考构型质心；
 * mass 为单元质量 rho*V（缺失或非正密度记为零）。
 */
typedef struct CcxNewtonBody {
    ccx_int element_index;            /* 源单元数组索引。 */
    double centroid[3];               /* 参考构型质心坐标。 */
    double mass;                      /* 单元质量。 */
} CcxNewtonBody;

/*
 * NEWTON 引力源缓存。
 * bodies 为活动三维实体源记录数组；count 为记录数量；capacity 为容量；
 * gravity 为 *PHYSICAL CONSTANTS 的引力常数 G。
 */
typedef struct CcxNewtonCache {
    CcxNewtonBody *bodies;            /* 引力源记录数组。 */
    ccx_int count;                    /* 记录数量。 */
    size_t capacity;                  /* 数组容量。 */
    double gravity;                   /* 牛顿引力常数。 */
} CcxNewtonCache;

/*
 * 动力学外部载荷分组。
 * 每个振幅曲线对应一个载荷向量，第 0 组为无振幅常数载荷。
 */
typedef struct CcxDynamicLoadSet {
    ccx_int group_count;              /* 载荷组数量。 */
    ccx_int *amplitudes;              /* 每组对应的振幅索引，-1 表示常值载荷。 */
    double **free_vectors;            /* 各组在自由方程空间中的载荷向量。 */
    double **global_vectors;          /* 各组在整体自由度空间中的载荷向量。 */
    double total_time_offset;         /* 总时间振幅求值时的此前步累计时间。 */
} CcxDynamicLoadSet;

/*
 * 动力学求解共用数据。
 * 保存自由度映射、刚度/质量/阻尼矩阵、集中质量和载荷组。
 */
typedef struct CcxDynamicSystem {
    ccx_int node_count;               /* 节点数量。 */
    ccx_int global_dof_count;         /* 整体自由度数量，6*node_count。 */
    ccx_int free_count;               /* 基本自由方程数量。 */
    ccx_int *free_index;              /* 整体自由度到自由方程的映射。 */
    unsigned char *active;            /* 整体自由度活动掩码。 */
    unsigned char *fixed;             /* 整体自由度固定掩码。 */
    CcxDofExpansion *expansions;      /* 依赖自由度展开式数组。 */
    CcxSolverEntry *stiffness;        /* 自由方程空间刚度矩阵条目。 */
    size_t stiffness_count;           /* 刚度条目数量。 */
    CcxSolverEntry *initial_stiffness; /* 隐式动力初始加速度完全积分刚度条目。 */
    size_t initial_stiffness_count;   /* 初始加速度刚度条目数量。 */
    CcxSolverEntry *mass;             /* 自由方程空间一致质量矩阵条目。 */
    size_t mass_count;                /* 质量条目数量。 */
    CcxSolverEntry *damping;          /* 自由方程空间总阻尼矩阵条目。 */
    size_t damping_count;             /* 阻尼条目数量。 */
    double *mass_diagonal;            /* 自由方程空间质量矩阵对角线。 */
    double *lumped_global;            /* 整体自由度空间集中质量对角线。 */
    double rayleigh_alpha;            /* Rayleigh 质量比例阻尼系数。 */
    double rayleigh_beta;             /* Rayleigh 刚度比例阻尼系数。 */
    int implicit_solid_mass;          /* 隐式动力是否按完全积分装配减缩实体质量。 */
    CcxDynamicLoadSet loads;          /* 外部载荷组。 */
} CcxDynamicSystem;

/* 模块内部跨文件函数声明。 */
int dyn_combine_entries(const CcxSolverEntry *a, size_t a_count, double factor_a, const CcxSolverEntry *b, size_t b_count, double factor_b, const CcxSolverEntry *c, size_t c_count, double factor_c, CcxSolverEntry **output, size_t *count, CcxError *error);
void dyn_matvec(const CcxSolverEntry *entries, size_t count, ccx_int size, const double *x, double *y);
void dyn_element_global_dofs(const CcxElement *element, ccx_int *global_dof);
int dyn_build_beam_geometry(const CcxModel *model, const CcxElement *element, const CcxSection *section, CcxBeamGeometry *geometry, CcxError *error);
int dyn_element_local_matrices(const CcxModel *model, const CcxElement *element, double *stiffness, double *mass, double *damping, int implicit_solid_mass, double *full_solid_stiffness, CcxError *error);
int dyn_assemble_element_matrix(const double *local, int local_count, const ccx_int *global_dof, const CcxDynamicSystem *system, CcxSolverEntry **entries, size_t *count, size_t *capacity, double *diagonal, CcxError *error);
int dyn_assemble_entry(const CcxDynamicSystem *system, ccx_int global_row, ccx_int global_col, double value, CcxSolverEntry **entries, size_t *count, size_t *capacity, CcxError *error);
int dyn_build_dof_map(const CcxModel *model, const unsigned char *active, const unsigned char *fixed, ccx_int **free_index_out, CcxDofExpansion **expansions_out, ccx_int *free_count_out, CcxError *error);
int dyn_build_load_set(const CcxModel *model, const CcxDynamicSystem *system, CcxDynamicLoadSet *loads, CcxError *error);
int dyn_build_load_set_case(const CcxModel *model, const CcxDynamicSystem *system, int load_case, CcxDynamicLoadSet *loads, CcxError *error);
int dyn_model_has_newton(const CcxModel *model);
int dyn_newton_cache_build(const CcxModel *model, const double *displacement, CcxNewtonCache *cache, CcxError *error);
int dyn_newton_load_vector(const CcxModel *model, const CcxDynamicSystem *system, const double *displacement, double *free_vector, double *global_vector, CcxError *error);
void dyn_newton_cache_free(CcxNewtonCache *cache);
int dyn_newton_acceleration(const CcxModel *model, const CcxNewtonCache *cache, ccx_int target_element_index, double acceleration[3], CcxError *error);
int dyn_newton_local_load(const CcxModel *model, const CcxNewtonCache *cache, const CcxElement *element, const CcxSolidGeometry *geometry, double density, double *local_load, CcxError *error);
void dyn_load_set_free(CcxDynamicLoadSet *loads);
void dyn_evaluate_load_vector(const CcxModel *model, const CcxDynamicLoadSet *loads, double time, ccx_int free_count, ccx_int global_count, double *free_out, double *global_out);
void dyn_expand_free_vector(const CcxDynamicSystem *system, const double *free_vector, double *global_vector);
int dyn_build_lumped_free_mass(const CcxDynamicSystem *system, double **mass_out, CcxError *error);
double dyn_explicit_stable_step(const CcxDynamicSystem *system, const double *mass_diagonal, CcxError *error);
int dyn_store_snapshot(const CcxModel *model, const CcxDynamicSystem *system, CcxStaticResult *result, const double *u_free, const double *v_free, const double *a_free, double time, ccx_int increment, int store_energy, CcxError *error);
int dyn_store_snapshot_global(const CcxModel *model, const CcxDynamicSystem *system, CcxStaticResult *result, const double *u, const double *v, const double *a, double time, ccx_int increment, int store_energy, CcxError *error);
int dyn_store_snapshot_custom(const CcxModel *model, const CcxDynamicSystem *system, CcxStaticResult *result, const double *u, const double *v, const double *a, const double *reactions, const double *element_internal, const double *element_kinetic, double time, ccx_int increment, CcxError *error);
ccx_int dyn_output_stride(const CcxAnalysisSpec *spec);
int dyn_initial_from_preload(const CcxModel *model, double *free_u, const CcxStaticResult *preload, const ccx_int *free_index, const CcxDofExpansion *expansions, ccx_int global_dof_count, CcxError *error);
int dyn_prepare_initial_state(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxDynamicSystem *system, int has_preload, double *u_free, double *v_free, CcxError *error);
void ccx_analysis_apply_preload_equations(const CcxAnalysisSpec *spec, CcxModel *preload_model);
void ccx_analysis_apply_preload_constraints(const CcxAnalysisSpec *spec, CcxModel *preload_model);
void dyn_system_free(CcxDynamicSystem *system);
int ccx_dynamics_model_has_beam_offset(const CcxModel *model);
int ccx_dynamics_model_has_shell_offset(const CcxModel *model);
int dyn_beam_offset_transform(const CcxBeamGeometry *geometry, const CcxSection *section, double *G, CcxError *error);
int dyn_build_explicit_mass(const CcxModel *model, const CcxDynamicSystem *system, CcxSolverEntry **entries_out, size_t *entry_count_out, double **diagonal_out, CcxError *error);
int dyn_solve_mass_acceleration(const CcxDynamicSystem *system, const double *rhs, double *acceleration, CcxError *error);
int dyn_validate_nlgeom_explicit(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 CcxError *error);
int dyn_run_explicit_nlgeom(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            CcxDynamicSystem *system,
                            CcxStaticResult *result, double *u_free,
                            double *v_free, double *a_free,
                            double time_period, ccx_int stride,
                            int store_energy, CcxError *error);
int dyn_contact_validate(const CcxModel *model, const CcxAnalysisSpec *spec, CcxError *error);
int dyn_massless_contact_validate(const CcxModel *model, const CcxAnalysisSpec *spec, CcxError *error);
int dyn_penalty_contact_validate(const CcxModel *model, const CcxAnalysisSpec *spec, CcxError *error);
int dyn_run_explicit_massless(const CcxModel *model, const CcxAnalysisSpec *spec, CcxDynamicSystem *system, CcxStaticResult *result, double *u_free, double *v_free, double *a_free, double time_period, ccx_int stride, int store_energy, CcxError *error);
int dyn_run_explicit_penalty(const CcxModel *model, const CcxAnalysisSpec *spec, CcxDynamicSystem *system, CcxStaticResult *result, double *u_free, double *v_free, double *a_free, double time_period, ccx_int stride, int store_energy, const CcxStaticResult *initial_contact_result, CcxError *error);
int dyn_contact_assemble(const CcxModel *model, CcxDynamicSystem *system, CcxSolverEntry **dash_entries, size_t *dash_count, size_t *dash_capacity, size_t *stiffness_capacity, size_t *initial_stiffness_capacity, CcxError *error);

#endif /* DYNAMICS_INTERNAL_H */
