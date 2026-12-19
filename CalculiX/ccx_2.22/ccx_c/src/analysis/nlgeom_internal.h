/*
 * 几何非线性静力分析模块内部头文件。
 * 声明拆分后的模块内部共享类型、常量和跨源文件辅助函数，不对外公开。
 */

#ifndef NLGEOM_INTERNAL_H
#define NLGEOM_INTERNAL_H

#include "analysis.h"
#include "beam.h"
#include "connection.h"
#include "contact.h"
#include "element.h"
#include "material.h"
#include "material_nl.h"
#include "membrane.h"
#include "shell.h"
#include "solver.h"
#include "static_energy.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CCX_NL_PI 3.14159265358979323846

/*
 * 几何非线性分析中每个单元的缓存数据。
 * 单元、截面、材料指针只读引用模型；参考几何、局部刚度和局部刚度矩阵由缓存拥有。
 */
typedef struct CcxNlElementCache {
    const CcxModel *model;                  /* 模型指针，不拥有内存。 */
    const CcxElement *element;              /* 单元指针，不拥有内存。 */
    const CcxSection *section;              /* 截面指针，不拥有内存。 */
    const CcxMaterial *base_material;       /* 模型原始材料指针，不拥有内存。 */
    const CcxMaterial *material;            /* 当前使用的材料指针，指向解析副本。 */
    CcxMaterial resolved_material;          /* 按单元平均温度解析的材料副本。 */
    double average_initial_temperature;     /* 单元节点初始温度加权平均值。 */
    double material_temperature;            /* 解析副本当前对应的单元平均总温度。 */
    int material_temperature_valid;         /* 解析副本是否已按当前平均温度更新。 */
    const CcxElementTypeInfo *info;         /* 单元类型静态信息。 */
    int node_count;                         /* 单元节点数量。 */
    int local_dof_count;                    /* 单元局部自由度数。 */
    double length_scale;                    /* 数值切线差分使用的长度尺度。 */
    double reference_coordinates[CCX_MAX_ELEMENT_NODES][3]; /* 参考节点坐标。 */
    CcxSolidGeometry solid;                 /* 三维实体参考几何。 */
    CcxTrussGeometry truss;                 /* 桁架参考几何。 */
    double stabilization_factor;            /* T3D3 初始横向切线数值稳定系数。 */
    CcxBeamGeometry beam;                   /* 梁参考几何。 */
    CcxShellGeometry shell;                 /* 壳参考几何。 */
    CcxMembraneGeometry membrane;           /* 薄膜参考几何。 */
    double *local_stiffness;                /* 梁/壳参考局部刚度，行主序存储。 */
    int symmetrize_tangent;                 /* 是否把数值切线对称化。 */
    int integration_point_count;            /* 实体单元积分点数量，非实体为 0。 */
    ccx_int state_offset;                   /* 该单元在积分点历史数组中的起始偏移。 */
    const double *initial_strain;           /* 应力-free 激活保存的初始应变，6*积分点数。 */
    int small_strain;                       /* 是否采用小应变材料非线性运动学。 */
    int legacy_thermal_stretch;             /* 1 表示三维大变形热弹性按旧程序 F-Theta 计算机械应变。 */
} CcxNlElementCache;

/*
 * 跨分析步保存的单元应力-free 初始应变映射。
 * offsets/counts 按模型单元数组索引给出该单元在积分点展开数组中的起点与
 * 数量（包含所有模型单元，不论当前是否移除）；values 按积分点连续存放
 * 六分量初始应变。用于两步/三步模型变更序列在重新激活单元时保存当前
 * 总应变并使激活瞬间应力为零。
 */
typedef struct NlInitialStrainMap {
    const CcxModel *model;                  /* 模型指针，不拥有内存。 */
    ccx_int element_count;                  /* 模型单元数量。 */
    ccx_int *offsets;                       /* 每单元积分点起点。 */
    int *counts;                            /* 每单元积分点数量。 */
    ccx_int total_points;                   /* 全部积分点总数。 */
    double *values;                         /* 6*total_points 初始应变。 */
} NlInitialStrainMap;

/*
 * 多点约束展开式中的单项。
 * index 为自由方程索引；coefficient 为展开系数。
 */
typedef struct NlDofTerm {
    ccx_int index;
    double coefficient;
} NlDofTerm;

/*
 * 依赖自由度相对于基本自由方程的稀疏展开式。
 */
typedef struct NlDofExpansion {
    int count;
    int capacity;
    NlDofTerm *terms;
    int fixed_count;
    int fixed_capacity;
    NlDofTerm *fixed_terms;             /* index 为固定自由度整体索引。 */
} NlDofExpansion;

/*
 * 几何非线性静力求解工作区。
 * 拥有自由度映射、载荷/残差向量、稀疏切线矩阵条目和单元缓存。
 */
typedef struct CcxNlWorkspace {
    const CcxModel *model;                  /* 模型指针，不拥有内存。 */
    const CcxAnalysisSpec *spec;            /* 分析请求指针，不拥有内存。 */
    CcxNlElementCache *elements;            /* 单元缓存数组。 */
    ccx_int element_count;                  /* 单元缓存数量。 */
    unsigned char *active;                  /* 全局自由度活动掩码。 */
    unsigned char *fixed;                   /* 全局自由度固定掩码。 */
    ccx_int *free_index;                    /* 全局自由度到自由方程的映射。 */
    NlDofExpansion *expansions;             /* 依赖自由度的自由方程展开式。 */
    size_t global_dof_count;                /* 全部 6 自由度节点总数。 */
    size_t free_count;                      /* 自由方程数量。 */
    double *u_free;                         /* 当前自由方程位移。 */
    double *work_u;                         /* 单次增量尝试的工作位移。 */
    double *u_global;                       /* 当前整体自由度向量。 */
    double *prescribed_global;              /* 各整体自由度的指定位移参考值。 */
    ccx_int *prescribed_amplitude;          /* 各整体自由度的振幅索引，-1 表示无振幅。 */
    double *temperature_target;             /* 各节点目标温度。 */
    double *temperature_start;              /* 各节点分析步起始总温度。 */
    double *temperature_change;             /* 各节点当前温度相对初始温度的变化。 */
    double *temperature_total;              /* 各节点当前总温度。 */
    int has_temperature;                    /* 是否读取了节点温度目标。 */
    int temperature_direct;                 /* 1 表示直接使用 temperature_total 而不再按时间 ramp。 */
    int prescribed_step;                    /* 1 表示无振幅指定位移按阶跃施加而非时间 ramp。 */
    int has_c3d8i;                          /* 模型是否包含 C3D8I 单元。 */
    int has_rigid_body;                     /* NLGEOM 下是否启用有限转动刚性体。 */
    double committed_time;                  /* 上一个收敛增量结束时的分析步时间。 */
    double absolute_residual_tolerance;     /* 额外自由方程残差绝对容差，0 表示未启用。 */
    double *external_global;                /* 参考构型全量外载荷。 */
    double *external_free;                  /* 参考构型自由方程外载荷。 */
    const double *load_baseline;            /* 第二分析步集中载荷起始值，长度 load_count，可为 NULL。 */
    const double *dload_baseline;           /* 当前步分布载荷起始值，长度 dload_count，可为 NULL。 */
    const double *prescribed_start;         /* 第二分析步固定自由度指定位移起始值，长度 global_dof_count，可为 NULL。 */
    double *internal_global;                /* 当前构型整体内力。 */
    double *internal_free;                  /* 当前构型自由方程内力。 */
    double *residual;                       /* 自由方程平衡残差。 */
    double *correction;                     /* 当前 Newton 修正向量。 */
    double *trial_u;                        /* 线搜索试验位移。 */
    double *local_f;                        /* 单元局部内力工作数组。 */
    double *local_k;                        /* 单元局部切线工作数组。 */
    double *local_u;                        /* 单元局部位移工作数组。 */
    ccx_int *global_dof;                    /* 单元局部到整体自由度映射。 */
    CcxSolverEntry *entries;                /* 稀疏切线矩阵条目。 */
    size_t entry_count;                     /* 当前稀疏条目数量。 */
    size_t entry_capacity;                  /* 稀疏条目数组容量。 */
    double *diagonal;                       /* 自由方程切线对角线。 */
    int use_dense;                          /* 是否使用稠密非对称线性求解器。 */
    CcxMaterialHistory *history;            /* 已提交的积分点材料历史。 */
    CcxMaterialHistory *trial_history;      /* 当前试验位移下的积分点材料历史。 */
    double *initial_strain;                 /* 当前工作区积分点初始应变，6*state_count。 */
    size_t state_count;                     /* 实体积分点历史总数。 */
    ccx_int history_count;                  /* 已记录的收敛增量数。 */
    ccx_int history_capacity;               /* 增量历史数组容量。 */
    ccx_int *history_increments;            /* 每个收敛增量的序号。 */
    double *history_times;                  /* 每个收敛增量的分析步时间。 */
    ccx_int *history_iterations;            /* 每个收敛增量的迭代次数。 */
    double *history_residuals;              /* 每个收敛增量的相对自由方程残差。 */
    CcxContactWorkspace contact;            /* 接触与绑定求解工作区。 */
} CcxNlWorkspace;

/*
 * 接触装配回调上下文。
 * 保存求解工作区、错误对象和稀疏条目追加失败标志。
 */
typedef struct CcxNlContactSink {
    CcxNlWorkspace *workspace;              /* 目标求解工作区。 */
    CcxError *error;                        /* 矩阵条目分配错误对象。 */
    int failed;                             /* 稀疏条目追加失败时为 1。 */
} CcxNlContactSink;

/* 模块内部跨文件函数声明。 */
int nl_resolve_dependent_dof(const CcxModel *model, ccx_int dof, const ccx_int *dep_equation, const ccx_int *free_index, const unsigned char *active, const unsigned char *fixed, NlDofExpansion *expansions, unsigned char *state, CcxError *error);
int nl_workspace_init(CcxNlWorkspace *workspace, const CcxModel *model,
                      const CcxAnalysisSpec *spec,
                      const double *temperature_start, CcxError *error);
void nl_workspace_free(CcxNlWorkspace *workspace);
int nl_solve_increment(CcxNlWorkspace *workspace, double target_time,
                       const double *start_u, double *out_u,
                       int *iteration_count, CcxError *error);
double nl_next_amplitude_breakpoint(const CcxNlWorkspace *workspace,
                                    double time, double target);
int nl_commit_trial_history(CcxNlWorkspace *workspace,
                            const double *u_free, double time,
                            double *committed_residual, CcxError *error);
int nl_record_history(CcxNlWorkspace *workspace, ccx_int increment,
                      double time, ccx_int iterations, double residual,
                      CcxError *error);
int nl_model_has_dist_mpc(const CcxModel *model);
int nl_analyze_dist_single_step(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxStaticResult *result, CcxError *error);
int nl_initial_strain_map_init(const CcxModel *model,
                               NlInitialStrainMap *map, CcxError *error);
void nl_initial_strain_map_free(NlInitialStrainMap *map);
void nl_initial_strain_sync_workspace(CcxNlWorkspace *workspace,
                                      const NlInitialStrainMap *map);
int nl_initial_strain_apply_changes(CcxNlWorkspace *workspace,
                                    NlInitialStrainMap *map,
                                    const double *prev_u,
                                    const CcxElementChange *changes,
                                    ccx_int change_count,
                                    CcxError *error);
int nl_run_analysis_step(
    const CcxModel *base_model, const CcxAnalysisSpec *spec, int has_dist,
    const CcxMpcDefinition *definition, CcxStaticResult *result,
    double *prev_u, int *dist_active, double *dist_force,
    const double *load_baseline, const double *prescribed_start,
    const double *dload_baseline,
    const CcxElementChange *changes, ccx_int change_count,
    NlInitialStrainMap *strain_map, CcxContactStateStore *contact_store,
    const unsigned char *pair_disabled,
    const unsigned char *pair_ramp,
    const double *temperature_start,
    CcxError *error);
int nl_validate_nlgeom_sequence_model(const CcxModel *model,
                                      const CcxAnalysisSpec *spec,
                                      int step_count, CcxError *error);
int nl_apply_contact_pair_changes(const CcxModel *model,
                                  unsigned char *pair_disabled,
                                  const CcxContactPairChange *changes,
                                  ccx_int change_count, CcxError *error);
int nl_build_contact_pair_ramp(const CcxModel *model,
                               unsigned char *pair_ramp,
                               const CcxContactPairChange *changes,
                               ccx_int change_count, CcxError *error);
int nl_temperature_state_init(const CcxModel *model, double **state,
                              CcxError *error);
void nl_temperature_state_advance(double *state,
                                  const CcxTemperatureEntry *temperatures,
                                  ccx_int temperature_count);
int nl_resolve_pretension_dependencies(const CcxModel *model, const ccx_int *dep_equation, const ccx_int *free_index, const unsigned char *active, const unsigned char *fixed, NlDofExpansion *expansions, CcxError *error);
void nl_element_global_dofs(const CcxElement *element, ccx_int *global_dof);
void nl_mat3_vec(double matrix[3][3], const double vector[3], double result[3]);
void nl_mat3_mul(double left[3][3], double right[3][3], double result[3][3]);
void nl_mat3_transpose(double matrix[3][3], double result[3][3]);
double nl_mat3_det(double matrix[3][3]);
void nl_rotation_exp(const double rotation_vector[3], double result[3][3]);
void nl_rotation_log(double rotation[3][3], double rotation_vector[3]);
void nl_rigid_rotation_derivative(const double rotation_vector[3], double result[3][3], double derivative[3][3][3]);
int nl_mpc_update_dependents(CcxNlWorkspace *workspace, CcxError *error);
int nl_mpc_meanrot_eval(const CcxModel *model, const ccx_int *cloud_nodes,
                        ccx_int nkn, ccx_int axis_node,
                        const double *u_cloud, double theta, double *grad,
                        double *residual, CcxError *error);
int nl_rotation_between(const double from[3], const double to[3], double result[3][3], CcxError *error);
void nl_transform_vector_to_global(double axes[3][3], int node_count, const double *local_values, double *global_values);
void nl_transform_matrix_to_local(double axes[3][3], int node_count, int dof_count, const double *global_matrix, double *local_matrix);
int nl_build_element_cache(const CcxModel *model, ccx_int element_index, CcxNlElementCache *cache, CcxError *error);
int nl_update_element_temperature_material( CcxNlElementCache *cache, const double *temperature_total, CcxError *error);
int nl_solid_2d_material_supported(CcxElementType type);
int nl_solid_2d_nlgeom_supported(CcxElementType type);
int nl_solid_2d_hyperelastic_supported(CcxElementType type);
int nl_explicit_solid_type_supported(CcxElementType type);
double nl_explicit_element_factor(CcxElementType type);
int nl_explicit_element_hmin(const CcxNlElementCache *cache, double *volume, double *hmin, CcxError *error);
int nl_explicit_material_wave_speed(const CcxMaterial *material, double *speed, CcxError *error);
int nl_solid_internal(const CcxNlElementCache *cache, const double *u_local, double *f_local, double *k_local, CcxSolidPointResult *points, int *point_count, const CcxMaterialHistory *history, CcxMaterialHistory *trial_history, const double *nodal_temperature, const double *nodal_total_temperature, double time_increment, double step_time, CcxError *error);
int nl_solid_green_strain(const CcxNlElementCache *cache,
                          const double *u_local, double *strains,
                          int *point_count, CcxError *error);
int nl_truss_internal(const CcxNlElementCache *cache, const double *u_local, double *f_local, double *k_local, const double *nodal_temperature_change, CcxError *error);
int nl_truss3_internal(const CcxNlElementCache *cache, const double *u_local, double *f_local, double *k_local, const double *nodal_temperature_change, CcxError *error);
int nl_connection_internal(const CcxNlElementCache *cache, const double *u_local, double *f_local, double *k_local, double temperature, CcxError *error);
int nl_gap_internal(const CcxNlElementCache *cache, const double *u_local, double *f_local, double *k_local, CcxError *error);
int nl_beam_local_deformation(const CcxNlElementCache *cache, const double *u_local, double *d_local, double axes_current[3][3], CcxError *error);
int nl_shell_local_deformation(const CcxNlElementCache *cache, const double *u_local, double *d_local, double axes_current[3][3], CcxError *error);
int nl_membrane_internal(const CcxNlElementCache *cache, const double *u_local, double *f_local, double *k_local, CcxSolidPointResult *points, int *point_count, const double *nodal_temperature_change, double time_increment, double step_time, CcxError *error);
int nl_numerical_tangent( const CcxNlElementCache *cache, const double *u_local, double *f_local, double *k_local, int (*force_function)(const CcxNlElementCache *, const double *, double *, const double *, CcxError *), const double *nodal_temperature_change, CcxError *error);
int nl_element_internal(const CcxNlElementCache *cache, const double *u_local, double *f_local, double *k_local, const CcxMaterialHistory *history, CcxMaterialHistory *trial_history, const double *nodal_temperature, const double *nodal_total_temperature, double time_increment, double step_time, CcxError *error);
int nl_assemble_external_loads(CcxNlWorkspace *workspace, double time, CcxError *error);
int nl_assemble_system(CcxNlWorkspace *workspace, const double *u_free, double time, int tangent_needed, double *residual_norm, CcxError *error);
double nl_vector_norm(const double *vector, size_t count);
int nl_dense_solve(size_t equation_count, const CcxSolverEntry *entries, size_t entry_count, const double *rhs, double *solution, CcxError *error);
int nl_dense_solve_shifted(size_t equation_count, const CcxSolverEntry *entries, size_t entry_count, const double *rhs, double *solution, double diagonal_shift, CcxError *error);
int nl_prepare_result(CcxNlWorkspace *workspace, CcxStaticResult *result, CcxError *error);
int nl_collect_element_results(CcxNlWorkspace *workspace, CcxStaticResult *result, CcxError *error);

#endif /* NLGEOM_INTERNAL_H */
