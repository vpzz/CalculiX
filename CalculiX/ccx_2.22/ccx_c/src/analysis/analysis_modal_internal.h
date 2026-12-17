/*
 * 模态动力模块内部头文件。
 * 声明自适应/稳态时间步循环与模态动力积分辅助函数之间的共享接口。
 */

#ifndef ANALYSIS_MODAL_INTERNAL_H
#define ANALYSIS_MODAL_INTERNAL_H

#include "dynamics_internal.h"

/*
 * 模态动力时间步循环所需的共享状态。
 * 所有数组由外层模态动力分析分配并在循环结束后释放；循环只读写这些数组
 * 和结果快照，不拥有它们。
 */
typedef struct CcxModalLoopContext {
    const CcxModel *model;            /* 模型，不拥有。 */
    const CcxAnalysisSpec *spec;      /* 分析请求，不拥有。 */
    CcxDynamicSystem *system;         /* 模态动力自由度与载荷系统。 */
    const CcxEigenResult *modes;      /* 质量归一化特征模态。 */
    CcxStaticResult *result;          /* 输出时间快照结果。 */
    double *u_free;                   /* 自由方程位移工作数组。 */
    double *v_free;                   /* 自由方程速度工作数组。 */
    double *a_free;                   /* 自由方程加速度工作数组。 */
    double *u_global;                 /* 整体自由度位移工作数组。 */
    double *v_global;                 /* 整体自由度速度工作数组。 */
    double *a_global;                 /* 整体自由度加速度工作数组。 */
    double *external;                 /* 整体自由度外载荷向量。 */
    double *f0;                       /* 步起点模态广义力。 */
    double *f1;                       /* 步终点模态广义力。 */
    double *q;                        /* 模态位移坐标。 */
    double *v;                        /* 模态速度坐标。 */
    double *a;                        /* 模态加速度坐标。 */
    double *omega;                    /* 各阶模态角频率。 */
    double *zeta;                     /* 各阶模态阻尼比。 */
    const double *c_modal;            /* 阻尼器模态投影矩阵，可为 NULL。 */
    int has_c_modal;                  /* 是否使用非零阻尼器模态阻尼矩阵。 */
    ccx_int mode_count;               /* 模态数量。 */
    ccx_int free_count;               /* 自由方程数量。 */
    ccx_int max_increments;           /* 增量上限。 */
    ccx_int stride;                   /* 固定输出间隔，0 表示仅最终时刻。 */
    size_t global_dof_count;          /* 整体自由度数量 6*node_count。 */
    int store_energy;                 /* 是否保存节点应变能快照。 */
    double initial_step;              /* 初始时间增量。 */
    double period;                    /* 分析步总时间（稳态名义 1e10）。 */
    const CcxTimePointSet *timepoints; /* 合并后的时间点集合，NULL 表示无。 */
} CcxModalLoopContext;

void ccx_modal_project_forces(const CcxEigenResult *modes,
                              const double *external, ccx_int mode_count,
                              size_t global_dof_count, double *forces);
int ccx_modal_dashpot_matrix(const CcxModel *model,
                             const CcxEigenResult *modes,
                             double *c_modal, int *nonzero, CcxError *error);
int ccx_modal_integrate_coupled(ccx_int mode_count, const double *omega,
                                const double *zeta, const double *c_modal,
                                double h, const double *f0, const double *f1,
                                double *q, double *v, double *a,
                                CcxError *error);
int ccx_modal_integrate_step(double omega, double zeta, double h, double f0,
                             double f1, double *q, double *v, double *a,
                             CcxError *error);
void ccx_modal_assemble_global(const CcxEigenResult *modes,
                               ccx_int mode_count, size_t global_dof_count,
                               const double *q, const double *v,
                               const double *a, double *u, double *vel,
                               double *acc);
void ccx_modal_extract_free(const CcxDynamicSystem *system,
                            const double *global, double *free_vector);
int ccx_modal_run_variable_loop(CcxModalLoopContext *loop,
                                ccx_int *increment_out,
                                double *min_step_out, double *max_step_out,
                                CcxError *error);

#endif /* ANALYSIS_MODAL_INTERNAL_H */
