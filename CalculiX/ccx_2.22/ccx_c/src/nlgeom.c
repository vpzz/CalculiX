#include "analysis.h"

#include "beam.h"
#include "connection.h"
#include "contact.h"
#include "element.h"
#include "material.h"
#include "material_nl.h"
#include "shell.h"
#include "solver.h"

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
    CcxBeamGeometry beam;                   /* 梁参考几何。 */
    CcxShellGeometry shell;                 /* 壳参考几何。 */
    double *local_stiffness;                /* 梁/壳参考局部刚度，行主序存储。 */
    int symmetrize_tangent;                 /* 是否把数值切线对称化。 */
    int integration_point_count;            /* 实体单元积分点数量，非实体为 0。 */
    ccx_int state_offset;                   /* 该单元在积分点历史数组中的起始偏移。 */
    int small_strain;                       /* 是否采用小应变材料非线性运动学。 */
} CcxNlElementCache;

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
    double *temperature_change;             /* 各节点当前温度相对初始温度的变化。 */
    double *temperature_total;              /* 各节点当前总温度。 */
    int has_temperature;                    /* 是否读取了节点温度目标。 */
    double committed_time;                  /* 上一个收敛增量结束时的分析步时间。 */
    double *external_global;                /* 参考构型全量外载荷。 */
    double *external_free;                  /* 参考构型自由方程外载荷。 */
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
static int nl_resolve_dependent_dof(const CcxModel *model, ccx_int dof,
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
static void nl_element_global_dofs(const CcxElement *element, ccx_int *global_dof)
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
 * 计算 3x3 矩阵与向量的乘积。
 * matrix：3x3 行主序矩阵；vector：输入向量；result：输出向量。
 */
static void nl_mat3_vec(double matrix[3][3], const double vector[3],
                        double result[3])
{
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        result[i] = 0.0;
        for (j = 0; j < 3; ++j) {
            result[i] += matrix[i][j] * vector[j];
        }
    }
}

/*
 * 计算 3x3 矩阵乘积。
 * left、right：输入矩阵；result：输出矩阵。
 */
static void nl_mat3_mul(double left[3][3], double right[3][3],
                        double result[3][3])
{
    int i;
    int j;
    int k;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            result[i][j] = 0.0;
            for (k = 0; k < 3; ++k) {
                result[i][j] += left[i][k] * right[k][j];
            }
        }
    }
}

/*
 * 计算 3x3 矩阵转置。
 * matrix：输入矩阵；result：输出转置矩阵。
 */
static void nl_mat3_transpose(double matrix[3][3], double result[3][3])
{
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            result[i][j] = matrix[j][i];
        }
    }
}

/*
 * 计算 3x3 矩阵行列式。
 * matrix：输入矩阵。
 * 返回值：行列式值。
 */
static double nl_mat3_det(double matrix[3][3])
{
    return matrix[0][0] * (matrix[1][1] * matrix[2][2] -
                           matrix[1][2] * matrix[2][1]) -
           matrix[0][1] * (matrix[1][0] * matrix[2][2] -
                           matrix[1][2] * matrix[2][0]) +
           matrix[0][2] * (matrix[1][0] * matrix[2][1] -
                           matrix[1][1] * matrix[2][0]);
}

/*
 * 计算以旋转向量表示的指数映射旋转矩阵。
 * rotation_vector：整体旋转向量，模长为转角；result：输出旋转矩阵。
 */
static void nl_rotation_exp(const double rotation_vector[3],
                            double result[3][3])
{
    double angle = sqrt(rotation_vector[0] * rotation_vector[0] +
                        rotation_vector[1] * rotation_vector[1] +
                        rotation_vector[2] * rotation_vector[2]);
    double x;
    double y;
    double z;
    double c;
    double s;
    double v;
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            result[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    if (angle < 1.0e-12) {
        result[0][1] = -rotation_vector[2];
        result[0][2] = rotation_vector[1];
        result[1][0] = rotation_vector[2];
        result[1][2] = -rotation_vector[0];
        result[2][0] = -rotation_vector[1];
        result[2][1] = rotation_vector[0];
        return;
    }
    x = rotation_vector[0] / angle;
    y = rotation_vector[1] / angle;
    z = rotation_vector[2] / angle;
    c = cos(angle);
    s = sin(angle);
    v = 1.0 - c;
    result[0][0] = c + x * x * v;
    result[0][1] = x * y * v - z * s;
    result[0][2] = x * z * v + y * s;
    result[1][0] = y * x * v + z * s;
    result[1][1] = c + y * y * v;
    result[1][2] = y * z * v - x * s;
    result[2][0] = z * x * v - y * s;
    result[2][1] = z * y * v + x * s;
    result[2][2] = c + z * z * v;
}

/*
 * 计算旋转矩阵的对数映射旋转向量。
 * rotation：输入旋转矩阵；rotation_vector：输出旋转向量。
 */
static void nl_rotation_log(double rotation[3][3],
                            double rotation_vector[3])
{
    double trace = rotation[0][0] + rotation[1][1] + rotation[2][2];
    double cosine = 0.5 * (trace - 1.0);
    double angle;
    double scale;

    if (cosine > 1.0) {
        cosine = 1.0;
    } else if (cosine < -1.0) {
        cosine = -1.0;
    }
    angle = acos(cosine);
    if (angle < 1.0e-8) {
        rotation_vector[0] = 0.5 * (rotation[2][1] - rotation[1][2]);
        rotation_vector[1] = 0.5 * (rotation[0][2] - rotation[2][0]);
        rotation_vector[2] = 0.5 * (rotation[1][0] - rotation[0][1]);
        return;
    }
    if (fabs(CCX_NL_PI - angle) < 1.0e-5) {
        double x;
        double y;
        double z;
        double x2 = fmax(0.0, (1.0 + rotation[0][0] - rotation[1][1] -
                               rotation[2][2]) * 0.25);
        double y2 = fmax(0.0, (1.0 + rotation[1][1] - rotation[0][0] -
                               rotation[2][2]) * 0.25);
        double z2 = fmax(0.0, (1.0 + rotation[2][2] - rotation[0][0] -
                               rotation[1][1]) * 0.25);
        if (x2 >= y2 && x2 >= z2) {
            x = sqrt(x2);
            y = (x > 0.0) ? (rotation[0][1] + rotation[1][0]) / (4.0 * x) : 0.0;
            z = (x > 0.0) ? (rotation[0][2] + rotation[2][0]) / (4.0 * x) : 0.0;
        } else if (y2 >= z2) {
            y = sqrt(y2);
            x = (y > 0.0) ? (rotation[0][1] + rotation[1][0]) / (4.0 * y) : 0.0;
            z = (y > 0.0) ? (rotation[1][2] + rotation[2][1]) / (4.0 * y) : 0.0;
        } else {
            z = sqrt(z2);
            x = (z > 0.0) ? (rotation[0][2] + rotation[2][0]) / (4.0 * z) : 0.0;
            y = (z > 0.0) ? (rotation[1][2] + rotation[2][1]) / (4.0 * z) : 0.0;
        }
        scale = sqrt(x * x + y * y + z * z);
        if (scale > 0.0) {
            rotation_vector[0] = angle * x / scale;
            rotation_vector[1] = angle * y / scale;
            rotation_vector[2] = angle * z / scale;
        } else {
            rotation_vector[0] = angle;
            rotation_vector[1] = 0.0;
            rotation_vector[2] = 0.0;
        }
        return;
    }
    scale = angle / (2.0 * sin(angle));
    rotation_vector[0] = scale * (rotation[2][1] - rotation[1][2]);
    rotation_vector[1] = scale * (rotation[0][2] - rotation[2][0]);
    rotation_vector[2] = scale * (rotation[1][0] - rotation[0][1]);
}

/*
 * 计算把单位向量 from 转到 to 的最小旋转矩阵。
 * from：起始单位向量；to：目标单位向量；result：输出旋转矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，向量无效返回 CCX_ERR_MODEL。
 */
static int nl_rotation_between(const double from[3], const double to[3],
                               double result[3][3], CcxError *error)
{
    double dot = from[0] * to[0] + from[1] * to[1] + from[2] * to[2];
    double cross[3];
    double norm;
    double angle;
    double axis[3];
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            result[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    if (dot > 1.0) {
        dot = 1.0;
    } else if (dot < -1.0) {
        dot = -1.0;
    }
    cross[0] = from[1] * to[2] - from[2] * to[1];
    cross[1] = from[2] * to[0] - from[0] * to[2];
    cross[2] = from[0] * to[1] - from[1] * to[0];
    norm = sqrt(cross[0] * cross[0] + cross[1] * cross[1] +
                cross[2] * cross[2]);
    if (norm < 1.0e-12) {
        if (dot >= 0.0) {
            return CCX_OK;
        }
        axis[0] = (fabs(from[0]) < 0.9) ? 1.0 : 0.0;
        axis[1] = (fabs(from[0]) < 0.9) ? 0.0 : 1.0;
        axis[2] = 0.0;
        norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1]);
        if (norm < 1.0e-12) {
            axis[0] = 0.0;
            axis[1] = 0.0;
            axis[2] = 1.0;
        } else {
            axis[0] /= norm;
            axis[1] /= norm;
        }
        angle = CCX_NL_PI;
    } else {
        axis[0] = cross[0] / norm;
        axis[1] = cross[1] / norm;
        axis[2] = cross[2] / norm;
        angle = atan2(norm, dot);
    }
    {
        double rotation_vector[3] = {axis[0] * angle, axis[1] * angle,
                                     axis[2] * angle};
        nl_rotation_exp(rotation_vector, result);
    }
    (void)error;
    return CCX_OK;
}

/*
 * 用按行存放的局部坐标轴把节点自由度向量从局部坐标变换到整体坐标。
 * axes：三行依次为局部坐标轴在整体坐标中的分量；node_count：节点数；
 * local_values：长度 6*node_count 的局部向量；global_values：输出整体向量。
 */
static void nl_transform_vector_to_global(double axes[3][3],
                                          int node_count,
                                          const double *local_values,
                                          double *global_values)
{
    int node;
    int block;
    int i;
    int j;

    for (node = 0; node < node_count; ++node) {
        for (block = 0; block < 2; ++block) {
            for (j = 0; j < 3; ++j) {
                double value = 0.0;
                for (i = 0; i < 3; ++i) {
                    value += axes[i][j] *
                             local_values[node * 6 + block * 3 + i];
                }
                global_values[node * 6 + block * 3 + j] = value;
            }
        }
    }
}

/*
 * 把梁或壳的整体刚度矩阵按局部坐标轴变换为局部刚度矩阵。
 * axes：按行存放的局部坐标轴；node_count：节点数；dof_count：局部自由度数；
 * global_matrix：整体刚度矩阵；local_matrix：输出局部刚度矩阵。
 */
static void nl_transform_matrix_to_local(double axes[3][3],
                                         int node_count, int dof_count,
                                         const double *global_matrix,
                                         double *local_matrix)
{
    int a;
    int b;
    int node_a;
    int node_b;
    int block_a;
    int block_b;
    int comp_a;
    int comp_b;
    int i;
    int j;
    int col_a;
    int col_b;
    double sum;

    for (a = 0; a < dof_count; ++a) {
        node_a = a / 6;
        block_a = (a % 6) / 3;
        comp_a = a % 3;
        for (b = 0; b < dof_count; ++b) {
            node_b = b / 6;
            block_b = (b % 6) / 3;
            comp_b = b % 3;
            sum = 0.0;
            for (i = 0; i < 3; ++i) {
                col_a = node_a * 6 + block_a * 3 + i;
                for (j = 0; j < 3; ++j) {
                    col_b = node_b * 6 + block_b * 3 + j;
                    sum += axes[comp_a][i] *
                           global_matrix[(size_t)col_a * (size_t)dof_count +
                                         (size_t)col_b] *
                           axes[comp_b][j];
                }
            }
            local_matrix[(size_t)a * (size_t)dof_count + (size_t)b] = sum;
        }
    }
    (void)node_count;
}

/*
 * 由模型参考几何构造一个单元的非线性缓存数据。
 * model：模型；element_index：单元索引；cache：输出缓存；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int nl_build_element_cache(const CcxModel *model, ccx_int element_index,
                                  CcxNlElementCache *cache, CcxError *error)
{
    const CcxElement *element = &model->elements[element_index];
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    int i;
    int status;
    double max_extent = 0.0;
    double *global_stiffness = NULL;

    memset(cache, 0, sizeof(*cache));
    cache->element = element;
    cache->info = info;
    cache->node_count = element->node_count;
    cache->local_dof_count = element->node_count * info->dof_per_node;
    for (i = 0; i < element->node_count; ++i) {
        const CcxNode *node = &model->nodes[element->node_index[i]];
        cache->reference_coordinates[i][0] = node->xyz[0];
        cache->reference_coordinates[i][1] = node->xyz[1];
        cache->reference_coordinates[i][2] = node->xyz[2];
        if (i > 0) {
            double dx = node->xyz[0] -
                        model->nodes[element->node_index[0]].xyz[0];
            double dy = node->xyz[1] -
                        model->nodes[element->node_index[0]].xyz[1];
            double dz = node->xyz[2] -
                        model->nodes[element->node_index[0]].xyz[2];
            double extent = sqrt(dx * dx + dy * dy + dz * dz);
            if (extent > max_extent) {
                max_extent = extent;
            }
        }
    }
    cache->length_scale = fmax(1.0, max_extent);
    if (info->category == CCX_CATEGORY_SPRING ||
        info->category == CCX_CATEGORY_DASHPOT) {
        return CCX_OK;
    }
    cache->section = &model->sections[element->section_index];
    cache->base_material = &model->materials[cache->section->material_index];
    cache->material = cache->base_material;
    {
        double average_temperature = 0.0;
        double weight;

        for (i = 0; i < element->node_count; ++i) {
            if ((element->type == CCX_ELEMENT_B32 ||
                 element->type == CCX_ELEMENT_B32R) &&
                element->node_count == 3) {
                weight = (i == 1) ? (4.0 / 6.0) : (1.0 / 6.0);
            } else {
                weight = 1.0 / (double)element->node_count;
            }
            average_temperature +=
                weight *
                model->nodes[element->node_index[i]].initial_temperature;
        }
        status = ccx_material_resolve_temperature(
            cache->base_material, average_temperature,
            &cache->resolved_material,
            error);
        if (status != CCX_OK) {
            return status;
        }
        cache->material = &cache->resolved_material;
        cache->average_initial_temperature = average_temperature;
        cache->material_temperature = average_temperature;
        cache->material_temperature_valid = 1;
    }
    if (info->category == CCX_CATEGORY_SOLID) {
        double temperatures[CCX_MAX_ELEMENT_NODES];

        cache->length_scale = fmax(cache->length_scale, max_extent);
        status = ccx_solid_geometry_init(
            element->type,
            (const double (*)[3])cache->reference_coordinates,
            element->node_count, cache->section->area, &cache->solid, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < element->node_count; ++i) {
            temperatures[i] =
                model->nodes[element->node_index[i]].initial_temperature;
        }
        status = ccx_solid_geometry_set_temperature(
            &cache->solid, temperatures, element->node_count, error);
        if (status != CCX_OK) {
            return status;
        }
    } else if (info->category == CCX_CATEGORY_TRUSS) {
        status = ccx_truss_geometry(cache->reference_coordinates[0],
                                    cache->reference_coordinates[1],
                                    &cache->truss, error);
        if (status != CCX_OK) {
            return status;
        }
    } else if (info->category == CCX_CATEGORY_BEAM) {
        status = ccx_beam_geometry(
            element->type,
            (const double (*)[3])cache->reference_coordinates,
            element->node_count, cache->section->beam_axis, &cache->beam,
            error);
        if (status != CCX_OK) {
            return status;
        }
        cache->length_scale = fmax(cache->length_scale, cache->beam.length);
        cache->local_stiffness = (double *)calloc(
            (size_t)cache->local_dof_count *
                (size_t)cache->local_dof_count,
            sizeof(*cache->local_stiffness));
        global_stiffness = (double *)calloc(
            (size_t)cache->local_dof_count *
                (size_t)cache->local_dof_count,
            sizeof(*global_stiffness));
        if (cache->local_stiffness == NULL || global_stiffness == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配梁局部刚度失败");
            free(global_stiffness);
            return error->code;
        }
        status = ccx_beam_stiffness(element->type, &cache->beam,
                                    cache->section, cache->material,
                                    global_stiffness, error);
        if (status == CCX_OK) {
            nl_transform_matrix_to_local(
                cache->beam.axes, element->node_count, cache->local_dof_count,
                global_stiffness, cache->local_stiffness);
        }
        free(global_stiffness);
        if (status != CCX_OK) {
            return status;
        }
    } else if (info->category == CCX_CATEGORY_SHELL) {
        if (cache->section->nodal_thickness) {
            double nodal_thickness[CCX_MAX_ELEMENT_NODES];
            status = ccx_model_element_nodal_thickness(
                model, element, nodal_thickness, error);
            if (status == CCX_OK) {
                status = ccx_shell_geometry_init_nodal_offset(
                    element->type,
                    (const double (*)[3])cache->reference_coordinates,
                    element->node_count, cache->section->area,
                    nodal_thickness, cache->section->offset, &cache->shell,
                    error);
            }
        } else {
            status = ccx_shell_geometry_init_offset(
                element->type,
                (const double (*)[3])cache->reference_coordinates,
                element->node_count, cache->section->area,
                cache->section->offset, &cache->shell, error);
        }
        if (status != CCX_OK) {
            return status;
        }
        cache->local_stiffness = (double *)calloc(
            (size_t)cache->local_dof_count *
                (size_t)cache->local_dof_count,
            sizeof(*cache->local_stiffness));
        global_stiffness = (double *)calloc(
            (size_t)cache->local_dof_count *
                (size_t)cache->local_dof_count,
            sizeof(*global_stiffness));
        if (cache->local_stiffness == NULL || global_stiffness == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配壳局部刚度失败");
            free(global_stiffness);
            return error->code;
        }
        status = ccx_shell_stiffness(&cache->shell, cache->material,
                                     global_stiffness, error);
        if (status == CCX_OK) {
            nl_transform_matrix_to_local(
                cache->shell.axes, element->node_count, cache->local_dof_count,
                global_stiffness, cache->local_stiffness);
        }
        free(global_stiffness);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 按节点当前总温度更新非实体单元的单元平均温度材料副本。
 * cache：桁架、梁或壳单元缓存；model：模型；temperature_total：长度
 * node_count 的节点总温度数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料温度解析或壳局部刚度重建失败返回相应错误码。
 * 平均温度权重与线性静力一致：B32/B32R 使用 (1,4,1)/6，其余单元使用节点
 * 算术平均；温度相关 *ELASTIC 与 *EXPANSION 按平均温度解析，后者转换为平均温度
 * 区间上的 secant 等效膨胀系数。材料或温度无关时保持既有常值副本；壳单元
 * 在温度相关材料重新解析后重建参考局部刚度，梁和桁架的内力实时读取当前材料。
 */
static int nl_update_element_temperature_material(
    CcxNlElementCache *cache, const double *temperature_total,
    CcxError *error)
{
    const CcxMaterial *base = cache->base_material;
    const CcxElement *element = cache->element;
    double average_temperature = 0.0;
    double weight;
    int i;
    int status;
    double *global_stiffness;

    if (base == NULL || element == NULL) {
        return CCX_OK;
    }
    if (!(base->elastic_temperature_dependent ||
          base->expansion_temperature_dependent)) {
        return CCX_OK;
    }
    for (i = 0; i < element->node_count; ++i) {
        if ((element->type == CCX_ELEMENT_B32 ||
             element->type == CCX_ELEMENT_B32R) &&
            element->node_count == 3) {
            weight = (i == 1) ? (4.0 / 6.0) : (1.0 / 6.0);
        } else {
            weight = 1.0 / (double)element->node_count;
        }
        average_temperature +=
            weight * temperature_total[element->node_index[i]];
    }
    if (cache->material_temperature_valid &&
        average_temperature == cache->material_temperature) {
        return CCX_OK;
    }
    status = ccx_material_resolve_temperature(
        base, average_temperature, &cache->resolved_material, error);
    if (status != CCX_OK) {
        return status;
    }
    cache->material = &cache->resolved_material;
    if (base->expansion_defined &&
        base->expansion_temperature_dependent) {
        double alpha_current;
        double alpha_initial;
        double thermal;
        double delta;

        status = ccx_material_expansion_coefficient(
            base, average_temperature, &alpha_current, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_material_expansion_coefficient(
            base, cache->average_initial_temperature, &alpha_initial,
            error);
        if (status != CCX_OK) {
            return status;
        }
        thermal = alpha_current *
                      (average_temperature - base->expansion_zero) -
                  alpha_initial *
                      (cache->average_initial_temperature -
                       base->expansion_zero);
        delta = average_temperature - cache->average_initial_temperature;
        cache->resolved_material.expansion =
            (delta != 0.0) ? (thermal / delta) : alpha_current;
    }
    cache->material_temperature = average_temperature;
    cache->material_temperature_valid = 1;
    if (cache->info->category == CCX_CATEGORY_SHELL) {
        global_stiffness = (double *)calloc(
            (size_t)cache->local_dof_count *
                (size_t)cache->local_dof_count,
            sizeof(*global_stiffness));
        if (global_stiffness == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配壳温度材料局部刚度失败");
            return error->code;
        }
        status = ccx_shell_stiffness(&cache->shell, cache->material,
                                     global_stiffness, error);
        if (status == CCX_OK) {
            nl_transform_matrix_to_local(
                cache->shell.axes, element->node_count,
                cache->local_dof_count, global_stiffness,
                cache->local_stiffness);
        }
        free(global_stiffness);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 计算三维实体单元的当前位置内力和切线刚度，并更新积分点试验材料状态。
 * cache：单元缓存；u_local：单元局部自由度总位移；f_local：输出局部内力；
 * k_local：输出局部切线矩阵，传 NULL 时跳过；points：可选积分点结果数组；
 * point_count：可选输出积分点数量；history：增量开始时已提交的积分点材料历史；
 * trial_history：输出当前试验位移下的材料历史，传 NULL 时跳过；
 * nodal_temperature：节点当前温差数组，传 NULL 表示无温度载荷；
 * nodal_total_temperature：节点当前总温度数组，传 NULL 时按温差作为总温度；
 * time_increment：当前增量的时间增量；step_time：增量结束时的分析步时间；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，变形梯度非正或材料更新失败返回相应错误码。
 * 小应变模式下应变取位移梯度的对称部分且不装配几何刚度；大变形模式采用
 * 总拉格朗日 Green-Lagrange 应变和第二 Piola-Kirchhoff 应力。
 */
static int nl_solid_internal(const CcxNlElementCache *cache,
                             const double *u_local, double *f_local,
                             double *k_local, CcxSolidPointResult *points,
                             int *point_count,
                             const CcxMaterialHistory *history,
                             CcxMaterialHistory *trial_history,
                             const double *nodal_temperature,
                             const double *nodal_total_temperature,
                             double time_increment, double step_time,
                             CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    CcxMaterialHistory zero_history;
    CcxMaterialPointResult material_result;
    CcxMaterial point_material;
    double d_matrix[36];
    double deformation[3][3];
    double right_cauchy[3][3];
    double strain[6];
    double mechanical_strain[6];
    double thermal_strain[6];
    double stress[6];
    double stress_matrix[3][3];
    double b_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double db_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double volume_weight;
    double determinant;
    double value;
    int dof_count;
    int small_strain = cache->small_strain;
    int hyperelastic = cache->material->hyperelastic_defined;
    int point;
    double delta_temperature;
    double point_temperature;
    int a;
    int b;
    int i;
    int j;
    int k;
    int status;

    if (cache->info->category != CCX_CATEGORY_SOLID ||
        cache->solid.dimension != 3) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非线性实体单元只支持三维实体");
        return error->code;
    }
    rule = ccx_solid_quadrature(cache->element->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    ccx_material_history_init(&zero_history);
    dof_count = cache->node_count * 3;
    memset(f_local, 0, (size_t)dof_count * sizeof(*f_local));
    if (k_local != NULL) {
        memset(k_local, 0,
               (size_t)dof_count * (size_t)dof_count * sizeof(*k_local));
    }
    for (point = 0; point < rule->point_count; ++point) {
        status = ccx_solid_shape_evaluate(&cache->solid, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                deformation[i][j] = (i == j) ? 1.0 : 0.0;
            }
        }
        for (a = 0; a < cache->node_count; ++a) {
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    deformation[i][j] += u_local[a * 3 + i] *
                                         shape.derivative_global[a][j];
                }
            }
        }
        determinant = nl_mat3_det(deformation);
        if (!(determinant > 1.0e-12) || !isfinite(determinant)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "实体单元变形梯度行列式非正：%" PRId64,
                          cache->element->id);
            return error->code;
        }
        memset(b_matrix, 0, sizeof(b_matrix));
        if (small_strain) {
            strain[0] = deformation[0][0] - 1.0;
            strain[1] = deformation[1][1] - 1.0;
            strain[2] = deformation[2][2] - 1.0;
            strain[3] = deformation[0][1] + deformation[1][0];
            strain[4] = deformation[0][2] + deformation[2][0];
            strain[5] = deformation[1][2] + deformation[2][1];
            for (a = 0; a < cache->node_count; ++a) {
                int col_x = a * 3;
                int col_y = a * 3 + 1;
                int col_z = a * 3 + 2;
                double n0 = shape.derivative_global[a][0];
                double n1 = shape.derivative_global[a][1];
                double n2 = shape.derivative_global[a][2];
                b_matrix[0][col_x] = n0;
                b_matrix[1][col_y] = n1;
                b_matrix[2][col_z] = n2;
                b_matrix[3][col_x] = n1;
                b_matrix[3][col_y] = n0;
                b_matrix[4][col_x] = n2;
                b_matrix[4][col_z] = n0;
                b_matrix[5][col_y] = n2;
                b_matrix[5][col_z] = n1;
            }
        } else {
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    right_cauchy[i][j] = 0.0;
                    for (k = 0; k < 3; ++k) {
                        right_cauchy[i][j] += deformation[k][i] *
                                              deformation[k][j];
                    }
                }
            }
            strain[0] = 0.5 * (right_cauchy[0][0] - 1.0);
            strain[1] = 0.5 * (right_cauchy[1][1] - 1.0);
            strain[2] = 0.5 * (right_cauchy[2][2] - 1.0);
            strain[3] = right_cauchy[0][1];
            strain[4] = right_cauchy[0][2];
            strain[5] = right_cauchy[1][2];
            for (a = 0; a < cache->node_count; ++a) {
                for (i = 0; i < 3; ++i) {
                    int col = a * 3 + i;
                    double n0 = shape.derivative_global[a][0];
                    double n1 = shape.derivative_global[a][1];
                    double n2 = shape.derivative_global[a][2];
                    b_matrix[0][col] = deformation[i][0] * n0;
                    b_matrix[1][col] = deformation[i][1] * n1;
                    b_matrix[2][col] = deformation[i][2] * n2;
                    b_matrix[3][col] = deformation[i][0] * n1 +
                                       deformation[i][1] * n0;
                    b_matrix[4][col] = deformation[i][0] * n2 +
                                       deformation[i][2] * n0;
                    b_matrix[5][col] = deformation[i][1] * n2 +
                                       deformation[i][2] * n1;
                }
            }
        }
        memset(thermal_strain, 0, sizeof(thermal_strain));
        delta_temperature = 0.0;
        if (nodal_temperature != NULL) {
            for (a = 0; a < cache->node_count; ++a) {
                delta_temperature +=
                    shape.shape[a] * nodal_temperature[a];
            }
        }
        point_temperature = delta_temperature;
        if (nodal_total_temperature != NULL) {
            point_temperature = 0.0;
            for (a = 0; a < cache->node_count; ++a) {
                point_temperature +=
                    shape.shape[a] * nodal_total_temperature[a];
            }
        }
        status = ccx_material_resolve_temperature(
            cache->material, point_temperature, &point_material, error);
        if (status != CCX_OK) {
            return status;
        }
        if (nodal_temperature != NULL) {
            status = ccx_elastic_thermal_strain_temperature(
                cache->material, point_temperature,
                point_temperature - delta_temperature, thermal_strain,
                error);
            if (status != CCX_OK) {
                return status;
            }
            if (hyperelastic && delta_temperature != 0.0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "超弹性材料暂不支持温度载荷");
                return error->code;
            }
        }
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            mechanical_strain[i] = strain[i] - thermal_strain[i];
        }
        if (hyperelastic) {
            status = ccx_neo_hooke_stress_tangent(
                &point_material, deformation, stress, d_matrix, error);
            if (status == CCX_OK && trial_history != NULL) {
                trial_history[point] = (history != NULL) ? history[point]
                                                         : zero_history;
            }
        } else {
            const CcxMaterialHistory *old =
                (history != NULL) ? &history[point] : &zero_history;
            status = ccx_material_solid_update_step(
                &point_material, mechanical_strain, old, time_increment,
                step_time, &material_result, error);
            if (status == CCX_OK) {
                memcpy(stress, material_result.stress, sizeof(stress));
                memcpy(d_matrix, material_result.tangent, sizeof(d_matrix));
                if (trial_history != NULL) {
                    trial_history[point] = material_result.history;
                }
            }
        }
        if (status != CCX_OK) {
            return status;
        }
        stress_matrix[0][0] = stress[0];
        stress_matrix[1][1] = stress[1];
        stress_matrix[2][2] = stress[2];
        stress_matrix[0][1] = stress[3];
        stress_matrix[1][0] = stress[3];
        stress_matrix[0][2] = stress[4];
        stress_matrix[2][0] = stress[4];
        stress_matrix[1][2] = stress[5];
        stress_matrix[2][1] = stress[5];
        volume_weight = rule->points[point].weight * shape.jacobian_det;
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            for (j = 0; j < dof_count; ++j) {
                value = 0.0;
                for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                    value += d_matrix[i * CCX_SOLID_COMPONENTS + k] *
                             b_matrix[k][j];
                }
                db_matrix[i][j] = value;
            }
        }
        for (j = 0; j < dof_count; ++j) {
            value = 0.0;
            for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                value += b_matrix[k][j] * stress[k];
            }
            f_local[j] += value * volume_weight;
        }
        if (k_local != NULL) {
            for (i = 0; i < dof_count; ++i) {
                for (j = 0; j < dof_count; ++j) {
                    value = 0.0;
                    for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                        value += b_matrix[k][i] * db_matrix[k][j];
                    }
                    k_local[(size_t)i * (size_t)dof_count + (size_t)j] +=
                        value * volume_weight;
                }
            }
            if (!small_strain) {
                for (a = 0; a < cache->node_count; ++a) {
                    for (b = 0; b < cache->node_count; ++b) {
                        value = 0.0;
                        for (i = 0; i < 3; ++i) {
                            for (j = 0; j < 3; ++j) {
                                value += shape.derivative_global[a][i] *
                                         stress_matrix[i][j] *
                                         shape.derivative_global[b][j];
                            }
                        }
                        for (i = 0; i < 3; ++i) {
                            k_local[(size_t)(a * 3 + i) * (size_t)dof_count +
                                    (size_t)(b * 3 + i)] +=
                                value * volume_weight;
                        }
                    }
                }
            }
        }
        if (points != NULL) {
            double cauchy[3][3];
            points[point].natural[0] = rule->points[point].natural[0];
            points[point].natural[1] = rule->points[point].natural[1];
            points[point].natural[2] = rule->points[point].natural[2];
            points[point].weight = rule->points[point].weight;
            for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
                points[point].strain[i] = strain[i];
            }
            if (small_strain) {
                for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
                    points[point].stress[i] = stress[i];
                }
            } else {
                for (i = 0; i < 3; ++i) {
                    for (j = 0; j < 3; ++j) {
                        cauchy[i][j] = 0.0;
                        for (a = 0; a < 3; ++a) {
                            for (b = 0; b < 3; ++b) {
                                cauchy[i][j] += deformation[i][a] *
                                                 stress_matrix[a][b] *
                                                 deformation[j][b];
                            }
                        }
                        cauchy[i][j] /= determinant;
                    }
                }
                points[point].stress[0] = cauchy[0][0];
                points[point].stress[1] = cauchy[1][1];
                points[point].stress[2] = cauchy[2][2];
                points[point].stress[3] = cauchy[0][1];
                points[point].stress[4] = cauchy[0][2];
                points[point].stress[5] = cauchy[1][2];
            }
        }
    }
    if (cache->element->type == CCX_ELEMENT_C3D8R) {
        double *hourglass;
        double hourglass_temperature = 0.0;
        CcxMaterial hourglass_material;
        CcxSolidGeometry hourglass_geometry = cache->solid;
        size_t entry;
        size_t entry_count = (size_t)dof_count * (size_t)dof_count;

        hourglass = (double *)calloc(entry_count, sizeof(*hourglass));
        if (hourglass == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配沙漏稳定刚度失败");
            return error->code;
        }
        if (nodal_total_temperature != NULL) {
            status = ccx_solid_geometry_set_temperature(
                &hourglass_geometry, nodal_total_temperature,
                cache->node_count, error);
            if (status != CCX_OK) {
                free(hourglass);
                return status;
            }
        }
        if (hourglass_geometry.temperature_defined) {
            for (a = 0; a < cache->node_count; ++a) {
                hourglass_temperature +=
                    hourglass_geometry.node_temperature[a];
            }
            hourglass_temperature /= (double)cache->node_count;
        }
        status = ccx_material_resolve_temperature(
            cache->material, hourglass_temperature, &hourglass_material,
            error);
        if (status == CCX_OK) {
            status = ccx_solid_hourglass_stiffness(
                &hourglass_geometry, &hourglass_material, hourglass, error);
        }
        if (status == CCX_OK) {
            for (i = 0; i < dof_count; ++i) {
                value = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    value += hourglass[(size_t)i * (size_t)dof_count +
                                       (size_t)j] *
                             u_local[j];
                }
                f_local[i] += value;
            }
            if (k_local != NULL) {
                for (entry = 0; entry < entry_count; ++entry) {
                    k_local[entry] += hourglass[entry];
                }
            }
        }
        free(hourglass);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (point_count != NULL) {
        *point_count = rule->point_count;
    }
    return CCX_OK;
}

/*
 * 用总拉格朗日格式计算两节点桁架的当前位置内力和切线刚度。
 * cache：单元缓存；u_local：长度 6 的局部自由度位移；f_local：输出局部内力；
 * k_local：输出 6x6 局部切线矩阵，传 NULL 时跳过；
 * nodal_temperature_change：两节点当前温差数组，传 NULL 表示无温差；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，长度无效或材料热应变求值失败返回相应错误码。
 * 机械 Green-Lagrange 应变取总 Green-Lagrange 应变减去单元平均热应变
 * alpha_eff*ΔT，轴力由机械应变乘弹性模量得到，切线对位移的导数保持一致。
 */
static int nl_truss_internal(const CcxNlElementCache *cache,
                             const double *u_local, double *f_local,
                             double *k_local,
                             const double *nodal_temperature_change,
                             CcxError *error)
{
    const CcxElement *element = cache->element;
    const CcxSection *section = cache->section;
    const CcxMaterial *material = cache->material;
    double length0 = cache->truss.length;
    double dx[3];
    double length;
    double stretch;
    double green_strain;
    double second_pk;
    double thermal_strain[6];
    double mechanical_strain;
    double force_vector[3];
    double tangent[3][3];
    double coefficient;
    double identity[3][3];
    int i;
    int j;
    int status;

    memset(f_local, 0, 6 * sizeof(*f_local));
    if (k_local != NULL) {
        memset(k_local, 0, 36 * sizeof(*k_local));
    }
    if (!(length0 > 0.0) || !(material->young > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架参考长度或弹性模量无效");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        dx[i] = cache->reference_coordinates[1][i] -
                cache->reference_coordinates[0][i] +
                u_local[3 + i] - u_local[i];
    }
    length = sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]);
    if (!(length > 1.0e-14) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架当前长度非正：%" PRId64,
                      element->id);
        return error->code;
    }
    stretch = length / length0;
    green_strain = 0.5 * (stretch * stretch - 1.0);
    mechanical_strain = green_strain;
    if (nodal_temperature_change != NULL) {
        double delta_temperature =
            0.5 * (nodal_temperature_change[0] +
                   nodal_temperature_change[1]);
        status = ccx_elastic_thermal_strain(
            material, delta_temperature, thermal_strain, error);
        if (status != CCX_OK) {
            return status;
        }
        mechanical_strain -= thermal_strain[0];
    }
    second_pk = material->young * mechanical_strain;
    coefficient = second_pk * section->area / length0;
    for (i = 0; i < 3; ++i) {
        force_vector[i] = coefficient * dx[i];
        f_local[i] = -force_vector[i];
        f_local[3 + i] = force_vector[i];
    }
    if (k_local != NULL) {
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                identity[i][j] = (i == j) ? 1.0 : 0.0;
            }
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                tangent[i][j] =
                    (section->area / length0) *
                    (second_pk * identity[i][j] +
                     material->young * dx[i] * dx[j] /
                         (length0 * length0));
            }
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                k_local[i * 6 + j] = tangent[i][j];
                k_local[i * 6 + (3 + j)] = -tangent[i][j];
                k_local[(3 + i) * 6 + j] = -tangent[i][j];
                k_local[(3 + i) * 6 + (3 + j)] = tangent[i][j];
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算弹簧或阻尼器单元的当前位置内力和切线刚度。
 * cache：单元缓存；u_local：长度 6*node_count 的局部位移；f_local：输出局部内力；
 * k_local：输出局部切线，传 NULL 时跳过；error：错误对象。
 * 返回值：成功返回 CCX_OK，长度无效或材料/截面缺失返回相应错误码。
 * SPRINGA 按当前长度计算轴向力，SPRING1/SPRING2 保持固定方向线性刚度。
 */
static int nl_connection_internal(const CcxNlElementCache *cache,
                                  const double *u_local, double *f_local,
                                  double *k_local, CcxError *error)
{
    const CcxElement *element = cache->element;
    const CcxElementTypeInfo *info = cache->info;
    int dof_count = cache->local_dof_count;
    int i;
    int j;
    double stiffness[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double dx[3];
    double length0;
    double length;
    double direction[3];
    double force[3];
    double k3[3][3];
    double axial_force;
    double k;
    int status;

    memset(f_local, 0, (size_t)dof_count * sizeof(*f_local));
    if (k_local != NULL) {
        memset(k_local, 0,
               (size_t)dof_count * (size_t)dof_count * sizeof(*k_local));
    }
    if (info->category == CCX_CATEGORY_DASHPOT) {
        return CCX_OK;
    }
    if (element->type == CCX_ELEMENT_SPRINGA) {
        k = element->spring_stiffness;
        if (!(k >= 0.0) || !isfinite(k)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "SPRINGA 刚度无效");
            return error->code;
        }
        for (i = 0; i < 3; ++i) {
            dx[i] = cache->reference_coordinates[1][i] -
                    cache->reference_coordinates[0][i] +
                    u_local[6 + i] - u_local[i];
        }
        length0 = sqrt(
            (cache->reference_coordinates[1][0] -
             cache->reference_coordinates[0][0]) *
                (cache->reference_coordinates[1][0] -
                 cache->reference_coordinates[0][0]) +
            (cache->reference_coordinates[1][1] -
             cache->reference_coordinates[0][1]) *
                (cache->reference_coordinates[1][1] -
                 cache->reference_coordinates[0][1]) +
            (cache->reference_coordinates[1][2] -
             cache->reference_coordinates[0][2]) *
                (cache->reference_coordinates[1][2] -
                 cache->reference_coordinates[0][2]));
        length = sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]);
        if (!(length0 > 0.0) || !(length > 1.0e-14) || !isfinite(length)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SPRINGA 当前或参考长度非正：%" PRId64,
                          element->id);
            return error->code;
        }
        for (i = 0; i < 3; ++i) {
            direction[i] = dx[i] / length;
        }
        axial_force = k * (length - length0);
        for (i = 0; i < 3; ++i) {
            force[i] = axial_force * direction[i];
            f_local[i] = -force[i];
            f_local[6 + i] = force[i];
        }
        if (k_local != NULL) {
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    k3[i][j] = k * direction[i] * direction[j];
                    if (i == j) {
                        k3[i][j] += k * (length - length0) / length;
                    } else {
                        k3[i][j] -= k * (length - length0) / length *
                                    direction[i] * direction[j];
                    }
                }
            }
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    k_local[i * dof_count + j] = k3[i][j];
                    k_local[i * dof_count + (6 + j)] = -k3[i][j];
                    k_local[(6 + i) * dof_count + j] = -k3[i][j];
                    k_local[(6 + i) * dof_count + (6 + j)] = k3[i][j];
                }
            }
        }
        return CCX_OK;
    }
    status = ccx_connection_stiffness(
        element, (const double (*)[3])cache->reference_coordinates, stiffness,
        error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < dof_count; ++i) {
        double value = 0.0;
        for (j = 0; j < dof_count; ++j) {
            value += stiffness[(size_t)i * (size_t)dof_count + (size_t)j] *
                     u_local[j];
        }
        f_local[i] = value;
    }
    if (k_local != NULL) {
        memcpy(k_local, stiffness,
               (size_t)dof_count * (size_t)dof_count * sizeof(*k_local));
    }
    return CCX_OK;
}

/*
 * 计算梁单元的当前共旋局部变形。
 * cache：梁单元缓存；u_local：长度 6*node_count 的整体自由度向量；
 * d_local：输出共旋局部变形向量；axes_current：输出当前局部坐标轴；
 * error：错误对象。返回值：成功返回 CCX_OK，几何退化返回 CCX_ERR_MODEL。
 */
static int nl_beam_local_deformation(const CcxNlElementCache *cache,
                                     const double *u_local, double *d_local,
                                     double axes_current[3][3],
                                     CcxError *error)
{
    int node_count = cache->node_count;
    double current_position[CCX_MAX_ELEMENT_NODES][3];
    double nodal_rotation[CCX_MAX_ELEMENT_NODES][3][3];
    double reference_axes[3][3];
    double reversed[3][3];
    double current_axes[3][3];
    double rotation_vector[3];
    double align[3][3];
    double chord[3];
    double chord_length;
    double chord_direction[3];
    double reference_local[CCX_MAX_ELEMENT_NODES][3];
    double current_local[3];
    double relative[3];
    double rotation_matrix[3][3];
    double nodal_transpose[3][3];
    int i;
    int j;
    int status;

    memcpy(reference_axes, cache->beam.axes, sizeof(reference_axes));
    for (i = 0; i < node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            current_position[i][j] =
                cache->reference_coordinates[i][j] + u_local[i * 6 + j];
            rotation_vector[j] = u_local[i * 6 + 3 + j];
        }
        nl_rotation_exp(rotation_vector, rotation_matrix);
        nl_mat3_transpose(rotation_matrix, reversed);
        nl_mat3_mul(reference_axes, reversed, nodal_rotation[i]);
    }
    for (i = 0; i < node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            relative[j] = cache->reference_coordinates[i][j] -
                          cache->reference_coordinates[0][j];
        }
        nl_mat3_vec(reference_axes, relative, reference_local[i]);
    }
    for (i = 0; i < 3; ++i) {
        chord[i] = current_position[node_count - 1][i] -
                   current_position[0][i];
    }
    chord_length = sqrt(chord[0] * chord[0] + chord[1] * chord[1] +
                        chord[2] * chord[2]);
    if (!(chord_length > 1.0e-14) || !isfinite(chord_length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁单元当前长度非正：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        chord_direction[i] = chord[i] / chord_length;
    }
    status = nl_rotation_between(reference_axes[0], chord_direction, align,
                                 error);
    if (status != CCX_OK) {
        return status;
    }
    nl_mat3_transpose(align, reversed);
    nl_mat3_mul(reference_axes, reversed, current_axes);
    for (i = 0; i < node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            relative[j] = current_position[i][j] - current_position[0][j];
        }
        nl_mat3_vec(current_axes, relative, current_local);
        for (j = 0; j < 3; ++j) {
            d_local[i * 6 + j] = current_local[j] - reference_local[i][j];
        }
        nl_mat3_transpose(nodal_rotation[i], nodal_transpose);
        nl_mat3_mul(current_axes, nodal_transpose, rotation_matrix);
        nl_rotation_log(rotation_matrix, rotation_vector);
        for (j = 0; j < 3; ++j) {
            d_local[i * 6 + 3 + j] = rotation_vector[j];
        }
    }
    if (axes_current != NULL) {
        memcpy(axes_current, current_axes, sizeof(current_axes));
    }
    return CCX_OK;
}

/*
 * 按梁单元当前弦长构造共旋局部切线刚度。
 * cache：梁单元缓存；current_length：当前弦长；stiffness：输出局部刚度；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int nl_beam_current_local_stiffness(const CcxNlElementCache *cache,
                                           double current_length,
                                           double *stiffness,
                                           CcxError *error)
{
    CcxBeamGeometry current_geometry = cache->beam;
    double global_stiffness[18 * 18];
    double axes[3][3];
    int dof_count = cache->local_dof_count;
    int status;

    current_geometry.length = current_length;
    memset(global_stiffness, 0, sizeof(global_stiffness));
    status = ccx_beam_stiffness(cache->element->type, &current_geometry,
                                cache->section, cache->material,
                                global_stiffness, error);
    if (status != CCX_OK) {
        return status;
    }
    memcpy(axes, cache->beam.axes, sizeof(axes));
    nl_transform_matrix_to_local(axes, cache->node_count, dof_count,
                                 global_stiffness, stiffness);
    if (current_length != cache->beam.length) {
        double scale = current_length / cache->beam.length;
        int a;
        int b;
        for (a = 0; a < dof_count; ++a) {
            if (a % 6 != 0) {
                continue;
            }
            for (b = 0; b < dof_count; ++b) {
                if (b % 6 == 0) {
                    stiffness[(size_t)a * (size_t)dof_count + (size_t)b] *=
                        scale;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 用共旋梁局部刚度计算当前整体内力。
 * cache：梁单元缓存；u_local：整体局部自由度向量；f_local：输出整体内力；
 * nodal_temperature_change：节点当前温差数组，传 NULL 表示无温差；
 * error：错误对象。返回值：成功返回 CCX_OK，几何或刚度错误返回相应错误码。
 * 局部内力扣除按单元温度加权的轴向热等效节点力后再变换到当前局部坐标轴，
 * 热轴力为 E*A*alpha_eff*ΔT，弯曲项不含热应变。
 */
static int nl_beam_force_only(const CcxNlElementCache *cache,
                              const double *u_local, double *f_local,
                              const double *nodal_temperature_change,
                              CcxError *error)
{
    double d_local[CCX_MAX_ELEMENT_DOFS];
    double local_force[CCX_MAX_ELEMENT_DOFS];
    double thermal_local[18];
    double current_stiffness[18 * 18];
    double axes_current[3][3];
    double chord[3];
    double chord_length;
    int dof_count = cache->local_dof_count;
    int i;
    int j;
    int status;

    status = nl_beam_local_deformation(cache, u_local, d_local,
                                       axes_current, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 3; ++i) {
        chord[i] = cache->reference_coordinates[cache->node_count - 1][i] +
                   u_local[(cache->node_count - 1) * 6 + i] -
                   cache->reference_coordinates[0][i] - u_local[i];
    }
    chord_length = sqrt(chord[0] * chord[0] + chord[1] * chord[1] +
                        chord[2] * chord[2]);
    if (!(chord_length > 1.0e-14) || !isfinite(chord_length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁单元当前长度非正：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    memset(current_stiffness, 0, sizeof(current_stiffness));
    status = nl_beam_current_local_stiffness(cache, chord_length,
                                             current_stiffness, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < dof_count; ++i) {
        double value = 0.0;
        for (j = 0; j < dof_count; ++j) {
            value += current_stiffness[
                         (size_t)i * (size_t)dof_count + (size_t)j] *
                     d_local[j];
        }
        local_force[i] = value;
    }
    if (nodal_temperature_change != NULL) {
        CcxBeamGeometry identity_geometry = cache->beam;
        memset(identity_geometry.axes, 0, sizeof(identity_geometry.axes));
        identity_geometry.axes[0][0] = 1.0;
        identity_geometry.axes[1][1] = 1.0;
        identity_geometry.axes[2][2] = 1.0;
        memset(thermal_local, 0, sizeof(thermal_local));
        status = ccx_beam_thermal_load(
            cache->element->type, &identity_geometry, cache->section,
            cache->material, nodal_temperature_change, thermal_local, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < dof_count; ++i) {
            local_force[i] -= thermal_local[i];
        }
    }
    nl_transform_vector_to_global(axes_current, cache->node_count,
                                  local_force, f_local);
    return CCX_OK;
}

/*
 * 计算壳单元的当前共旋局部变形。
 * cache：壳单元缓存；u_local：长度 6*node_count 的整体自由度向量；
 * d_local：输出共旋局部变形；axes_current：输出当前局部坐标轴；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何退化返回 CCX_ERR_MODEL。
 */
static int nl_shell_local_deformation(const CcxNlElementCache *cache,
                                      const double *u_local, double *d_local,
                                      double axes_current[3][3],
                                      CcxError *error)
{
    int node_count = cache->node_count;
    int corner_third = (cache->info->family == CCX_SHAPE_TRI3 ||
                        cache->info->family == CCX_SHAPE_TRI6)
                           ? 2
                           : 3;
    double current_position[CCX_MAX_ELEMENT_NODES][3];
    double reference_axes[3][3];
    double current_axes[3][3];
    double nodal_rotation[CCX_MAX_ELEMENT_NODES][3][3];
    double rotation_matrix[3][3];
    double reversed[3][3];
    double first_edge[3];
    double second_edge[3];
    double edge_length;
    double normal[3];
    double normal_length;
    double second_axis[3];
    double relative[3];
    double current_local[3];
    double reference_local[3];
    double rotation_vector[3];
    double nodal_transpose[3][3];
    double relative_rotation[3][3];
    int i;
    int j;
    int status;

    memcpy(reference_axes, cache->shell.axes, sizeof(reference_axes));
    for (i = 0; i < node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            current_position[i][j] =
                cache->reference_coordinates[i][j] + u_local[i * 6 + j];
            rotation_vector[j] = u_local[i * 6 + 3 + j];
        }
        nl_rotation_exp(rotation_vector, rotation_matrix);
        nl_mat3_transpose(rotation_matrix, reversed);
        nl_mat3_mul(reference_axes, reversed, nodal_rotation[i]);
    }
    for (i = 0; i < 3; ++i) {
        first_edge[i] = current_position[1][i] - current_position[0][i];
        second_edge[i] = current_position[corner_third][i] -
                         current_position[0][i];
    }
    edge_length = sqrt(first_edge[0] * first_edge[0] +
                       first_edge[1] * first_edge[1] +
                       first_edge[2] * first_edge[2]);
    if (!(edge_length > 1.0e-14) || !isfinite(edge_length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元当前第一条边长度非正：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        first_edge[i] /= edge_length;
    }
    normal[0] = first_edge[1] * second_edge[2] -
                first_edge[2] * second_edge[1];
    normal[1] = first_edge[2] * second_edge[0] -
                first_edge[0] * second_edge[2];
    normal[2] = first_edge[0] * second_edge[1] -
                first_edge[1] * second_edge[0];
    normal_length = sqrt(normal[0] * normal[0] + normal[1] * normal[1] +
                         normal[2] * normal[2]);
    if (!(normal_length > 1.0e-14) || !isfinite(normal_length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元当前面积为零：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        normal[i] /= normal_length;
    }
    second_axis[0] = normal[1] * first_edge[2] -
                     normal[2] * first_edge[1];
    second_axis[1] = normal[2] * first_edge[0] -
                     normal[0] * first_edge[2];
    second_axis[2] = normal[0] * first_edge[1] -
                     normal[1] * first_edge[0];
    for (i = 0; i < 3; ++i) {
        current_axes[0][i] = first_edge[i];
        current_axes[1][i] = second_axis[i];
        current_axes[2][i] = normal[i];
    }
    for (i = 0; i < node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            relative[j] = current_position[i][j] - current_position[0][j];
        }
        nl_mat3_vec(current_axes, relative, current_local);
        reference_local[0] = cache->shell.node_xy[i][0];
        reference_local[1] = cache->shell.node_xy[i][1];
        reference_local[2] = 0.0;
        for (j = 0; j < 3; ++j) {
            d_local[i * 6 + j] = current_local[j] - reference_local[j];
        }
        nl_mat3_transpose(nodal_rotation[i], nodal_transpose);
        nl_mat3_mul(current_axes, nodal_transpose, relative_rotation);
        nl_rotation_log(relative_rotation, rotation_vector);
        for (j = 0; j < 3; ++j) {
            d_local[i * 6 + 3 + j] = rotation_vector[j];
        }
    }
    if (axes_current != NULL) {
        memcpy(axes_current, current_axes, sizeof(current_axes));
    }
    status = CCX_OK;
    return status;
}

/*
 * 用共旋壳局部刚度计算当前整体内力。
 * cache：壳单元缓存；u_local：整体局部自由度向量；f_local：输出整体内力；
 * nodal_temperature_change：节点当前温差数组，传 NULL 表示无温差；
 * error：错误对象。返回值：成功返回 CCX_OK，几何或刚度错误返回相应错误码。
 * 局部膜内力扣除按形函数积分得到的各向同性膜热等效节点力后再变换到当前
 * 局部坐标轴；弯曲和横向剪切分量不含热应变。
 */
static int nl_shell_force_only(const CcxNlElementCache *cache,
                               const double *u_local, double *f_local,
                               const double *nodal_temperature_change,
                               CcxError *error)
{
    double d_local[CCX_MAX_ELEMENT_DOFS];
    double local_force[CCX_MAX_ELEMENT_DOFS];
    double global_thermal[CCX_MAX_ELEMENT_DOFS];
    double local_thermal[CCX_MAX_ELEMENT_DOFS];
    double axes_current[3][3];
    int dof_count = cache->local_dof_count;
    int i;
    int j;
    int status;

    status = nl_shell_local_deformation(cache, u_local, d_local,
                                        axes_current, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < dof_count; ++i) {
        double value = 0.0;
        for (j = 0; j < dof_count; ++j) {
            value += cache->local_stiffness[
                         (size_t)i * (size_t)dof_count + (size_t)j] *
                     d_local[j];
        }
        local_force[i] = value;
    }
    if (nodal_temperature_change != NULL) {
        memset(global_thermal, 0, sizeof(global_thermal));
        status = ccx_shell_thermal_load(
            &cache->shell, cache->material, nodal_temperature_change,
            global_thermal, error);
        if (status != CCX_OK) {
            return status;
        }
        ccx_shell_global_to_local(&cache->shell, global_thermal,
                                  local_thermal);
        for (i = 0; i < dof_count; ++i) {
            local_force[i] -= local_thermal[i];
        }
    }
    nl_transform_vector_to_global(axes_current, cache->node_count,
                                  local_force, f_local);
    return CCX_OK;
}

/*
 * 用中心差分计算单元内力关于整体局部自由度的切线矩阵。
 * cache：单元缓存；u_local：当前局部自由度向量；f_local：输出当前内力；
 * k_local：输出切线矩阵；force_function：内力计算函数；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足或内力计算失败返回相应错误码。
 */
static int nl_numerical_tangent(
    const CcxNlElementCache *cache, const double *u_local, double *f_local,
    double *k_local,
    int (*force_function)(const CcxNlElementCache *, const double *, double *,
                          const double *, CcxError *),
    const double *nodal_temperature_change,
    CcxError *error)
{
    int dof_count = cache->local_dof_count;
    double *perturbed = (double *)malloc((size_t)dof_count * sizeof(*perturbed));
    double *plus = (double *)malloc((size_t)dof_count * sizeof(*plus));
    double *minus = (double *)malloc((size_t)dof_count * sizeof(*minus));
    int i;
    int j;
    int status;
    double step;
    double value;

    if (perturbed == NULL || plus == NULL || minus == NULL) {
        free(perturbed);
        free(plus);
        free(minus);
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配数值切线工作数组失败");
        return error->code;
    }
    status = force_function(cache, u_local, f_local,
                            nodal_temperature_change, error);
    if (status != CCX_OK) {
        free(perturbed);
        free(plus);
        free(minus);
        return status;
    }
    for (j = 0; j < dof_count; ++j) {
        memcpy(perturbed, u_local, (size_t)dof_count * sizeof(*perturbed));
        step = ((j % 6) < 3) ? 1.0e-8 * cache->length_scale : 1.0e-8;
        perturbed[j] += step;
        status = force_function(cache, perturbed, plus,
                                nodal_temperature_change, error);
        if (status != CCX_OK) {
            free(perturbed);
            free(plus);
            free(minus);
            return status;
        }
        memcpy(perturbed, u_local, (size_t)dof_count * sizeof(*perturbed));
        perturbed[j] -= step;
        status = force_function(cache, perturbed, minus,
                                nodal_temperature_change, error);
        if (status != CCX_OK) {
            free(perturbed);
            free(plus);
            free(minus);
            return status;
        }
        for (i = 0; i < dof_count; ++i) {
            k_local[(size_t)i * (size_t)dof_count + (size_t)j] =
                (plus[i] - minus[i]) / (2.0 * step);
        }
    }
    if (cache->symmetrize_tangent) {
        for (i = 0; i < dof_count; ++i) {
            for (j = i + 1; j < dof_count; ++j) {
                value = 0.5 *
                        (k_local[(size_t)i * (size_t)dof_count + (size_t)j] +
                         k_local[(size_t)j * (size_t)dof_count + (size_t)i]);
                k_local[(size_t)i * (size_t)dof_count + (size_t)j] = value;
                k_local[(size_t)j * (size_t)dof_count + (size_t)i] = value;
            }
        }
    }
    free(perturbed);
    free(plus);
    free(minus);
    return CCX_OK;
}

/*
 * 计算梁单元的当前位置内力和切线刚度。
 * cache：梁单元缓存；u_local：整体局部自由度向量；f_local：输出内力；
 * k_local：输出切线，传 NULL 时跳过；
 * nodal_temperature_change：节点当前温差数组，传 NULL 表示无温差；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或求解错误返回相应错误码。
 */
static int nl_beam_internal(const CcxNlElementCache *cache,
                            const double *u_local, double *f_local,
                            double *k_local,
                            const double *nodal_temperature_change,
                            CcxError *error)
{
    if (k_local == NULL) {
        return nl_beam_force_only(cache, u_local, f_local,
                                  nodal_temperature_change, error);
    }
    return nl_numerical_tangent(cache, u_local, f_local, k_local,
                                nl_beam_force_only, nodal_temperature_change,
                                error);
}

/*
 * 计算壳单元的当前位置内力和切线刚度。
 * cache：壳单元缓存；u_local：整体局部自由度向量；f_local：输出内力；
 * k_local：输出切线，传 NULL 时跳过；
 * nodal_temperature_change：节点当前温差数组，传 NULL 表示无温差；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或求解错误返回相应错误码。
 */
static int nl_shell_internal(const CcxNlElementCache *cache,
                             const double *u_local, double *f_local,
                             double *k_local,
                             const double *nodal_temperature_change,
                             CcxError *error)
{
    if (k_local == NULL) {
        return nl_shell_force_only(cache, u_local, f_local,
                                   nodal_temperature_change, error);
    }
    return nl_numerical_tangent(cache, u_local, f_local, k_local,
                                nl_shell_force_only,
                                nodal_temperature_change, error);
}

/*
 * 按单元类别分派并计算当前位置内力和切线刚度。
 * cache：单元缓存；u_local：局部自由度向量；f_local：输出内力；
 * k_local：输出切线，传 NULL 时跳过；history：已提交的积分点材料历史；
 * trial_history：输出试验材料历史，传 NULL 时跳过；
 * nodal_temperature：节点当前温差数组；time_increment：当前增量时间增量；
 * step_time：增量结束时的分析步时间；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int nl_element_internal(const CcxNlElementCache *cache,
                               const double *u_local, double *f_local,
                               double *k_local,
                               const CcxMaterialHistory *history,
                               CcxMaterialHistory *trial_history,
                               const double *nodal_temperature,
                               const double *nodal_total_temperature,
                               double time_increment, double step_time,
                               CcxError *error)
{
    const CcxElementCategory category = cache->info->category;

    if (category == CCX_CATEGORY_SOLID) {
        return nl_solid_internal(cache, u_local, f_local, k_local, NULL,
                                 NULL, history, trial_history,
                                 nodal_temperature, nodal_total_temperature,
                                 time_increment, step_time, error);
    }
    if (category == CCX_CATEGORY_TRUSS) {
        return nl_truss_internal(cache, u_local, f_local, k_local,
                                 nodal_temperature, error);
    }
    if (category == CCX_CATEGORY_BEAM) {
        return nl_beam_internal(cache, u_local, f_local, k_local,
                                nodal_temperature, error);
    }
    if (category == CCX_CATEGORY_SHELL) {
        return nl_shell_internal(cache, u_local, f_local, k_local,
                                 nodal_temperature, error);
    }
    if (category == CCX_CATEGORY_SPRING ||
        category == CCX_CATEGORY_DASHPOT) {
        return nl_connection_internal(cache, u_local, f_local, k_local, error);
    }
    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "几何非线性单元类别不支持");
    return error->code;
}

/*
 * 判断模型中是否存在绑定的接触面相互作用。
 * model：模型。
 * 返回值：存在 PRESSURE-OVERCLOSURE=TIED 的相互作用返回 1，否则返回 0。
 */
static int model_has_tied_interaction(const CcxModel *model)
{
    ccx_int i;

    for (i = 0; i < model->interaction_count; ++i) {
        if (model->interactions[i].behavior_tied) {
            return 1;
        }
    }
    return 0;
}

/*
 * 检查模型在几何或材料非线性增量静力分析下的适用条件。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：适用返回 CCX_OK，否则返回相应错误码。
 */
static int nl_validate_geometry(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxError *error)
{
    ccx_int i;
    int status;
    int has_material_nonlinear = ccx_model_has_material_nonlinearity(model);
    int small_strain_material = (!spec->nlgeom && has_material_nonlinear);
    int has_contact_constraint =
        (model->contact_pair_count > 0 || model->tie_count > 0 ||
         model_has_tied_interaction(model)) ? 1 : 0;

    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < model->amplitude_count; ++i) {
        if (model->amplitudes[i].point_count <= 0 ||
            model->amplitudes[i].points == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "振幅曲线没有数据点");
            return error->code;
        }
    }
    for (i = 0; i < model->load_count; ++i) {
        if (model->loads[i].amplitude_index < -1 ||
            model->loads[i].amplitude_index >= model->amplitude_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "集中载荷振幅索引无效");
            return error->code;
        }
    }
    for (i = 0; i < model->dload_count; ++i) {
        if (model->dloads[i].amplitude_index < -1 ||
            model->dloads[i].amplitude_index >= model->amplitude_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷振幅索引无效");
            return error->code;
        }
    }
    for (i = 0; i < model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        const CcxMaterial *material = NULL;
        int material_nonlinear = 0;

        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            return error->code;
        }
        if (info->category != CCX_CATEGORY_SPRING &&
            info->category != CCX_CATEGORY_DASHPOT &&
            element->section_index >= 0 &&
            element->section_index < model->section_count) {
            const CcxSection *section = &model->sections[element->section_index];
            if (section->material_index >= 0 &&
                section->material_index < model->material_count) {
                material = &model->materials[section->material_index];
                material_nonlinear = ccx_material_is_nonlinear(material);
            }
        }
        if (info->category == CCX_CATEGORY_SOLID && info->dimension != 3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "非线性静力暂不支持二维实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (spec->temperature_count > 0) {
            int temperature_category_supported =
                ((info->category == CCX_CATEGORY_SOLID &&
                  info->dimension == 3) ||
                 info->category == CCX_CATEGORY_TRUSS ||
                 info->category == CCX_CATEGORY_BEAM ||
                 info->category == CCX_CATEGORY_SHELL) ? 1 : 0;

            if (!temperature_category_supported) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "非线性静力温度载荷暂不支持该单元类型或连接单元：%" PRId64,
                              element->id);
                return error->code;
            }
            if (info->category != CCX_CATEGORY_SOLID &&
                has_contact_constraint) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "非线性静力非实体单元温度载荷暂不支持与接触或绑定组合：%" PRId64,
                              element->id);
                return error->code;
            }
            if (material == NULL || !material->expansion_defined) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "非线性静力温度载荷需要材料定义 *EXPANSION：%" PRId64,
                              element->id);
                return error->code;
            }
            if (material->hyperelastic_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "超弹性材料暂不支持温度载荷：%" PRId64,
                              element->id);
                return error->code;
            }
        }
        if (!spec->nlgeom &&
            (model->contact_pair_count > 0 || model->tie_count > 0) &&
            (info->category != CCX_CATEGORY_SOLID ||
             info->dimension != 3)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "未启用 NLGEOM 的接触或绑定只支持三维实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material_nonlinear &&
            (info->category != CCX_CATEGORY_SOLID ||
             info->dimension != 3)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "材料非线性（塑性、超弹性或蠕变）只支持三维实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material != NULL && material->hyperelastic_defined &&
            !spec->nlgeom) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*HYPERELASTIC 需要与 *STEP,NLGEOM 一起使用");
            return error->code;
        }
        if (small_strain_material &&
            info->category != CCX_CATEGORY_SOLID) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "材料非线性静力未启用 *NLGEOM 时只支持三维实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 释放几何非线性求解工作区拥有的全部数组并清零。
 * workspace：待释放工作区。
 */
static void nl_workspace_free(CcxNlWorkspace *workspace)
{
    ccx_int i;

    if (workspace == NULL) {
        return;
    }
    if (workspace->elements != NULL) {
        for (i = 0; i < workspace->element_count; ++i) {
            free(workspace->elements[i].local_stiffness);
        }
        free(workspace->elements);
    }
    if (workspace->expansions != NULL) {
        for (i = 0; i < (ccx_int)workspace->global_dof_count; ++i) {
            free(workspace->expansions[i].terms);
        }
        free(workspace->expansions);
    }
    free(workspace->active);
    free(workspace->fixed);
    free(workspace->free_index);
    free(workspace->u_free);
    free(workspace->work_u);
    free(workspace->u_global);
    free(workspace->prescribed_global);
    free(workspace->prescribed_amplitude);
    free(workspace->temperature_target);
    free(workspace->temperature_change);
    free(workspace->temperature_total);
    free(workspace->external_global);
    free(workspace->external_free);
    free(workspace->internal_global);
    free(workspace->internal_free);
    free(workspace->residual);
    free(workspace->correction);
    free(workspace->trial_u);
    free(workspace->local_f);
    free(workspace->local_k);
    free(workspace->local_u);
    free(workspace->global_dof);
    free(workspace->entries);
    free(workspace->diagonal);
    free(workspace->history);
    free(workspace->trial_history);
    free(workspace->history_increments);
    free(workspace->history_times);
    free(workspace->history_iterations);
    free(workspace->history_residuals);
    ccx_contact_workspace_free(&workspace->contact);
    memset(workspace, 0, sizeof(*workspace));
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
 * 按给定分析步时间装配当前步全部机械外载荷。
 * workspace：已初始化工作区；time：当前分析步时间；
 * error：错误对象。无振幅载荷按时间占分析步总时间的比例线性加载，
 * 带振幅载荷按振幅曲线在 time 处的值缩放。
 * 返回值：成功返回 CCX_OK，载荷或内存错误返回相应错误码。
 */
static int nl_assemble_external_loads(CcxNlWorkspace *workspace,
                                      double time, CcxError *error)
{
    const CcxModel *model = workspace->model;
    double period = workspace->spec->static_time_period;
    ccx_int i;
    int a;
    int status;
    double scale;
    double local_load[CCX_MAX_ELEMENT_DOFS];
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
        if (model->loads[i].amplitude_index >= 0) {
            scale = ccx_model_amplitude_value(
                model, model->loads[i].amplitude_index, time);
        } else {
            scale = time / period;
        }
        workspace->external_global[g] += scale * model->loads[i].value;
    }
    for (i = 0; i < model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];
        const CcxNlElementCache *cache = &workspace->elements[dload->element_index];
        const CcxElement *element = cache->element;
        int local_dof_count = cache->local_dof_count;

        memset(local_load, 0, (size_t)local_dof_count * sizeof(*local_load));
        nl_element_global_dofs(element, global_dof);
        status = CCX_OK;
        if (dload->kind == CCX_DLOAD_PRESSURE) {
            status = ccx_solid_pressure_load(&cache->solid, dload->face,
                                             dload->magnitude, local_load,
                                             error);
        } else if (dload->kind == CCX_DLOAD_SHELL_PRESSURE) {
            status = ccx_shell_pressure_load(&cache->shell, dload->magnitude,
                                             local_load, error);
        } else if (dload->kind == CCX_DLOAD_BEAM_PRESSURE) {
            status = ccx_beam_distributed_load_section(
                element->type, &cache->beam, cache->section, dload->face,
                dload->magnitude, local_load, error);
        } else if (dload->kind == CCX_DLOAD_CENTRIF) {
            if (cache->info->category == CCX_CATEGORY_TRUSS) {
                status = ccx_truss_centrifugal_load(
                    (const double (*)[3])cache->reference_coordinates,
                    &cache->truss, cache->material, cache->section->area,
                    dload->omega_squared, dload->center, dload->axis,
                    local_load, error);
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
            if (cache->info->category == CCX_CATEGORY_BEAM) {
                status = ccx_beam_gravity_load(
                    element->type, &cache->beam, cache->section,
                    cache->material->density, acceleration, local_load, error);
            } else if (cache->info->category == CCX_CATEGORY_SHELL) {
                status = ccx_shell_gravity_load(
                    &cache->shell, cache->material->density, acceleration,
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
        if (dload->amplitude_index >= 0) {
            scale = ccx_model_amplitude_value(
                model, dload->amplitude_index, time);
        } else {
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
 * 在零位移参考构型下估算结构单元切线刚度最大对角值。
 * workspace：已建立单元缓存与材料历史数组的工作区；scale：输出最大对角值；
 * error：错误对象。函数调用单元内力/切线计算，不修改已提交材料历史。
 * 返回值：成功返回 CCX_OK，单元计算失败返回相应错误码。
 */
static int nl_estimate_stiffness_scale(CcxNlWorkspace *workspace,
                                       double *scale, CcxError *error)
{
    double zero_u[CCX_MAX_ELEMENT_DOFS];
    double local_total_temperature[CCX_MAX_ELEMENT_NODES];
    double maximum = 0.0;
    size_t element_index;
    int a;

    memset(zero_u, 0, sizeof(zero_u));
    for (element_index = 0;
         element_index < (size_t)workspace->element_count; ++element_index) {
        CcxNlElementCache *cache = &workspace->elements[element_index];
        const CcxMaterialHistory *history = NULL;
        int local_dof_count = cache->local_dof_count;
        int status;
        int dof;

        if (cache->integration_point_count > 0) {
            history = &workspace->history[cache->state_offset];
        }
        for (a = 0; a < cache->node_count; ++a) {
            local_total_temperature[a] =
                workspace->temperature_total[
                    cache->element->node_index[a]];
        }
        status = nl_element_internal(cache, zero_u, workspace->local_f,
                                     workspace->local_k, history, NULL,
                                     NULL, local_total_temperature, 0.0,
                                     0.0, error);
        if (status != CCX_OK) {
            return status;
        }
        for (dof = 0; dof < local_dof_count; ++dof) {
            double value = fabs(workspace->local_k[
                (size_t)dof * (size_t)local_dof_count + (size_t)dof]);
            if (value > maximum) {
                maximum = value;
            }
        }
    }
    if (!(maximum > 0.0) || !isfinite(maximum)) {
        maximum = 1.0;
    }
    *scale = maximum;
    return CCX_OK;
}

/*
 * 初始化几何非线性求解工作区，建立自由度映射、单元缓存和参考载荷。
 * workspace：待初始化工作区；model：模型；spec：分析请求；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int nl_workspace_init(CcxNlWorkspace *workspace, const CcxModel *model,
                             const CcxAnalysisSpec *spec, CcxError *error)
{
    size_t i;
    int a;
    int status;
    size_t free_alloc;
    size_t global_alloc;
    size_t total_state = 0;
    ccx_int *dep_equation = NULL;
    unsigned char *mpc_state = NULL;

    memset(workspace, 0, sizeof(*workspace));
    workspace->model = model;
    workspace->spec = spec;
    workspace->element_count = model->element_count;
    status = nl_validate_geometry(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    workspace->global_dof_count = (size_t)model->node_count * 6;
    status = ccx_analysis_build_active_mask(model, &workspace->active, error);
    if (status != CCX_OK) {
        return status;
    }
    global_alloc = workspace->global_dof_count > 0
                       ? workspace->global_dof_count
                       : 1;
    workspace->fixed = (unsigned char *)calloc(global_alloc, sizeof(*workspace->fixed));
    workspace->free_index = (ccx_int *)malloc(
        global_alloc * sizeof(*workspace->free_index));
    workspace->expansions = (NlDofExpansion *)calloc(
        global_alloc, sizeof(*workspace->expansions));
    dep_equation = (ccx_int *)malloc(
        global_alloc * sizeof(*dep_equation));
    mpc_state = (unsigned char *)calloc(global_alloc, sizeof(*mpc_state));
    if (workspace->fixed == NULL || workspace->free_index == NULL ||
        workspace->expansions == NULL || dep_equation == NULL ||
        mpc_state == NULL) {
        free(dep_equation);
        free(mpc_state);
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配几何非线性自由度映射失败");
        return error->code;
    }
    if (model->equation_count > 0 &&
        ccx_model_has_nonzero_constraint(model)) {
        free(dep_equation);
        free(mpc_state);
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非零指定位移暂不支持与多点约束或运动耦合同时使用");
        return error->code;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        ccx_int node = model->constraints[i].node_index;
        for (a = 0; a < 6; ++a) {
            if ((model->constraints[i].dof_mask & (1U << (unsigned int)a)) != 0) {
                workspace->fixed[(size_t)node * 6 + (size_t)a] = 1;
            }
        }
    }
    for (i = 0; i < workspace->global_dof_count; ++i) {
        workspace->free_index[i] = CCX_INDEX_NONE;
        dep_equation[i] = -1;
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        ccx_int dependent;
        int t;

        if (equation->term_count < 2) {
            free(dep_equation);
            free(mpc_state);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束方程项数无效");
            return error->code;
        }
        dependent = equation->terms[0].node_index * 6 +
                    (equation->terms[0].dof - 1);
        if (dependent < 0 ||
            (size_t)dependent >= workspace->global_dof_count ||
            !workspace->active[dependent]) {
            free(dep_equation);
            free(mpc_state);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度不活动或不存在");
            return error->code;
        }
        if (workspace->fixed[dependent]) {
            free(dep_equation);
            free(mpc_state);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度同时被 *BOUNDARY 固定");
            return error->code;
        }
        if (dep_equation[dependent] != -1) {
            free(dep_equation);
            free(mpc_state);
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "多点约束依赖自由度重复定义");
            return error->code;
        }
        for (t = 1; t < equation->term_count; ++t) {
            ccx_int other = equation->terms[t].node_index * 6 +
                            (equation->terms[t].dof - 1);
            if (other < 0 ||
                (size_t)other >= workspace->global_dof_count ||
                !workspace->active[other]) {
                free(dep_equation);
                free(mpc_state);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "多点约束引用了不活动的自由度");
                return error->code;
            }
        }
        dep_equation[dependent] = (ccx_int)i;
    }
    workspace->free_count = 0;
    for (i = 0; i < workspace->global_dof_count; ++i) {
        if (workspace->active[i] && !workspace->fixed[i] &&
            dep_equation[i] == -1) {
            workspace->free_index[i] = (ccx_int)workspace->free_count++;
        }
    }
    for (i = 0; i < workspace->global_dof_count; ++i) {
        if (dep_equation[i] != -1) {
            status = nl_resolve_dependent_dof(
                model, (ccx_int)i, dep_equation, workspace->free_index,
                workspace->active, workspace->fixed, workspace->expansions,
                mpc_state, error);
            if (status != CCX_OK) {
                free(dep_equation);
                free(mpc_state);
                return status;
            }
        }
    }
    free(dep_equation);
    free(mpc_state);
    if (workspace->free_count == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "模型没有自由自由度");
        return error->code;
    }
    workspace->use_dense = (workspace->free_count <= 800) ? 1 : 0;
    free_alloc = workspace->free_count > 0 ? workspace->free_count : 1;
    workspace->u_free = (double *)calloc(free_alloc, sizeof(*workspace->u_free));
    workspace->work_u = (double *)calloc(free_alloc, sizeof(*workspace->work_u));
    workspace->u_global = (double *)calloc(global_alloc, sizeof(*workspace->u_global));
    workspace->prescribed_global =
        (double *)calloc(global_alloc, sizeof(*workspace->prescribed_global));
    workspace->prescribed_amplitude =
        (ccx_int *)malloc(global_alloc * sizeof(*workspace->prescribed_amplitude));
    workspace->temperature_target = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*workspace->temperature_target));
    workspace->temperature_change = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*workspace->temperature_change));
    workspace->temperature_total = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*workspace->temperature_total));
    workspace->external_global =
        (double *)calloc(global_alloc, sizeof(*workspace->external_global));
    workspace->external_free =
        (double *)calloc(free_alloc, sizeof(*workspace->external_free));
    workspace->internal_global =
        (double *)calloc(global_alloc, sizeof(*workspace->internal_global));
    workspace->internal_free =
        (double *)calloc(free_alloc, sizeof(*workspace->internal_free));
    workspace->residual = (double *)calloc(free_alloc, sizeof(*workspace->residual));
    workspace->correction =
        (double *)calloc(free_alloc, sizeof(*workspace->correction));
    workspace->trial_u = (double *)calloc(free_alloc, sizeof(*workspace->trial_u));
    workspace->local_f =
        (double *)calloc(CCX_MAX_ELEMENT_DOFS, sizeof(*workspace->local_f));
    workspace->local_k = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS,
        sizeof(*workspace->local_k));
    workspace->local_u =
        (double *)calloc(CCX_MAX_ELEMENT_DOFS, sizeof(*workspace->local_u));
    workspace->global_dof =
        (ccx_int *)calloc(CCX_MAX_ELEMENT_DOFS, sizeof(*workspace->global_dof));
    workspace->diagonal = (double *)calloc(free_alloc, sizeof(*workspace->diagonal));
    if (workspace->u_free == NULL || workspace->work_u == NULL ||
        workspace->u_global == NULL || workspace->prescribed_global == NULL ||
        workspace->prescribed_amplitude == NULL ||
        workspace->temperature_target == NULL ||
        workspace->temperature_change == NULL ||
        workspace->temperature_total == NULL ||
        workspace->external_global == NULL ||
        workspace->external_free == NULL || workspace->internal_global == NULL ||
        workspace->internal_free == NULL || workspace->residual == NULL ||
        workspace->correction == NULL || workspace->trial_u == NULL ||
        workspace->local_f == NULL || workspace->local_k == NULL ||
        workspace->local_u == NULL || workspace->global_dof == NULL ||
        workspace->diagonal == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配几何非线性工作数组失败");
        return error->code;
    }
    for (i = 0; i < workspace->global_dof_count; ++i) {
        workspace->prescribed_amplitude[i] = -1;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        const CcxConstraint *constraint = &model->constraints[i];
        for (a = 0; a < 6; ++a) {
            size_t global;
            if ((constraint->dof_mask & (1U << (unsigned int)a)) == 0) {
                continue;
            }
            global = (size_t)constraint->node_index * 6 + (size_t)a;
            workspace->prescribed_global[global] = constraint->prescribed[a];
            workspace->prescribed_amplitude[global] =
                constraint->amplitude_index[a];
            if (!workspace->active[global] &&
                constraint->prescribed[a] != 0.0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "非零指定位移作用在非活动的自由度：节点 %" PRId64
                              " 第 %d 自由度",
                              model->nodes[constraint->node_index].id, a + 1);
                return error->code;
            }
        }
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        workspace->temperature_target[i] = model->nodes[i].initial_temperature;
        workspace->temperature_total[i] = model->nodes[i].initial_temperature;
    }
    for (i = 0; i < (size_t)spec->temperature_count; ++i) {
        workspace->temperature_target[spec->temperatures[i].node_index] =
            spec->temperatures[i].value;
    }
    workspace->has_temperature = (spec->temperature_count > 0) ? 1 : 0;
    workspace->elements = (CcxNlElementCache *)calloc(
        workspace->element_count > 0 ? (size_t)workspace->element_count : 1,
        sizeof(*workspace->elements));
    if (workspace->elements == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配几何非线性单元缓存失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElementTypeInfo *info;
        status = nl_build_element_cache(model, (ccx_int)i,
                                        &workspace->elements[i], error);
        if (status != CCX_OK) {
            return status;
        }
        workspace->elements[i].symmetrize_tangent =
            workspace->use_dense ? 0 : 1;
        workspace->elements[i].small_strain = spec->nlgeom ? 0 : 1;
        info = workspace->elements[i].info;
        if (info != NULL && info->category == CCX_CATEGORY_SOLID) {
            const CcxQuadratureRule *rule =
                ccx_solid_quadrature(workspace->elements[i].element->type);
            workspace->elements[i].integration_point_count =
                (rule != NULL) ? rule->point_count : 0;
            workspace->elements[i].state_offset = (ccx_int)total_state;
            total_state += (size_t)workspace->elements[i].integration_point_count;
        }
    }
    workspace->state_count = total_state;
    workspace->history = (CcxMaterialHistory *)calloc(
        total_state > 0 ? total_state : 1, sizeof(*workspace->history));
    workspace->trial_history = (CcxMaterialHistory *)calloc(
        total_state > 0 ? total_state : 1, sizeof(*workspace->trial_history));
    if (workspace->history == NULL || workspace->trial_history == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配积分点材料历史数组失败");
        return error->code;
    }
    {
        double tie_stiffness = 1.0;
        int needs_tie_stiffness = (model->tie_count > 0) ? 1 : 0;
        if (!needs_tie_stiffness) {
            ccx_int interaction_index;
            for (interaction_index = 0;
                 interaction_index < model->interaction_count;
                 ++interaction_index) {
                if (model->interactions[interaction_index].behavior_tied) {
                    needs_tie_stiffness = 1;
                    break;
                }
            }
        }
        if (needs_tie_stiffness) {
            double scale = 1.0;
            status = nl_estimate_stiffness_scale(workspace, &scale, error);
            if (status != CCX_OK) {
                return status;
            }
            tie_stiffness = 1.0e4 * scale;
        }
        status = ccx_contact_workspace_build(
            &workspace->contact, model, spec->nlgeom, tie_stiffness, error);
        if (status != CCX_OK) {
            return status;
        }
        workspace->contact.symmetric_tangent =
            workspace->use_dense ? 0 : 1;
    }
    status = nl_assemble_external_loads(workspace, 0.0, error);
    if (status != CCX_OK) {
        return status;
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
static int nl_assemble_system(CcxNlWorkspace *workspace,
                              const double *u_free, double time,
                              int tangent_needed, double *residual_norm,
                              CcxError *error)
{
    const CcxModel *model = workspace->model;
    size_t i;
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
    double norm = 0.0;
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    double local_temperature[CCX_MAX_ELEMENT_NODES];
    double local_total_temperature[CCX_MAX_ELEMENT_NODES];
    double time_increment;

    time_increment = time - workspace->committed_time;
    if (time_increment < 0.0) {
        time_increment = 0.0;
    }

    status = nl_assemble_external_loads(workspace, time, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(workspace->u_global, 0,
           workspace->global_dof_count * sizeof(*workspace->u_global));
    for (i = 0; i < workspace->global_dof_count; ++i) {
        if (workspace->free_index[i] != CCX_INDEX_NONE) {
            workspace->u_global[i] =
                u_free[workspace->free_index[i]];
        } else if (workspace->expansions[i].count > 0) {
            double value = 0.0;
            int term;
            for (term = 0; term < workspace->expansions[i].count; ++term) {
                value += workspace->expansions[i].terms[term].coefficient *
                         u_free[workspace->expansions[i].terms[term].index];
            }
            workspace->u_global[i] = value;
        }
    }
    {
        double period = workspace->spec->static_time_period;
        double ramp = (period > 0.0) ? (time / period) : 0.0;
        for (i = 0; i < (size_t)model->node_count; ++i) {
            if (workspace->has_temperature) {
                workspace->temperature_change[i] =
                    (workspace->temperature_target[i] -
                     model->nodes[i].initial_temperature) *
                    ramp;
            } else {
                workspace->temperature_change[i] = 0.0;
            }
            workspace->temperature_total[i] =
                model->nodes[i].initial_temperature +
                workspace->temperature_change[i];
        }
        for (i = 0; i < workspace->global_dof_count; ++i) {
            ccx_int amplitude = workspace->prescribed_amplitude[i];
            double factor;
            if (workspace->prescribed_global[i] == 0.0) {
                continue;
            }
            if (amplitude >= 0) {
                factor = ccx_model_amplitude_value(model, amplitude, time);
            } else {
                factor = ramp;
            }
            workspace->u_global[i] = workspace->prescribed_global[i] * factor;
        }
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
            cache->info->category == CCX_CATEGORY_SHELL) {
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
            for (a = 0; a < local_dof_count; ++a) {
                nl_dof_terms(workspace->free_index, workspace->expansions,
                             global_dof[a], &single_a, &terms_a, &count_a);
                if (count_a == 0) {
                    continue;
                }
                for (b = 0; b < local_dof_count; ++b) {
                    double local_value = workspace->local_k[
                        (size_t)a * (size_t)local_dof_count + (size_t)b];
                    if (local_value == 0.0) {
                        continue;
                    }
                    nl_dof_terms(workspace->free_index,
                                 workspace->expansions, global_dof[b],
                                 &single_b, &terms_b, &count_b);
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
                            status = nl_append_entry(workspace, fa, fb,
                                                     value, error);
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
static double nl_vector_norm(const double *vector, size_t count)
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
 * solution：输出解向量；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足或矩阵奇异返回相应错误码。
 */
static int nl_dense_solve(size_t equation_count,
                          const CcxSolverEntry *entries, size_t entry_count,
                          const double *rhs, double *solution,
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
 * 用回溯线搜索寻找使残差下降的 Newton 步长。
 * workspace：工作区；u_free：当前自由方程位移；direction：Newton 修正方向；
 * residual_norm：当前残差范数；time：当前分析步时间；
 * error：错误对象。成功时把接受位移写入 workspace->trial_u。
 * 返回值：成功返回 CCX_OK，找不到下降步返回 CCX_ERR_SOLVER。
 */
static int nl_line_search(CcxNlWorkspace *workspace,
                          const double *u_free, const double *direction,
                          double residual_norm, double time,
                          CcxError *error)
{
    double alpha = 1.0;
    double trial_norm;
    size_t i;
    int attempt;
    int status;

    for (attempt = 0; attempt < 14; ++attempt) {
        for (i = 0; i < workspace->free_count; ++i) {
            workspace->trial_u[i] =
                u_free[i] + alpha * direction[i];
        }
        status = nl_assemble_system(workspace, workspace->trial_u,
                                    time, 0, &trial_norm, error);
        if (status == CCX_OK &&
            trial_norm < residual_norm * (1.0 - 1.0e-4 * alpha)) {
            if (error->code != CCX_OK) {
                ccx_error_init(error);
            }
            return CCX_OK;
        }
        alpha *= 0.5;
    }
    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                  "非线性静力线搜索未找到残差下降步");
    return error->code;
}

/*
 * 用全 Newton 迭代求解一个固定时间的增量。
 * workspace：工作区；target_time：目标分析步时间；start_u：增量起始位移；
 * out_u：成功时输出收敛位移；iteration_count：输出本次迭代次数；error：错误对象。
 * 返回值：成功返回 CCX_OK，不收敛或矩阵奇异返回相应错误码。
 */
static int nl_solve_increment(CcxNlWorkspace *workspace,
                              double target_time, const double *start_u,
                              double *out_u, int *iteration_count,
                              CcxError *error)
{
    int max_iterations = 30;
    int iteration;
    double residual_norm;
    double force_norm;
    double tolerance;
    int status;
    CcxSolverInfo solver_info;
    size_t i;

    memcpy(workspace->work_u, start_u,
           workspace->free_count * sizeof(*workspace->work_u));
    for (iteration = 0;; ++iteration) {
        status = nl_assemble_system(workspace, workspace->work_u,
                                    target_time, 1, &residual_norm, error);
        if (status != CCX_OK) {
            return status;
        }
        force_norm = nl_vector_norm(workspace->internal_free,
                                    workspace->free_count);
        {
            double external_norm = nl_vector_norm(
                workspace->external_free, workspace->free_count);
            force_norm = fmax(force_norm, external_norm);
        }
        force_norm = fmax(force_norm, 1.0e-12);
        tolerance = 1.0e-8 * force_norm + 1.0e-12;
        if (residual_norm <= tolerance) {
            memcpy(out_u, workspace->work_u,
                   workspace->free_count * sizeof(*out_u));
            *iteration_count = iteration;
            return CCX_OK;
        }
        if (iteration >= max_iterations) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非线性静力 Newton 迭代超过 %d 次仍未收敛",
                          max_iterations);
            return error->code;
        }
        for (i = 0; i < workspace->free_count; ++i) {
            workspace->trial_u[i] = -workspace->residual[i];
        }
        memset(&solver_info, 0, sizeof(solver_info));
        if (workspace->use_dense) {
            status = nl_dense_solve(
                workspace->free_count, workspace->entries,
                workspace->entry_count, workspace->trial_u,
                workspace->correction, error);
        } else {
            status = ccx_solver_spooles_solve(
                (ccx_int)workspace->free_count, workspace->entries,
                workspace->entry_count, workspace->trial_u,
                workspace->correction, &solver_info, error);
        }
        if (status != CCX_OK) {
            return status;
        }
        {
            double correction_norm = nl_vector_norm(
                workspace->correction, workspace->free_count);
            double displacement_norm = nl_vector_norm(
                workspace->work_u, workspace->free_count);
            if (residual_norm <= 20.0 * tolerance &&
                correction_norm <= 1.0e-8 * fmax(1.0, displacement_norm)) {
                memcpy(out_u, workspace->work_u,
                       workspace->free_count * sizeof(*out_u));
                *iteration_count = iteration + 1;
                return CCX_OK;
            }
        }
        status = nl_line_search(workspace, workspace->work_u,
                                workspace->correction, residual_norm,
                                target_time, error);
        if (status != CCX_OK) {
            if (residual_norm <= 5.0 * tolerance) {
                memcpy(out_u, workspace->work_u,
                       workspace->free_count * sizeof(*out_u));
                *iteration_count = iteration + 1;
                ccx_error_init(error);
                return CCX_OK;
            }
            return status;
        }
        memcpy(workspace->work_u, workspace->trial_u,
               workspace->free_count * sizeof(*workspace->work_u));
    }
}

/*
 * 查找当前增量区间内最近的振幅曲线转折时间。
 * workspace：已初始化工作区；time：当前分析步时间；target：原定目标时间。
 * 返回值：不越过原定目标且晚于当前时间的最近振幅数据点时间；
 * 没有更近转折点时返回原定目标时间。
 */
static double nl_next_amplitude_breakpoint(const CcxNlWorkspace *workspace,
                                           double time, double target)
{
    const CcxModel *model = workspace->model;
    double period = workspace->spec->static_time_period;
    double tolerance = 1.0e-12 * period;
    double next = target;
    ccx_int i;
    ccx_int j;

    for (i = 0; i < model->amplitude_count; ++i) {
        const CcxAmplitude *amplitude = &model->amplitudes[i];
        for (j = 0; j < amplitude->point_count; ++j) {
            double point_time = amplitude->points[j].time;
            if (point_time <= time + tolerance) {
                continue;
            }
            if (point_time > period + tolerance) {
                break;
            }
            if (point_time < next - tolerance) {
                next = point_time;
            }
            break;
        }
    }
    return next;
}

/*
 * 追加一条收敛增量历史记录。
 * workspace：工作区；increment：增量序号；time：分析步时间；
 * iterations：本次增量迭代次数；residual：自由方程残差范数；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int nl_record_history(CcxNlWorkspace *workspace, ccx_int increment,
                             double time, ccx_int iterations,
                             double residual, CcxError *error)
{
    ccx_int new_capacity;

    if (workspace->history_count == workspace->history_capacity) {
        new_capacity = (workspace->history_capacity == 0)
                           ? 16
                           : workspace->history_capacity * 2;
        if (new_capacity <= workspace->history_capacity) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "增量历史记录过多");
            return error->code;
        }
        workspace->history_increments = (ccx_int *)realloc(
            workspace->history_increments,
            (size_t)new_capacity * sizeof(*workspace->history_increments));
        workspace->history_times = (double *)realloc(
            workspace->history_times,
            (size_t)new_capacity * sizeof(*workspace->history_times));
        workspace->history_iterations = (ccx_int *)realloc(
            workspace->history_iterations,
            (size_t)new_capacity * sizeof(*workspace->history_iterations));
        workspace->history_residuals = (double *)realloc(
            workspace->history_residuals,
            (size_t)new_capacity * sizeof(*workspace->history_residuals));
        if (workspace->history_increments == NULL ||
            workspace->history_times == NULL ||
            workspace->history_iterations == NULL ||
            workspace->history_residuals == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配非线性增量历史数组失败");
            return error->code;
        }
        workspace->history_capacity = new_capacity;
    }
    workspace->history_increments[workspace->history_count] = increment;
    workspace->history_times[workspace->history_count] = time;
    workspace->history_iterations[workspace->history_count] = iterations;
    workspace->history_residuals[workspace->history_count] = residual;
    ++workspace->history_count;
    return CCX_OK;
}

/*
 * 在增量收敛位移处重新计算试验材料历史并提交为已提交历史。
 * workspace：工作区；u_free：收敛位移；time：当前分析步时间；
 * committed_residual：输出提交状态下的相对自由方程残差
 * （残差范数除以内力与外载荷范数的较大值，分母下限 1.0）；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料更新或装配失败返回相应错误码。
 * 只有完整装配成功后才复制历史数组，失败时保留增量前的已提交状态。
 */
static int nl_commit_trial_history(CcxNlWorkspace *workspace,
                                   const double *u_free, double time,
                                   double *committed_residual,
                                   CcxError *error)
{
    double residual_norm = 0.0;
    int status;

    status = nl_assemble_system(workspace, u_free, time, 0, &residual_norm,
                                error);
    if (status == CCX_OK && workspace->state_count > 0) {
        memcpy(workspace->history, workspace->trial_history,
               workspace->state_count * sizeof(*workspace->history));
    }
    if (status == CCX_OK) {
        ccx_contact_commit(&workspace->contact);
    }
    if (status == CCX_OK && committed_residual != NULL) {
        double force_norm = fmax(
            nl_vector_norm(workspace->internal_free, workspace->free_count),
            nl_vector_norm(workspace->external_free, workspace->free_count));
        *committed_residual = residual_norm / fmax(force_norm, 1.0);
    }
    return status;
}

/*
 * 按自适应时间增量运行完整非线性静力分析，并提交每个收敛增量的材料状态。
 * workspace：已初始化工作区；residual_norm：输出最终自由方程残差范数；
 * increment_count：输出完成增量数；iteration_count：输出累计迭代次数；
 * error：错误对象。返回值：成功返回 CCX_OK，不收敛返回相应错误码。
 * 增量目标时间会被限制在振幅曲线转折点上，保证卸载和再加载拐点不被跳过。
 */
static int nl_run_load_steps(CcxNlWorkspace *workspace, double *residual_norm,
                             ccx_int *increment_count,
                             ccx_int *iteration_count, CcxError *error)
{
    const CcxAnalysisSpec *spec = workspace->spec;
    double period = spec->static_time_period;
    double min_delta;
    double max_delta;
    double delta;
    double time = 0.0;
    double target;
    double committed_residual = 0.0;
    int used_iterations = 0;
    char saved_message[512];
    int status;

    if (!(period > 0.0) || !isfinite(period)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "分析步总时间必须为正");
        return error->code;
    }
    min_delta = spec->static_min_increment;
    max_delta = spec->static_max_increment;
    if (!(min_delta > 0.0) || !isfinite(min_delta)) {
        min_delta = 1.0e-6;
    }
    if (!(max_delta > 0.0) || !isfinite(max_delta)) {
        max_delta = period;
    }
    if (min_delta > period) {
        min_delta = period;
    }
    if (max_delta > period) {
        max_delta = period;
    }
    if (max_delta < min_delta) {
        max_delta = min_delta;
    }
    delta = spec->static_initial_increment;
    if (!(delta > 0.0) || !isfinite(delta)) {
        delta = max_delta;
    }
    if (delta < min_delta) {
        delta = min_delta;
    }
    if (delta > max_delta) {
        delta = max_delta;
    }
    *increment_count = 0;
    *iteration_count = 0;
    workspace->committed_time = 0.0;
    while (time < period - 1.0e-12 * period) {
        if (spec->step_max_increments > 0 &&
            *increment_count >= spec->step_max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非线性静力达到 *STEP,INC 增量上限");
            return error->code;
        }
        target = time + delta;
        if (target > period) {
            target = period;
        }
        target = nl_next_amplitude_breakpoint(workspace, time, target);
        if (!(target > time + 1.0e-14 * period)) {
            target = fmin(period, time + delta);
        }
        status = nl_solve_increment(workspace, target, workspace->u_free,
                                    workspace->work_u, &used_iterations, error);
        if (status == CCX_OK) {
            status = nl_commit_trial_history(workspace, workspace->work_u,
                                             target, &committed_residual,
                                             error);
        }
        if (status == CCX_OK) {
            memcpy(workspace->u_free, workspace->work_u,
                   workspace->free_count * sizeof(*workspace->u_free));
            time = target;
            workspace->committed_time = time;
            ++*increment_count;
            *iteration_count += used_iterations;
            status = nl_record_history(
                workspace, *increment_count, time,
                (used_iterations > 0) ? used_iterations : 1,
                committed_residual, error);
            if (status != CCX_OK) {
                return status;
            }
            if (!spec->static_direct && used_iterations <= 12) {
                delta = fmin(max_delta, delta * 1.5);
            } else if (!spec->static_direct && used_iterations >= 20) {
                delta = fmax(min_delta, delta * 0.75);
            }
            ccx_error_init(error);
        } else {
            snprintf(saved_message, sizeof(saved_message), "%s", error->message);
            if (!spec->static_direct &&
                delta > min_delta * (1.0 + 1.0e-9) && delta > 1.0e-12) {
                delta *= 0.5;
                if (delta < min_delta) {
                    delta = min_delta;
                }
                continue;
            }
            ccx_error_set(error, status, 0,
                          spec->static_direct
                              ? "非线性静力固定增量求解未收敛：%s"
                              : "非线性静力求解在最小增量下未收敛：%s",
                          saved_message);
            return status;
        }
        if (*increment_count > 20000) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非线性静力载荷增量数量超过上限");
            return error->code;
        }
    }
    status = nl_assemble_system(workspace, workspace->u_free, period, 0,
                                residual_norm, error);
    return status;
}

/*
 * 为非线性静力结果分配数组并写入位移和反力。
 * workspace：工作区；result：输出结果结构；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int nl_prepare_result(CcxNlWorkspace *workspace,
                             CcxStaticResult *result, CcxError *error)
{
    const CcxModel *model = workspace->model;
    size_t node_dof_count = (size_t)model->node_count * 3;
    size_t global_dof_count = (size_t)model->node_count * 6;
    size_t total_ip = 0;
    size_t i;
    int j;
    ccx_int element_index;

    result->displacements = (double *)calloc(
        node_dof_count > 0 ? node_dof_count : 1, sizeof(*result->displacements));
    result->rotations = (double *)calloc(
        node_dof_count > 0 ? node_dof_count : 1, sizeof(*result->rotations));
    result->reactions = (double *)calloc(
        node_dof_count > 0 ? node_dof_count : 1, sizeof(*result->reactions));
    result->reaction_moments = (double *)calloc(
        node_dof_count > 0 ? node_dof_count : 1,
        sizeof(*result->reaction_moments));
    result->nodal_stress = (double *)calloc(
        (size_t)model->node_count * 6, sizeof(*result->nodal_stress));
    result->nodal_strain = (double *)calloc(
        (size_t)model->node_count * 6, sizeof(*result->nodal_strain));
    result->nodal_equivalent_plastic_strain = (double *)calloc(
        (size_t)model->node_count,
        sizeof(*result->nodal_equivalent_plastic_strain));
    result->element_axial_stress = (double *)calloc(
        (size_t)model->element_count, sizeof(*result->element_axial_stress));
    result->element_axial_force = (double *)calloc(
        (size_t)model->element_count, sizeof(*result->element_axial_force));
    result->element_ip_offset = (ccx_int *)calloc(
        (size_t)model->element_count + 1, sizeof(*result->element_ip_offset));
    result->element_ip_count = (int *)calloc(
        (size_t)model->element_count, sizeof(*result->element_ip_count));
    if (result->displacements == NULL || result->rotations == NULL ||
        result->reactions == NULL || result->reaction_moments == NULL ||
        result->nodal_stress == NULL || result->nodal_strain == NULL ||
        result->nodal_equivalent_plastic_strain == NULL ||
        result->element_axial_stress == NULL ||
        result->element_axial_force == NULL ||
        result->element_ip_offset == NULL ||
        result->element_ip_count == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配几何非线性结果数组失败");
        return error->code;
    }
    for (element_index = 0; element_index < model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        int ip_count;
        if (info->category == CCX_CATEGORY_TRUSS ||
            info->category == CCX_CATEGORY_BEAM) {
            ip_count = 1;
        } else if (info->category == CCX_CATEGORY_SOLID ||
                   info->category == CCX_CATEGORY_SHELL) {
            ip_count = info->integration_point_count;
        } else {
            ip_count = 0;
        }
        result->element_ip_offset[element_index] = (ccx_int)total_ip;
        result->element_ip_count[element_index] = ip_count;
        total_ip += (size_t)ip_count;
    }
    result->element_ip_offset[model->element_count] = (ccx_int)total_ip;
    result->element_stress = (double *)calloc(
        (total_ip > 0 ? total_ip : 1) * 6, sizeof(*result->element_stress));
    result->element_strain = (double *)calloc(
        (total_ip > 0 ? total_ip : 1) * 6, sizeof(*result->element_strain));
    result->element_plastic_strain = (double *)calloc(
        (total_ip > 0 ? total_ip : 1) * 6,
        sizeof(*result->element_plastic_strain));
    result->element_equivalent_plastic_strain = (double *)calloc(
        total_ip > 0 ? total_ip : 1,
        sizeof(*result->element_equivalent_plastic_strain));
    if (result->element_stress == NULL || result->element_strain == NULL ||
        result->element_plastic_strain == NULL ||
        result->element_equivalent_plastic_strain == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配非线性积分点结果数组失败");
        return error->code;
    }
    result->free_dof_count = (ccx_int)workspace->free_count;
    for (i = 0; i < (size_t)model->node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            result->displacements[i * 3 + (size_t)j] =
                workspace->u_global[i * 6 + (size_t)j];
            result->rotations[i * 3 + (size_t)j] =
                workspace->u_global[i * 6 + 3 + (size_t)j];
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        size_t node = i / 6;
        size_t component = i % 6;
        double reaction = workspace->internal_global[i] -
                          workspace->external_global[i];
        if (component < 3) {
            result->reactions[node * 3 + component] = reaction;
        } else {
            result->reaction_moments[node * 3 + (component - 3)] = reaction;
        }
    }
    return CCX_OK;
}

/*
 * 提取几何非线性分析的各单元积分点和节点应力应变结果。
 * workspace：工作区；result：已分配数组的结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或结果计算失败返回相应错误码。
 */
static int nl_collect_element_results(CcxNlWorkspace *workspace,
                                      CcxStaticResult *result,
                                      CcxError *error)
{
    const CcxModel *model = workspace->model;
    double *node_weights = (double *)calloc(
        (size_t)model->node_count, sizeof(*node_weights));
    CcxSolidPointResult points[27];
    double point_stress_values[27 * CCX_SOLID_COMPONENTS];
    double point_strain_values[27 * CCX_SOLID_COMPONENTS];
    double local_nodal_stress[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double local_nodal_strain[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double point_peeq_values[27];
    double local_nodal_peeq[CCX_MAX_ELEMENT_NODES];
    double local_displacement[CCX_MAX_ELEMENT_DOFS];
    double local_temperature[CCX_MAX_ELEMENT_NODES];
    double local_total_temperature[CCX_MAX_ELEMENT_NODES];
    double local_stress[6];
    double local_strain[6];
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    ccx_int element_index;
    int a;
    int b;
    int c;
    int ip_count;
    int status;

    if (node_weights == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配节点平均权重失败");
        return error->code;
    }
    for (element_index = 0; element_index < model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        CcxNlElementCache *cache = &workspace->elements[element_index];
        const CcxElementTypeInfo *info = cache->info;
        int local_dof_count = cache->local_dof_count;
        int offset = (int)result->element_ip_offset[element_index];

        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            continue;
        }
        nl_element_global_dofs(element, global_dof);
        for (a = 0; a < local_dof_count; ++a) {
            local_displacement[a] = workspace->u_global[global_dof[a]];
        }
        for (a = 0; a < element->node_count; ++a) {
            local_temperature[a] =
                workspace->temperature_change[element->node_index[a]];
            local_total_temperature[a] =
                workspace->temperature_total[element->node_index[a]];
        }
        if (info->category == CCX_CATEGORY_TRUSS ||
            info->category == CCX_CATEGORY_BEAM ||
            info->category == CCX_CATEGORY_SHELL) {
            status = nl_update_element_temperature_material(
                cache, workspace->temperature_total, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
        }
        if (info->category == CCX_CATEGORY_SOLID) {
            const CcxMaterialHistory *history = NULL;
            CcxMaterialHistory *trial_history = NULL;
            if (cache->integration_point_count > 0) {
                history = &workspace->history[cache->state_offset];
                trial_history = &workspace->trial_history[cache->state_offset];
            }
            status = nl_solid_internal(
                cache, local_displacement, workspace->local_f, NULL, points,
                &ip_count, history, trial_history, local_temperature,
                local_total_temperature, 0.0, 0.0, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            for (b = 0; b < ip_count; ++b) {
                for (c = 0; c < 6; ++c) {
                    point_stress_values[b * 6 + c] = points[b].stress[c];
                    point_strain_values[b * 6 + c] = points[b].strain[c];
                    result->element_stress[
                        ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].stress[c];
                    result->element_strain[
                        ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].strain[c];
                }
                if (history != NULL) {
                    for (c = 0; c < 6; ++c) {
                        result->element_plastic_strain[
                            ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                            history[b].plastic_strain[c];
                    }
                    result->element_equivalent_plastic_strain[
                        (size_t)offset + (size_t)b] =
                        history[b].equivalent_plastic_strain;
                }
                point_peeq_values[b] =
                    result->element_equivalent_plastic_strain[
                        (size_t)offset + (size_t)b];
            }
            status = ccx_solid_extrapolate_to_nodes(
                &cache->solid, point_stress_values, ip_count,
                local_nodal_stress, 6, error);
            if (status == CCX_OK) {
                status = ccx_solid_extrapolate_to_nodes(
                    &cache->solid, point_strain_values, ip_count,
                    local_nodal_strain, 6, error);
            }
            if (status == CCX_OK) {
                status = ccx_solid_extrapolate_to_nodes(
                    &cache->solid, point_peeq_values, ip_count,
                    local_nodal_peeq, 1, error);
            }
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_nodal_stress[a * 6 + c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_nodal_strain[a * 6 + c];
                }
                result->nodal_equivalent_plastic_strain[node_index] +=
                    local_nodal_peeq[a];
                node_weights[node_index] += 1.0;
            }
        } else if (info->category == CCX_CATEGORY_TRUSS) {
            double dx[3];
            double length;
            double stretch;
            double green_strain;
            double second_pk;
            double axial_stress;
            double axial_force;
            double mechanical_strain;
            double thermal_strain[6];
            double delta_temperature =
                0.5 * (local_temperature[0] + local_temperature[1]);
            status = ccx_elastic_thermal_strain(
                cache->material, delta_temperature, thermal_strain, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            for (a = 0; a < 3; ++a) {
                dx[a] = cache->reference_coordinates[1][a] -
                        cache->reference_coordinates[0][a] +
                        local_displacement[3 + a] - local_displacement[a];
            }
            length = sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]);
            stretch = length / cache->truss.length;
            green_strain = 0.5 * (stretch * stretch - 1.0);
            mechanical_strain = green_strain - thermal_strain[0];
            second_pk = cache->material->young * mechanical_strain;
            axial_stress = second_pk * stretch;
            axial_force = axial_stress * cache->section->area;
            result->element_axial_stress[element_index] = axial_stress;
            result->element_axial_force[element_index] = axial_force;
            memset(local_stress, 0, sizeof(local_stress));
            memset(local_strain, 0, sizeof(local_strain));
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) {
                    int component;
                    if (a == 0 && b == 0) {
                        component = 0;
                    } else if (a == 1 && b == 1) {
                        component = 1;
                    } else if (a == 2 && b == 2) {
                        component = 2;
                    } else if ((a == 0 && b == 1) || (a == 1 && b == 0)) {
                        component = 3;
                    } else if ((a == 0 && b == 2) || (a == 2 && b == 0)) {
                        component = 4;
                    } else {
                        component = 5;
                    }
                    local_stress[component] += axial_stress *
                        cache->truss.direction[a] *
                        cache->truss.direction[b];
                    local_strain[component] += green_strain *
                        cache->truss.direction[a] *
                        cache->truss.direction[b];
                }
            }
            for (c = 0; c < 6; ++c) {
                result->element_stress[(size_t)offset * 6 + (size_t)c] =
                    local_stress[c];
                result->element_strain[(size_t)offset * 6 + (size_t)c] =
                    local_strain[c];
            }
            for (a = 0; a < 2; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_stress[c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_strain[c];
                }
                node_weights[node_index] += 1.0;
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            double local_deformation[CCX_MAX_ELEMENT_DOFS];
            double axes_current[3][3];
            double thermal_strain[6];
            double delta_temperature;
            status = CCX_OK;
            if (element->node_count == 2) {
                delta_temperature =
                    0.5 * (local_temperature[0] + local_temperature[1]);
            } else {
                delta_temperature =
                    (local_temperature[0] +
                     4.0 * local_temperature[1] +
                     local_temperature[2]) / 6.0;
            }
            status = ccx_elastic_thermal_strain(
                cache->material, delta_temperature, thermal_strain, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            status = nl_beam_local_deformation(
                cache, local_displacement, local_deformation, axes_current,
                error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            status = ccx_beam_axial_results(
                element->type, &cache->beam, cache->section, cache->material,
                local_deformation, thermal_strain[0], local_stress,
                local_strain, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            for (c = 0; c < 6; ++c) {
                result->element_stress[(size_t)offset * 6 + (size_t)c] =
                    local_stress[c];
                result->element_strain[(size_t)offset * 6 + (size_t)c] =
                    local_strain[c];
            }
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_stress[c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_strain[c];
                }
                node_weights[node_index] += 1.0;
            }
        } else if (info->category == CCX_CATEGORY_SHELL) {
            double local_deformation[CCX_MAX_ELEMENT_DOFS];
            double axes_current[3][3];
            int shell_ip = 0;
            status = nl_shell_local_deformation(
                cache, local_displacement, local_deformation, axes_current,
                error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            status = ccx_shell_integration_results(
                &cache->shell, cache->material, local_deformation,
                local_temperature,
                points, 27, &shell_ip, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            memset(local_nodal_stress, 0, sizeof(local_nodal_stress));
            memset(local_nodal_strain, 0, sizeof(local_nodal_strain));
            for (b = 0; b < shell_ip; ++b) {
                for (c = 0; c < 6; ++c) {
                    result->element_stress[
                        ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].stress[c];
                    result->element_strain[
                        ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].strain[c];
                    local_nodal_stress[c] += points[b].stress[c];
                    local_nodal_strain[c] += points[b].strain[c];
                }
            }
            for (c = 0; c < 6; ++c) {
                local_nodal_stress[c] /= (double)shell_ip;
                local_nodal_strain[c] /= (double)shell_ip;
            }
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_nodal_stress[c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_nodal_strain[c];
                }
                node_weights[node_index] += 1.0;
            }
        }
    }
    for (a = 0; a < model->node_count; ++a) {
        if (node_weights[a] > 0.0) {
            for (c = 0; c < 6; ++c) {
                result->nodal_stress[(size_t)a * 6 + (size_t)c] /=
                    node_weights[a];
                result->nodal_strain[(size_t)a * 6 + (size_t)c] /=
                    node_weights[a];
            }
            result->nodal_equivalent_plastic_strain[a] /= node_weights[a];
        }
    }
    free(node_weights);
    return CCX_OK;
}

/*
 * 判断模型中是否存在非零偏移的壳截面。
 * model：模型。
 * 返回值：存在至少一个 offset 非零的壳截面返回 1，否则返回 0。
 */
static int model_has_shell_offset(const CcxModel *model)
{
    size_t i;

    for (i = 0; i < (size_t)model->section_count; ++i) {
        if (model->sections[i].kind == CCX_SECTION_SHELL &&
            model->sections[i].offset != 0.0) {
            return 1;
        }
    }
    return 0;
}

/*
 * 判断模型中是否存在非零偏移的梁截面。
 * model：模型。
 * 返回值：存在至少一个 OFFSET1 或 OFFSET2 非零的梁截面返回 1，否则返回 0。
 */
static int model_has_beam_offset(const CcxModel *model)
{
    size_t i;

    for (i = 0; i < (size_t)model->section_count; ++i) {
        if (model->sections[i].kind == CCX_SECTION_BEAM &&
            (model->sections[i].beam_offset1 != 0.0 ||
             model->sections[i].beam_offset2 != 0.0)) {
            return 1;
        }
    }
    return 0;
}

/*
 * 执行几何、材料或接触非线性增量静力分析并返回最终收敛状态结果。
 * model：已解析模型；spec：分析请求；result：调用前已初始化、调用后拥有结果
 * 数组的结果结构；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 非零壳截面偏移与非线性路径组合暂不支持，进入工作区前明确报错。
 */
int ccx_analyze_geometric_static(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 CcxStaticResult *result, CcxError *error)
{
    CcxNlWorkspace workspace;
    int status;
    double residual_norm = 0.0;
    ccx_int increments = 0;
    ccx_int iterations = 0;

    memset(&workspace, 0, sizeof(workspace));
    if (model_has_shell_offset(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "壳截面非零 OFFSET 暂不支持几何、材料或接触非线性组合");
        return error->code;
    }
    if (model_has_beam_offset(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "梁截面非零 OFFSET1/OFFSET2 暂不支持几何、材料或接触非线性组合");
        return error->code;
    }
    status = nl_workspace_init(&workspace, model, spec, error);
    if (status != CCX_OK) {
        nl_workspace_free(&workspace);
        return status;
    }
    status = nl_run_load_steps(&workspace, &residual_norm, &increments,
                               &iterations, error);
    if (status != CCX_OK) {
        nl_workspace_free(&workspace);
        return status;
    }
    status = nl_prepare_result(&workspace, result, error);
    if (status == CCX_OK && workspace.history_count > 0) {
        size_t count = (size_t)workspace.history_count;
        result->history_increments = (ccx_int *)malloc(
            count * sizeof(*result->history_increments));
        result->history_times = (double *)malloc(
            count * sizeof(*result->history_times));
        result->history_iterations = (ccx_int *)malloc(
            count * sizeof(*result->history_iterations));
        result->history_residuals = (double *)malloc(
            count * sizeof(*result->history_residuals));
        if (result->history_increments == NULL ||
            result->history_times == NULL ||
            result->history_iterations == NULL ||
            result->history_residuals == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配非线性增量历史结果数组失败");
            status = error->code;
        } else {
            memcpy(result->history_increments, workspace.history_increments,
                   count * sizeof(*result->history_increments));
            memcpy(result->history_times, workspace.history_times,
                   count * sizeof(*result->history_times));
            memcpy(result->history_iterations, workspace.history_iterations,
                   count * sizeof(*result->history_iterations));
            memcpy(result->history_residuals, workspace.history_residuals,
                   count * sizeof(*result->history_residuals));
            result->history_count = workspace.history_count;
        }
    }
    if (status == CCX_OK) {
        status = nl_collect_element_results(&workspace, result, error);
    }
    if (status == CCX_OK) {
        status = ccx_contact_fill_result(&workspace.contact, result, error);
    }
    if (status == CCX_OK) {
        result->max_free_residual = residual_norm;
        result->is_nonlinear = 1;
        result->is_material_nonlinear =
            ccx_model_has_material_nonlinearity(model);
        result->is_contact_nonlinear =
            (model->contact_pair_count > 0 || model->tie_count > 0) ? 1 : 0;
        result->increment_count = increments;
        result->iteration_count = iterations;
        result->final_load_factor = 1.0;
    }
    nl_workspace_free(&workspace);
    if (status != CCX_OK) {
        ccx_static_result_free(result);
    }
    return status;
}
