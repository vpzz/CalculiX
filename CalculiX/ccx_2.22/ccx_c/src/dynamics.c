#include "dynamics.h"

#include "beam.h"
#include "connection.h"
#include "element.h"
#include "element_types.h"
#include "material.h"
#include "material_nl.h"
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
 * 动力学外部载荷分组。
 * 每个振幅曲线对应一个载荷向量，第 0 组为无振幅常数载荷。
 */
typedef struct CcxDynamicLoadSet {
    ccx_int group_count;              /* 载荷组数量。 */
    ccx_int *amplitudes;              /* 每组对应的振幅索引，-1 表示常值载荷。 */
    double **free_vectors;            /* 各组在自由方程空间中的载荷向量。 */
    double **global_vectors;          /* 各组在整体自由度空间中的载荷向量。 */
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
    CcxSolverEntry *mass;             /* 自由方程空间一致质量矩阵条目。 */
    size_t mass_count;                /* 质量条目数量。 */
    CcxSolverEntry *damping;          /* 自由方程空间总阻尼矩阵条目。 */
    size_t damping_count;             /* 阻尼条目数量。 */
    double *mass_diagonal;            /* 自由方程空间质量矩阵对角线。 */
    double *lumped_global;            /* 整体自由度空间集中质量对角线。 */
    double rayleigh_alpha;            /* Rayleigh 质量比例阻尼系数。 */
    double rayleigh_beta;             /* Rayleigh 刚度比例阻尼系数。 */
    CcxDynamicLoadSet loads;          /* 外部载荷组。 */
} CcxDynamicSystem;

/*
 * 向稀疏条目数组追加一个条目，必要时扩展数组容量。
 * entries：条目数组地址；count：当前条目数地址；capacity：容量地址；
 * row、col：自由方程行列索引；value：条目值；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int dyn_append_entry(CcxSolverEntry **entries, size_t *count,
                            size_t *capacity, ccx_int row, ccx_int col,
                            double value, CcxError *error)
{
    CcxSolverEntry *new_entries;
    size_t new_capacity;

    if (value == 0.0) {
        return CCX_OK;
    }
    if (*count == *capacity) {
        new_capacity = (*capacity == 0) ? 128 : *capacity * 2;
        new_entries = (CcxSolverEntry *)realloc(
            *entries, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配动力学稀疏矩阵条目失败");
            return error->code;
        }
        *entries = new_entries;
        *capacity = new_capacity;
    }
    (*entries)[*count].row = row;
    (*entries)[*count].col = col;
    (*entries)[*count].value = value;
    ++*count;
    return CCX_OK;
}

/*
 * 把来源稀疏矩阵按比例追加到目标条目数组。
 * output、count、capacity：目标数组状态；source、source_count：来源矩阵；
 * factor：比例系数；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int dyn_append_scaled_entries(CcxSolverEntry **output, size_t *count,
                                     size_t *capacity,
                                     const CcxSolverEntry *source,
                                     size_t source_count, double factor,
                                     CcxError *error)
{
    size_t i;
    int status;

    if (factor == 0.0) {
        return CCX_OK;
    }
    for (i = 0; i < source_count; ++i) {
        status = dyn_append_entry(output, count, capacity, source[i].row,
                                  source[i].col, factor * source[i].value,
                                  error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 由最多三个稀疏矩阵线性组合生成新的条目数组。
 * a、b、c：来源矩阵，允许为 NULL；factor_a、factor_b、factor_c：比例系数；
 * output：输出数组地址；count：输出条目数地址；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int dyn_combine_entries(const CcxSolverEntry *a, size_t a_count,
                               double factor_a,
                               const CcxSolverEntry *b, size_t b_count,
                               double factor_b,
                               const CcxSolverEntry *c, size_t c_count,
                               double factor_c,
                               CcxSolverEntry **output, size_t *count,
                               CcxError *error)
{
    size_t capacity = 0;
    int status;

    *output = NULL;
    *count = 0;
    status = dyn_append_scaled_entries(output, count, &capacity, a, a_count,
                                       factor_a, error);
    if (status == CCX_OK) {
        status = dyn_append_scaled_entries(output, count, &capacity, b,
                                           b_count, factor_b, error);
    }
    if (status == CCX_OK) {
        status = dyn_append_scaled_entries(output, count, &capacity, c,
                                           c_count, factor_c, error);
    }
    if (status != CCX_OK) {
        free(*output);
        *output = NULL;
        *count = 0;
    }
    return status;
}

/*
 * 计算稀疏矩阵与向量的乘积 y = A*x，重复条目按各自贡献累加。
 * entries：条目数组；count：条目数量；size：向量长度；x：输入向量；
 * y：输出向量，调用方提供长度为 size 的存储。
 */
static void dyn_matvec(const CcxSolverEntry *entries, size_t count, ccx_int size,
                       const double *x, double *y)
{
    size_t i;

    memset(y, 0, (size_t)size * sizeof(*y));
    for (i = 0; i < count; ++i) {
        y[entries[i].row] += entries[i].value * x[entries[i].col];
    }
}

/*
 * 计算单元局部自由度对应的整体 6 自由度节点索引。
 * element：单元；global_dof：输出局部自由度映射。
 */
static void dyn_element_global_dofs(const CcxElement *element,
                                    ccx_int *global_dof)
{
    const CcxElementTypeInfo *info;
    int i;
    int j;

    info = ccx_element_type_info(element->type);
    for (i = 0; i < element->node_count; ++i) {
        for (j = 0; j < info->dof_per_node; ++j) {
            global_dof[i * info->dof_per_node + j] =
                element->node_index[i] * 6 + j;
        }
    }
}

/*
 * 取单元节点整体坐标数组。
 * model：模型；element：单元；coordinates：输出坐标数组。
 */
static void dyn_element_coordinates(const CcxModel *model,
                                    const CcxElement *element,
                                    double coordinates[CCX_MAX_ELEMENT_NODES][3])
{
    int i;

    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
    }
}

/*
 * 由模型节点和截面构造实体单元几何对象。
 * model：模型；element：单元；section：截面；geometry：输出几何对象；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_build_solid_geometry(const CcxModel *model,
                                    const CcxElement *element,
                                    const CcxSection *section,
                                    CcxSolidGeometry *geometry,
                                    CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    double temperatures[CCX_MAX_ELEMENT_NODES];
    int status;
    int i;

    dyn_element_coordinates(model, element, coordinates);
    for (i = 0; i < element->node_count; ++i) {
        temperatures[i] =
            model->nodes[element->node_index[i]].initial_temperature;
    }
    status = ccx_solid_geometry_init(element->type,
                                     (const double (*)[3])coordinates,
                                     element->node_count, section->area,
                                     geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_solid_geometry_set_temperature(geometry, temperatures,
                                              element->node_count, error);
}

/*
 * 按单元平均初始温度解析非实体单元材料常值字段。
 * model：模型；element：单元；material：原始材料；resolved：输出只读浅拷贝；
 * error：错误对象。返回值：成功返回 CCX_OK，插值失败返回相应错误码。
 * 温度平均权重与静力热载荷一致：B32 按 (1,4,1)/6 加权，其余节点算术平均。
 */
static int dyn_resolve_material(const CcxModel *model,
                                const CcxElement *element,
                                const CcxMaterial *material,
                                CcxMaterial *resolved, CcxError *error)
{
    double temperature = 0.0;
    double weight;
    int i;

    for (i = 0; i < element->node_count; ++i) {
        if ((element->type == CCX_ELEMENT_B32 ||
             element->type == CCX_ELEMENT_B32R) &&
            element->node_count == 3) {
            weight = (i == 1) ? (4.0 / 6.0) : (1.0 / 6.0);
        } else {
            weight = 1.0 / (double)element->node_count;
        }
        temperature +=
            weight *
            model->nodes[element->node_index[i]].initial_temperature;
    }
    return ccx_material_resolve_temperature(material, temperature, resolved,
                                            error);
}

/*
 * 由模型节点和梁截面构造梁单元几何对象。
 * model：模型；element：单元；section：截面；geometry：输出几何对象；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_build_beam_geometry(const CcxModel *model,
                                   const CcxElement *element,
                                   const CcxSection *section,
                                   CcxBeamGeometry *geometry,
                                   CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];

    dyn_element_coordinates(model, element, coordinates);
    return ccx_beam_geometry(element->type, (const double (*)[3])coordinates,
                             element->node_count, section->beam_axis, geometry,
                             error);
}

/*
 * 由模型节点和壳截面构造壳单元几何对象。
 * model：模型；element：单元；section：截面；geometry：输出几何对象；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_build_shell_geometry(const CcxModel *model,
                                    const CcxElement *element,
                                    const CcxSection *section,
                                    CcxShellGeometry *geometry,
                                    CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    double nodal_thickness[CCX_MAX_ELEMENT_NODES];
    int status;

    dyn_element_coordinates(model, element, coordinates);
    if (section->nodal_thickness) {
        status = ccx_model_element_nodal_thickness(model, element,
                                                   nodal_thickness, error);
        if (status != CCX_OK) {
            return status;
        }
        return ccx_shell_geometry_init_nodal_offset(
            element->type, (const double (*)[3])coordinates,
            element->node_count, section->area, nodal_thickness,
            section->offset, geometry, error);
    }
    return ccx_shell_geometry_init_offset(
        element->type, (const double (*)[3])coordinates,
        element->node_count, section->area, section->offset, geometry,
        error);
}

/*
 * 计算一个单元的局部刚度、一致质量和阻尼矩阵；不需要的矩阵可传 NULL。
 * model：模型；element：单元；stiffness、mass、damping：输出矩阵；
 * error：错误对象。矩阵按局部自由度行主序存储，函数先清零再累加。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_element_local_matrices(const CcxModel *model,
                                      const CcxElement *element,
                                      double *stiffness, double *mass,
                                      double *damping, CcxError *error)
{
    const CcxElementTypeInfo *info;
    const CcxSection *section;
    const CcxMaterial *material;
    int local_count;
    size_t matrix_size;
    int status = CCX_OK;

    info = ccx_element_type_info(element->type);
    if (info == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学单元类型无效");
        return error->code;
    }
    local_count = element->node_count * info->dof_per_node;
    matrix_size = (size_t)local_count * (size_t)local_count;
    if (stiffness != NULL) {
        memset(stiffness, 0, matrix_size * sizeof(*stiffness));
    }
    if (mass != NULL) {
        memset(mass, 0, matrix_size * sizeof(*mass));
    }
    if (damping != NULL) {
        memset(damping, 0, matrix_size * sizeof(*damping));
    }
    if (info->category == CCX_CATEGORY_SPRING ||
        info->category == CCX_CATEGORY_DASHPOT) {
        double coordinates[CCX_MAX_ELEMENT_NODES][3];

        dyn_element_coordinates(model, element, coordinates);
        if (stiffness != NULL) {
            status = ccx_connection_stiffness(
                element, (const double (*)[3])coordinates, stiffness, error);
        }
        if (status == CCX_OK && damping != NULL &&
            info->category == CCX_CATEGORY_DASHPOT) {
            status = ccx_connection_damping(
                element, (const double (*)[3])coordinates, damping, error);
        }
        return status;
    }
    section = &model->sections[element->section_index];
    material = &model->materials[section->material_index];
    {
        CcxMaterial resolved_material;

        if (info->category != CCX_CATEGORY_SOLID &&
            info->category != CCX_CATEGORY_SPRING &&
            info->category != CCX_CATEGORY_DASHPOT) {
            status = dyn_resolve_material(model, element, material,
                                          &resolved_material, error);
            if (status != CCX_OK) {
                return status;
            }
            material = &resolved_material;
        }
        if (info->category == CCX_CATEGORY_TRUSS) {
            CcxTrussGeometry geometry;

            status = ccx_truss_geometry(
                model->nodes[element->node_index[0]].xyz,
                model->nodes[element->node_index[1]].xyz, &geometry, error);
            if (status == CCX_OK && stiffness != NULL) {
                status = ccx_truss_stiffness(&geometry, material, section->area,
                                             stiffness, error);
            }
            if (status == CCX_OK && mass != NULL) {
                status = ccx_truss_mass(&geometry, material, section->area, mass,
                                        error);
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            CcxBeamGeometry geometry;

            status = dyn_build_beam_geometry(model, element, section, &geometry,
                                             error);
            if (status == CCX_OK && stiffness != NULL) {
                status = ccx_beam_stiffness(element->type, &geometry, section,
                                            material, stiffness, error);
            }
            if (status == CCX_OK && mass != NULL) {
                status = ccx_beam_mass(element->type, &geometry, section, material,
                                       mass, error);
            }
        } else if (info->category == CCX_CATEGORY_SHELL) {
            CcxShellGeometry geometry;

            status = dyn_build_shell_geometry(model, element, section, &geometry,
                                              error);
            if (status == CCX_OK && stiffness != NULL) {
                status = ccx_shell_stiffness(&geometry, material, stiffness, error);
            }
            if (status == CCX_OK && mass != NULL) {
                status = ccx_shell_mass(&geometry, material, mass, error);
            }
        } else if (info->category == CCX_CATEGORY_SOLID) {
            CcxSolidGeometry geometry;

            status = dyn_build_solid_geometry(model, element, section, &geometry,
                                              error);
            if (status == CCX_OK && stiffness != NULL) {
                status = ccx_solid_stiffness(&geometry, material, stiffness, error);
            }
            if (status == CCX_OK && mass != NULL) {
                status = ccx_solid_mass(&geometry, material, mass, error);
            }
        } else {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "动力学单元类别不支持");
            return error->code;
        }
    }
    return status;
}

/*
 * 计算单个分布载荷记录的局部等效节点力。
 * model：模型；dload：分布载荷记录；local_load：输出长度
 * CCX_MAX_ELEMENT_DOFS 的局部载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_build_dload_local(const CcxModel *model,
                                 const CcxDistributedLoad *dload,
                                 double *local_load, CcxError *error)
{
    const CcxElement *element = &model->elements[dload->element_index];
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    const CcxSection *section = &model->sections[element->section_index];
    const CcxMaterial *material = &model->materials[section->material_index];
    int local_count = element->node_count * info->dof_per_node;
    CcxSolidGeometry solid_geometry;
    CcxShellGeometry shell_geometry;
    CcxBeamGeometry beam_geometry;
    double acceleration[3];
    int status;
    int i;

    memset(local_load, 0,
           (size_t)local_count * sizeof(*local_load));
    if (dload->kind == CCX_DLOAD_PRESSURE) {
        status = dyn_build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
        if (status == CCX_OK) {
            status = ccx_solid_pressure_load(&solid_geometry, dload->face,
                                             dload->magnitude, local_load,
                                             error);
        }
    } else if (dload->kind == CCX_DLOAD_SHELL_PRESSURE) {
        status = dyn_build_shell_geometry(model, element, section,
                                          &shell_geometry, error);
        if (status == CCX_OK) {
            status = ccx_shell_pressure_load(&shell_geometry, dload->magnitude,
                                             local_load, error);
        }
    } else if (dload->kind == CCX_DLOAD_BEAM_PRESSURE) {
        status = dyn_build_beam_geometry(model, element, section, &beam_geometry,
                                         error);
        if (status == CCX_OK) {
            status = ccx_beam_distributed_load_section(
                element->type, &beam_geometry, section, dload->face,
                dload->magnitude, local_load, error);
        }
    } else if (info->category == CCX_CATEGORY_BEAM) {
        status = dyn_build_beam_geometry(model, element, section, &beam_geometry,
                                         error);
        for (i = 0; i < 3 && status == CCX_OK; ++i) {
            acceleration[i] = dload->magnitude * dload->direction[i];
        }
        if (status == CCX_OK) {
            status = ccx_beam_gravity_load(element->type, &beam_geometry,
                                           section, material->density,
                                           acceleration, local_load, error);
        }
    } else if (info->category == CCX_CATEGORY_SHELL) {
        status = dyn_build_shell_geometry(model, element, section,
                                          &shell_geometry, error);
        for (i = 0; i < 3 && status == CCX_OK; ++i) {
            acceleration[i] = dload->magnitude * dload->direction[i];
        }
        if (status == CCX_OK) {
            status = ccx_shell_gravity_load(&shell_geometry, material->density,
                                            acceleration, local_load, error);
        }
    } else {
        status = dyn_build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
        for (i = 0; i < 3 && status == CCX_OK; ++i) {
            acceleration[i] = dload->magnitude * dload->direction[i];
        }
        if (status == CCX_OK) {
            status = ccx_solid_body_load(&solid_geometry, material->density,
                                         acceleration, local_load, error);
        }
    }
    return status;
}

/*
 * 向展开式加入一项，同一自由方程索引的系数累加。
 * expansion：目标展开式；index：自由方程索引；coefficient：系数；
 * error：错误对象。返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int dyn_expansion_add(CcxDofExpansion *expansion, ccx_int index,
                             double coefficient, CcxError *error)
{
    int i;
    CcxDofTerm *new_terms;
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
        new_terms = (CcxDofTerm *)realloc(
            expansion->terms, (size_t)new_capacity * sizeof(*new_terms));
        if (new_terms == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配动力学多点约束展开项失败");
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
 * model：模型；dof：当前整体自由度；dep_equation：自由度到方程索引映射；
 * free_index：基本自由方程映射；active、fixed：活动与固定掩码；
 * expansions：全部依赖自由度展开式；state：递归状态数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，循环依赖或内存不足返回相应错误码。
 */
static int dyn_resolve_dependent_dof(const CcxModel *model, ccx_int dof,
                                     const ccx_int *dep_equation,
                                     const ccx_int *free_index,
                                     const unsigned char *active,
                                     const unsigned char *fixed,
                                     CcxDofExpansion *expansions,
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
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学多点约束形成循环依赖");
        return error->code;
    }
    state[dof] = 1;
    equation_index = dep_equation[dof];
    if (equation_index < 0 || equation_index >= model->equation_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学多点约束方程索引无效");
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
                          "动力学多点约束引用了不活动的自由度");
            return error->code;
        }
        if (dep_equation[other] == -1) {
            status = dyn_expansion_add(&expansions[dof], free_index[other],
                                       coefficient, error);
            if (status != CCX_OK) {
                return status;
            }
        } else {
            status = dyn_resolve_dependent_dof(model, other, dep_equation,
                                               free_index, active, fixed,
                                               expansions, state, error);
            if (status != CCX_OK) {
                return status;
            }
            for (j = 0; j < expansions[other].count; ++j) {
                status = dyn_expansion_add(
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
 * 取一个整体自由度在基本自由方程上的展开项。
 * free_index：基本自由方程映射；expansions：依赖展开式；dof：整体自由度；
 * single：直接自由度存储槽；terms：输出展开项指针；count：输出项数。
 * 固定或不活动自由度返回 0 项。
 */
static void dyn_dof_terms(const ccx_int *free_index,
                          const CcxDofExpansion *expansions, ccx_int dof,
                          CcxDofTerm *single, const CcxDofTerm **terms,
                          int *count)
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
 * 把一个整体自由度空间载荷向量按自由度映射装配到自由方程空间。
 * external：整体载荷向量，允许为 NULL；free_vector：自由方程载荷向量；
 * global_dof：局部到整体自由度映射；local_load：局部载荷；
 * local_count：局部自由度数；system：动力学自由度映射。
 */
static void dyn_scatter_load(const double *local_load, const ccx_int *global_dof,
                             int local_count, double *external,
                             double *free_vector,
                             const CcxDynamicSystem *system)
{
    int i;
    int j;
    CcxDofTerm single;
    const CcxDofTerm *terms;
    int count;

    for (i = 0; i < local_count; ++i) {
        ccx_int global = global_dof[i];
        if (local_load[i] == 0.0) {
            continue;
        }
        if (external != NULL) {
            external[global] += local_load[i];
        }
        dyn_dof_terms(system->free_index, system->expansions, global, &single,
                      &terms, &count);
        for (j = 0; j < count; ++j) {
            free_vector[terms[j].index] += terms[j].coefficient * local_load[i];
        }
    }
}

/*
 * 把单元局部矩阵变换并装配到自由方程稀疏矩阵。
 * local：局部矩阵；local_count：局部自由度数；global_dof：局部自由度映射；
 * system：自由度映射；entries、count、capacity：目标稀疏条目状态；
 * diagonal：可选的自由方程对角线累加数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int dyn_assemble_element_matrix(const double *local, int local_count,
                                       const ccx_int *global_dof,
                                       const CcxDynamicSystem *system,
                                       CcxSolverEntry **entries,
                                       size_t *count, size_t *capacity,
                                       double *diagonal, CcxError *error)
{
    int a;
    int b;
    int ia;
    int ib;
    CcxDofTerm single_a;
    CcxDofTerm single_b;
    const CcxDofTerm *terms_a;
    const CcxDofTerm *terms_b;
    int count_a;
    int count_b;
    double value;
    int status;

    for (a = 0; a < local_count; ++a) {
        dyn_dof_terms(system->free_index, system->expansions, global_dof[a],
                      &single_a, &terms_a, &count_a);
        if (count_a == 0) {
            continue;
        }
        for (b = 0; b < local_count; ++b) {
            value = local[a * local_count + b];
            if (value == 0.0) {
                continue;
            }
            dyn_dof_terms(system->free_index, system->expansions,
                          global_dof[b], &single_b, &terms_b, &count_b);
            if (count_b == 0) {
                continue;
            }
            for (ia = 0; ia < count_a; ++ia) {
                for (ib = 0; ib < count_b; ++ib) {
                    double transformed = value * terms_a[ia].coefficient *
                                         terms_b[ib].coefficient;
                    status = dyn_append_entry(
                        entries, count, capacity, terms_a[ia].index,
                        terms_b[ib].index, transformed, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                    if (diagonal != NULL &&
                        terms_a[ia].index == terms_b[ib].index) {
                        diagonal[terms_a[ia].index] += transformed;
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 建立动力学自由方程映射和依赖自由度展开式。
 * model：模型；active：活动掩码；fixed：固定掩码；free_index_out：输出映射；
 * expansions_out：输出展开式数组；free_count_out：输出自由方程数；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int dyn_build_dof_map(const CcxModel *model, const unsigned char *active,
                             const unsigned char *fixed,
                             ccx_int **free_index_out,
                             CcxDofExpansion **expansions_out,
                             ccx_int *free_count_out, CcxError *error)
{
    size_t global_dof_count = (size_t)model->node_count * 6;
    ccx_int *free_index = NULL;
    ccx_int *dep_equation = NULL;
    CcxDofExpansion *expansions = NULL;
    unsigned char *state = NULL;
    ccx_int free_count = 0;
    size_t i;
    int status;
    int a;

    free_index = (ccx_int *)malloc((global_dof_count > 0 ? global_dof_count : 1) *
                                   sizeof(*free_index));
    dep_equation = (ccx_int *)malloc((global_dof_count > 0 ? global_dof_count : 1) *
                                     sizeof(*dep_equation));
    expansions = (CcxDofExpansion *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*expansions));
    state = (unsigned char *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                    sizeof(*state));
    if (free_index == NULL || dep_equation == NULL || expansions == NULL ||
        state == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学自由度映射失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < global_dof_count; ++i) {
        free_index[i] = CCX_INDEX_NONE;
        dep_equation[i] = -1;
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        ccx_int dependent;
        if (model->equations[i].term_count < 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束方程项数无效");
            status = error->code;
            goto cleanup;
        }
        dependent = model->equations[i].terms[0].node_index * 6 +
                    (model->equations[i].terms[0].dof - 1);
        if (dependent < 0 || (size_t)dependent >= global_dof_count ||
            !active[dependent]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度不活动或不存在");
            status = error->code;
            goto cleanup;
        }
        if (fixed[dependent]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度同时被 *BOUNDARY 固定");
            status = error->code;
            goto cleanup;
        }
        if (dep_equation[dependent] != -1) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "多点约束依赖自由度重复定义");
            status = error->code;
            goto cleanup;
        }
        for (a = 1; a < model->equations[i].term_count; ++a) {
            ccx_int other = model->equations[i].terms[a].node_index * 6 +
                            (model->equations[i].terms[a].dof - 1);
            if (other < 0 || (size_t)other >= global_dof_count ||
                !active[other]) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "多点约束引用了不活动的自由度");
                status = error->code;
                goto cleanup;
            }
        }
        dep_equation[dependent] = (ccx_int)i;
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (active[i] && !fixed[i] && dep_equation[i] == -1) {
            free_index[i] = free_count++;
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (dep_equation[i] != -1) {
            status = dyn_resolve_dependent_dof(
                model, (ccx_int)i, dep_equation, free_index, active, fixed,
                expansions, state, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    if (free_count == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学模型没有自由自由度");
        status = error->code;
        goto cleanup;
    }
    status = CCX_OK;
    *free_index_out = free_index;
    *expansions_out = expansions;
    *free_count_out = free_count;
    free_index = NULL;
    expansions = NULL;

cleanup:
    free(state);
    free(dep_equation);
    if (expansions != NULL) {
        for (i = 0; i < global_dof_count; ++i) {
            free(expansions[i].terms);
        }
        free(expansions);
    }
    free(free_index);
    return status;
}

/*
 * 释放动力学载荷组及其向量。
 * loads：待释放的载荷组，允许为 NULL。
 */
static void dyn_load_set_free(CcxDynamicLoadSet *loads)
{
    ccx_int i;

    if (loads == NULL) {
        return;
    }
    if (loads->free_vectors != NULL) {
        for (i = 0; i < loads->group_count; ++i) {
            free(loads->free_vectors[i]);
        }
    }
    if (loads->global_vectors != NULL) {
        for (i = 0; i < loads->group_count; ++i) {
            free(loads->global_vectors[i]);
        }
    }
    free(loads->free_vectors);
    free(loads->global_vectors);
    free(loads->amplitudes);
    memset(loads, 0, sizeof(*loads));
}

/*
 * 按振幅分组预装配动力学外载荷，供各时间点线性组合求值。
 * model：模型；system：自由度映射；loads：输出载荷组；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_build_load_set(const CcxModel *model,
                              const CcxDynamicSystem *system,
                              CcxDynamicLoadSet *loads, CcxError *error)
{
    ccx_int group_count = 1 + model->amplitude_count;
    size_t i;
    ccx_int g;
    ccx_int global_dof_count = system->global_dof_count;
    ccx_int free_count = system->free_count;
    int status = CCX_OK;
    double *local_load = NULL;
    ccx_int *global_dof = NULL;

    memset(loads, 0, sizeof(*loads));
    loads->group_count = group_count;
    loads->amplitudes = (ccx_int *)malloc((size_t)group_count *
                                          sizeof(*loads->amplitudes));
    loads->free_vectors = (double **)calloc((size_t)group_count,
                                            sizeof(*loads->free_vectors));
    loads->global_vectors = (double **)calloc((size_t)group_count,
                                              sizeof(*loads->global_vectors));
    if (loads->amplitudes == NULL || loads->free_vectors == NULL ||
        loads->global_vectors == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学载荷组失败");
        status = error->code;
        goto cleanup;
    }
    loads->amplitudes[0] = -1;
    for (g = 1; g < group_count; ++g) {
        loads->amplitudes[g] = g - 1;
    }
    for (g = 0; g < group_count; ++g) {
        loads->free_vectors[g] =
            (double *)calloc((size_t)free_count, sizeof(double));
        loads->global_vectors[g] =
            (double *)calloc((size_t)global_dof_count, sizeof(double));
        if (loads->free_vectors[g] == NULL ||
            loads->global_vectors[g] == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配动力学载荷向量失败");
            status = error->code;
            goto cleanup;
        }
    }
    local_load = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_load));
    global_dof = (ccx_int *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*global_dof));
    if (local_load == NULL || global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学校核载荷缓存失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->load_count; ++i) {
        const CcxLoad *load = &model->loads[i];
        ccx_int group = (load->amplitude_index >= 0)
                            ? load->amplitude_index + 1
                            : 0;
        ccx_int dof = load->node_index * 6 + (load->dof - 1);
        CcxDofTerm single;
        const CcxDofTerm *terms;
        int count;
        int j;

        loads->global_vectors[group][dof] += load->value;
        dyn_dof_terms(system->free_index, system->expansions, dof, &single,
                      &terms, &count);
        for (j = 0; j < count; ++j) {
            loads->free_vectors[group][terms[j].index] +=
                terms[j].coefficient * load->value;
        }
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];
        const CcxElement *element = &model->elements[dload->element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int local_count = element->node_count * info->dof_per_node;
        ccx_int group = (dload->amplitude_index >= 0)
                            ? dload->amplitude_index + 1
                            : 0;

        status = dyn_build_dload_local(model, dload, local_load, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        dyn_element_global_dofs(element, global_dof);
        dyn_scatter_load(local_load, global_dof, local_count,
                         loads->global_vectors[group],
                         loads->free_vectors[group], system);
    }
    status = CCX_OK;

cleanup:
    free(global_dof);
    free(local_load);
    if (status != CCX_OK) {
        dyn_load_set_free(loads);
    }
    return status;
}

/*
 * 在给定分析步时间处组合各载荷组，得到自由方程和整体空间载荷向量。
 * model：模型；loads：载荷组；time：分析步时间；free_count：自由方程数量；
 * global_count：整体自由度数量；free_out：自由方程载荷输出，允许为 NULL；
 * global_out：整体载荷输出，允许为 NULL。
 */
static void dyn_evaluate_load_vector(const CcxModel *model,
                                     const CcxDynamicLoadSet *loads,
                                     double time, ccx_int free_count,
                                     ccx_int global_count, double *free_out,
                                     double *global_out)
{
    ccx_int g;
    ccx_int i;
    double factor;

    if (free_out != NULL) {
        memset(free_out, 0, (size_t)free_count * sizeof(*free_out));
    }
    if (global_out != NULL) {
        memset(global_out, 0, (size_t)global_count * sizeof(*global_out));
    }
    for (g = 0; g < loads->group_count; ++g) {
        if (loads->amplitudes[g] < 0) {
            factor = 1.0;
        } else {
            factor = ccx_model_amplitude_value(model, loads->amplitudes[g],
                                               time);
        }
        if (factor == 0.0) {
            continue;
        }
        if (free_out != NULL) {
            for (i = 0; i < free_count; ++i) {
                free_out[i] += factor * loads->free_vectors[g][i];
            }
        }
        if (global_out != NULL) {
            for (i = 0; i < global_count; ++i) {
                global_out[i] += factor * loads->global_vectors[g][i];
            }
        }
    }
}

/*
 * 把自由方程向量展开为整体自由度向量，固定自由度取零。
 * system：自由度映射；free_vector：自由方程向量；global_vector：输出向量。
 */
static void dyn_expand_free_vector(const CcxDynamicSystem *system,
                                   const double *free_vector,
                                   double *global_vector)
{
    ccx_int g;
    int j;

    for (g = 0; g < system->global_dof_count; ++g) {
        if (system->free_index[g] != CCX_INDEX_NONE) {
            global_vector[g] = free_vector[system->free_index[g]];
        } else if (system->expansions[g].count > 0) {
            double value = 0.0;
            for (j = 0; j < system->expansions[g].count; ++j) {
                value += system->expansions[g].terms[j].coefficient *
                         free_vector[system->expansions[g].terms[j].index];
            }
            global_vector[g] = value;
        } else {
            global_vector[g] = 0.0;
        }
    }
}

/*
 * 由整体集中质量对角线生成显式分析自由方程对角质量。
 * 同时检查多点约束变换后是否产生非对角质量耦合和零质量自由度。
 * system：动力学系统；mass_out：输出自由方程对角质量；error：错误对象。
 * 返回值：成功返回 CCX_OK，出现耦合或零质量返回 CCX_ERR_UNSUPPORTED。
 */
static int dyn_build_lumped_free_mass(const CcxDynamicSystem *system,
                                      double **mass_out, CcxError *error)
{
    double *mass = NULL;
    double off_diagonal = 0.0;
    double max_diagonal = 0.0;
    double tolerance;
    ccx_int g;
    ccx_int a;
    ccx_int b;

    mass = (double *)calloc((size_t)system->free_count, sizeof(*mass));
    if (mass == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配显式集中质量数组失败");
        return error->code;
    }
    for (g = 0; g < system->global_dof_count; ++g) {
        double m = system->lumped_global[g];
        if (m == 0.0) {
            continue;
        }
        if (system->free_index[g] != CCX_INDEX_NONE) {
            mass[system->free_index[g]] += m;
        } else if (system->expansions[g].count > 0) {
            const CcxDofExpansion *expansion = &system->expansions[g];
            for (a = 0; a < expansion->count; ++a) {
                ccx_int index_a = expansion->terms[a].index;
                double coefficient_a = expansion->terms[a].coefficient;
                mass[index_a] += m * coefficient_a * coefficient_a;
                for (b = 0; b < expansion->count; ++b) {
                    if (a != b) {
                        double term = fabs(m * coefficient_a *
                                           expansion->terms[b].coefficient);
                        if (term > off_diagonal) {
                            off_diagonal = term;
                        }
                    }
                }
            }
        }
    }
    for (a = 0; a < system->free_count; ++a) {
        if (fabs(mass[a]) > max_diagonal) {
            max_diagonal = fabs(mass[a]);
        }
    }
    tolerance = 1.0e-12 * (max_diagonal > 1.0 ? max_diagonal : 1.0);
    if (off_diagonal > tolerance) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式动力学的多点约束集中质量出现非对角耦合");
        free(mass);
        return error->code;
    }
    if (!(max_diagonal > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "显式动力学模型没有集中质量");
        free(mass);
        return error->code;
    }
    for (a = 0; a < system->free_count; ++a) {
        if (!(mass[a] > tolerance)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "显式动力学自由度 %" PRId64 " 缺少集中质量", a + 1);
            free(mass);
            return error->code;
        }
    }
    *mass_out = mass;
    return CCX_OK;
}

/*
 * 用 Gershgorin 界估算显式中心差分稳定临界时间步 2/omega_max。
 * system：动力学系统；mass_diagonal：自由方程对角质量；error：错误对象。
 * 返回值：大于零的临界时间步；刚度全为零时返回 0 表示无刚度限制。
 */
static double dyn_explicit_stable_step(const CcxDynamicSystem *system,
                                       const double *mass_diagonal,
                                       CcxError *error)
{
    double *row_sum;
    double lambda_bound = 0.0;
    size_t i;
    ccx_int row;
    double result;

    row_sum = (double *)calloc((size_t)system->free_count, sizeof(*row_sum));
    if (row_sum == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配稳定时间步估算数组失败");
        return 0.0;
    }
    for (i = 0; i < system->stiffness_count; ++i) {
        const CcxSolverEntry *entry = &system->stiffness[i];
        row_sum[entry->row] += fabs(entry->value);
    }
    for (row = 0; row < system->free_count; ++row) {
        double value = row_sum[row] / mass_diagonal[row];
        if (value > lambda_bound) {
            lambda_bound = value;
        }
    }
    free(row_sum);
    if (!(lambda_bound > 0.0)) {
        return 0.0;
    }
    result = 2.0 / sqrt(lambda_bound);
    if (!isfinite(result) || !(result > 0.0)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "显式稳定时间步计算无效");
        return 0.0;
    }
    return result;
}

/*
 * 计算给定整体位移、速度和加速度状态下的整体动态残差和单元应变能。
 * model：模型；system：动力学系统；u、v、a：整体状态向量；
 * external：整体外载荷向量；residual：输出长度 global_dof_count 的残差；
 * energy_node：输出长度 node_count 的节点分配应变能，允许为 NULL；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_global_state_residual(const CcxModel *model,
                                     const CcxDynamicSystem *system,
                                     const double *u, const double *v,
                                     const double *a, const double *external,
                                     double *residual, double *energy_node,
                                     CcxError *error)
{
    double *stiffness = NULL;
    double *mass = NULL;
    double *damping = NULL;
    double *local_u = NULL;
    double *local_v = NULL;
    double *local_a = NULL;
    double *local_internal = NULL;
    ccx_int *global_dof = NULL;
    size_t i;
    ccx_int g;
    int status = CCX_OK;

    stiffness = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                                 CCX_MAX_ELEMENT_DOFS * sizeof(*stiffness));
    mass = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                            CCX_MAX_ELEMENT_DOFS * sizeof(*mass));
    damping = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                               CCX_MAX_ELEMENT_DOFS * sizeof(*damping));
    local_u = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_u));
    local_v = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_v));
    local_a = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_a));
    local_internal = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                                      sizeof(*local_internal));
    global_dof = (ccx_int *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*global_dof));
    if (stiffness == NULL || mass == NULL || damping == NULL ||
        local_u == NULL || local_v == NULL || local_a == NULL ||
        local_internal == NULL || global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配动态残差计算数组失败");
        status = error->code;
        goto cleanup;
    }
    memset(residual, 0, (size_t)system->global_dof_count * sizeof(*residual));
    if (energy_node != NULL) {
        memset(energy_node, 0, (size_t)system->node_count *
                               sizeof(*energy_node));
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        int local_count = element->node_count * info->dof_per_node;
        int p;
        int q;
        double element_energy = 0.0;

        status = dyn_element_local_matrices(model, element, stiffness, mass,
                                            damping, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        dyn_element_global_dofs(element, global_dof);
        for (p = 0; p < local_count; ++p) {
            ccx_int dof = global_dof[p];
            local_u[p] = u[dof];
            local_v[p] = v[dof];
            local_a[p] = a[dof];
            local_internal[p] = 0.0;
        }
        for (p = 0; p < local_count; ++p) {
            double ku = 0.0;
            double mv = 0.0;
            double ma = 0.0;
            double cv = 0.0;
            for (q = 0; q < local_count; ++q) {
                ku += stiffness[p * local_count + q] * local_u[q];
                mv += mass[p * local_count + q] * local_v[q];
                ma += mass[p * local_count + q] * local_a[q];
                cv += damping[p * local_count + q] * local_v[q];
            }
            local_internal[p] = ku + ma + cv +
                                system->rayleigh_alpha * mv +
                                system->rayleigh_beta * ku;
            if (energy_node != NULL) {
                element_energy += 0.5 * local_u[p] * ku;
            }
        }
        for (p = 0; p < local_count; ++p) {
            residual[global_dof[p]] += local_internal[p];
        }
        if (energy_node != NULL) {
            double share = element_energy / (double)element->node_count;
            for (p = 0; p < element->node_count; ++p) {
                energy_node[element->node_index[p]] += share;
            }
        }
    }
    for (g = 0; g < system->global_dof_count; ++g) {
        residual[g] -= external[g];
    }

cleanup:
    free(global_dof);
    free(local_internal);
    free(local_a);
    free(local_v);
    free(local_u);
    free(damping);
    free(mass);
    free(stiffness);
    return status;
}

/*
 * 向动态结果追加一个时间快照并复制状态数组。
 * result：动态结果；increment：增量序号；time：分析步时间；
 * u、v、a：整体空间 6 自由度状态，长度 6*node_count；
 * reactions：整体动态残差，长度 6*node_count；energy_node：节点分配应变能，
 * 未请求时为 NULL；store_energy：是否保存能量；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int dyn_result_append_snapshot(CcxStaticResult *result, ccx_int increment,
                                      double time, const double *u,
                                      const double *v, const double *a,
                                      const double *reactions,
                                      const double *energy_node,
                                      int store_energy, ccx_int node_count,
                                      CcxError *error)
{
    ccx_int old_count = result->dynamic_output_count;
    ccx_int new_count = old_count + 1;
    size_t six_dofs = (size_t)node_count * 6;
    size_t three_dofs = (size_t)node_count * 3;
    ccx_int *new_increments;
    double *new_values;

    new_increments = (ccx_int *)realloc(
        result->dynamic_increments, (size_t)new_count * sizeof(*new_increments));
    if (new_increments == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果增量数组失败");
        return error->code;
    }
    result->dynamic_increments = new_increments;
    result->dynamic_increments[old_count] = increment;

    new_values = (double *)realloc(result->dynamic_times,
                                   (size_t)new_count * sizeof(*new_values));
    if (new_values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果时间数组失败");
        return error->code;
    }
    result->dynamic_times = new_values;
    result->dynamic_times[old_count] = time;

    new_values = (double *)realloc(
        result->dynamic_displacements,
        (size_t)new_count * six_dofs * sizeof(*new_values));
    if (new_values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果位移数组失败");
        return error->code;
    }
    result->dynamic_displacements = new_values;
    memcpy(&new_values[(size_t)old_count * six_dofs], u,
           six_dofs * sizeof(*u));

    new_values = (double *)realloc(
        result->dynamic_velocities,
        (size_t)new_count * six_dofs * sizeof(*new_values));
    if (new_values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果速度数组失败");
        return error->code;
    }
    result->dynamic_velocities = new_values;
    memcpy(&new_values[(size_t)old_count * six_dofs], v,
           six_dofs * sizeof(*v));

    new_values = (double *)realloc(
        result->dynamic_accelerations,
        (size_t)new_count * six_dofs * sizeof(*new_values));
    if (new_values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果加速度数组失败");
        return error->code;
    }
    result->dynamic_accelerations = new_values;
    memcpy(&new_values[(size_t)old_count * six_dofs], a,
           six_dofs * sizeof(*a));

    new_values = (double *)realloc(
        result->dynamic_reactions,
        (size_t)new_count * six_dofs * sizeof(*new_values));
    if (new_values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果反力数组失败");
        return error->code;
    }
    result->dynamic_reactions = new_values;
    memcpy(&new_values[(size_t)old_count * six_dofs], reactions,
           six_dofs * sizeof(*reactions));
    (void)three_dofs;

    if (store_energy) {
        new_values = (double *)realloc(
            result->dynamic_energies,
            (size_t)new_count * (size_t)node_count * sizeof(*new_values));
        if (new_values == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果能量数组失败");
            return error->code;
        }
        result->dynamic_energies = new_values;
        memcpy(&new_values[(size_t)old_count * (size_t)node_count], energy_node,
               (size_t)node_count * sizeof(*energy_node));
    }
    result->dynamic_output_count = new_count;
    return CCX_OK;
}

/*
 * 计算并保存指定时间点的动态结果快照。
 * model：模型；system：动力学系统；result：动态结果；u_free、v_free、a_free：
 * 自由方程状态；time：分析步时间；increment：增量序号；store_energy：是否保存
 * 应变能；error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int dyn_store_snapshot(const CcxModel *model,
                              const CcxDynamicSystem *system,
                              CcxStaticResult *result, const double *u_free,
                              const double *v_free, const double *a_free,
                              double time, ccx_int increment, int store_energy,
                              CcxError *error)
{
    double *u = NULL;
    double *v = NULL;
    double *a = NULL;
    double *external = NULL;
    double *residual = NULL;
    double *energy = NULL;
    int status;

    u = (double *)calloc((size_t)system->global_dof_count, sizeof(*u));
    v = (double *)calloc((size_t)system->global_dof_count, sizeof(*v));
    a = (double *)calloc((size_t)system->global_dof_count, sizeof(*a));
    external = (double *)calloc((size_t)system->global_dof_count,
                                sizeof(*external));
    residual = (double *)calloc((size_t)system->global_dof_count,
                                sizeof(*residual));
    if (store_energy) {
        energy = (double *)calloc((size_t)system->node_count, sizeof(*energy));
    }
    if (u == NULL || v == NULL || a == NULL || external == NULL ||
        residual == NULL || (store_energy && energy == NULL)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动态快照状态数组失败");
        status = error->code;
        goto cleanup;
    }
    dyn_expand_free_vector(system, u_free, u);
    dyn_expand_free_vector(system, v_free, v);
    dyn_expand_free_vector(system, a_free, a);
    dyn_evaluate_load_vector(model, &system->loads, time, system->free_count,
                             system->global_dof_count, NULL, external);
    status = dyn_global_state_residual(model, system, u, v, a, external,
                                       residual, energy, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = dyn_result_append_snapshot(result, increment, time, u, v, a,
                                        residual, energy, store_energy,
                                        system->node_count, error);

cleanup:
    free(energy);
    free(residual);
    free(external);
    free(a);
    free(v);
    free(u);
    return status;
}

/*
 * 计算两个正整数的最大公约数。
 * a、b：输入整数；返回值：最大公约数，零输入按另一个数返回。
 */
static ccx_int dyn_gcd(ccx_int a, ccx_int b)
{
    while (b != 0) {
        ccx_int remainder = a % b;
        a = b;
        b = remainder;
    }
    return a < 0 ? -a : a;
}

/*
 * 根据输出请求计算时间快照保存间隔，返回 0 表示只保存最终时刻。
 * spec：分析请求。节点文件和单元文件频率为正时取最大公约数；
 * 全部输出频率为零或没有输出请求时返回 0。
 */
static ccx_int dyn_output_stride(const CcxAnalysisSpec *spec)
{
    ccx_int stride = 0;
    ccx_int frequency;
    int node_file = spec->node_file_u || spec->node_file_rot ||
                    spec->node_file_v ||
                    spec->node_file_rf;
    int el_file = spec->el_file_ener || spec->el_file_s ||
                  spec->el_file_e;
    int node_print = spec->node_print_u || spec->node_print_rot ||
                     spec->node_print_rf || spec->node_print_v;
    int el_print = spec->el_print_s || spec->el_print_e;

    if (node_file) {
        frequency = spec->node_file_frequency;
        if (frequency > 0) {
            stride = (stride == 0) ? frequency : dyn_gcd(stride, frequency);
        }
    }
    if (el_file) {
        frequency = spec->el_file_frequency;
        if (frequency > 0) {
            stride = (stride == 0) ? frequency : dyn_gcd(stride, frequency);
        }
    }
    if (node_print) {
        frequency = (ccx_int)spec->node_print_frequency;
        if (frequency > 0) {
            stride = (stride == 0) ? frequency : dyn_gcd(stride, frequency);
        }
    }
    if (el_print) {
        frequency = (ccx_int)spec->el_print_frequency;
        if (frequency > 0) {
            stride = (stride == 0) ? frequency : dyn_gcd(stride, frequency);
        }
    }
    return stride;
}

/*
 * 把静态预载结果平移部分转换为整体位移向量并检查多点约束一致性。
 * model：模型；free_u：输出自由方程初始位移；preload：预载分析结果；
 * free_index、expansions：自由度映射；error：错误对象。
 * 返回值：成功返回 CCX_OK，初始状态与多点约束不一致返回相应错误码。
 */
static int dyn_initial_from_preload(const CcxModel *model, double *free_u,
                                    const CcxStaticResult *preload,
                                    const ccx_int *free_index,
                                    const CcxDofExpansion *expansions,
                                    ccx_int global_dof_count,
                                    CcxError *error)
{
    double *global_u;
    ccx_int g;
    ccx_int j;
    size_t i;

    global_u = (double *)calloc((size_t)global_dof_count, sizeof(*global_u));
    if (global_u == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配预载位移数组失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        global_u[i * 6] = preload->displacements[i * 3];
        global_u[i * 6 + 1] = preload->displacements[i * 3 + 1];
        global_u[i * 6 + 2] = preload->displacements[i * 3 + 2];
        global_u[i * 6 + 3] = preload->rotations[i * 3];
        global_u[i * 6 + 4] = preload->rotations[i * 3 + 1];
        global_u[i * 6 + 5] = preload->rotations[i * 3 + 2];
    }
    for (g = 0; g < global_dof_count; ++g) {
        if (free_index[g] != CCX_INDEX_NONE) {
            free_u[free_index[g]] = global_u[g];
        }
    }
    for (g = 0; g < global_dof_count; ++g) {
        if (free_index[g] == CCX_INDEX_NONE && expansions[g].count > 0) {
            double value = 0.0;
            for (j = 0; j < expansions[g].count; ++j) {
                value += expansions[g].terms[j].coefficient *
                         free_u[expansions[g].terms[j].index];
            }
            if (fabs(value - global_u[g]) >
                1.0e-8 * (1.0 + fabs(global_u[g]))) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "静力预载位移不满足多点约束");
                free(global_u);
                return error->code;
            }
        }
    }
    free(global_u);
    return CCX_OK;
}

/*
 * 把输入初始条件记录映射到整体初始位移和速度，并校验边界与多点约束一致性。
 * model：模型；spec：分析请求；system：动力学系统；has_preload：是否有静力预载；
 * u_free：输出自由方程初始位移；v_free：输出自由方程初始速度；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入违反约束返回相应错误码。
 */
static int dyn_prepare_initial_state(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     const CcxDynamicSystem *system,
                                     int has_preload, double *u_free,
                                     double *v_free, CcxError *error)
{
    double *global_u;
    double *global_v;
    ccx_int g;
    ccx_int j;
    size_t i;

    (void)model;
    global_u = (double *)calloc((size_t)system->global_dof_count,
                                sizeof(*global_u));
    global_v = (double *)calloc((size_t)system->global_dof_count,
                                sizeof(*global_v));
    if (global_u == NULL || global_v == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配初始状态数组失败");
        free(global_u);
        free(global_v);
        return error->code;
    }
    for (i = 0; i < (size_t)spec->initial_displacement_count; ++i) {
        const CcxInitialCondition *entry = &spec->initial_displacements[i];
        ccx_int gdof = entry->node_index * 6 + (entry->dof - 1);
        global_u[gdof] = entry->value;
    }
    for (i = 0; i < (size_t)spec->initial_velocity_count; ++i) {
        const CcxInitialCondition *entry = &spec->initial_velocities[i];
        ccx_int gdof = entry->node_index * 6 + (entry->dof - 1);
        global_v[gdof] = entry->value;
    }
    for (g = 0; g < system->global_dof_count; ++g) {
        if (!system->active[g] &&
            (global_u[g] != 0.0 || global_v[g] != 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "初始条件作用在非活动自由度上");
            free(global_u);
            free(global_v);
            return error->code;
        }
        if (system->fixed[g] &&
            (global_u[g] != 0.0 || global_v[g] != 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "固定自由度存在非零初始条件");
            free(global_u);
            free(global_v);
            return error->code;
        }
    }
    if (has_preload) {
        for (i = 0; i < (size_t)spec->initial_displacement_count; ++i) {
            const CcxInitialCondition *entry = &spec->initial_displacements[i];
            if (entry->value != 0.0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "静力预载步后不能同时给出非零初始位移");
                free(global_u);
                free(global_v);
                return error->code;
            }
        }
    } else {
        for (g = 0; g < system->global_dof_count; ++g) {
            if (system->free_index[g] != CCX_INDEX_NONE) {
                u_free[system->free_index[g]] = global_u[g];
            }
        }
    }
    for (g = 0; g < system->global_dof_count; ++g) {
        if (system->free_index[g] != CCX_INDEX_NONE) {
            v_free[system->free_index[g]] = global_v[g];
        }
    }
    if (!has_preload) {
        for (g = 0; g < system->global_dof_count; ++g) {
            if (system->free_index[g] == CCX_INDEX_NONE &&
                system->expansions[g].count > 0) {
                double value = 0.0;
                for (j = 0; j < system->expansions[g].count; ++j) {
                    value += system->expansions[g].terms[j].coefficient *
                             u_free[system->expansions[g].terms[j].index];
                }
                if (fabs(value - global_u[g]) >
                    1.0e-10 * (1.0 + fabs(global_u[g]))) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "初始位移不满足多点约束");
                    free(global_u);
                    free(global_v);
                    return error->code;
                }
            }
        }
    }
    for (g = 0; g < system->global_dof_count; ++g) {
        if (system->free_index[g] == CCX_INDEX_NONE &&
            system->expansions[g].count > 0) {
            double value = 0.0;
            for (j = 0; j < system->expansions[g].count; ++j) {
                value += system->expansions[g].terms[j].coefficient *
                         v_free[system->expansions[g].terms[j].index];
            }
            if (fabs(value - global_v[g]) >
                1.0e-10 * (1.0 + fabs(global_v[g]))) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "初始速度不满足多点约束");
                free(global_u);
                free(global_v);
                return error->code;
            }
        }
    }
    free(global_u);
    free(global_v);
    return CCX_OK;
}

/*
 * 释放动力学系统拥有的数组。
 * system：待释放的动力学系统，允许为 NULL。
 */
static void dyn_system_free(CcxDynamicSystem *system)
{
    ccx_int i;

    if (system == NULL) {
        return;
    }
    dyn_load_set_free(&system->loads);
    free(system->lumped_global);
    free(system->mass_diagonal);
    free(system->damping);
    free(system->mass);
    free(system->stiffness);
    if (system->expansions != NULL) {
        for (i = 0; i < system->global_dof_count; ++i) {
            free(system->expansions[i].terms);
        }
    }
    free(system->expansions);
    free(system->fixed);
    free(system->active);
    free(system->free_index);
    memset(system, 0, sizeof(*system));
}

/*
 * 判断模型中是否存在非零偏移的梁截面。
 * model：模型。
 * 返回值：存在至少一个 OFFSET1/OFFSET2 非零的梁截面返回 1，否则返回 0。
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
 * 构造梁截面重心偏移在整体自由度下的变换矩阵 G（q_c = G*q_ref）。
 * geometry：梁几何；section：梁截面；G：输出 6*node_count 阶矩阵。
 */
static void dyn_beam_offset_transform(const CcxBeamGeometry *geometry,
                                      const CcxSection *section, double *G)
{
    double r1 = -section->beam_offset1 * section->beam_dim1;
    double r2 = -section->beam_offset2 * section->beam_dim2;
    double r[3];
    int n = geometry->node_count * 6;
    int node;
    int k;
    int i;

    for (k = 0; k < 3; ++k) {
        r[k] = r1 * geometry->axes[1][k] + r2 * geometry->axes[2][k];
    }
    memset(G, 0, (size_t)n * (size_t)n * sizeof(*G));
    for (i = 0; i < n; ++i) {
        G[i * n + i] = 1.0;
    }
    for (node = 0; node < geometry->node_count; ++node) {
        int base = node * 6;
        G[(base + 0) * n + base + 3 + 1] = r[2];
        G[(base + 0) * n + base + 3 + 2] = -r[1];
        G[(base + 1) * n + base + 3 + 0] = -r[2];
        G[(base + 1) * n + base + 3 + 2] = r[0];
        G[(base + 2) * n + base + 3 + 0] = r[1];
        G[(base + 2) * n + base + 3 + 1] = -r[0];
    }
}

/*
 * 构造显式动力学的集中质量矩阵。
 * model：模型；system：动力学系统；entries_out：输出稀疏条目数组；
 * entry_count_out：输出条目数量；diagonal_out：输出自由方程质量对角估计；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 对非偏梁单元沿用局部质量矩阵行和的集中质量；对非零偏移梁单元先在
 * 重心轴求零偏移局部质量行和，再按 M_lump = G^T*diag(D_c)*G 变换到参考轴，
 * 以保持参考自由度下集中质量的正定性和重心坐标动力响应一致性。
 */
static int dyn_build_explicit_mass(const CcxModel *model,
                                   const CcxDynamicSystem *system,
                                   CcxSolverEntry **entries_out,
                                   size_t *entry_count_out,
                                   double **diagonal_out, CcxError *error)
{
    CcxSolverEntry *entries = NULL;
    double *diagonal = NULL;
    double *local_mass = NULL;
    double *local_lump = NULL;
    double *mass_zero = NULL;
    ccx_int *global_dof = NULL;
    size_t entry_count = 0;
    size_t capacity = 0;
    size_t matrix_size = (size_t)CCX_MAX_ELEMENT_DOFS *
                         (size_t)CCX_MAX_ELEMENT_DOFS;
    size_t element_index;
    int status = CCX_OK;

    local_mass = (double *)malloc(matrix_size * sizeof(*local_mass));
    local_lump = (double *)malloc(matrix_size * sizeof(*local_lump));
    mass_zero = (double *)malloc(matrix_size * sizeof(*mass_zero));
    global_dof = (ccx_int *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                   sizeof(*global_dof));
    diagonal = (double *)calloc(
        system->free_count > 0 ? (size_t)system->free_count : 1,
        sizeof(*diagonal));
    if (local_mass == NULL || local_lump == NULL || mass_zero == NULL ||
        global_dof == NULL || diagonal == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配显式集中质量装配数组失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        int local_count = element->node_count * info->dof_per_node;
        int i;
        int j;
        int k;

        dyn_element_global_dofs(element, global_dof);
        status = dyn_element_local_matrices(model, element, NULL, local_mass,
                                            NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        memset(local_lump, 0,
               (size_t)local_count * (size_t)local_count *
                   sizeof(*local_lump));
        if (info->category == CCX_CATEGORY_BEAM) {
            const CcxSection *section = &model->sections[element->section_index];
            if (section->beam_offset1 != 0.0 ||
                section->beam_offset2 != 0.0) {
                CcxBeamGeometry geometry;
                CcxSection zero_section = *section;
                double transform[18 * 18];
                double *row_sum;
                double *centroid_mass;

                zero_section.beam_offset1 = 0.0;
                zero_section.beam_offset2 = 0.0;
                status = dyn_build_beam_geometry(model, element, section,
                                                 &geometry, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                status = ccx_beam_mass(
                    element->type, &geometry, &zero_section,
                    &model->materials[section->material_index], mass_zero,
                    error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                row_sum = (double *)calloc((size_t)local_count,
                                           sizeof(*row_sum));
                centroid_mass = (double *)calloc(
                    (size_t)local_count * (size_t)local_count,
                    sizeof(*centroid_mass));
                if (row_sum == NULL || centroid_mass == NULL) {
                    free(row_sum);
                    free(centroid_mass);
                    ccx_error_set(error, CCX_ERR_MEMORY, 0,
                                  "分配显式梁集中质量数组失败");
                    status = error->code;
                    goto cleanup;
                }
                for (i = 0; i < local_count; ++i) {
                    for (j = 0; j < local_count; ++j) {
                        row_sum[i] += mass_zero[i * local_count + j];
                    }
                }
                {
                    int positive = 1;
                    for (i = 0; i < local_count; ++i) {
                        if (!(row_sum[i] > 0.0)) {
                            positive = 0;
                            break;
                        }
                    }
                    if (!positive) {
                        for (i = 0; i < local_count; ++i) {
                            row_sum[i] = mass_zero[i * local_count + i];
                        }
                    }
                }
                dyn_beam_offset_transform(&geometry, section, transform);
                for (i = 0; i < local_count; ++i) {
                    for (j = 0; j < local_count; ++j) {
                        double value = 0.0;
                        for (k = 0; k < local_count; ++k) {
                            value += transform[k * local_count + i] *
                                     row_sum[k] *
                                     transform[k * local_count + j];
                        }
                        centroid_mass[i * local_count + j] = value;
                    }
                }
                memcpy(local_lump, centroid_mass,
                       (size_t)local_count * (size_t)local_count *
                           sizeof(*local_lump));
                free(row_sum);
                free(centroid_mass);
            } else {
                for (i = 0; i < local_count; ++i) {
                    double row_sum = 0.0;
                    for (j = 0; j < local_count; ++j) {
                        row_sum += local_mass[i * local_count + j];
                    }
                    local_lump[i * local_count + i] = row_sum;
                }
            }
        } else if (info->category != CCX_CATEGORY_SPRING &&
                   info->category != CCX_CATEGORY_DASHPOT) {
            for (i = 0; i < local_count; ++i) {
                double row_sum = 0.0;
                for (j = 0; j < local_count; ++j) {
                    row_sum += local_mass[i * local_count + j];
                }
                local_lump[i * local_count + i] = row_sum;
            }
        }
        status = dyn_assemble_element_matrix(
            local_lump, local_count, global_dof, system, &entries,
            &entry_count, &capacity, diagonal, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    *entries_out = entries;
    *entry_count_out = entry_count;
    *diagonal_out = diagonal;
    free(local_mass);
    free(local_lump);
    free(mass_zero);
    free(global_dof);
    return CCX_OK;

cleanup:
    free(entries);
    free(diagonal);
    free(local_mass);
    free(local_lump);
    free(mass_zero);
    free(global_dof);
    return status;
}

/*
 * 用 SPOOLES 求解 M*a = rhs，得到自由方程初始加速度向量。
 * system：动力学系统；rhs：自由方程右端；acceleration：输出自由方程加速度；
 * error：错误对象。返回值：成功返回 CCX_OK，奇异或内存不足返回相应错误码。
 */
static int dyn_solve_mass_acceleration(const CcxDynamicSystem *system,
                                       const double *rhs, double *acceleration,
                                       CcxError *error)
{
    CcxSolverInfo info;

    memset(&info, 0, sizeof(info));
    if (system->mass_count == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学质量矩阵为空");
        return error->code;
    }
    return ccx_solver_spooles_solve(system->free_count, system->mass,
                                    system->mass_count, rhs, acceleration,
                                    &info, error);
}

/*
 * 执行隐式 HHT-α / Newmark 结构动力学时间积分。
 * model：模型；spec：分析请求；system：动力系统；result：结果；u_free、v_free、
 * a_free：初始自由方程状态；time_period：分析步总时间；stride：快照间隔；
 * store_energy：是否保存能量；error：错误对象。
 * 返回值：成功返回 CCX_OK，求解或输入失败返回相应错误码。
 */
static int dyn_run_implicit(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            CcxDynamicSystem *system,
                            CcxStaticResult *result, double *u_free,
                            double *v_free, double *a_free,
                            double time_period, ccx_int stride,
                            int store_energy, CcxError *error)
{
    const double alpha = spec->dynamic_alpha;
    const double gamma = 0.5 - alpha;
    const double beta = 0.25 * (1.0 - alpha) * (1.0 - alpha);
    double time = 0.0;
    double increment_size = spec->dynamic_initial_increment;
    double min_time_step = 0.0;
    double max_time_step = 0.0;
    ccx_int increment = 0;
    ccx_int max_increments = spec->step_max_increments > 0
                                 ? spec->step_max_increments
                                 : 100000;
    double *f_old = NULL;
    double *f_new = NULL;
    double *rhs = NULL;
    double *u_pred = NULL;
    double *v_pred = NULL;
    double *u_new = NULL;
    double *a_new = NULL;
    double *v_new = NULL;
    double *temp = NULL;
    double *ma_pred = NULL;
    double *c_temp = NULL;
    double *k_uold = NULL;
    double *k_eff_solution = NULL;
    CcxSolverEntry *k_effective = NULL;
    size_t k_effective_count = 0;
    CcxSolverInfo solver_info;
    int status = CCX_OK;
    ccx_int i;

    if (!(increment_size > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "隐式动力学初始增量必须为正");
        return error->code;
    }
    increment_size = spec->dynamic_initial_increment;
    if (spec->dynamic_max_increment > 0.0 &&
        increment_size > spec->dynamic_max_increment) {
        increment_size = spec->dynamic_max_increment;
    }
    if (spec->dynamic_min_increment > 0.0 &&
        increment_size < spec->dynamic_min_increment) {
        increment_size = spec->dynamic_min_increment;
    }
    if (increment_size > time_period) {
        increment_size = time_period;
    }
    f_old = (double *)calloc((size_t)system->free_count, sizeof(*f_old));
    f_new = (double *)calloc((size_t)system->free_count, sizeof(*f_new));
    rhs = (double *)calloc((size_t)system->free_count, sizeof(*rhs));
    u_pred = (double *)calloc((size_t)system->free_count, sizeof(*u_pred));
    v_pred = (double *)calloc((size_t)system->free_count, sizeof(*v_pred));
    u_new = (double *)calloc((size_t)system->free_count, sizeof(*u_new));
    a_new = (double *)calloc((size_t)system->free_count, sizeof(*a_new));
    v_new = (double *)calloc((size_t)system->free_count, sizeof(*v_new));
    temp = (double *)calloc((size_t)system->free_count, sizeof(*temp));
    ma_pred = (double *)calloc((size_t)system->free_count, sizeof(*ma_pred));
    c_temp = (double *)calloc((size_t)system->free_count, sizeof(*c_temp));
    k_uold = (double *)calloc((size_t)system->free_count, sizeof(*k_uold));
    k_eff_solution = (double *)calloc((size_t)system->free_count,
                                      sizeof(*k_eff_solution));
    if (f_old == NULL || f_new == NULL || rhs == NULL || u_pred == NULL ||
        v_pred == NULL || u_new == NULL || a_new == NULL || v_new == NULL ||
        temp == NULL || ma_pred == NULL || c_temp == NULL || k_uold == NULL ||
        k_eff_solution == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配隐式动力学工作数组失败");
        status = error->code;
        goto cleanup;
    }
    dyn_evaluate_load_vector(model, &system->loads, 0.0, system->free_count,
                             system->global_dof_count, f_old, NULL);
    while (time < time_period - 1.0e-12 * time_period) {
        double step = increment_size;
        double remaining = time_period - time;
        double cm;
        double cc;
        double ck;
        double gamma_over_beta_h;

        if (remaining < step) {
            step = remaining;
        }
        if (increment >= max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "隐式动力学达到 *STEP,INC 增量上限");
            status = error->code;
            goto cleanup;
        }
        if (increment == 0 || step < min_time_step) {
            min_time_step = step;
        }
        if (step > max_time_step) {
            max_time_step = step;
        }
        cm = 1.0 / (beta * step * step);
        cc = (1.0 + alpha) * gamma / (beta * step);
        ck = 1.0 + alpha;
        gamma_over_beta_h = gamma / (beta * step);
        for (i = 0; i < system->free_count; ++i) {
            u_pred[i] = u_free[i] + step * v_free[i] +
                        step * step * (0.5 - beta) * a_free[i];
            v_pred[i] = v_free[i] + step * (1.0 - gamma) * a_free[i];
        }
        dyn_evaluate_load_vector(model, &system->loads, time + step,
                                 system->free_count,
                                 system->global_dof_count, f_new, NULL);
        dyn_matvec(system->mass, system->mass_count, system->free_count,
                   u_pred, ma_pred);
        for (i = 0; i < system->free_count; ++i) {
            temp[i] = (1.0 + alpha) *
                          (gamma_over_beta_h * u_pred[i] - v_pred[i]) +
                      alpha * v_free[i];
        }
        dyn_matvec(system->damping, system->damping_count, system->free_count,
                   temp, c_temp);
        dyn_matvec(system->stiffness, system->stiffness_count,
                   system->free_count, u_free, k_uold);
        for (i = 0; i < system->free_count; ++i) {
            rhs[i] = (1.0 + alpha) * f_new[i] - alpha * f_old[i] +
                     cm * ma_pred[i] + c_temp[i] + alpha * k_uold[i];
        }
        status = dyn_combine_entries(
            system->mass, system->mass_count, cm, system->damping,
            system->damping_count, cc, system->stiffness,
            system->stiffness_count, ck, &k_effective, &k_effective_count,
            error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        memset(&solver_info, 0, sizeof(solver_info));
        status = ccx_solver_spooles_solve(system->free_count, k_effective,
                                          k_effective_count, rhs,
                                          k_eff_solution, &solver_info, error);
        free(k_effective);
        k_effective = NULL;
        k_effective_count = 0;
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (i = 0; i < system->free_count; ++i) {
            u_new[i] = k_eff_solution[i];
            a_new[i] = (u_new[i] - u_pred[i]) / (beta * step * step);
            v_new[i] = v_pred[i] + gamma * step * a_new[i];
            u_free[i] = u_new[i];
            v_free[i] = v_new[i];
            a_free[i] = a_new[i];
        }
        time += step;
        if (step == remaining) {
            time = time_period;
        }
        memcpy(f_old, f_new, (size_t)system->free_count * sizeof(*f_old));
        ++increment;
        if ((stride > 0 && (increment % stride) == 0) ||
            time >= time_period - 1.0e-12 * time_period) {
            status = dyn_store_snapshot(model, system, result, u_free, v_free,
                                        a_free, time, increment, store_energy,
                                        error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    result->dynamic_increment_count = increment;
    result->dynamic_min_time_step = min_time_step;
    result->dynamic_max_time_step = max_time_step;
    result->dynamic_critical_time_step = 0.0;
    status = CCX_OK;

cleanup:
    free(k_effective);
    free(k_eff_solution);
    free(k_uold);
    free(c_temp);
    free(ma_pred);
    free(temp);
    free(v_new);
    free(a_new);
    free(u_new);
    free(v_pred);
    free(u_pred);
    free(rhs);
    free(f_new);
    free(f_old);
    return status;
}

/*
 * 执行显式中心差分结构动力学时间积分。
 * model：模型；spec：分析请求；system：动力系统；result：结果；u_free、v_free、
 * a_free：初始自由方程状态；time_period：分析步总时间；stride：快照间隔；
 * store_energy：是否保存能量；error：错误对象。
 * 返回值：成功返回 CCX_OK，求解或输入失败返回相应错误码。
 */
static int dyn_run_explicit(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            CcxDynamicSystem *system,
                            CcxStaticResult *result, double *u_free,
                            double *v_free, double *a_free,
                            double time_period, ccx_int stride,
                            int store_energy, CcxError *error)
{
    double *mass_diagonal = NULL;
    double *f_new = NULL;
    double *kv = NULL;
    double *cv = NULL;
    double *u_new = NULL;
    double *v_half = NULL;
    double *v_new = NULL;
    double *a_new = NULL;
    double *rhs_new = NULL;
    CcxSolverEntry *mass_entries = NULL;
    size_t mass_entry_count = 0;
    CcxSolverInfo mass_info;
    int use_beam_offset_mass = model_has_beam_offset(model);
    double stable;
    double step;
    double time = 0.0;
    double min_time_step = 0.0;
    double max_time_step = 0.0;
    ccx_int increment = 0;
    ccx_int max_increments = spec->step_max_increments > 0
                                 ? spec->step_max_increments
                                 : 1000000;
    ccx_int i;
    int status = CCX_OK;

    if (use_beam_offset_mass) {
        status = dyn_build_explicit_mass(model, system, &mass_entries,
                                         &mass_entry_count, &mass_diagonal,
                                         error);
        if (status != CCX_OK) {
            return status;
        }
    } else {
        status = dyn_build_lumped_free_mass(system, &mass_diagonal, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    stable = dyn_explicit_stable_step(system, mass_diagonal, error);
    if (error->code != CCX_OK) {
        free(mass_diagonal);
        return error->code;
    }
    result->dynamic_critical_time_step = stable;
    if (stable > 0.0) {
        step = 0.8 * stable;
        if (spec->dynamic_initial_increment > 0.0 &&
            spec->dynamic_initial_increment < step) {
            step = spec->dynamic_initial_increment;
        }
    } else {
        step = spec->dynamic_initial_increment;
        if (!(step > 0.0)) {
            step = time_period / 1000.0;
        }
    }
    if (spec->dynamic_max_increment > 0.0 && step > spec->dynamic_max_increment) {
        step = spec->dynamic_max_increment;
    }
    if (step > time_period) {
        step = time_period;
    }
    if (!(step > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "显式动力学时间增量必须为正");
        free(mass_diagonal);
        return error->code;
    }
    f_new = (double *)calloc((size_t)system->free_count, sizeof(*f_new));
    kv = (double *)calloc((size_t)system->free_count, sizeof(*kv));
    cv = (double *)calloc((size_t)system->free_count, sizeof(*cv));
    u_new = (double *)calloc((size_t)system->free_count, sizeof(*u_new));
    v_half = (double *)calloc((size_t)system->free_count, sizeof(*v_half));
    v_new = (double *)calloc((size_t)system->free_count, sizeof(*v_new));
    a_new = (double *)calloc((size_t)system->free_count, sizeof(*a_new));
    rhs_new = (double *)calloc((size_t)system->free_count, sizeof(*rhs_new));
    if (f_new == NULL || kv == NULL || cv == NULL ||
        u_new == NULL || v_half == NULL || v_new == NULL || a_new == NULL ||
        rhs_new == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配显式动力学工作数组失败");
        status = error->code;
        goto cleanup;
    }
    while (time < time_period - 1.0e-12 * time_period) {
        double h = step;
        double remaining = time_period - time;

        if (remaining < h) {
            h = remaining;
        }
        if (increment >= max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "显式动力学达到 *STEP,INC 增量上限");
            status = error->code;
            goto cleanup;
        }
        if (increment == 0 || h < min_time_step) {
            min_time_step = h;
        }
        if (h > max_time_step) {
            max_time_step = h;
        }
        for (i = 0; i < system->free_count; ++i) {
            v_half[i] = v_free[i] + 0.5 * h * a_free[i];
        }
        for (i = 0; i < system->free_count; ++i) {
            u_new[i] = u_free[i] + h * v_half[i];
        }
        dyn_evaluate_load_vector(model, &system->loads, time + h,
                                 system->free_count,
                                 system->global_dof_count, f_new, NULL);
        dyn_matvec(system->stiffness, system->stiffness_count,
                   system->free_count, u_new, kv);
        dyn_matvec(system->damping, system->damping_count,
                   system->free_count, v_half, cv);
        if (use_beam_offset_mass) {
            for (i = 0; i < system->free_count; ++i) {
                rhs_new[i] = f_new[i] - cv[i] - kv[i];
            }
            memset(&mass_info, 0, sizeof(mass_info));
            status = ccx_solver_spooles_solve(
                system->free_count, mass_entries, mass_entry_count, rhs_new,
                a_new, &mass_info, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (i = 0; i < system->free_count; ++i) {
                v_new[i] = v_half[i] + 0.5 * h * a_new[i];
            }
        } else {
            for (i = 0; i < system->free_count; ++i) {
                a_new[i] = (f_new[i] - cv[i] - kv[i]) / mass_diagonal[i];
                v_new[i] = v_half[i] + 0.5 * h * a_new[i];
            }
        }
        for (i = 0; i < system->free_count; ++i) {
            u_free[i] = u_new[i];
            v_free[i] = v_new[i];
            a_free[i] = a_new[i];
        }
        time += h;
        if (h == remaining) {
            time = time_period;
        }
        ++increment;
        if ((stride > 0 && (increment % stride) == 0) ||
            time >= time_period - 1.0e-12 * time_period) {
            status = dyn_store_snapshot(model, system, result, u_free, v_free,
                                        a_free, time, increment, store_energy,
                                        error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    result->dynamic_increment_count = increment;
    result->dynamic_min_time_step = min_time_step;
    result->dynamic_max_time_step = max_time_step;
    status = CCX_OK;

cleanup:
    free(a_new);
    free(v_new);
    free(v_half);
    free(u_new);
    free(cv);
    free(kv);
    free(f_new);
    free(rhs_new);
    free(mass_entries);
    free(mass_diagonal);
    return status;
}

/*
 * 执行一个线性隐式或显式结构动力学分析步。
 * model：已解析模型；spec：分析请求；result：调用前初始化的结果；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 该入口支持线性弹性单元、*EQUATION 多点约束、零位移固定边界、
 * 初始位移/速度、Rayleigh 阻尼、阻尼器单元和 *AMPLITUDE 载荷。
 */
int ccx_analyze_dynamic(const CcxModel *model, const CcxAnalysisSpec *spec,
                        CcxStaticResult *result, CcxError *error)
{
    CcxDynamicSystem system;
    CcxStaticResult preload_result;
    double *u_free = NULL;
    double *v_free = NULL;
    double *a_free = NULL;
    double *f0 = NULL;
    double *rhs = NULL;
    double *kv = NULL;
    double *cv = NULL;
    double *local_stiffness = NULL;
    double *local_mass = NULL;
    double *local_damping = NULL;
    ccx_int *global_dof = NULL;
    CcxSolverEntry *dash_entries = NULL;
    size_t dash_count = 0;
    size_t dash_capacity = 0;
    size_t k_capacity = 0;
    size_t m_capacity = 0;
    ccx_int global_dof_count;
    size_t global_dof_size;
    ccx_int free_count;
    ccx_int stride;
    int store_energy;
    int has_preload;
    int status = CCX_OK;
    int i;
    size_t element_index;
    ccx_int q;
    double max_mass = 0.0;
    double mass_tolerance;
    double time_period;

    memset(&system, 0, sizeof(system));
    ccx_static_result_init(&preload_result);
    if (spec == NULL || model == NULL || result == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "动力学分析参数为空");
        return error->code;
    }
    if (!spec->has_dynamic) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "当前分析步不是 *DYNAMIC");
        return error->code;
    }
    if (spec->nlgeom) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前阶段动力学只支持线性弹性，不接受 NLGEOM");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前阶段动力学不支持 *PLASTIC 或 *HYPERELASTIC");
        return error->code;
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前阶段动力学不支持接触或绑定");
        return error->code;
    }
    if (spec->temperature_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前阶段动力学不支持温度载荷");
        return error->code;
    }
    {
        size_t dload_index;

        for (dload_index = 0;
             dload_index < (size_t)model->dload_count; ++dload_index) {
            if (model->dloads[dload_index].kind == CCX_DLOAD_CENTRIF) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "动力分析不支持 *DLOAD CENTRIF 离心载荷");
                return error->code;
            }
        }
    }
    if (ccx_model_has_nonzero_constraint(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非零指定位移仅支持静力分析，动力学只支持固定零位移");
        return error->code;
    }
    if (spec->el_file_peeq || spec->el_print_peeq ||
        spec->el_print_cent) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前阶段动力学不支持 PEEQ 或 CENT 输出");
        return error->code;
    }
    if (spec->node_print_nt) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前阶段动力学不支持 NT 温度输出");
        return error->code;
    }
    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_analysis_build_active_mask(model, &system.active, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    global_dof_count = model->node_count * 6;
    global_dof_size = (size_t)global_dof_count;
    system.node_count = model->node_count;
    system.global_dof_count = global_dof_count;
    system.rayleigh_alpha = spec->rayleigh_alpha;
    system.rayleigh_beta = spec->rayleigh_beta;
    system.fixed = (unsigned char *)calloc(
        global_dof_size > 0 ? global_dof_size : 1, sizeof(*system.fixed));
    if (system.fixed == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配固定自由度掩码失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < (size_t)model->constraint_count;
         ++element_index) {
        ccx_int node = model->constraints[element_index].node_index;
        for (i = 0; i < 6; ++i) {
            if ((model->constraints[element_index].dof_mask &
                 (1U << (unsigned int)i)) != 0) {
                system.fixed[node * 6 + i] = 1;
            }
        }
    }
    status = dyn_build_dof_map(model, system.active, system.fixed,
                               &system.free_index, &system.expansions,
                               &system.free_count, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    free_count = system.free_count;
    system.mass_diagonal = (double *)calloc((size_t)free_count,
                                            sizeof(*system.mass_diagonal));
    system.lumped_global = (double *)calloc(
        global_dof_size > 0 ? global_dof_size : 1, sizeof(*system.lumped_global));
    local_stiffness = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*local_stiffness));
    local_mass = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*local_mass));
    local_damping = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*local_damping));
    global_dof = (ccx_int *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*global_dof));
    if (system.mass_diagonal == NULL || system.lumped_global == NULL ||
        local_stiffness == NULL || local_mass == NULL ||
        local_damping == NULL || global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学装配数组失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        int local_count = element->node_count * info->dof_per_node;
        int local_i;
        int local_j;
        double row_sum;

        dyn_element_global_dofs(element, global_dof);
        status = dyn_element_local_matrices(model, element, local_stiffness,
                                            local_mass, local_damping, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = dyn_assemble_element_matrix(
            local_stiffness, local_count, global_dof, &system,
            &system.stiffness, &system.stiffness_count, &k_capacity, NULL,
            error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = dyn_assemble_element_matrix(
            local_mass, local_count, global_dof, &system, &system.mass,
            &system.mass_count, &m_capacity, system.mass_diagonal, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = dyn_assemble_element_matrix(
            local_damping, local_count, global_dof, &system, &dash_entries,
            &dash_count, &dash_capacity, NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (local_i = 0; local_i < local_count; ++local_i) {
            row_sum = 0.0;
            for (local_j = 0; local_j < local_count; ++local_j) {
                row_sum += local_mass[local_i * local_count + local_j];
            }
            system.lumped_global[global_dof[local_i]] += row_sum;
        }
    }
    status = dyn_combine_entries(
        system.mass, system.mass_count, spec->rayleigh_alpha,
        system.stiffness, system.stiffness_count, spec->rayleigh_beta,
        dash_entries, dash_count, 1.0, &system.damping, &system.damping_count,
        error);
    free(dash_entries);
    dash_entries = NULL;
    dash_count = 0;
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (q = 0; q < free_count; ++q) {
        if (fabs(system.mass_diagonal[q]) > max_mass) {
            max_mass = fabs(system.mass_diagonal[q]);
        }
    }
    mass_tolerance = 1.0e-12 * (max_mass > 1.0 ? max_mass : 1.0);
    if (!(max_mass > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学质量矩阵为空");
        status = error->code;
        goto cleanup;
    }
    for (q = 0; q < free_count; ++q) {
        if (!(system.mass_diagonal[q] > mass_tolerance)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "动力自由度 %" PRId64 " 缺少质量", q + 1);
            status = error->code;
            goto cleanup;
        }
    }
    status = dyn_build_load_set(model, &system, &system.loads, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    u_free = (double *)calloc((size_t)free_count, sizeof(*u_free));
    v_free = (double *)calloc((size_t)free_count, sizeof(*v_free));
    a_free = (double *)calloc((size_t)free_count, sizeof(*a_free));
    f0 = (double *)calloc((size_t)free_count, sizeof(*f0));
    rhs = (double *)calloc((size_t)free_count, sizeof(*rhs));
    kv = (double *)calloc((size_t)free_count, sizeof(*kv));
    cv = (double *)calloc((size_t)free_count, sizeof(*cv));
    if (u_free == NULL || v_free == NULL || a_free == NULL || f0 == NULL ||
        rhs == NULL || kv == NULL || cv == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学状态向量失败");
        status = error->code;
        goto cleanup;
    }
    has_preload = spec->has_preload;
    if (has_preload) {
        CcxModel preload_model = *model;
        CcxAnalysisSpec preload_spec = *spec;

        preload_model.loads = spec->preload_loads;
        preload_model.load_count = spec->preload_load_count;
        preload_model.dloads = spec->preload_dloads;
        preload_model.dload_count = spec->preload_dload_count;
        preload_spec.temperatures = spec->preload_temperatures;
        preload_spec.temperature_count = spec->preload_temperature_count;
        preload_spec.has_preload = 0;
        status = ccx_analyze_static(&preload_model, &preload_spec,
                                    &preload_result, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = dyn_initial_from_preload(
            model, u_free, &preload_result, system.free_index,
            system.expansions, global_dof_count, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    status = dyn_prepare_initial_state(model, spec, &system, has_preload,
                                       u_free, v_free, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    dyn_evaluate_load_vector(model, &system.loads, 0.0, free_count,
                             global_dof_count, f0, NULL);
    dyn_matvec(system.stiffness, system.stiffness_count, free_count, u_free, kv);
    dyn_matvec(system.damping, system.damping_count, free_count, v_free, cv);
    for (q = 0; q < free_count; ++q) {
        rhs[q] = f0[q] - cv[q] - kv[q];
    }
    status = dyn_solve_mass_acceleration(&system, rhs, a_free, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    result->free_dof_count = free_count;
    result->increment_count = 0;
    result->iteration_count = 0;
    result->final_load_factor = 1.0;
    stride = dyn_output_stride(spec);
    store_energy = spec->el_file_ener;
    time_period = spec->dynamic_time_period;
    if (spec->dynamic_explicit) {
        status = dyn_run_explicit(model, spec, &system, result, u_free, v_free,
                                  a_free, time_period, stride, store_energy,
                                  error);
    } else {
        status = dyn_run_implicit(model, spec, &system, result, u_free, v_free,
                                  a_free, time_period, stride, store_energy,
                                  error);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }
    if (result->dynamic_output_count <= 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "动力学分析没有生成结果快照");
        status = error->code;
        goto cleanup;
    }
    result->displacements = (double *)calloc(
        (size_t)model->node_count * 3, sizeof(*result->displacements));
    result->rotations = (double *)calloc((size_t)model->node_count * 3,
                                         sizeof(*result->rotations));
    result->reactions = (double *)calloc((size_t)model->node_count * 3,
                                         sizeof(*result->reactions));
    result->reaction_moments = (double *)calloc(
        (size_t)model->node_count * 3, sizeof(*result->reaction_moments));
    if (result->displacements == NULL || result->rotations == NULL ||
        result->reactions == NULL || result->reaction_moments == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学最终结果数组失败");
        status = error->code;
        goto cleanup;
    }
    {
        ccx_int last = result->dynamic_output_count - 1;
        const double *u_last = &result->dynamic_displacements[
            (size_t)last * (size_t)model->node_count * 6];
        const double *r_last = &result->dynamic_reactions[
            (size_t)last * (size_t)model->node_count * 6];

        for (element_index = 0; element_index < (size_t)model->node_count;
             ++element_index) {
            for (i = 0; i < 3; ++i) {
                result->displacements[element_index * 3 + (size_t)i] =
                    u_last[element_index * 6 + (size_t)i];
                result->rotations[element_index * 3 + (size_t)i] =
                    u_last[element_index * 6 + 3 + (size_t)i];
                result->reactions[element_index * 3 + (size_t)i] =
                    r_last[element_index * 6 + (size_t)i];
                result->reaction_moments[element_index * 3 + (size_t)i] =
                    r_last[element_index * 6 + 3 + (size_t)i];
            }
        }
    }
    result->max_free_residual = 0.0;
    result->is_dynamic = 1;
    result->is_explicit = spec->dynamic_explicit;
    result->is_nonlinear = 0;
    result->is_material_nonlinear = 0;
    result->is_contact_nonlinear = 0;
    result->increment_count = result->dynamic_increment_count;
    result->iteration_count = result->dynamic_increment_count;
    result->final_load_factor = 1.0;
    status = CCX_OK;

cleanup:
    if (status != CCX_OK) {
        ccx_static_result_free(result);
    }
    ccx_static_result_free(&preload_result);
    free(dash_entries);
    free(cv);
    free(kv);
    free(rhs);
    free(f0);
    free(a_free);
    free(v_free);
    free(u_free);
    free(global_dof);
    free(local_damping);
    free(local_mass);
    free(local_stiffness);
    dyn_system_free(&system);
    return status;
}
