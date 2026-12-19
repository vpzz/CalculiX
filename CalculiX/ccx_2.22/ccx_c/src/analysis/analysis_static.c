/*
 * 线性静力、模态与屈曲分析：analysis_static 源文件。
 */

#include "analysis_internal.h"

/*
 * 在装配过程中追加一个稀疏矩阵条目并按需扩展数组。
 * entries：条目数组地址；count：当前条目数地址；capacity：容量地址；
 * row、col：方程行列索引，0 基；value：条目值；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int append_solver_entry(CcxSolverEntry **entries, size_t *count,
                               size_t *capacity, ccx_int row, ccx_int col,
                               double value, CcxError *error)
{
    CcxSolverEntry *new_entries;
    size_t new_capacity;

    if (value == 0.0) {
        return CCX_OK;
    }
    if (*count == *capacity) {
        new_capacity = (*capacity == 0) ? 256 : *capacity * 2;
        if (new_capacity < *capacity ||
            new_capacity > SIZE_MAX / sizeof(**entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "稀疏矩阵条目过多");
            return error->code;
        }
        new_entries = (CcxSolverEntry *)realloc(
            *entries, new_capacity * sizeof(**entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配稀疏矩阵条目失败");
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
 * 向展开式加入一项，已有同一自由方程索引时累加系数。
 * expansion：目标展开式；index：自由方程索引；coefficient：系数；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int analysis_expansion_add(CcxDofExpansion *expansion, ccx_int index,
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
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配多点约束展开项失败");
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
 * prescribed_value：固定自由度指定值数组，可为 NULL；
 * constant：依赖自由度常数偏移输出数组，可为 NULL；
 * expansions：全部依赖自由度展开式；state：递归状态数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，循环依赖或内存不足返回相应错误码。
 */
int resolve_dependent_dof(const CcxModel *model, ccx_int dof,
                                 const ccx_int *dep_equation,
                                 const ccx_int *free_index,
                                 const unsigned char *active,
                                 const unsigned char *fixed,
                                 const double *prescribed_value,
                                 double *constant,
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
        if (coefficient == 0.0) {
            continue;
        }
        if (fixed[other]) {
            if (constant != NULL && prescribed_value != NULL) {
                constant[dof] += coefficient * prescribed_value[other];
            }
            continue;
        }
        if (!active[other]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束引用了不活动的自由度");
            return error->code;
        }
        if (dep_equation[other] == -1) {
            status = analysis_expansion_add(&expansions[dof], free_index[other],
                                   coefficient, error);
            if (status != CCX_OK) {
                return status;
            }
        } else {
            status = resolve_dependent_dof(model, other, dep_equation,
                                           free_index, active, fixed,
                                           prescribed_value, constant,
                                           expansions, state, error);
            if (status != CCX_OK) {
                return status;
            }
            for (j = 0; j < expansions[other].count; ++j) {
                status = analysis_expansion_add(&expansions[dof],
                                       expansions[other].terms[j].index,
                                       coefficient *
                                           expansions[other].terms[j].coefficient,
                                       error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (constant != NULL) {
                constant[dof] += coefficient * constant[other];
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
 * 返回值：无。固定或不活动自由度返回 0 项。
 */
static void dof_terms(const ccx_int *free_index,
                      const CcxDofExpansion *expansions, ccx_int dof,
                      CcxDofTerm *single, const CcxDofTerm **terms, int *count)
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
 * 把整体坐标载荷向量按多点约束变换到基本自由方程右端，同时记录外力。
 * local_load：局部载荷向量；global_dof：局部到整体自由度映射；
 * local_dof_count：局部自由度数；external：整体节点外力数组；rhs：自由方程右端；
 * free_index、expansions：自由度映射；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int scatter_load_vector(const double *local_load,
                               const ccx_int *global_dof,
                               int local_dof_count,
                               double *external, double *rhs,
                               const ccx_int *free_index,
                               const CcxDofExpansion *expansions,
                               CcxError *error)
{
    int i;
    int j;
    CcxDofTerm single;
    const CcxDofTerm *terms;
    int count;

    (void)error;
    for (i = 0; i < local_dof_count; ++i) {
        ccx_int global = global_dof[i];
        if (local_load[i] == 0.0) {
            continue;
        }
        if (external != NULL) {
            external[global] += local_load[i];
        }
        dof_terms(free_index, expansions, global, &single, &terms, &count);
        for (j = 0; j < count; ++j) {
            rhs[terms[j].index] += terms[j].coefficient * local_load[i];
        }
    }
    return CCX_OK;
}

/*
 * 把整体节点内力投影到基本自由方程空间。
 * global_dof：局部到整体自由度映射；local_internal：局部内力向量；
 * local_dof_count：局部自由度数；free_internal：自由方程空间内力；
 * free_index、expansions：自由度映射。
 */
void scatter_internal_vector(const ccx_int *global_dof,
                                    const double *local_internal,
                                    int local_dof_count,
                                    double *free_internal,
                                    const ccx_int *free_index,
                                    const CcxDofExpansion *expansions)
{
    int i;
    int j;
    CcxDofTerm single;
    const CcxDofTerm *terms;
    int count;

    for (i = 0; i < local_dof_count; ++i) {
        dof_terms(free_index, expansions, global_dof[i], &single, &terms, &count);
        for (j = 0; j < count; ++j) {
            free_internal[terms[j].index] +=
                terms[j].coefficient * local_internal[i];
        }
    }
}

/*
 * 装配一个单元刚度矩阵到全局自由方程空间并累积对角线。
 * element_stiffness：整体坐标局部刚度；local_dof_count：局部自由度数；
 * global_dof：局部自由度映射；free_index、expansions：受约束自由度映射；
 * entries、entry_count、entry_capacity：稀疏条目数组及容量；
 * diagonal：自由方程空间对角线；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int assemble_element_stiffness(const double *element_stiffness,
                                      int local_dof_count,
                                      const ccx_int *global_dof,
                                      const ccx_int *free_index,
                                      const CcxDofExpansion *expansions,
                                      CcxSolverEntry **entries,
                                      size_t *entry_count, size_t *entry_capacity,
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
    int status;
    double value;

    for (a = 0; a < local_dof_count; ++a) {
        dof_terms(free_index, expansions, global_dof[a], &single_a,
                  &terms_a, &count_a);
        if (count_a == 0) {
            continue;
        }
        for (b = 0; b < local_dof_count; ++b) {
            value = element_stiffness[a * local_dof_count + b];
            if (value == 0.0) {
                continue;
            }
            dof_terms(free_index, expansions, global_dof[b], &single_b,
                      &terms_b, &count_b);
            if (count_b == 0) {
                continue;
            }
            for (ia = 0; ia < count_a; ++ia) {
                for (ib = 0; ib < count_b; ++ib) {
                    double transformed = value * terms_a[ia].coefficient *
                                         terms_b[ib].coefficient;
                    status = append_solver_entry(
                        entries, entry_count, entry_capacity,
                        terms_a[ia].index, terms_b[ib].index,
                        transformed, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                    if (terms_a[ia].index == terms_b[ib].index) {
                        diagonal[terms_a[ia].index] += transformed;
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 把单元刚度与自由度常数位移偏移（固定指定位移及依赖自由度常数项）
 * 的乘积移到自由方程右端。
 * element_stiffness：整体坐标局部刚度；local_dof_count：局部自由度数；
 * global_dof：局部到整体自由度映射；free_index、expansions：自由度映射；
 * constant：各整体自由度常数位移偏移；rhs：自由方程右端。
 * 返回值：无。
 */
static void apply_constant_displacement_rhs(
    const double *element_stiffness, int local_dof_count,
    const ccx_int *global_dof, const ccx_int *free_index,
    const CcxDofExpansion *expansions, const double *constant, double *rhs)
{
    int a;
    int b;
    int ia;
    CcxDofTerm single_a;
    const CcxDofTerm *terms_a;
    int count_a;

    for (a = 0; a < local_dof_count; ++a) {
        dof_terms(free_index, expansions, global_dof[a], &single_a,
                  &terms_a, &count_a);
        if (count_a == 0) {
            continue;
        }
        for (b = 0; b < local_dof_count; ++b) {
            double column_constant = constant[global_dof[b]];
            double value;

            if (column_constant == 0.0) {
                continue;
            }
            value = element_stiffness[a * local_dof_count + b] *
                    column_constant;
            if (value == 0.0) {
                continue;
            }
            for (ia = 0; ia < count_a; ++ia) {
                rhs[terms_a[ia].index] -=
                    terms_a[ia].coefficient * value;
            }
        }
    }
}

/*
 * 为线性静力 MEANROT 约束的固定转轴节点补充广义约束反力。
 * model：模型；result：已填充内部力与反力的结果。
 * 函数修改 result 的 internal_forces 和 reactions 中转轴节点自由度 1。
 */
static void apply_meanrot_axis_force(const CcxModel *model,
                                     CcxStaticResult *result)
{
    ccx_int e;

    if (result == NULL || result->internal_forces == NULL ||
        result->reactions == NULL) {
        return;
    }
    for (e = 0; e < model->equation_count; ++e) {
        const CcxMpcEquation *equation = &model->equations[e];
        const CcxMpcDefinition *definition;
        ccx_int axis;
        ccx_int dep_node;
        int dep_dof;
        int axis_fixed = 0;
        double c_dep;
        double c_axis = 0.0;
        double r_dep;
        double correction;
        int t;
        size_t ci;

        if (equation->mpc_kind != CCX_MPC_CONSTRAINT_MEANROT ||
            equation->terms == NULL || equation->term_count < 2 ||
            equation->mpc_group < 0 ||
            equation->mpc_group >= model->mpc_definition_count) {
            continue;
        }
        definition = &model->mpc_definitions[equation->mpc_group];
        if (definition->kind != CCX_MPC_CONSTRAINT_MEANROT) {
            continue;
        }
        axis = definition->axis_node_index;
        if (axis < 0 || axis >= model->node_count) {
            continue;
        }
        for (ci = 0; ci < (size_t)model->constraint_count; ++ci) {
            const CcxConstraint *constraint = &model->constraints[ci];

            if (constraint->node_index == axis &&
                (constraint->dof_mask & 1U) != 0) {
                axis_fixed = 1;
                break;
            }
        }
        if (!axis_fixed) {
            continue;
        }
        dep_node = equation->terms[0].node_index;
        dep_dof = equation->terms[0].dof - 1;
        c_dep = equation->terms[0].coefficient;
        if (dep_node < 0 || dep_node >= model->node_count ||
            dep_dof < 0 || dep_dof > 2 || c_dep == 0.0) {
            continue;
        }
        for (t = 1; t < equation->term_count; ++t) {
            if (equation->terms[t].node_index == axis &&
                equation->terms[t].dof == 1) {
                c_axis = equation->terms[t].coefficient;
                break;
            }
        }
        if (c_axis == 0.0) {
            continue;
        }
        r_dep = result->internal_forces[
            (size_t)dep_node * 3 + (size_t)dep_dof];
        correction = -(c_axis / c_dep) * r_dep;
        result->internal_forces[(size_t)axis * 3] += correction;
        result->reactions[(size_t)axis * 3] += correction;
    }
}

/*
 * 执行一个线性静力分析步，装配总刚、施加机械与温度载荷、求解并提取结果。
 * model：已解析并校验的模型；spec：分析请求；result：调用前已初始化且调用后拥有
 * 新结果数组的结果对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_analyze_static(const CcxModel *model, const CcxAnalysisSpec *spec,
                       CcxStaticResult *result, CcxError *error)
{
    int status;
    size_t node_dof_count;
    size_t global_dof_count;
    size_t i;
    size_t j;
    size_t entry_count = 0;
    size_t entry_capacity = 0;
    size_t free_count = 0;
    size_t total_ip = 0;
    ccx_int *free_index = NULL;
    ccx_int *dep_equation = NULL;
    CcxDofExpansion *expansions = NULL;
    unsigned char *state = NULL;
    unsigned char *active = NULL;
    unsigned char *fixed = NULL;
    double *diagonal = NULL;
    double *rhs = NULL;
    double *rhs_mechanical = NULL;
    double *free_size_solution = NULL;
    double *global_solution = NULL;
    double *external = NULL;
    double *prescribed_value = NULL;
    double *constant = NULL;
    double *free_internal = NULL;
    double *reaction_global = NULL;
    double *temperature_change = NULL;
    double *temperature_total = NULL;
    CcxSolverEntry *entries = NULL;
    double *stiffness = NULL;
    double *local_load = NULL;
    double nodal_temperature[CCX_MAX_ELEMENT_NODES];
    double initial_plastic_strain[27 * CCX_SOLID_COMPONENTS];
    int has_initial_plastic_strain;
    double initial_stress[27 * CCX_SOLID_COMPONENTS];
    int has_initial_stress;
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    const CcxElement *element;
    const CcxSection *section;
    const CcxElementTypeInfo *info;
    const CcxMaterial *material;
    CcxMaterial resolved_material;
    CcxTrussGeometry truss_geometry;
    double truss3_coordinates[3][3];
    CcxSolidGeometry solid_geometry;
    CcxBeamGeometry beam_geometry;
    CcxShellGeometry shell_geometry;
    CcxMembraneGeometry membrane_geometry;
    double truss_stiffness[36];
    double max_diagonal = 0.0;
    double diag_limit;
    int dof_per_node;
    int local_dof_count;
    int a;
    int ip_count;
    int any_temperature;
    CcxSolverInfo solver_info;

    if (spec->static_two_step_nlgeom) {
        CcxStaticResult first_result;
        int two_step_status;

        ccx_static_result_init(&first_result);
        two_step_status = ccx_analyze_geometric_static_two_step(
            model, spec, &first_result, result, error);
        ccx_static_result_free(&first_result);
        return two_step_status;
    }
    if (model->initial_plastic_strain_defined ||
        model->initial_plastic_strain_count > 0 ||
        spec->initial_strain_increase_count > 0) {
        status = ccx_analysis_validate_initial_plastic_strain(
            model, spec, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (model->initial_stress_defined ||
        model->initial_stress_count > 0) {
        status = ccx_analysis_validate_initial_stress(model, spec, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (ccx_model_has_transforms(model)) {
        status = analysis_validate_transforms(model, spec, 0, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if ((spec->el_file_the || spec->el_file_me) &&
        (spec->nlgeom || ccx_model_has_material_nonlinearity(model) ||
         model->contact_pair_count > 0 || model->tie_count > 0)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*EL FILE 的 THE/ME 输出仅支持线性静力路径，不支持几何"
                      "非线性、材料非线性或接触/绑定组合");
        return error->code;
    }
    if (spec->nlgeom || ccx_model_has_material_nonlinearity(model) ||
        model->contact_pair_count > 0 || model->tie_count > 0) {
        for (i = 0; i < (size_t)model->element_count; ++i) {
            const CcxElementTypeInfo *element_info =
                ccx_element_type_info(model->elements[i].type);

            if (element_info != NULL &&
                element_info->category == CCX_CATEGORY_DCOUP) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "DCOUP3D 分布耦合不支持几何非线性、材料非线性或"
                              "接触/绑定组合：%" PRId64,
                              model->elements[i].id);
                return error->code;
            }
        }
    }
    if (model->rigid_body_count > 0 &&
        (ccx_model_has_material_nonlinearity(model) ||
         model->contact_pair_count > 0 || model->tie_count > 0)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*RIGID BODY 不支持几何非线性、材料非线性或接触/绑定组合");
        return error->code;
    }
    if (spec->nlgeom || ccx_model_has_material_nonlinearity(model) ||
        model->contact_pair_count > 0 || model->tie_count > 0) {
        return ccx_analyze_geometric_static(model, spec, result, error);
    }
    if (ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非线性弹簧 (*SPRING,NONLINEAR) 仅支持几何、材料或接触"
                      "非线性静力分析，不能按线性静力计算");
        return error->code;
    }
    if (spec->temperature_count > 0) {
        for (i = 0; i < (size_t)model->element_count; ++i) {
            const CcxElementTypeInfo *connection_info =
                ccx_element_type_info(model->elements[i].type);

            if (model->elements[i].removed) {
                continue;
            }
            if (connection_info != NULL &&
                (connection_info->category == CCX_CATEGORY_SPRING ||
                 connection_info->category == CCX_CATEGORY_DASHPOT)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "线性弹簧或阻尼器等连接单元不支持温度载荷：%" PRId64,
                              model->elements[i].id);
                return error->code;
            }
        }
    }
    if (model->amplitude_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*AMPLITUDE 仅支持几何/材料非线性增量静力分析");
        return error->code;
    }
    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!model->pretension.defined && model->equation_count > 0 &&
        ccx_model_has_nonzero_constraint(model) &&
        model->rigid_body_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非零指定位移暂不支持与刚性体同时使用");
        return error->code;
    }
    node_dof_count = (size_t)model->node_count * 3;
    global_dof_count = (size_t)model->node_count * 6;
    status = ccx_analysis_build_active_mask(model, &active, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = analysis_validate_transform_active_dofs(model, active, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    fixed = (unsigned char *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                    sizeof(*fixed));
    prescribed_value = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*prescribed_value));
    constant = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*constant));
    free_index = (ccx_int *)malloc((global_dof_count > 0 ? global_dof_count : 1) *
                                   sizeof(*free_index));
    dep_equation = (ccx_int *)malloc((global_dof_count > 0 ? global_dof_count : 1) *
                                     sizeof(*dep_equation));
    expansions = (CcxDofExpansion *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*expansions));
    state = (unsigned char *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                    sizeof(*state));
    if (fixed == NULL || prescribed_value == NULL || constant == NULL ||
        free_index == NULL ||
        dep_equation == NULL ||
        expansions == NULL || state == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配自由度映射数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        ccx_int node = model->constraints[i].node_index;
        for (a = 0; a < 6; ++a) {
            if ((model->constraints[i].dof_mask & (1U << (unsigned int)a)) != 0) {
                size_t global = (size_t)node * 6 + (size_t)a;
                fixed[(size_t)node * 6 + (size_t)a] = 1;
                prescribed_value[global] =
                    model->constraints[i].prescribed[a];
                if (!active[global] &&
                    model->constraints[i].prescribed[a] != 0.0) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "非零指定位移作用在非活动的自由度：节点 %" PRId64
                                  " 第 %d 自由度",
                                  model->nodes[node].id, a + 1);
                    status = error->code;
                    goto cleanup;
                }
            }
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        constant[i] = fixed[i] ? prescribed_value[i] : 0.0;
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
            free_index[i] = (ccx_int)free_count++;
        }
    }
    if (model->pretension.defined) {
        status = analysis_resolve_dependency_system_general(
            model, dep_equation, free_index, active, fixed,
            prescribed_value, expansions, constant, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    } else {
        for (i = 0; i < global_dof_count; ++i) {
            if (dep_equation[i] != -1) {
                status = resolve_dependent_dof(
                    model, (ccx_int)i, dep_equation, free_index, active,
                    fixed, prescribed_value, constant, expansions, state,
                    error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        }
    }
    for (i = 0; i < (size_t)model->load_count; ++i) {
        ccx_int g = model->loads[i].node_index * 6 +
                    (ccx_int)(model->loads[i].dof - 1);
        if (!active[g]) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "集中载荷作用在非活动的自由度上");
            status = error->code;
            goto cleanup;
        }
    }
    diagonal = (double *)calloc(free_count > 0 ? free_count : 1,
                                sizeof(*diagonal));
    rhs = (double *)calloc(free_count > 0 ? free_count : 1, sizeof(*rhs));
    rhs_mechanical = (double *)calloc(free_count > 0 ? free_count : 1,
                                      sizeof(*rhs_mechanical));
    free_size_solution = (double *)calloc(free_count > 0 ? free_count : 1,
                                          sizeof(*free_size_solution));
    global_solution = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                       sizeof(*global_solution));
    external = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                sizeof(*external));
    free_internal = (double *)calloc(free_count > 0 ? free_count : 1,
                                     sizeof(*free_internal));
    reaction_global = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                       sizeof(*reaction_global));
    stiffness = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                                 CCX_MAX_ELEMENT_DOFS * sizeof(*stiffness));
    local_load = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_load));
    if (diagonal == NULL || rhs == NULL || rhs_mechanical == NULL ||
        free_size_solution == NULL ||
        global_solution == NULL || external == NULL || free_internal == NULL ||
        reaction_global == NULL || stiffness == NULL || local_load == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配分析工作数组失败");
        status = error->code;
        goto cleanup;
    }
    temperature_change = (double *)calloc((size_t)model->node_count,
                                          sizeof(*temperature_change));
    temperature_total = (double *)calloc((size_t)model->node_count,
                                         sizeof(*temperature_total));
    if (temperature_change == NULL || temperature_total == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配温度数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        temperature_total[i] = model->nodes[i].initial_temperature;
    }
    for (i = 0; i < (size_t)spec->temperature_count; ++i) {
        ccx_int node = spec->temperatures[i].node_index;
        temperature_total[node] = spec->temperatures[i].value;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        temperature_change[i] =
            temperature_total[i] - model->nodes[i].initial_temperature;
    }

    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        dof_per_node = info->dof_per_node;
        local_dof_count = element->node_count * dof_per_node;
        element_global_dofs(element, global_dof);
        memset(stiffness, 0,
               (size_t)local_dof_count * (size_t)local_dof_count *
                   sizeof(*stiffness));
        if (info->category == CCX_CATEGORY_MASS ||
            info->category == CCX_CATEGORY_DCOUP) {
            status = CCX_OK;
        } else if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            double coordinates[CCX_MAX_ELEMENT_NODES][3];
            element_coordinates(model, element, coordinates);
            status = ccx_connection_stiffness(element,
                                              (const double (*)[3])coordinates,
                                              stiffness, error);
        } else {
            section = &model->sections[element->section_index];
            material = &model->materials[section->material_index];
            if (info->category == CCX_CATEGORY_TRUSS) {
                status = analysis_resolve_element_material(
                    model, element, material, temperature_total,
                    &resolved_material, error);
                if (status == CCX_OK && element->type == CCX_ELEMENT_T2D2) {
                    status = ccx_truss_2d_geometry(
                        model->nodes[element->node_index[0]].xyz,
                        model->nodes[element->node_index[1]].xyz,
                        &truss_geometry, error);
                    if (status == CCX_OK) {
                        status = ccx_truss_2d_stiffness(
                            &truss_geometry, &resolved_material,
                            section->area, stiffness, error);
                    }
                } else if (status == CCX_OK &&
                           element->type == CCX_ELEMENT_T3D3) {
                    int a;
                    int b;

                    for (a = 0; a < 3; ++a) {
                        for (b = 0; b < 3; ++b) {
                            truss3_coordinates[a][b] =
                                model->nodes[element->node_index[a]].xyz[b];
                        }
                    }
                    status = ccx_truss_3d_stiffness(
                        (const double (*)[3])truss3_coordinates,
                        &resolved_material,
                        section->area, stiffness, error);
                } else if (status == CCX_OK) {
                    status = ccx_truss_geometry(
                        model->nodes[element->node_index[0]].xyz,
                        model->nodes[element->node_index[1]].xyz,
                        &truss_geometry, error);
                    if (status == CCX_OK) {
                        status = ccx_truss_stiffness(&truss_geometry,
                                                     &resolved_material,
                                                     section->area,
                                                     truss_stiffness, error);
                    }
                    if (status == CCX_OK) {
                        memcpy(stiffness, truss_stiffness,
                               36 * sizeof(*stiffness));
                    }
                }
            } else if (info->category == CCX_CATEGORY_BEAM) {
                status = analysis_resolve_element_material(
                    model, element, material, temperature_total,
                    &resolved_material, error);
                if (status == CCX_OK) {
                    status = build_beam_geometry(model, element, section,
                                                 &beam_geometry, error);
                }
                if (status == CCX_OK) {
                    status = ccx_beam_stiffness(element->type, &beam_geometry,
                                                section, &resolved_material,
                                                stiffness, error);
                }
            } else if (info->category == CCX_CATEGORY_SHELL) {
                status = analysis_resolve_element_material(
                    model, element, material, temperature_total,
                    &resolved_material, error);
                if (status == CCX_OK) {
                    status = build_shell_geometry_temperature(
                        model, element, section, temperature_total,
                        &shell_geometry, error);
                }
                if (status == CCX_OK) {
                    status = ccx_shell_stiffness(&shell_geometry,
                                                 &resolved_material,
                                                 stiffness, error);
                }
            } else if (info->category == CCX_CATEGORY_MEMBRANE) {
                status = analysis_resolve_element_material(
                    model, element, material, temperature_total,
                    &resolved_material, error);
                if (status == CCX_OK) {
                    status = build_membrane_geometry(model, element, section,
                                                     &membrane_geometry,
                                                     error);
                }
                if (status == CCX_OK) {
                    status = ccx_membrane_stiffness(&membrane_geometry,
                                                    &resolved_material,
                                                    stiffness, error);
                }
            } else {
                status = build_solid_geometry(model, element, section,
                                              &solid_geometry, error);
                if (status == CCX_OK) {
                    status = analysis_set_solid_temperature(
                        model, element, temperature_total, &solid_geometry,
                        error);
                }
                if (status == CCX_OK) {
                    status = ccx_solid_stiffness(&solid_geometry, material,
                                                 stiffness, error);
                }
            }
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (ccx_model_has_transforms(model) &&
            info->category != CCX_CATEGORY_MASS &&
            info->category != CCX_CATEGORY_DCOUP &&
            info->category != CCX_CATEGORY_DASHPOT) {
            analysis_rotate_element_matrix(model, element, dof_per_node,
                                           stiffness, local_dof_count);
        }
        status = assemble_element_stiffness(stiffness, local_dof_count,
                                            global_dof, free_index, expansions,
                                            &entries, &entry_count,
                                            &entry_capacity, diagonal, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        apply_constant_displacement_rhs(
            stiffness, local_dof_count, global_dof, free_index, expansions,
            constant, rhs);
    }
    for (i = 0; i < free_count; ++i) {
        if (fabs(diagonal[i]) > max_diagonal) {
            max_diagonal = fabs(diagonal[i]);
        }
    }
    diag_limit = max_diagonal * 1.0e-14;
    if (max_diagonal == 0.0) {
        diag_limit = 0.0;
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (free_index[i] != CCX_INDEX_NONE &&
            fabs(diagonal[free_index[i]]) <= diag_limit) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "悬空自由度：节点 %" PRId64 " 的第 %d 自由度",
                          model->nodes[i / 6].id,
                          (int)(i % 6) + 1);
            status = error->code;
            goto cleanup;
        }
    }

    for (i = 0; i < (size_t)model->load_count; ++i) {
        ccx_int dof = model->loads[i].node_index * 6 +
                      (ccx_int)(model->loads[i].dof - 1);
        double local_value[1];
        ccx_int local_dof[1];
        local_value[0] = model->loads[i].value;
        local_dof[0] = dof;
        scatter_load_vector(local_value, local_dof, 1, external, rhs,
                            free_index, expansions, error);
        scatter_load_vector(local_value, local_dof, 1, NULL, rhs_mechanical,
                            free_index, expansions, error);
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];
        double pressure_value = dload->magnitude;
        CcxMaterial dload_material;
        const CcxMaterial *load_material = NULL;
        element = &model->elements[dload->element_index];
        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        section = NULL;
        material = NULL;
        if (info->category != CCX_CATEGORY_MASS) {
            section = &model->sections[element->section_index];
            material = &model->materials[section->material_index];
        }
        load_material = material;
        if (material != NULL && material->density_temperature_dependent &&
            (dload->kind == CCX_DLOAD_CENTRIF ||
             dload->kind == CCX_DLOAD_GRAVITY)) {
            status = analysis_resolve_element_material(
                model, element, material, temperature_total, &dload_material,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            load_material = &dload_material;
        }
        local_dof_count = element->node_count * info->dof_per_node;
        element_global_dofs(element, global_dof);
        memset(local_load, 0,
               (size_t)local_dof_count * sizeof(*local_load));
        status = CCX_OK;
        if (dload->pressure_node_index >= 0) {
            ccx_int pnode = dload->pressure_node_index;
            double prescribed = 0.0;
            ccx_int amplitude = -1;

            if (pnode < 0 || pnode >= model->node_count ||
                !ccx_model_constraint_value(model, pnode, 2, &prescribed,
                                            &amplitude)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*DLOAD P?NP 引用的节点缺少第 2 自由度约束");
                status = error->code;
                goto cleanup;
            }
            pressure_value = prescribed;
        }
        if (dload->kind == CCX_DLOAD_PRESSURE) {
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            if (status == CCX_OK) {
                status = ccx_solid_pressure_load(&solid_geometry, dload->face,
                                                 pressure_value, local_load,
                                                 error);
            }
        } else if (dload->kind == CCX_DLOAD_SHELL_PRESSURE) {
            status = build_shell_geometry(model, element, section,
                                          &shell_geometry, error);
            if (status == CCX_OK) {
                status = ccx_shell_pressure_load(&shell_geometry,
                                                 pressure_value, local_load,
                                                 error);
            }
        } else if (dload->kind == CCX_DLOAD_BEAM_PRESSURE) {
            status = build_beam_geometry(model, element, section,
                                         &beam_geometry, error);
            if (status == CCX_OK) {
                status = ccx_beam_distributed_load_section(
                    element->type, &beam_geometry, section, dload->face,
                    pressure_value, local_load, error);
            }
        } else if (dload->kind == CCX_DLOAD_CENTRIF) {
            double coordinates[CCX_MAX_ELEMENT_NODES][3];
            element_coordinates(model, element, coordinates);
            if (info->category == CCX_CATEGORY_MASS) {
                status = ccx_mass_centrifugal_load(
                    element, (const double (*)[3])coordinates,
                    dload->omega_squared, dload->center, dload->axis,
                    local_load, error);
            } else if (info->category == CCX_CATEGORY_TRUSS) {
                if (element->type == CCX_ELEMENT_T2D2 ||
                    element->type == CCX_ELEMENT_T3D3) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "T2D2/T3D3 桁架不支持离心载荷：%" PRId64,
                                  element->id);
                    status = error->code;
                } else {
                    status = ccx_truss_geometry(
                        model->nodes[element->node_index[0]].xyz,
                        model->nodes[element->node_index[1]].xyz,
                        &truss_geometry, error);
                    if (status == CCX_OK) {
                        status = ccx_truss_centrifugal_load(
                            (const double (*)[3])coordinates, &truss_geometry,
                            load_material, section->area,
                            dload->omega_squared, dload->center, dload->axis,
                            local_load, error);
                    }
                }
            } else if (info->category == CCX_CATEGORY_BEAM) {
                status = build_beam_geometry(model, element, section,
                                             &beam_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_beam_centrifugal_load(
                        element->type, &beam_geometry, section,
                        (const double (*)[3])coordinates,
                        load_material->density,
                        dload->omega_squared, dload->center, dload->axis,
                        local_load, error);
                }
            } else if (info->category == CCX_CATEGORY_SHELL) {
                status = build_shell_geometry(model, element, section,
                                              &shell_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_shell_centrifugal_load(
                        &shell_geometry, load_material->density,
                        dload->omega_squared, dload->center, dload->axis,
                        local_load, error);
                }
            } else if (info->category == CCX_CATEGORY_MEMBRANE) {
                status = build_membrane_geometry(model, element, section,
                                                 &membrane_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_membrane_centrifugal_load(
                        &membrane_geometry, load_material->density,
                        dload->omega_squared, dload->center, dload->axis,
                        local_load, error);
                }
            } else {
                status = build_solid_geometry(model, element, section,
                                              &solid_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_solid_centrifugal_load(
                        &solid_geometry, load_material->density,
                        dload->omega_squared, dload->center, dload->axis,
                        local_load, error);
                }
            }
        } else if (info->category == CCX_CATEGORY_MASS) {
            status = ccx_mass_gravity_load(
                element, dload->magnitude, dload->direction, local_load,
                error);
        } else if (info->category == CCX_CATEGORY_TRUSS) {
            if (element->type == CCX_ELEMENT_T3D3) {
                int node;
                int axis;
                double acceleration[3];

                for (node = 0; node < 3; ++node) {
                    for (axis = 0; axis < 3; ++axis) {
                        truss3_coordinates[node][axis] =
                            model->nodes[element->node_index[node]].xyz[axis];
                    }
                }
                for (axis = 0; axis < 3; ++axis) {
                    acceleration[axis] =
                        dload->magnitude * dload->direction[axis];
                }
                status = ccx_truss_3d_body_load(
                    (const double (*)[3])truss3_coordinates,
                    load_material->density, acceleration,
                    section->area, local_load, error);
            } else {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "该桁架单元不支持重力体力载荷：%" PRId64,
                              element->id);
                status = error->code;
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            double acceleration[3];
            status = build_beam_geometry(model, element, section,
                                         &beam_geometry, error);
            for (a = 0; a < 3 && status == CCX_OK; ++a) {
                acceleration[a] = dload->magnitude * dload->direction[a];
            }
            if (status == CCX_OK) {
                status = ccx_beam_gravity_load(
                    element->type, &beam_geometry, section,
                    load_material->density,
                    acceleration, local_load, error);
            }
        } else if (info->category == CCX_CATEGORY_SHELL) {
            double acceleration[3];
            status = build_shell_geometry(model, element, section,
                                          &shell_geometry, error);
            for (a = 0; a < 3 && status == CCX_OK; ++a) {
                acceleration[a] = dload->magnitude * dload->direction[a];
            }
            if (status == CCX_OK) {
                status = ccx_shell_gravity_load(
                    &shell_geometry, load_material->density, acceleration,
                    local_load, error);
            }
        } else if (info->category == CCX_CATEGORY_MEMBRANE) {
            double acceleration[3];
            status = build_membrane_geometry(model, element, section,
                                             &membrane_geometry, error);
            for (a = 0; a < 3 && status == CCX_OK; ++a) {
                acceleration[a] = dload->magnitude * dload->direction[a];
            }
            if (status == CCX_OK) {
                status = ccx_membrane_gravity_load(
                    &membrane_geometry, load_material->density, acceleration,
                    local_load, error);
            }
        } else {
            double acceleration[3];
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            for (a = 0; a < 3 && status == CCX_OK; ++a) {
                acceleration[a] = dload->magnitude * dload->direction[a];
            }
            if (status == CCX_OK) {
                status = ccx_solid_body_load(&solid_geometry,
                                             load_material->density,
                                             acceleration, local_load, error);
            }
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (info->category == CCX_CATEGORY_MASS) {
            for (a = 0; a < local_dof_count; ++a) {
                if (!active[global_dof[a]]) {
                    local_load[a] = 0.0;
                }
            }
        }
        if (ccx_model_has_transforms(model) && local_dof_count > 0) {
            analysis_rotate_element_vector_to_local(
                model, element, info->dof_per_node, local_load,
                local_dof_count);
        }
        scatter_load_vector(local_load, global_dof, local_dof_count,
                            external, rhs, free_index, expansions, error);
        scatter_load_vector(local_load, global_dof, local_dof_count, NULL,
                            rhs_mechanical, free_index, expansions, error);
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        any_temperature = 0;
        for (a = 0; a < element->node_count; ++a) {
            nodal_temperature[a] = temperature_change[element->node_index[a]];
            if (nodal_temperature[a] != 0.0) {
                any_temperature = 1;
            }
        }
        if (!any_temperature) {
            continue;
        }
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT ||
            info->category == CCX_CATEGORY_MASS) {
            continue;
        }
        if (info->category != CCX_CATEGORY_SOLID &&
            info->category != CCX_CATEGORY_TRUSS &&
            info->category != CCX_CATEGORY_BEAM &&
            info->category != CCX_CATEGORY_SHELL &&
            info->category != CCX_CATEGORY_MEMBRANE) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "温度载荷只支持实体、桁架、梁、壳和薄膜单元");
            status = error->code;
            goto cleanup;
        }
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
        local_dof_count = element->node_count * info->dof_per_node;
        element_global_dofs(element, global_dof);
        memset(local_load, 0,
               (size_t)local_dof_count * sizeof(*local_load));
        if (info->category == CCX_CATEGORY_SOLID) {
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            if (status == CCX_OK) {
                status = analysis_set_solid_temperature(
                    model, element, temperature_total, &solid_geometry,
                    error);
            }
            if (status == CCX_OK) {
                status = ccx_solid_thermal_load(&solid_geometry, material,
                                                nodal_temperature, local_load,
                                                error);
            }
        } else if (info->category == CCX_CATEGORY_TRUSS) {
            if (element->type == CCX_ELEMENT_T2D2 ||
                element->type == CCX_ELEMENT_T3D3) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "T2D2/T3D3 桁架不支持温度载荷：%" PRId64,
                              element->id);
                status = error->code;
                goto cleanup;
            }
            status = analysis_resolve_element_material(
                model, element, material, temperature_total,
                &resolved_material, error);
            if (status == CCX_OK) {
                status = ccx_truss_geometry(
                    model->nodes[element->node_index[0]].xyz,
                    model->nodes[element->node_index[1]].xyz,
                    &truss_geometry, error);
            }
            if (status == CCX_OK) {
                status = ccx_truss_thermal_load(
                    &truss_geometry, &resolved_material, section->area,
                    nodal_temperature, local_load, error);
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            status = analysis_resolve_element_material(
                model, element, material, temperature_total,
                &resolved_material, error);
            if (status == CCX_OK) {
                status = build_beam_geometry(model, element, section,
                                             &beam_geometry, error);
            }
            if (status == CCX_OK) {
                status = ccx_beam_thermal_load(
                    element->type, &beam_geometry, section,
                    &resolved_material,
                    nodal_temperature, local_load, error);
            }
        } else if (info->category == CCX_CATEGORY_MEMBRANE) {
            status = analysis_resolve_element_material(
                model, element, material, temperature_total,
                &resolved_material, error);
            if (status == CCX_OK) {
                status = build_membrane_geometry(model, element, section,
                                                 &membrane_geometry, error);
            }
            if (status == CCX_OK) {
                status = ccx_membrane_thermal_load(
                    &membrane_geometry, &resolved_material, nodal_temperature,
                    local_load, error);
            }
        } else {
            status = analysis_resolve_element_material(
                model, element, material, temperature_total,
                &resolved_material, error);
            if (status == CCX_OK) {
                status = build_shell_geometry_temperature(
                    model, element, section, temperature_total,
                    &shell_geometry, error);
            }
            if (status == CCX_OK) {
                status = ccx_shell_thermal_load(
                    &shell_geometry, &resolved_material, nodal_temperature,
                    local_load, error);
            }
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (ccx_model_has_transforms(model) && local_dof_count > 0) {
            analysis_rotate_element_vector_to_local(
                model, element, info->dof_per_node, local_load,
                local_dof_count);
        }
        scatter_load_vector(local_load, global_dof, local_dof_count,
                            NULL, rhs, free_index, expansions, error);
    }
    if (model->initial_plastic_strain_count > 0) {
        for (i = 0; i < (size_t)model->element_count; ++i) {
            element = &model->elements[i];
            if (element->removed) {
                continue;
            }
            info = ccx_element_type_info(element->type);
            if (info->category != CCX_CATEGORY_SOLID) {
                continue;
            }
            if (info->integration_point_count <= 0 ||
                info->integration_point_count > 27) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "初始塑性应变实体单元积分点数量无效：%"
                              PRId64,
                              element->id);
                status = error->code;
                goto cleanup;
            }
            status = ccx_model_element_initial_plastic_strain(
                model, (ccx_int)i, info->integration_point_count,
                initial_plastic_strain, &has_initial_plastic_strain);
            if (status != CCX_OK) {
                ccx_error_set(error, status, 0,
                              "读取单元初始塑性应变失败：%" PRId64,
                              element->id);
                status = error->code;
                goto cleanup;
            }
            if (!has_initial_plastic_strain) {
                continue;
            }
            section = &model->sections[element->section_index];
            material = &model->materials[section->material_index];
            local_dof_count = element->node_count * info->dof_per_node;
            element_global_dofs(element, global_dof);
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            if (status == CCX_OK) {
                status = analysis_set_solid_temperature(
                    model, element, temperature_total, &solid_geometry,
                    error);
            }
            if (status == CCX_OK) {
                status = ccx_solid_initial_strain_load(
                    &solid_geometry, material, initial_plastic_strain,
                    local_load, error);
            }
            if (status != CCX_OK) {
                goto cleanup;
            }
            if (ccx_model_has_transforms(model) && local_dof_count > 0) {
                analysis_rotate_element_vector_to_local(
                    model, element, info->dof_per_node, local_load,
                    local_dof_count);
            }
            scatter_load_vector(local_load, global_dof, local_dof_count,
                                NULL, rhs, free_index, expansions, error);
        }
    }
    if (model->initial_stress_count > 0) {
        for (i = 0; i < (size_t)model->element_count; ++i) {
            element = &model->elements[i];
            if (element->removed) {
                continue;
            }
            info = ccx_element_type_info(element->type);
            if (info->category != CCX_CATEGORY_SOLID) {
                continue;
            }
            if (info->integration_point_count <= 0 ||
                info->integration_point_count > 27) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "初始应力实体单元积分点数量无效：%" PRId64,
                              element->id);
                status = error->code;
                goto cleanup;
            }
            status = ccx_model_element_initial_stress(
                model, (ccx_int)i, info->integration_point_count,
                initial_stress, &has_initial_stress);
            if (status != CCX_OK) {
                ccx_error_set(error, status, 0,
                              "读取单元初始应力失败：%" PRId64,
                              element->id);
                status = error->code;
                goto cleanup;
            }
            if (!has_initial_stress) {
                continue;
            }
            section = &model->sections[element->section_index];
            local_dof_count = element->node_count * info->dof_per_node;
            element_global_dofs(element, global_dof);
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            if (status == CCX_OK) {
                status = ccx_solid_initial_stress_load(
                    &solid_geometry, initial_stress, local_load, error);
            }
            if (status != CCX_OK) {
                goto cleanup;
            }
            if (ccx_model_has_transforms(model) && local_dof_count > 0) {
                analysis_rotate_element_vector_to_local(
                    model, element, info->dof_per_node, local_load,
                    local_dof_count);
            }
            scatter_load_vector(local_load, global_dof, local_dof_count,
                                NULL, rhs, free_index, expansions, error);
        }
    }

    memset(&solver_info, 0, sizeof(solver_info));
    if (free_count > 0) {
        status = ccx_solver_spooles_solve((ccx_int)free_count, entries,
                                          entry_count, rhs,
                                          free_size_solution, &solver_info,
                                          error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (free_index[i] != CCX_INDEX_NONE) {
            global_solution[i] = free_size_solution[free_index[i]];
        } else if (dep_equation[i] != -1) {
            double value = constant[i];
            for (j = 0; j < (size_t)expansions[i].count; ++j) {
                value += expansions[i].terms[j].coefficient *
                         free_size_solution[expansions[i].terms[j].index];
            }
            global_solution[i] = value;
        } else if (fixed[i]) {
            global_solution[i] = prescribed_value[i];
        }
    }
    result->free_dof_count = (ccx_int)free_count;
    result->displacements = (double *)calloc(node_dof_count > 0 ? node_dof_count : 1,
                                              sizeof(*result->displacements));
    result->rotations = (double *)calloc(node_dof_count > 0 ? node_dof_count : 1,
                                         sizeof(*result->rotations));
    result->reactions = (double *)calloc(node_dof_count > 0 ? node_dof_count : 1,
                                         sizeof(*result->reactions));
    result->internal_forces =
        (double *)calloc(node_dof_count > 0 ? node_dof_count : 1,
                         sizeof(*result->internal_forces));
    result->reaction_moments =
        (double *)calloc(node_dof_count > 0 ? node_dof_count : 1,
                         sizeof(*result->reaction_moments));
    result->nodal_stress = (double *)calloc((size_t)model->node_count * 6,
                                            sizeof(*result->nodal_stress));
    result->nodal_strain = (double *)calloc((size_t)model->node_count * 6,
                                            sizeof(*result->nodal_strain));
    result->nodal_mechanical_strain = (double *)calloc(
        (size_t)model->node_count * 6, sizeof(*result->nodal_mechanical_strain));
    result->nodal_energy_density = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*result->nodal_energy_density));
    result->element_axial_stress =
        (double *)calloc((size_t)model->element_count,
                         sizeof(*result->element_axial_stress));
    result->element_axial_force =
        (double *)calloc((size_t)model->element_count,
                         sizeof(*result->element_axial_force));
    result->element_ip_offset =
        (ccx_int *)calloc((size_t)model->element_count + 1,
                          sizeof(*result->element_ip_offset));
    result->element_ip_count =
        (int *)calloc((size_t)model->element_count,
                      sizeof(*result->element_ip_count));
    if (result->displacements == NULL || result->rotations == NULL ||
        result->reactions == NULL || result->internal_forces == NULL ||
        result->reaction_moments == NULL ||
        result->nodal_stress == NULL || result->nodal_strain == NULL ||
        result->nodal_mechanical_strain == NULL ||
        result->nodal_energy_density == NULL ||
        result->element_axial_stress == NULL ||
        result->element_axial_force == NULL ||
        result->element_ip_offset == NULL ||
        result->element_ip_count == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配静力结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        if (element->removed) {
            ip_count = 0;
            result->element_ip_offset[i] = (ccx_int)total_ip;
            result->element_ip_count[i] = ip_count;
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info->category == CCX_CATEGORY_TRUSS) {
            ip_count = info->integration_point_count > 0
                           ? info->integration_point_count
                           : 1;
        } else if (info->category == CCX_CATEGORY_BEAM) {
            ip_count = 1;
        } else if (info->category == CCX_CATEGORY_SHELL) {
            if (element->section_index < 0 ||
                element->section_index >= model->section_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "壳单元截面索引无效");
                status = error->code;
                goto cleanup;
            }
            section = &model->sections[element->section_index];
            status = ccx_shell_result_point_count(element->type, section,
                                                  &ip_count, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        } else if (info->category == CCX_CATEGORY_SOLID ||
                   info->category == CCX_CATEGORY_MEMBRANE) {
            ip_count = info->integration_point_count;
        } else {
            ip_count = 0;
        }
        result->element_ip_offset[i] = (ccx_int)total_ip;
        result->element_ip_count[i] = ip_count;
        total_ip += (size_t)ip_count;
    }
    result->element_ip_offset[model->element_count] = (ccx_int)total_ip;
    {
        size_t alloc_ip = total_ip > 0 ? total_ip : 1;
        result->element_stress =
            (double *)calloc(alloc_ip * 6, sizeof(*result->element_stress));
        result->element_strain =
            (double *)calloc(alloc_ip * 6, sizeof(*result->element_strain));
        result->element_mechanical_strain = (double *)calloc(
            alloc_ip * 6, sizeof(*result->element_mechanical_strain));
        if (ccx_model_has_composite_shell_section(model)) {
            result->element_local_stress = (double *)calloc(
                alloc_ip * 6, sizeof(*result->element_local_stress));
            result->element_local_strain = (double *)calloc(
                alloc_ip * 6, sizeof(*result->element_local_strain));
            result->element_local_mechanical_strain = (double *)calloc(
                alloc_ip * 6,
                sizeof(*result->element_local_mechanical_strain));
            result->element_ip_layer = (ccx_int *)calloc(
                alloc_ip, sizeof(*result->element_ip_layer));
            result->element_ip_z = (double *)calloc(
                alloc_ip, sizeof(*result->element_ip_z));
        }
        result->element_energy_density = (double *)calloc(
            alloc_ip, sizeof(*result->element_energy_density));
        result->element_internal_energy = (double *)calloc(
            (size_t)model->element_count > 0 ? (size_t)model->element_count
                                             : 1,
            sizeof(*result->element_internal_energy));
        result->element_volume = (double *)calloc(
            (size_t)model->element_count > 0 ? (size_t)model->element_count
                                             : 1,
            sizeof(*result->element_volume));
    }
    if (result->element_stress == NULL || result->element_strain == NULL ||
        result->element_mechanical_strain == NULL ||
        result->element_energy_density == NULL ||
        result->element_internal_energy == NULL ||
        result->element_volume == NULL ||
        (ccx_model_has_composite_shell_section(model) &&
         (result->element_local_stress == NULL ||
          result->element_local_strain == NULL ||
          result->element_local_mechanical_strain == NULL ||
          result->element_ip_layer == NULL ||
          result->element_ip_z == NULL))) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配单元积分点结果数组失败");
        status = error->code;
        goto cleanup;
    }
    if (result->element_ip_layer != NULL) {
        for (i = 0; i < (total_ip > 0 ? total_ip : 1); ++i) {
            result->element_ip_layer[i] = -1;
        }
    }
    if (ccx_model_has_transforms(model)) {
        analysis_rotate_node_values_local_to_global(
            model, external, (size_t)model->node_count, 6, 0);
    }
    for (i = 0; i < global_dof_count; ++i) {
        reaction_global[i] = -external[i];
    }
    if (ccx_model_has_transforms(model)) {
        analysis_rotate_node_values_local_to_global(
            model, global_solution, (size_t)model->node_count, 6, 0);
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            result->displacements[i * 3 + j] = global_solution[i * 6 + j];
            result->rotations[i * 3 + j] = global_solution[i * 6 + 3 + j];
        }
    }

    status = analysis_collect_linear_results(
        model, global_solution, temperature_change, temperature_total,
        reaction_global, free_internal, free_index, expansions,
        ccx_model_has_transforms(model) ? 1 : 0,
        spec->el_file_section_forces && spec->el_file_s, result, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            result->reactions[i * 3 + j] = reaction_global[i * 6 + j];
            result->internal_forces[i * 3 + j] =
                reaction_global[i * 6 + j] + external[i * 6 + j];
            result->reaction_moments[i * 3 + j] =
                reaction_global[i * 6 + 3 + j];
        }
    }
    if (model->mpc_definition_count > 0) {
        apply_meanrot_axis_force(model, result);
    }
    if (model->pretension.defined) {
        ccx_int ref = model->pretension.ref_node_index;
        ccx_int dep = model->pretension.first_dependent_node_index;
        int dof = model->pretension.first_normal_dof;

        if (ref >= 0 && ref < model->node_count && dep >= 0 &&
            dep < model->node_count && dof >= 1 && dof <= 3 &&
            fabs(model->pretension.first_dependent_coefficient) > 1.0e-300 &&
            isfinite(model->pretension.first_dependent_coefficient) &&
            isfinite(model->pretension.reference_coefficient)) {
            result->internal_forces[ref * 3] +=
                -(model->pretension.reference_coefficient /
                  model->pretension.first_dependent_coefficient) *
                result->internal_forces[dep * 3 + (ccx_int)(dof - 1)];
        }
    }
    result->max_free_residual = 0.0;
    result->is_nonlinear = 0;
    result->increment_count = 1;
    result->iteration_count = 0;
    result->final_load_factor = 1.0;
    for (i = 0; i < free_count; ++i) {
        double residual = free_internal[i] - rhs_mechanical[i];
        if (fabs(residual) > result->max_free_residual) {
            result->max_free_residual = fabs(residual);
        }
    }
    status = CCX_OK;

cleanup:
    free(local_load);
    free(stiffness);
    free(entries);
    free(reaction_global);
    free(free_internal);
    free(external);
    free(global_solution);
    free(free_size_solution);
    free(rhs);
    free(rhs_mechanical);
    free(constant);
    free(prescribed_value);
    free(diagonal);
    if (expansions != NULL) {
        for (i = 0; i < global_dof_count; ++i) {
            free(expansions[i].terms);
        }
        free(expansions);
    }
    free(state);
    free(dep_equation);
    free(free_index);
    free(fixed);
    free(active);
    free(temperature_change);
    free(temperature_total);
    if (status != CCX_OK) {
        ccx_static_result_free(result);
    }
    return status;
}

/*
 * 把一个自由方程向量通过约束和多点约束消元展开为整体自由度向量。
 * free_vector：长度 free_count 的自由向量；free_index、expansions：
 * 自由度映射；global_dof_count：整体自由度数；global_vector：输出向量。
 */
void expand_free_vector(const double *free_vector,
                               const ccx_int *free_index,
                               const CcxDofExpansion *expansions,
                               size_t global_dof_count,
                               double *global_vector)
{
    size_t i;
    size_t j;

    for (i = 0; i < global_dof_count; ++i) {
        if (free_index[i] != CCX_INDEX_NONE) {
            global_vector[i] = free_vector[free_index[i]];
        } else if (expansions[i].count > 0) {
            double value = 0.0;
            for (j = 0; j < (size_t)expansions[i].count; ++j) {
                value += expansions[i].terms[j].coefficient *
                         free_vector[expansions[i].terms[j].index];
            }
            global_vector[i] = value;
        } else {
            global_vector[i] = 0.0;
        }
    }
}
