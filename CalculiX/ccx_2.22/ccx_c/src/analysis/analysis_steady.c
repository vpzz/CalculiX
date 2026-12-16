/*
 * 稳态谐响应分析：analysis_steady 源文件。
 * 该模块在 *FREQUENCY,STORAGE=YES 之后按存储的质量归一化特征模态计算
 * *STEADY STATE DYNAMICS 的复频响，支持无阻尼、全局 Rayleigh 与结构阻尼、
 * 以及 *MODAL DAMPING 直接模态阻尼，并输出复位移、复反力及模态参与坐标。
 */

#include "dynamics_internal.h"

/* 频率单位换算使用的圆周率。 */
static const double steady_pi = 3.14159265358979323846;

/*
 * 初始化稳态频响结果结构，全部指针清零。
 * result：待初始化的结果结构，允许为 NULL。
 */
void ccx_steady_state_result_init(CcxSteadyStateResult *result)
{
    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
}

/*
 * 释放稳态频响结果拥有的全部数组并清零。
 * result：待释放的结果结构，允许为 NULL。
 */
void ccx_steady_state_result_free(CcxSteadyStateResult *result)
{
    if (result == NULL) {
        return;
    }
    free(result->frequencies);
    free(result->omegas);
    free(result->modal_factor_real);
    free(result->modal_factor_imag);
    free(result->displacements_real);
    free(result->displacements_imag);
    free(result->reactions_real);
    free(result->reactions_imag);
    ccx_steady_state_result_init(result);
}

/*
 * 判断模型中是否包含阻尼器单元。
 * model：模型。
 * 返回值：存在 DASHPOTA/DASHPOT1/DASHPOT2 时返回 1，否则返回 0。
 */
static int steady_model_has_dashpot(const CcxModel *model)
{
    size_t i;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(model->elements[i].type);
        if (info != NULL && info->category == CCX_CATEGORY_DASHPOT) {
            return 1;
        }
    }
    return 0;
}

/*
 * 清除频率求解副本中的全部输出请求，避免稳态频响输出分量影响特征值求解。
 * spec：待修改的分析请求副本。
 */
static void steady_clear_frequency_outputs(CcxAnalysisSpec *spec)
{
    spec->node_file_u = 0;
    spec->node_file_rot = 0;
    spec->node_file_nt = 0;
    spec->node_file_rf = 0;
    spec->node_file_v = 0;
    spec->node_file_frequency = 1;
    spec->el_file_s = 0;
    spec->el_file_e = 0;
    spec->el_file_peeq = 0;
    spec->el_file_noe = 0;
    spec->el_file_ener = 0;
    spec->el_file_frequency = 1;
    spec->node_print_u = 0;
    spec->node_print_rot = 0;
    spec->node_print_nt = 0;
    spec->node_print_rf = 0;
    spec->node_print_v = 0;
    spec->el_print_s = 0;
    spec->el_print_e = 0;
    spec->el_print_peeq = 0;
    spec->el_print_cent = 0;
    spec->el_print_coord = 0;
    spec->node_print_frequency = 1.0;
    spec->el_print_frequency = 1.0;
    spec->node_print_nset[0] = '\0';
    spec->el_print_elset[0] = '\0';
    spec->contact_file_cdisp = 0;
    spec->contact_file_cstress = 0;
    spec->contact_file_frequency = 0.0;
    spec->contact_file_nset[0] = '\0';
    spec->contact_print_cdis = 0;
    spec->contact_print_cstr = 0;
    spec->contact_print_frequency = 0.0;
    spec->contact_print_slave[0] = '\0';
    spec->contact_print_master[0] = '\0';
}

/*
 * 构造稳态频响所需的最小动力系统：活动/固定自由度掩码、自由方程映射和
 * 按振幅分组的载荷向量，不装配全局刚度/质量矩阵。
 * model：模型；spec：分析请求；system：输出动力系统；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int steady_build_system(const CcxModel *model,
                               const CcxAnalysisSpec *spec,
                               CcxDynamicSystem *system, CcxError *error)
{
    ccx_int global_dof_count = model->node_count * 6;
    size_t global_dof_size = (size_t)global_dof_count;
    size_t i;
    int a;
    int status;

    memset(system, 0, sizeof(*system));
    system->node_count = model->node_count;
    system->global_dof_count = global_dof_count;
    system->rayleigh_alpha = spec->rayleigh_alpha;
    system->rayleigh_beta = spec->rayleigh_beta;
    status = ccx_analysis_build_active_mask(model, &system->active, error);
    if (status != CCX_OK) {
        return status;
    }
    system->fixed = (unsigned char *)calloc(
        global_dof_size > 0 ? global_dof_size : 1, sizeof(*system->fixed));
    if (system->fixed == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配稳态频响固定自由度掩码失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        ccx_int node = model->constraints[i].node_index;
        for (a = 0; a < 6; ++a) {
            if ((model->constraints[i].dof_mask &
                 (1U << (unsigned int)a)) != 0) {
                system->fixed[(size_t)node * 6 + (size_t)a] = 1;
            }
        }
    }
    status = dyn_build_dof_map(model, system->active, system->fixed,
                               &system->free_index, &system->expansions,
                               &system->free_count, error);
    if (status != CCX_OK) {
        return status;
    }
    status = dyn_build_load_set(model, system, &system->loads, error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;
}

/*
 * 把整体外载荷向量投影到各阶质量归一化模态，得到广义力 phi_i^T F。
 * modes：模态结果；external：长度 global_dof_count 的整体外载荷；
 * mode_count：模态数；global_dof_count：整体自由度数；forces：输出广义力。
 */
static void steady_project_forces(const CcxEigenResult *modes,
                                  const double *external, ccx_int mode_count,
                                  size_t global_dof_count, double *forces)
{
    ccx_int mode;
    size_t d;

    for (mode = 0; mode < mode_count; ++mode) {
        const double *shape =
            &modes->mode_shapes[(size_t)mode * global_dof_count];
        double sum = 0.0;

        for (d = 0; d < global_dof_count; ++d) {
            sum += shape[d] * external[d];
        }
        forces[mode] = sum;
    }
}

/*
 * 按旧程序规则构造频率采样点（内部 rad/time）：起始频率、频率范围内的
 * 各阶不重复特征频率、终止频率为固定点，固定点之间按 ndata 和 bias 插值。
 * modes：特征模态结果；lower、upper：频率范围（cycles/time）；
 * points：每段数据点数 n；bias：偏置；frequencies：输出 rad/time 数组；
 * count：输出频率点数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int steady_build_frequency_list(const CcxEigenResult *modes,
                                       double lower, double upper,
                                       ccx_int points, double bias,
                                       double **frequencies, ccx_int *count,
                                       CcxError *error)
{
    double fmin = 2.0 * steady_pi * lower;
    double fmax = 2.0 * steady_pi * upper;
    double *result = NULL;
    double *sorted = NULL;
    size_t max_count;
    size_t total = 0;
    ccx_int mode;
    ccx_int j;
    double previous = 0.0;
    int have_previous = 0;

    if (points < 2 || !isfinite(bias) || bias < 1.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "稳态频响频率点数和 bias 无效");
        return error->code;
    }
    if (fabs(fmax - fmin) < 1.0e-10) {
        result = (double *)malloc(sizeof(*result));
        if (result == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配稳态频响频率数组失败");
            return error->code;
        }
        result[0] = fmin;
        *frequencies = result;
        *count = 1;
        return CCX_OK;
    }
    sorted = (double *)malloc(
        ((size_t)modes->mode_count > 0 ? (size_t)modes->mode_count : 1) *
        sizeof(*sorted));
    if (sorted == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响特征频率排序数组失败");
        return error->code;
    }
    for (mode = 0; mode < modes->mode_count; ++mode) {
        double lambda = modes->eigenvalues[mode];
        if (!isfinite(lambda) || lambda < 0.0) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响收到无效特征值");
            free(sorted);
            return error->code;
        }
        sorted[mode] = sqrt(lambda);
    }
    for (mode = 1; mode < modes->mode_count; ++mode) {
        double key = sorted[mode];
        ccx_int i = mode;

        while (i > 0 && sorted[i - 1] > key) {
            sorted[i] = sorted[i - 1];
            --i;
        }
        sorted[i] = key;
    }
    if ((size_t)modes->mode_count >
        (SIZE_MAX - (size_t)points) / (size_t)(points - 1)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "稳态频响频率点数量溢出");
        free(sorted);
        return error->code;
    }
    max_count = (size_t)modes->mode_count * (size_t)(points - 1) +
                (size_t)points;
    if (max_count > SIZE_MAX / sizeof(*result)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "稳态频响频率点数组过大");
        free(sorted);
        return error->code;
    }
    result = (double *)malloc(max_count * sizeof(*result));
    if (result == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响频率点数组失败");
        free(sorted);
        return error->code;
    }
    result[0] = fmin;
    for (mode = 0; mode < modes->mode_count; ++mode) {
        double e = sorted[mode];
        double start;

        if (have_previous && fabs(e - previous) < 1.0e-5) {
            continue;
        }
        previous = e;
        have_previous = 1;
        if (e < fmin) {
            continue;
        }
        if (e > fmax) {
            break;
        }
        start = result[total];
        for (j = 1; j < points; ++j) {
            double y = -1.0 + 2.0 * (double)j / (double)(points - 1);

            if (fabs(y) < 1.0e-10) {
                result[total + (size_t)j] = (start + e) / 2.0;
            } else {
                result[total + (size_t)j] =
                    (start + e) / 2.0 +
                    (e - start) * pow(fabs(y), 1.0 / bias) * y /
                        (2.0 * fabs(y));
            }
        }
        total += (size_t)(points - 1);
    }
    {
        double start = result[total];

        for (j = 1; j < points; ++j) {
            double y = -1.0 + 2.0 * (double)j / (double)(points - 1);

            if (fabs(y) < 1.0e-10) {
                result[total + (size_t)j] = (start + fmax) / 2.0;
            } else {
                result[total + (size_t)j] =
                    (start + fmax) / 2.0 +
                    (fmax - start) * pow(fabs(y), 1.0 / bias) * y /
                        (2.0 * fabs(y));
            }
        }
        total += (size_t)points;
    }
    free(sorted);
    *frequencies = result;
    *count = (ccx_int)total;
    return CCX_OK;
}

/*
 * 按 *MODAL DAMPING、全局 *DAMPING 和模态频率计算各阶模态的粘性阻尼系数
 * fric_i = 2*zeta_i*omega_i（Rayleigh 时为 alpha + beta*lambda_i）以及
 * 结构阻尼虚部项 structural_i = eta*lambda_i（刚体模态为 0）。
 * spec：分析请求；modes：特征模态结果；fric：输出长度 mode_count 的粘性
 * 阻尼系数；structural：输出长度 mode_count 的结构阻尼虚部项；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int steady_build_damping(const CcxAnalysisSpec *spec,
                                const CcxEigenResult *modes, double *fric,
                                double *structural, CcxError *error)
{
    ccx_int mode;
    double eta = spec->modal_damping_defined ? 0.0
                                             : spec->structural_damping;

    if (spec->modal_damping_defined) {
        if (spec->modal_damping_rayleigh) {
            double alpha = spec->modal_damping_alpha;
            double beta = spec->modal_damping_beta;

            for (mode = 0; mode < modes->mode_count; ++mode) {
                double lambda = modes->eigenvalues[mode];
                double omega = sqrt(lambda);

                fric[mode] = (omega > 1.0e-10)
                                 ? (alpha + beta * lambda)
                                 : 0.0;
            }
        } else {
            double *zeta = (double *)calloc(
                (size_t)modes->mode_count > 0 ? (size_t)modes->mode_count : 1,
                sizeof(*zeta));
            ccx_int range_index;

            if (zeta == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配稳态频响模态阻尼比数组失败");
                return error->code;
            }
            for (range_index = 0;
                 range_index < spec->modal_damping_range_count;
                 ++range_index) {
                const CcxModalDampingRange *range =
                    &spec->modal_damping_ranges[range_index];
                ccx_int index;

                if (range->high_mode > modes->mode_count) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "*MODAL DAMPING 模态号 %" PRId64
                                  " 超过存储模态数量 %" PRId64,
                                  range->high_mode, modes->mode_count);
                    free(zeta);
                    return error->code;
                }
                for (index = range->low_mode; index <= range->high_mode;
                     ++index) {
                    zeta[index - 1] = range->zeta;
                }
            }
            for (mode = 0; mode < modes->mode_count; ++mode) {
                double omega = sqrt(modes->eigenvalues[mode]);
                fric[mode] =
                    (omega > 1.0e-10) ? 2.0 * omega * zeta[mode] : 0.0;
            }
            free(zeta);
        }
    } else {
        double alpha = spec->rayleigh_alpha;
        double beta = spec->rayleigh_beta;

        for (mode = 0; mode < modes->mode_count; ++mode) {
            double lambda = modes->eigenvalues[mode];
            double omega = sqrt(lambda);

            fric[mode] =
                (omega > 1.0e-10) ? (alpha + beta * lambda) : 0.0;
        }
    }
    for (mode = 0; mode < modes->mode_count; ++mode) {
        double lambda = modes->eigenvalues[mode];
        double omega = sqrt(lambda);
        double eta_term = (omega > 1.0e-10) ? eta * lambda : 0.0;

        structural[mode] = eta_term;
        if (!isfinite(fric[mode]) || fric[mode] < 0.0 ||
            !isfinite(eta_term) || eta_term < 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响模态阻尼系数无效");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 用单元弹性刚度矩阵乘位移向量，累加到整体节点内力数组（不包含外载、
 * 质量和阻尼项）。
 * model：模型；displacement：长度 6*node_count 的整体位移；
 * reaction：长度 6*node_count 的输出内力累加数组；stiffness：局部刚度
 * 缓存，至少 CCX_MAX_ELEMENT_DOFS^2 个元素；global_dof：局部自由度缓存；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int steady_add_internal_force(const CcxModel *model,
                                     const double *displacement,
                                     double *reaction, double *stiffness,
                                     ccx_int *global_dof, CcxError *error)
{
    size_t element_index;

    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int local_count;
        double local_displacement[CCX_MAX_ELEMENT_DOFS];
        double local_force[CCX_MAX_ELEMENT_DOFS];
        int a;
        int b;
        int status;

        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            return error->code;
        }
        local_count = element->node_count * info->dof_per_node;
        status = dyn_element_local_matrices(model, element, stiffness, NULL,
                                            NULL, error);
        if (status != CCX_OK) {
            return status;
        }
        dyn_element_global_dofs(element, global_dof);
        for (a = 0; a < local_count; ++a) {
            local_displacement[a] = displacement[global_dof[a]];
        }
        for (a = 0; a < local_count; ++a) {
            double sum = 0.0;

            for (b = 0; b < local_count; ++b) {
                sum += stiffness[(size_t)a * (size_t)local_count +
                                 (size_t)b] *
                       local_displacement[b];
            }
            local_force[a] = sum;
        }
        for (a = 0; a < local_count; ++a) {
            reaction[global_dof[a]] += local_force[a];
        }
    }
    return CCX_OK;
}

/*
 * 执行稳态谐响应分析：先求解并存储前一频率步的特征模态，按旧程序规则
 * 构造频率采样点，对每个频率点求复模态坐标
 * q_i = (phi_i^T F) / (lambda_i*(1+i*eta) - omega^2
 *                      + i*omega*(alpha + beta*lambda_i))，
 * 叠加得到节点复位移，并由单元弹性刚度内力和外载得到复反力。
 * model：已解析模型；spec：分析请求；result：输出稳态频响结果；
 * modes：输出前一频率步的特征模态结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_analyze_steady_state(const CcxModel *model,
                             const CcxAnalysisSpec *spec,
                             CcxSteadyStateResult *result,
                             CcxEigenResult *modes, CcxError *error)
{
    CcxDynamicSystem system;
    CcxAnalysisSpec frequency_spec;
    CcxModel frequency_model;
    double *frequencies_rad = NULL;
    ccx_int frequency_count = 0;
    double *fric = NULL;
    double *structural = NULL;
    double *load_global = NULL;
    double *forces = NULL;
    double *stiffness = NULL;
    ccx_int *global_dof = NULL;
    size_t global_dof_count;
    size_t frequency_count_size;
    size_t mode_count_size;
    ccx_int l;
    int status = CCX_OK;
    size_t i;

    memset(&system, 0, sizeof(system));
    if (model == NULL || spec == NULL || result == NULL || modes == NULL ||
        error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "稳态频响分析参数为空");
        return error->code;
    }
    if (!spec->has_steady_state) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "当前分析步不是 *STEADY STATE DYNAMICS");
        return error->code;
    }
    if (!spec->previous_frequency_storage) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*STEADY STATE DYNAMICS 需要前一个 "
                      "*FREQUENCY,STORAGE=YES 分析步");
        return error->code;
    }
    if (spec->has_preload) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响暂不支持静力预载步后的分析");
        return error->code;
    }
    if (spec->nlgeom) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响不支持 NLGEOM");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响不支持 *PLASTIC、*HYPERELASTIC 或 *HYPERFOAM");
        return error->code;
    }
    if (ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响不支持非线性弹簧 (*SPRING,NONLINEAR)");
        return error->code;
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响不支持接触或绑定");
        return error->code;
    }
    if (spec->temperature_count > 0 || spec->preload_temperature_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响不支持温度载荷");
        return error->code;
    }
    if (ccx_model_has_nonzero_constraint(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非零指定位移仅支持静力分析，稳态频响只支持固定零位移");
        return error->code;
    }
    if (steady_model_has_dashpot(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响暂不支持阻尼器单元，仅支持 *MODAL DAMPING "
                      "或全局 Rayleigh 阻尼");
        return error->code;
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        if (model->dloads[i].kind == CCX_DLOAD_CENTRIF) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "稳态频响暂不支持离心载荷（旋转系及 Coriolis 效应）");
            return error->code;
        }
    }
    if (spec->node_file_u || spec->node_file_rot || spec->node_file_nt ||
        spec->node_file_rf || spec->node_file_v || spec->el_file_s ||
        spec->el_file_e || spec->el_file_peeq || spec->el_file_ener ||
        spec->contact_file_cdisp || spec->contact_file_cstress ||
        spec->contact_print_cdis || spec->contact_print_cstr) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响暂不支持文件输出或接触输出，仅支持 *NODE PRINT "
                      "的 U/ROT/RF 与 *EL PRINT 的 S/E");
        return error->code;
    }
    if (spec->node_print_nt || spec->node_print_v || spec->el_print_peeq ||
        spec->el_print_cent || spec->el_print_coord) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响不支持该打印分量，仅支持 *NODE PRINT 的 "
                      "U/ROT/RF 与 *EL PRINT 的 S/E");
        return error->code;
    }
    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    status = steady_build_system(model, spec, &system, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    global_dof_count = (size_t)system.global_dof_count;

    frequency_spec = *spec;
    frequency_spec.has_frequency = 1;
    frequency_spec.has_buckle = 0;
    frequency_spec.has_static = 0;
    frequency_spec.has_dynamic = 0;
    frequency_spec.has_modal_dynamic = 0;
    frequency_spec.has_steady_state = 0;
    frequency_spec.has_preload = 0;
    frequency_spec.nlgeom = 0;
    frequency_spec.frequency_storage = 1;
    frequency_spec.step_max_increments = 0;
    steady_clear_frequency_outputs(&frequency_spec);
    frequency_model = *model;
    frequency_model.loads = NULL;
    frequency_model.load_count = 0;
    frequency_model.dloads = NULL;
    frequency_model.dload_count = 0;
    status = ccx_analyze_eigen(&frequency_model, &frequency_spec, modes,
                               error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    if (modes->mode_count <= 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "频率存储步没有可用特征模态");
        status = error->code;
        goto cleanup;
    }
    if (modes->mode_shapes == NULL) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "频率存储步缺少模态振型");
        status = error->code;
        goto cleanup;
    }
    mode_count_size = (size_t)modes->mode_count;
    fric = (double *)calloc(mode_count_size, sizeof(*fric));
    structural = (double *)calloc(mode_count_size, sizeof(*structural));
    if (fric == NULL || structural == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响阻尼系数或结构阻尼数组失败");
        status = error->code;
        goto cleanup;
    }
    status = steady_build_damping(spec, modes, fric, structural, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = steady_build_frequency_list(
        modes, spec->steady_state_frequency_lower,
        spec->steady_state_frequency_upper,
        spec->steady_state_frequency_points, spec->steady_state_bias,
        &frequencies_rad, &frequency_count, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    frequency_count_size = (size_t)frequency_count;
    if (global_dof_count > 0 &&
        frequency_count_size > SIZE_MAX / global_dof_count) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "稳态频响结果数组大小溢出");
        status = error->code;
        goto cleanup;
    }
    if (mode_count_size > 0 &&
        frequency_count_size > SIZE_MAX / mode_count_size) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "稳态频响模态坐标数组大小溢出");
        status = error->code;
        goto cleanup;
    }
    result->frequency_count = frequency_count;
    result->mode_count = modes->mode_count;
    result->node_count = model->node_count;
    result->frequencies = (double *)malloc(
        frequency_count_size * sizeof(*result->frequencies));
    result->omegas = (double *)malloc(
        frequency_count_size * sizeof(*result->omegas));
    result->modal_factor_real = (double *)calloc(
        frequency_count_size * mode_count_size,
        sizeof(*result->modal_factor_real));
    result->modal_factor_imag = (double *)calloc(
        frequency_count_size * mode_count_size,
        sizeof(*result->modal_factor_imag));
    result->displacements_real = (double *)calloc(
        frequency_count_size * global_dof_count,
        sizeof(*result->displacements_real));
    result->displacements_imag = (double *)calloc(
        frequency_count_size * global_dof_count,
        sizeof(*result->displacements_imag));
    result->reactions_real = (double *)calloc(
        frequency_count_size * global_dof_count,
        sizeof(*result->reactions_real));
    result->reactions_imag = (double *)calloc(
        frequency_count_size * global_dof_count,
        sizeof(*result->reactions_imag));
    load_global = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                   sizeof(*load_global));
    forces = (double *)calloc(mode_count_size, sizeof(*forces));
    stiffness = (double *)malloc(
        (size_t)CCX_MAX_ELEMENT_DOFS * (size_t)CCX_MAX_ELEMENT_DOFS *
        sizeof(*stiffness));
    global_dof = (ccx_int *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                   sizeof(*global_dof));
    if (result->frequencies == NULL || result->omegas == NULL ||
        result->modal_factor_real == NULL ||
        result->modal_factor_imag == NULL ||
        result->displacements_real == NULL ||
        result->displacements_imag == NULL ||
        result->reactions_real == NULL || result->reactions_imag == NULL ||
        load_global == NULL || forces == NULL || stiffness == NULL ||
        global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响结果数组失败");
        status = error->code;
        goto cleanup;
    }

    for (l = 0; l < frequency_count; ++l) {
        double omega = frequencies_rad[l];
        double frequency_cycles = omega / (2.0 * steady_pi);
        size_t disp_base = (size_t)l * global_dof_count;
        size_t factor_base = (size_t)l * mode_count_size;
        ccx_int mode_index;

        result->omegas[l] = omega;
        result->frequencies[l] = frequency_cycles;
        dyn_evaluate_load_vector(model, &system.loads, frequency_cycles,
                                 system.free_count,
                                 system.global_dof_count, NULL, load_global);
        steady_project_forces(modes, load_global, modes->mode_count,
                              global_dof_count, forces);
        for (mode_index = 0; mode_index < modes->mode_count; ++mode_index) {
            double lambda = modes->eigenvalues[mode_index];
            double x = lambda - omega * omega;
            double y = structural[mode_index] + fric[mode_index] * omega;
            double denominator = x * x + y * y;
            double q_real;
            double q_imag;
            const double *shape =
                &modes->mode_shapes[(size_t)mode_index * global_dof_count];
            size_t d;
            double frequency_scale =
                fabs(lambda) + fabs(omega * omega);

            if (frequency_scale <= 0.0) {
                frequency_scale = 1.0;
            }
            if (!isfinite(x) || !isfinite(y)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态频响分母实部或虚部非有限");
                status = error->code;
                goto cleanup;
            }
            if (y == 0.0 && fabs(x) <= 1.0e-12 * frequency_scale) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态频响在无阻尼共振频率处奇异");
                status = error->code;
                goto cleanup;
            }
            if (!isfinite(denominator) || !(denominator > 0.0)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态频响分母为零或溢出");
                status = error->code;
                goto cleanup;
            }
            q_real = forces[mode_index] * x / denominator;
            q_imag = -forces[mode_index] * y / denominator;
            if (!isfinite(q_real) || !isfinite(q_imag)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态频响模态坐标非有限");
                status = error->code;
                goto cleanup;
            }
            result->modal_factor_real[factor_base + (size_t)mode_index] =
                q_real;
            result->modal_factor_imag[factor_base + (size_t)mode_index] =
                q_imag;
            for (d = 0; d < global_dof_count; ++d) {
                result->displacements_real[disp_base + d] +=
                    shape[d] * q_real;
                result->displacements_imag[disp_base + d] +=
                    shape[d] * q_imag;
            }
        }
        status = steady_add_internal_force(
            model, &result->displacements_real[disp_base],
            &result->reactions_real[disp_base], stiffness, global_dof, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = steady_add_internal_force(
            model, &result->displacements_imag[disp_base],
            &result->reactions_imag[disp_base], stiffness, global_dof, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (i = 0; i < global_dof_count; ++i) {
            result->reactions_real[disp_base + i] -= load_global[i];
        }
    }
    status = CCX_OK;

cleanup:
    free(global_dof);
    free(stiffness);
    free(forces);
    free(load_global);
    free(fric);
    free(structural);
    free(frequencies_rad);
    dyn_system_free(&system);
    if (status != CCX_OK) {
        ccx_steady_state_result_free(result);
        ccx_eigen_result_free(modes);
    }
    return status;
}
