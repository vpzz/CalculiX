/*
 * 模态动力基础运动辅助模块：analysis_modal_base 源文件。
 * 该模块为 *MODAL DYNAMIC 分析步内的 *BASE MOTION（仅 TYPE=DISPLACEMENT）
 * 构造单位边界静态场、静力特解和质量投影，并按时间振幅曲线的中心差分
 * 导数计算等效模态力与基础运动状态。
 */

#include "analysis_modal_base.h"
#include "analysis_steady_boundary.h"

/*
 * 初始化模态动力基础运动基向量集合为空。
 * bases：待初始化的集合，允许为 NULL。
 */
void ccx_modal_base_bases_init(CcxModalBaseBases *bases)
{
    if (bases != NULL) {
        bases->items = NULL;
        bases->count = 0;
    }
}

/*
 * 释放模态动力基础运动基向量集合的全部数组并清零。
 * bases：待释放的集合，允许为 NULL。
 */
void ccx_modal_base_bases_free(CcxModalBaseBases *bases)
{
    int i;

    if (bases == NULL) {
        return;
    }
    if (bases->items != NULL) {
        for (i = 0; i < bases->count; ++i) {
            free(bases->items[i].static_total);
            free(bases->items[i].mass_projection);
            free(bases->items[i].stiffness_projection);
        }
        free(bases->items);
    }
    bases->items = NULL;
    bases->count = 0;
}

/*
 * 计算整体向量 x 经单元刚度矩阵作用后在存储模态上的投影
 * k_i = phi_i^T K x（使用各单元局部刚度矩阵与整体模态振型）。
 * model：模型；modes：存储模态；x：长度 global_dof_count 的整体向量；
 * global_dof_count：整体自由度数；mode_count：模态数；
 * projection_out：输出长度 mode_count 的投影数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int modal_base_project_stiffness_vector(
    const CcxModel *model, const CcxEigenResult *modes, const double *x,
    size_t global_dof_count, size_t mode_count, double **projection_out,
    CcxError *error)
{
    double *projection = NULL;
    double *local_k = NULL;
    double *local_x = NULL;
    double *local_kx = NULL;
    ccx_int *global_dof = NULL;
    size_t element_index;
    size_t mode;

    *projection_out = NULL;
    projection = (double *)calloc(mode_count > 0 ? mode_count : 1,
                                  sizeof(*projection));
    local_k = (double *)malloc(
        (size_t)CCX_MAX_ELEMENT_DOFS * (size_t)CCX_MAX_ELEMENT_DOFS *
        sizeof(*local_k));
    local_x = (double *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                               sizeof(*local_x));
    local_kx = (double *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                sizeof(*local_kx));
    global_dof = (ccx_int *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                   sizeof(*global_dof));
    if (projection == NULL || local_k == NULL || local_x == NULL ||
        local_kx == NULL || global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配模态动力基础运动刚度投影数组失败");
        goto failure;
    }
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int local_count;
        int any_nonzero = 0;
        int a;
        int b;
        int status;

        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            goto failure;
        }
        local_count = element->node_count * info->dof_per_node;
        if (local_count <= 0 || local_count > CCX_MAX_ELEMENT_DOFS) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "模态动力基础运动刚度投影单元局部自由度数量无效");
            goto failure;
        }
        dyn_element_global_dofs(element, global_dof);
        for (a = 0; a < local_count; ++a) {
            if (global_dof[a] < 0 ||
                (size_t)global_dof[a] >= global_dof_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "模态动力基础运动刚度投影单元自由度越界");
                goto failure;
            }
            local_x[a] = x[global_dof[a]];
            if (local_x[a] != 0.0) {
                any_nonzero = 1;
            }
        }
        if (!any_nonzero) {
            continue;
        }
        status = dyn_element_local_matrices(model, element, local_k, NULL,
                                            NULL, error);
        if (status != CCX_OK) {
            goto failure;
        }
        for (a = 0; a < local_count; ++a) {
            double sum = 0.0;

            for (b = 0; b < local_count; ++b) {
                sum += local_k[(size_t)a * (size_t)local_count +
                               (size_t)b] *
                       local_x[b];
            }
            if (!isfinite(sum)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "模态动力基础运动刚度投影单元残差非有限");
                goto failure;
            }
            local_kx[a] = sum;
        }
        for (mode = 0; mode < mode_count; ++mode) {
            const double *shape =
                &modes->mode_shapes[mode * global_dof_count];
            double sum = 0.0;

            for (a = 0; a < local_count; ++a) {
                sum += shape[global_dof[a]] * local_kx[a];
            }
            if (!isfinite(sum)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "模态动力基础运动刚度投影非有限");
                goto failure;
            }
            projection[mode] += sum;
        }
    }
    free(global_dof);
    free(local_kx);
    free(local_x);
    free(local_k);
    *projection_out = projection;
    return CCX_OK;

failure:
    free(global_dof);
    free(local_kx);
    free(local_x);
    free(local_k);
    free(projection);
    return error->code;
}

/*
 * 构造模态动力基础运动全部基向量：每个 *BASE MOTION 请求在模型全部固定
 * 约束中该方向自由度位置取 1 的单位边界向量，计算零阶静态边界场 u_0、
 * 静力特解 u_p、静态总场 u_p+u_0 以及模态质量投影 A_i（固定边界质量
 * 耦合按旧程序约定省略，多点约束依赖偏移计入质量场）。要求该方向至少
 * 存在一个固定自由度，否则明确报错。
 * model：模型；spec：分析请求；system：自由度映射与静力矩阵条目；
 * modes：存储模态；global_dof_count：整体自由度数；mode_count：模态数；
 * bases：输出基向量集合（调用前已初始化或为空）；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_modal_build_base_bases(const CcxModel *model,
                               const CcxAnalysisSpec *spec,
                               const CcxDynamicSystem *system,
                               const CcxEigenResult *modes,
                               size_t global_dof_count, size_t mode_count,
                               CcxModalBaseBases *bases, CcxError *error)
{
    int count;
    int i;

    ccx_modal_base_bases_init(bases);
    if (spec->steady_base_motion_count <= 0) {
        return CCX_OK;
    }
    if (spec->steady_base_motions == NULL || system == NULL ||
        modes == NULL || model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "模态动力基础运动请求数组或求解上下文为空");
        return error->code;
    }
    count = (int)spec->steady_base_motion_count;
    bases->items = (CcxModalBaseBasis *)calloc((size_t)count,
                                               sizeof(*bases->items));
    if (bases->items == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配模态动力基础运动基向量数组失败");
        return error->code;
    }
    bases->count = count;
    for (i = 0; i < count; ++i) {
        const CcxSteadyBaseMotion *entry =
            &spec->steady_base_motions[i];
        CcxModalBaseBasis *basis = &bases->items[i];
        double *ub = NULL;
        double *u0 = NULL;
        double *up = NULL;
        double *mass_field = NULL;
        size_t constraint_index;
        int matched = 0;
        size_t g;
        size_t eq_index;
        int status;

        if (entry->dof < 1 || entry->dof > 3 ||
            entry->amplitude_index < 0 ||
            entry->amplitude_index >= model->amplitude_count ||
            entry->acceleration != 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "模态动力基础运动请求无效：仅支持 DOF=1..3、"
                          "TYPE=DISPLACEMENT 与已定义振幅");
            ccx_modal_base_bases_free(bases);
            return error->code;
        }
        ub = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                              sizeof(*ub));
        if (ub == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配模态动力基础运动单位边界向量失败");
            ccx_modal_base_bases_free(bases);
            return error->code;
        }
        for (constraint_index = 0;
             constraint_index < (size_t)model->constraint_count;
             ++constraint_index) {
            const CcxConstraint *constraint =
                &model->constraints[constraint_index];
            unsigned int bit = 1U << (unsigned int)(entry->dof - 1);

            if ((constraint->dof_mask & bit) == 0) {
                continue;
            }
            if (constraint->node_index < 0 ||
                constraint->node_index >= model->node_count) {
                free(ub);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "模态动力基础运动约束节点索引无效");
                ccx_modal_base_bases_free(bases);
                return error->code;
            }
            {
                size_t index = (size_t)constraint->node_index * 6 +
                               (size_t)(entry->dof - 1);

                if (index < global_dof_count && ub[index] == 0.0) {
                    ub[index] = 1.0;
                    ++matched;
                }
            }
        }
        if (matched <= 0) {
            free(ub);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "模态动力基础运动自由度 %d 在模型中没有对应的"
                          "固定自由度，无法施加基础运动",
                          entry->dof);
            ccx_modal_base_bases_free(bases);
            return error->code;
        }
        status = ccx_steady_build_static_field(model, ub, global_dof_count,
                                               &u0, error);
        if (status != CCX_OK) {
            free(ub);
            ccx_modal_base_bases_free(bases);
            return status;
        }
        status = ccx_steady_solve_static_particular(model, system, u0,
                                                    global_dof_count, &up,
                                                    error);
        free(ub);
        if (status != CCX_OK) {
            free(u0);
            ccx_modal_base_bases_free(bases);
            return status;
        }
        basis->dof = entry->dof;
        basis->amplitude_index = entry->amplitude_index;
        basis->static_total = (double *)calloc(
            global_dof_count > 0 ? global_dof_count : 1,
            sizeof(*basis->static_total));
        if (basis->static_total == NULL) {
            free(up);
            free(u0);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配模态动力基础运动静态场失败");
            ccx_modal_base_bases_free(bases);
            return error->code;
        }
        for (g = 0; g < global_dof_count; ++g) {
            basis->static_total[g] = up[g] + u0[g];
            if (!isfinite(basis->static_total[g])) {
                free(up);
                free(u0);
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "模态动力基础运动静态场非有限");
                ccx_modal_base_bases_free(bases);
                return error->code;
            }
        }
        mass_field = (double *)malloc(
            (global_dof_count > 0 ? global_dof_count : 1) *
            sizeof(*mass_field));
        if (mass_field == NULL) {
            free(up);
            free(u0);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配模态动力基础运动质量场失败");
            ccx_modal_base_bases_free(bases);
            return error->code;
        }
        for (g = 0; g < global_dof_count; ++g) {
            mass_field[g] = up[g];
        }
        for (eq_index = 0;
             eq_index < (size_t)model->equation_count; ++eq_index) {
            const CcxMpcEquation *equation = &model->equations[eq_index];
            ccx_int dependent = equation->terms[0].node_index * 6 +
                                (ccx_int)(equation->terms[0].dof - 1);

            if (dependent >= 0 && (size_t)dependent < global_dof_count) {
                mass_field[dependent] += u0[dependent];
            }
        }
        status = ccx_steady_project_mass_vector(
            model, modes, mass_field, global_dof_count, mode_count,
            &basis->mass_projection, error);
        if (status == CCX_OK) {
            status = modal_base_project_stiffness_vector(
                model, modes, up, global_dof_count, mode_count,
                &basis->stiffness_projection, error);
        }
        free(mass_field);
        free(up);
        free(u0);
        if (status != CCX_OK) {
            ccx_modal_base_bases_free(bases);
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 计算时间振幅曲线在给定时间与当前步长下的中心差分一阶/二阶导数。
 * 与旧程序 dynboun/temploadmodal 约定一致：分析步初始时刻按前一步边界
 * 为零处理，取 B_minus=B_center=0、B_plus=B(step)，从而
 * Bdot=B(step)/(2*step)、Bddot=B(step)/step^2；后续时刻取
 * Bminus=B(time-step)、Bcenter=B(time)、Bplus=B(time+step)，中心差分得到
 * Bdot=(Bplus-Bminus)/(2*step)、Bddot=(Bminus-2*Bcenter+Bplus)/step^2。
 * 曲线在首尾时间外按端点常值截断（超出末点即常值，对应端点斜率跳变）。
 * model：模型；amplitude_index：振幅索引；time：当前分析步时间；
 * step：当前时间步长；initial：1 表示初始时刻特殊差分，0 表示中心差分；
 * bdot、bddot：输出一阶、二阶导数；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数或幅值非有限返回相应错误码。
 */
static int modal_base_amplitude_derivatives(const CcxModel *model,
                                            ccx_int amplitude_index,
                                            double time, double step,
                                            int initial, double *bdot,
                                            double *bddot,
                                            CcxError *error)
{
    double bminus;
    double bcenter;
    double bplus;

    if (!isfinite(time) || !isfinite(step) || !(step > 0.0)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "模态动力基础运动时间步长无效");
        return error->code;
    }
    if (initial) {
        bminus = 0.0;
        bcenter = 0.0;
        bplus = ccx_model_amplitude_value_time(model, amplitude_index, step,
                                               0.0);
    } else {
        bminus = ccx_model_amplitude_value_time(model, amplitude_index,
                                                time - step, 0.0);
        bcenter = ccx_model_amplitude_value_time(model, amplitude_index, time,
                                                 0.0);
        bplus = ccx_model_amplitude_value_time(model, amplitude_index,
                                               time + step, 0.0);
    }
    if (!isfinite(bminus) || !isfinite(bcenter) || !isfinite(bplus) ||
        !isfinite(time + step) || !isfinite(time - step)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "模态动力基础运动振幅值非有限");
        return error->code;
    }
    *bdot = (bplus - bminus) / (2.0 * step);
    *bddot = (bminus - 2.0 * bcenter + bplus) / (step * step);
    if (!isfinite(*bdot) || !isfinite(*bddot)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "模态动力基础运动振幅导数非有限");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 把基础运动按时间幅值导数换算为模态等效广义力并累加到 forces 数组。
 * 对每个基向量 j 和模态 i，惯性项投影为 -A_i*B''(t)。阻尼项：
 * Rayleigh 阻尼（全局 *DAMPING 或 *MODAL DAMPING,RAYLEIGH）按旧程序
 * dynboun 约定为 -(alpha*A_i + beta*K_i)*B'(t)，其中 A_i=phi_i^T M u_p、
 * K_i=phi_i^T K u_p；直接模态阻尼区间按 -(2*zeta_i*omega_i*A_i)*B'(t)
 * 处理（未定义 *MODAL DAMPING 时 zeta 由全局 Rayleigh 给出，但此时走
 * Rayleigh 分支保持旧程序语义）。无阻尼时仅有惯性项。
 * model：模型；bases：基础运动基向量集合；modes：存储模态；
 * omega：各阶模态角频率；zeta：各阶模态阻尼比；rayleigh_damping：1 表示
 * 采用 Rayleigh 阻尼（alpha/beta 有效），0 表示直接模态阻尼比；
 * rayleigh_alpha、rayleigh_beta：当前模态阻尼采用的 Rayleigh 系数；
 * time：当前时间；step：当前时间步长；initial：1 表示分析步初始时刻
 * 特殊差分；forces：长度 mode_count 的模态广义力数组，调用时在其上累加；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_modal_base_force(const CcxModel *model,
                         const CcxModalBaseBases *bases,
                         const CcxEigenResult *modes, const double *omega,
                         const double *zeta, int rayleigh_damping,
                         double rayleigh_alpha, double rayleigh_beta,
                         double time, double step, int initial,
                         double *forces, CcxError *error)
{
    size_t mode_count;
    int i;
    size_t mode;

    if (bases->count <= 0) {
        return CCX_OK;
    }
    if (model == NULL || modes == NULL || omega == NULL || zeta == NULL ||
        forces == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "模态动力基础运动等效模态力参数为空");
        return error->code;
    }
    mode_count = (size_t)modes->mode_count;
    for (i = 0; i < bases->count; ++i) {
        const CcxModalBaseBasis *basis = &bases->items[i];
        double bdot;
        double bddot;
        int status;

        status = modal_base_amplitude_derivatives(
            model, basis->amplitude_index, time, step, initial, &bdot,
            &bddot, error);
        if (status != CCX_OK) {
            return status;
        }
        for (mode = 0; mode < mode_count; ++mode) {
            double inertia =
                basis->mass_projection[mode] * bddot;
            double damping = 0.0;
            double contribution;

            if (rayleigh_damping) {
                damping =
                    (rayleigh_alpha * basis->mass_projection[mode] +
                     rayleigh_beta * basis->stiffness_projection[mode]) *
                    bdot;
            } else {
                damping = 2.0 * zeta[mode] * omega[mode] *
                          basis->mass_projection[mode] * bdot;
            }
            contribution = -(inertia + damping);

            if (!isfinite(inertia) || !isfinite(damping) ||
                !isfinite(contribution) ||
                !isfinite(forces[mode] + contribution)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "模态动力基础运动等效模态力非有限");
                return error->code;
            }
            forces[mode] += contribution;
        }
    }
    return CCX_OK;
}

/*
 * 计算给定时刻基础运动贡献的整体静态位移、速度和加速度场：
 * u_static = sum_j static_total_j * B_j(t)，
 * v_static = sum_j static_total_j * Bdot_j(t)，
 * a_static = sum_j static_total_j * Bddot_j(t)，
 * 其中 B/dot B/ddot B 按与模态等效力相同的中心差分约定求值。
 * model：模型；bases：基础运动基向量集合；global_dof_count：整体自由度数；
 * time：当前时间；step：当前时间步长；initial：1 表示初始时刻特殊差分；
 * u_static、v_static、a_static：输出长度 global_dof_count 的整体场，
 * 调用前清零；error：错误对象。返回值：成功返回 CCX_OK。
 */
int ccx_modal_base_state(const CcxModel *model,
                         const CcxModalBaseBases *bases,
                         size_t global_dof_count, double time, double step,
                         int initial, double *u_static, double *v_static,
                         double *a_static, CcxError *error)
{
    int i;
    size_t g;

    if (bases->count <= 0) {
        return CCX_OK;
    }
    if (model == NULL || u_static == NULL || v_static == NULL ||
        a_static == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "模态动力基础运动状态输出数组为空");
        return error->code;
    }
    memset(u_static, 0, global_dof_count * sizeof(*u_static));
    memset(v_static, 0, global_dof_count * sizeof(*v_static));
    memset(a_static, 0, global_dof_count * sizeof(*a_static));
    for (i = 0; i < bases->count; ++i) {
        const CcxModalBaseBasis *basis = &bases->items[i];
        double b;
        double bdot;
        double bddot;
        int status;

        if (!initial) {
            b = ccx_model_amplitude_value_time(model, basis->amplitude_index,
                                               time, 0.0);
        } else {
            b = 0.0;
        }
        if (!isfinite(b)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "模态动力基础运动位移幅值非有限");
            return error->code;
        }
        status = modal_base_amplitude_derivatives(
            model, basis->amplitude_index, time, step, initial, &bdot,
            &bddot, error);
        if (status != CCX_OK) {
            return status;
        }
        for (g = 0; g < global_dof_count; ++g) {
            double value = basis->static_total != NULL
                               ? basis->static_total[g]
                               : 0.0;

            u_static[g] += value * b;
            v_static[g] += value * bdot;
            a_static[g] += value * bddot;
            if (!isfinite(u_static[g]) || !isfinite(v_static[g]) ||
                !isfinite(a_static[g])) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "模态动力基础运动状态非有限");
                return error->code;
            }
        }
    }
    return CCX_OK;
}
