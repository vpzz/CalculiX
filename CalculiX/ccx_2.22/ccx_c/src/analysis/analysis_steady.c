/*
 * 稳态谐响应分析：analysis_steady 源文件。
 * 该模块在 *FREQUENCY,STORAGE=YES 之后按存储的质量归一化特征模态计算
 * *STEADY STATE DYNAMICS 的复频响，支持无阻尼、全局 Rayleigh 与结构阻尼、
 * 以及 *MODAL DAMPING 直接模态阻尼，并输出复位移、复反力及模态参与坐标。
 */

#include "dynamics_internal.h"
#include "analysis_steady_boundary.h"
#include "analysis_steady_internal.h"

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
int steady_model_has_dashpot(const CcxModel *model)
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
 * 判断模型中是否存在稳态虚部载荷（LOAD CASE=2）。
 * model：模型。
 * 返回值：存在集中力或分布载荷的 load_case 为 2 时返回 1，否则返回 0。
 */
int steady_model_has_imaginary_load(const CcxModel *model)
{
    size_t i;

    for (i = 0; i < (size_t)model->load_count; ++i) {
        if (model->loads[i].load_case == 2) {
            return 1;
        }
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        if (model->dloads[i].load_case == 2) {
            return 1;
        }
    }
    return 0;
}

/*
 * 求解稠密复数线性方程组 (A_re + i A_im) x = b_re + i b_im。
 * n：方程维数；a_re、a_im：行主序 n×n 系数矩阵，调用时被选主元消元覆盖；
 * b_re、b_im：右端向量，调用时被消元覆盖；x_re、x_im：输出解；error：
 * 错误对象。采用部分主元高斯消元，奇异或出现非有限值明确报错。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int steady_complex_solve(ccx_int n, double *a_re, double *a_im,
                                double *b_re, double *b_im, double *x_re,
                                double *x_im, CcxError *error)
{
    size_t dim = (size_t)n;
    double scale = 0.0;
    size_t i;
    size_t j;
    ccx_int col;

    if (n <= 0 || a_re == NULL || a_im == NULL || b_re == NULL ||
        b_im == NULL || x_re == NULL || x_im == NULL) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "稳态频响复数线性方程求解参数为空");
        return error->code;
    }
    for (i = 0; i < dim * dim; ++i) {
        double magnitude = hypot(a_re[i], a_im[i]);

        if (!isfinite(magnitude)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响模态复数矩阵非有限");
            return error->code;
        }
        if (magnitude > scale) {
            scale = magnitude;
        }
    }
    if (!(scale > 0.0)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "稳态频响模态复数方程组奇异（无阻尼共振或阻尼矩阵退化）");
        return error->code;
    }
    for (col = 0; col < n; ++col) {
        ccx_int pivot = col;
        double best = hypot(a_re[(size_t)col * dim + (size_t)col],
                            a_im[(size_t)col * dim + (size_t)col]);

        for (i = (size_t)col + 1; i < dim; ++i) {
            double magnitude = hypot(a_re[i * dim + (size_t)col],
                                     a_im[i * dim + (size_t)col]);

            if (magnitude > best) {
                best = magnitude;
                pivot = (ccx_int)i;
            }
        }
        if (!isfinite(best) || best <= 1.0e-14 * scale) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响模态复数方程组奇异（无阻尼共振或阻尼矩阵退化）");
            return error->code;
        }
        if (pivot != col) {
            for (j = 0; j < dim; ++j) {
                size_t left = (size_t)col * dim + j;
                size_t right = (size_t)pivot * dim + j;
                double tmp_real = a_re[left];
                double tmp_imag = a_im[left];

                a_re[left] = a_re[right];
                a_im[left] = a_im[right];
                a_re[right] = tmp_real;
                a_im[right] = tmp_imag;
            }
            {
                double tmp_real = b_re[col];
                double tmp_imag = b_im[col];

                b_re[col] = b_re[pivot];
                b_im[col] = b_im[pivot];
                b_re[pivot] = tmp_real;
                b_im[pivot] = tmp_imag;
            }
        }
        {
            size_t row_base = (size_t)col * dim;
            double pr = a_re[row_base + (size_t)col];
            double pi = a_im[row_base + (size_t)col];
            double denom = pr * pr + pi * pi;

            for (i = (size_t)col + 1; i < dim; ++i) {
                size_t current = i * dim + (size_t)col;
                double ar = a_re[current];
                double ai = a_im[current];
                double fr;
                double fi;

                if (ar == 0.0 && ai == 0.0) {
                    continue;
                }
                fr = (ar * pr + ai * pi) / denom;
                fi = (ai * pr - ar * pi) / denom;
                for (j = (size_t)col; j < dim; ++j) {
                    size_t index = i * dim + j;
                    double cr = a_re[row_base + j];
                    double ci = a_im[row_base + j];

                    a_re[index] -= fr * cr - fi * ci;
                    a_im[index] -= fr * ci + fi * cr;
                }
                {
                    double cr = b_re[col];
                    double ci = b_im[col];

                    b_re[i] -= fr * cr - fi * ci;
                    b_im[i] -= fr * ci + fi * cr;
                }
            }
        }
    }
    for (col = n - 1; col >= 0; --col) {
        double sr = b_re[col];
        double si = b_im[col];
        double pr;
        double pi;
        double denom;

        for (j = (size_t)col + 1; j < dim; ++j) {
            size_t index = (size_t)col * dim + j;
            double ar = a_re[index];
            double ai = a_im[index];

            sr -= ar * x_re[j] - ai * x_im[j];
            si -= ar * x_im[j] + ai * x_re[j];
        }
        pr = a_re[(size_t)col * dim + (size_t)col];
        pi = a_im[(size_t)col * dim + (size_t)col];
        denom = pr * pr + pi * pi;
        if (!(denom > 0.0) || !isfinite(denom)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响模态复数方程组奇异（无阻尼共振或阻尼矩阵退化）");
            return error->code;
        }
        x_re[col] = (sr * pr + si * pi) / denom;
        x_im[col] = (si * pr - sr * pi) / denom;
        if (!isfinite(x_re[col]) || !isfinite(x_im[col])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响模态坐标非有限");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 计算当前频率下全部阻尼器单元在模态空间的投影阻尼矩阵
 * C_modal,ij = phi_i^T C_dashpot(f) phi_j。
 * model：模型；modes：存储模态结果；frequency：频率（cycles/time）；
 * c_modal：输出 mode_count×mode_count 行主序矩阵，调用前清零后累加；
 * nonzero：输出矩阵是否包含非零元素；error：错误对象。局部单元阻尼矩阵
 * 由自由/依赖展开后的整体模态振型在整体自由度空间投影，矩阵保持对称。
 * 返回值：成功返回 CCX_OK，系数或模态投影无效返回相应错误码。
 */
int steady_dashpot_modal_matrix(const CcxModel *model,
                                       const CcxEigenResult *modes,
                                       double frequency, double *c_modal,
                                       int *nonzero, CcxError *error)
{
    size_t element_index;
    size_t global_dof_count = (size_t)model->node_count * 6;
    size_t mode_count = (size_t)modes->mode_count;
    ccx_int global_dof[12];
    size_t k;

    *nonzero = 0;
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        double coordinates[CCX_MAX_ELEMENT_NODES][3];
        double local_damping[12 * 12];
        double coefficient;
        int local_count;
        int node_index;
        size_t i;
        size_t j;
        int status;

        if (info == NULL || info->category != CCX_CATEGORY_DASHPOT) {
            continue;
        }
        local_count = element->node_count * info->dof_per_node;
        if (local_count <= 0 || local_count > 12) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "阻尼器单元局部自由度数量无效");
            return error->code;
        }
        for (node_index = 0; node_index < element->node_count;
             ++node_index) {
            const CcxNode *node = &model->nodes[element->node_index[node_index]];

            coordinates[node_index][0] = node->xyz[0];
            coordinates[node_index][1] = node->xyz[1];
            coordinates[node_index][2] = node->xyz[2];
        }
        status = ccx_model_element_dashpot_coefficient(
            model, element, frequency, &coefficient, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_connection_damping_coefficient(
            element, (const double (*)[3])coordinates, coefficient,
            local_damping, error);
        if (status != CCX_OK) {
            return status;
        }
        dyn_element_global_dofs(element, global_dof);
        for (i = 0; i < mode_count; ++i) {
            const double *phi_i =
                &modes->mode_shapes[i * global_dof_count];

            for (j = 0; j <= i; ++j) {
                const double *phi_j =
                    &modes->mode_shapes[j * global_dof_count];
                double sum = 0.0;
                int a;

                for (a = 0; a < local_count; ++a) {
                    double row_value = 0.0;
                    int b;

                    for (b = 0; b < local_count; ++b) {
                        row_value +=
                            local_damping[a * local_count + b] *
                            phi_j[global_dof[b]];
                    }
                    sum += phi_i[global_dof[a]] * row_value;
                }
                if (!isfinite(sum)) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "稳态频响阻尼器模态阻尼矩阵非有限");
                    return error->code;
                }
                c_modal[i * mode_count + j] += sum;
                if (i != j) {
                    c_modal[j * mode_count + i] += sum;
                }
            }
        }
    }
    for (k = 0; k < mode_count * mode_count; ++k) {
        if (!isfinite(c_modal[k])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响阻尼器模态阻尼矩阵非有限");
            return error->code;
        }
        if (c_modal[k] != 0.0) {
            *nonzero = 1;
        }
    }
    return CCX_OK;
}

/*
 * 清除频率求解副本中的全部输出请求，避免稳态频响输出分量影响特征值求解。
 * spec：待修改的分析请求副本。
 */
void steady_clear_frequency_outputs(CcxAnalysisSpec *spec)
{
    spec->node_file_u = 0;
    spec->node_file_rot = 0;
    spec->node_file_nt = 0;
    spec->node_file_rf = 0;
    spec->node_file_pu = 0;
    spec->node_file_v = 0;
    spec->node_file_frequency = 1;
    spec->node_file_nset[0] = '\0';
    spec->el_file_s = 0;
    spec->el_file_section_forces = 0;
    spec->el_file_e = 0;
    spec->el_file_the = 0;
    spec->el_file_me = 0;
    spec->el_file_phs = 0;
    spec->el_file_peeq = 0;
    spec->el_file_noe = 0;
    spec->el_file_ener = 0;
    spec->el_file_frequency = 1;
    spec->el_file_elset[0] = '\0';
    spec->el_file_nset[0] = '\0';
    spec->node_print_u = 0;
    spec->node_print_rot = 0;
    spec->node_print_nt = 0;
    spec->node_print_rf = 0;
    spec->node_print_totals = 0;
    spec->node_print_global = 0;
    spec->node_print_v = 0;
    spec->el_print_s = 0;
    spec->el_print_e = 0;
    spec->el_print_me = 0;
    spec->el_print_peeq = 0;
    spec->el_print_cent = 0;
    spec->el_print_coord = 0;
    spec->el_print_ener = 0;
    spec->el_print_else = 0;
    spec->el_print_elke = 0;
    spec->el_print_evol = 0;
    spec->el_print_totals = 0;
    spec->el_print_global = 0;
    spec->node_print_frequency = 1.0;
    spec->el_print_frequency = 1.0;
    spec->node_print_nset[0] = '\0';
    spec->steady_node_print_count = 0;
    spec->el_print_elset[0] = '\0';
    spec->contact_file_cdisp = 0;
    spec->contact_file_cstress = 0;
    spec->contact_file_cels = 0;
    spec->contact_file_frequency = 0.0;
    spec->contact_file_nset[0] = '\0';
    spec->contact_print_cdis = 0;
    spec->contact_print_cstr = 0;
    spec->contact_print_cels = 0;
    spec->contact_print_cnum = 0;
    spec->contact_print_cf = 0;
    spec->contact_print_cfn = 0;
    spec->contact_print_cfs = 0;
    spec->contact_print_totals = 0;
    spec->section_prints = NULL;
    spec->section_print_count = 0;
    spec->section_print_capacity = 0;
    spec->contact_print_frequency = 0.0;
    spec->contact_print_slave[0] = '\0';
    spec->contact_print_master[0] = '\0';
    spec->contact_print_nset[0] = '\0';
}

/*
 * 构造稳态频响所需的最小动力系统：活动/固定自由度掩码、自由方程映射和
 * 按振幅分组的载荷向量，不装配全局刚度/质量矩阵。
 * model：模型；spec：分析请求；system：输出动力系统；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int steady_build_system(const CcxModel *model,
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
    status = dyn_build_load_set_case(model, system, 1, &system->loads,
                                     error);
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
void steady_project_forces(const CcxEigenResult *modes,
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
int steady_build_frequency_list(const CcxEigenResult *modes,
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

    if (points < 2 || !isfinite(bias) || !(bias > 0.0)) {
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
int steady_build_damping(const CcxAnalysisSpec *spec,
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
int steady_add_internal_force(const CcxModel *model,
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
        if (info->category == CCX_CATEGORY_DCOUP) {
            continue;
        }
        local_count = element->node_count * info->dof_per_node;
        status = dyn_element_local_matrices(model, element, stiffness, NULL,
                                            NULL, 0, NULL, error);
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
    double *load_imag_global = NULL;
    double *forces = NULL;
    double *forces_imag = NULL;
    double *stiffness = NULL;
    ccx_int *global_dof = NULL;
    CcxSteadyBoundaryBases boundary_bases;
    double *boundary_coefficients = NULL;
    double *boundary_static_total = NULL;
    double *boundary_a_projection = NULL;
    double *boundary_c_projection = NULL;
    double *c_modal = NULL;
    double *matrix_real = NULL;
    double *matrix_imag = NULL;
    double *rhs_real = NULL;
    double *rhs_imag = NULL;
    CcxDynamicLoadSet imaginary_loads;
    size_t global_dof_count;
    size_t frequency_count_size;
    size_t mode_count_size;
    size_t matrix_size = 0;
    int has_dashpot_elements = 0;
    int dashpot_frequency_dependent = 0;
    int c_modal_nonzero = 0;
    int has_imaginary_load = 0;
    int has_boundary = 0;
    int has_rhs_imag = 0;
    int boundary_direct_damping = 0;
    double boundary_alpha_damping = 0.0;
    ccx_int l;
    int status = CCX_OK;
    size_t i;

    memset(&system, 0, sizeof(system));
    memset(&imaginary_loads, 0, sizeof(imaginary_loads));
    ccx_steady_boundary_bases_init(&boundary_bases);
    if (ccx_model_has_transforms(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持 *STEADY STATE DYNAMICS 分析");
        return error->code;
    }
    if (model == NULL || spec == NULL || result == NULL || modes == NULL ||
        error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "稳态频响分析参数为空");
        return error->code;
    }
    if (ccx_model_has_membrane(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "薄膜单元仅支持静力分析，暂不支持稳态频响分析");
        return error->code;
    }
    if (ccx_model_has_c3d8i(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "C3D8I 不协调模式实体单元暂不支持稳态频响分析");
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
                      "稳态频响不支持模型全局非零指定位移（仅支持 "
                      "*STEADY STATE DYNAMICS 步内 *BOUNDARY 覆盖）");
        return error->code;
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        if (model->dloads[i].kind == CCX_DLOAD_CENTRIF) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "稳态频响暂不支持离心载荷（旋转系及 Coriolis 效应）");
            return error->code;
        }
    }
    if (spec->node_file_nt || spec->node_file_v || spec->el_file_peeq ||
        spec->el_file_ener || spec->contact_file_cdisp ||
        spec->contact_file_cstress || spec->contact_file_cels ||
        spec->contact_print_cdis ||
        spec->contact_print_cstr || spec->contact_print_cels ||
        spec->contact_print_cnum || spec->contact_print_cf ||
        spec->contact_print_cfn || spec->contact_print_cfs) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响不支持该文件或接触输出分量，仅支持 *NODE FILE "
                      "的 U/ROT/RF/PU 与 *EL FILE 的 E/S/PHS");
        return error->code;
    }
    if (spec->node_print_nt || spec->node_print_v || spec->el_print_peeq ||
        spec->el_print_cent || spec->el_print_coord || spec->el_print_ener ||
        spec->el_print_else || spec->el_print_elke ||
        spec->el_print_evol || spec->el_print_totals != 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态频响不支持该打印分量，仅支持 *NODE PRINT 的 "
                      "U/ROT/RF 与 *EL PRINT 的 S/E");
        return error->code;
    }
    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    if (spec->steady_state_harmonic == 0) {
        return ccx_analyze_steady_state_nonharmonic(model, spec, result,
                                                    modes, error);
    }
    status = steady_build_system(model, spec, &system, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    global_dof_count = (size_t)system.global_dof_count;
    has_imaginary_load = steady_model_has_imaginary_load(model);
    if (has_imaginary_load) {
        status = dyn_build_load_set_case(model, &system, 2,
                                         &imaginary_loads, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    has_rhs_imag = (has_imaginary_load ||
                    spec->steady_boundary_override_count > 0 ||
                    spec->steady_base_motion_count > 0)
                       ? 1
                       : 0;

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
    frequency_spec.steady_boundary_overrides = NULL;
    frequency_spec.steady_boundary_override_count = 0;
    frequency_spec.steady_boundary_override_capacity = 0;
    frequency_spec.steady_base_motions = NULL;
    frequency_spec.steady_base_motion_count = 0;
    frequency_spec.steady_base_motion_capacity = 0;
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
    has_dashpot_elements = steady_model_has_dashpot(model);
    dashpot_frequency_dependent =
        ccx_model_has_frequency_dependent_dashpot(model);
    status = ccx_steady_build_boundary_bases(
        model, spec, &system, modes, global_dof_count, mode_count_size,
        has_dashpot_elements, dashpot_frequency_dependent, &boundary_bases,
        error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    has_boundary = (boundary_bases.count > 0) ? 1 : 0;
    if (has_boundary) {
        if (spec->modal_damping_defined) {
            if (spec->modal_damping_rayleigh) {
                boundary_alpha_damping = spec->modal_damping_alpha;
            } else {
                boundary_direct_damping = 1;
            }
        } else {
            boundary_alpha_damping = spec->rayleigh_alpha;
        }
        boundary_coefficients = (double *)calloc(
            (size_t)boundary_bases.count, sizeof(*boundary_coefficients));
        boundary_static_total = (double *)calloc(
            global_dof_count > 0 ? global_dof_count : 1,
            sizeof(*boundary_static_total));
        boundary_a_projection = (double *)calloc(
            mode_count_size, sizeof(*boundary_a_projection));
        if (has_dashpot_elements) {
            boundary_c_projection = (double *)calloc(
                mode_count_size, sizeof(*boundary_c_projection));
        }
        if (boundary_coefficients == NULL ||
            boundary_static_total == NULL ||
            boundary_a_projection == NULL ||
            (has_dashpot_elements && boundary_c_projection == NULL)) {
            if (boundary_c_projection == NULL && has_dashpot_elements) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配稳态频响基础运动阻尼投影数组失败");
            } else {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配稳态频响基础运动边界响应数组失败");
            }
            status = error->code;
            goto cleanup;
        }
    }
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
    if (has_imaginary_load) {
        load_imag_global = (double *)calloc(
            global_dof_count > 0 ? global_dof_count : 1,
            sizeof(*load_imag_global));
    }
    if (has_rhs_imag) {
        forces_imag = (double *)calloc(mode_count_size,
                                       sizeof(*forces_imag));
    }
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
        global_dof == NULL ||
        (has_imaginary_load && load_imag_global == NULL) ||
        (has_rhs_imag && forces_imag == NULL)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响结果数组失败");
        status = error->code;
        goto cleanup;
    }
    if (has_dashpot_elements) {
        if (mode_count_size > SIZE_MAX / mode_count_size) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "稳态频响模态阻尼矩阵大小溢出");
            status = error->code;
            goto cleanup;
        }
        matrix_size = mode_count_size * mode_count_size;
        if (matrix_size > SIZE_MAX / sizeof(*matrix_real)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "稳态频响模态阻尼矩阵大小溢出");
            status = error->code;
            goto cleanup;
        }
        c_modal = (double *)calloc(matrix_size, sizeof(*c_modal));
        matrix_real = (double *)malloc(matrix_size * sizeof(*matrix_real));
        matrix_imag = (double *)malloc(matrix_size * sizeof(*matrix_imag));
        rhs_real = (double *)malloc(mode_count_size * sizeof(*rhs_real));
        rhs_imag = (double *)malloc(mode_count_size * sizeof(*rhs_imag));
        if (c_modal == NULL || matrix_real == NULL || matrix_imag == NULL ||
            rhs_real == NULL || rhs_imag == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配稳态频响阻尼器模态矩阵失败");
            status = error->code;
            goto cleanup;
        }
        if (!dashpot_frequency_dependent) {
            status = steady_dashpot_modal_matrix(
                model, modes, 0.0, c_modal, &c_modal_nonzero, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }

    for (l = 0; l < frequency_count; ++l) {
        double omega = frequencies_rad[l];
        double frequency_cycles = omega / (2.0 * steady_pi);
        size_t disp_base = (size_t)l * global_dof_count;
        size_t factor_base = (size_t)l * mode_count_size;
        ccx_int mode_index;

        result->omegas[l] = omega;
        result->frequencies[l] = frequency_cycles;
        if (has_dashpot_elements && dashpot_frequency_dependent) {
            memset(c_modal, 0, matrix_size * sizeof(*c_modal));
            status = steady_dashpot_modal_matrix(
                model, modes, frequency_cycles, c_modal, &c_modal_nonzero,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (has_boundary) {
            status = ccx_steady_evaluate_boundary_coefficients(
                model, &boundary_bases, omega, frequency_cycles,
                boundary_coefficients, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = ccx_steady_combine_boundary_bases(
                &boundary_bases, boundary_coefficients, global_dof_count,
                mode_count_size, has_dashpot_elements,
                boundary_static_total, boundary_a_projection,
                boundary_c_projection, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            if (has_dashpot_elements && dashpot_frequency_dependent) {
                status = ccx_steady_dashpot_displacement_vector(
                    model, modes, boundary_static_total, frequency_cycles,
                    boundary_c_projection, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        }
        dyn_evaluate_load_vector(model, &system.loads, frequency_cycles,
                                 system.free_count,
                                 system.global_dof_count, NULL, load_global);
        steady_project_forces(modes, load_global, modes->mode_count,
                              global_dof_count, forces);
        if (has_imaginary_load) {
            dyn_evaluate_load_vector(model, &imaginary_loads,
                                     frequency_cycles, system.free_count,
                                     system.global_dof_count, NULL,
                                     load_imag_global);
            steady_project_forces(modes, load_imag_global, modes->mode_count,
                                  global_dof_count, forces_imag);
        } else if (has_rhs_imag) {
            memset(forces_imag, 0,
                   mode_count_size * sizeof(*forces_imag));
        }
        if (has_boundary) {
            double omega_squared = omega * omega;

            for (mode_index = 0; mode_index < modes->mode_count;
                 ++mode_index) {
                double c_term = (boundary_c_projection != NULL)
                                    ? boundary_c_projection[mode_index]
                                    : 0.0;
                double mode_omega = sqrt(modes->eigenvalues[mode_index]);
                double rhs_damping;

                if (boundary_direct_damping) {
                    rhs_damping = fric[mode_index];
                } else {
                    rhs_damping = (mode_omega > 1.0e-10)
                                      ? boundary_alpha_damping
                                      : 0.0;
                }
                forces[mode_index] +=
                    omega_squared * boundary_a_projection[mode_index];
                forces_imag[mode_index] +=
                    -omega * rhs_damping *
                        boundary_a_projection[mode_index] -
                    omega * c_term;
                if (!isfinite(forces[mode_index]) ||
                    !isfinite(forces_imag[mode_index])) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "稳态频响指定位移等效力非有限");
                    status = error->code;
                    goto cleanup;
                }
            }
        }
        if (!has_dashpot_elements || !c_modal_nonzero) {
            for (mode_index = 0; mode_index < modes->mode_count;
                 ++mode_index) {
                double lambda = modes->eigenvalues[mode_index];
                double x = lambda - omega * omega;
                double y = structural[mode_index] + fric[mode_index] * omega;
                double denominator = x * x + y * y;
                double q_real;
                double q_imag;
                double f_re = forces[mode_index];
                double f_im = has_rhs_imag
                                  ? forces_imag[mode_index]
                                  : 0.0;
                const double *shape =
                    &modes->mode_shapes[(size_t)mode_index *
                                        global_dof_count];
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
                q_real = (f_re * x + f_im * y) / denominator;
                q_imag = (f_im * x - f_re * y) / denominator;
                if (!isfinite(q_real) || !isfinite(q_imag)) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "稳态频响模态坐标非有限");
                    status = error->code;
                    goto cleanup;
                }
                result->modal_factor_real[factor_base +
                                          (size_t)mode_index] = q_real;
                result->modal_factor_imag[factor_base +
                                          (size_t)mode_index] = q_imag;
                for (d = 0; d < global_dof_count; ++d) {
                    result->displacements_real[disp_base + d] +=
                        shape[d] * q_real;
                    result->displacements_imag[disp_base + d] +=
                        shape[d] * q_imag;
                }
            }
        } else {
            size_t row;
            size_t col;

            for (mode_index = 0; mode_index < modes->mode_count;
                 ++mode_index) {
                double lambda = modes->eigenvalues[mode_index];
                double x = lambda - omega * omega;
                double frequency_scale =
                    fabs(lambda) + fabs(omega * omega);
                int row_zero = 1;

                if (frequency_scale <= 0.0) {
                    frequency_scale = 1.0;
                }
                for (col = 0; col < mode_count_size; ++col) {
                    if (c_modal[(size_t)mode_index * mode_count_size + col] !=
                        0.0) {
                        row_zero = 0;
                        break;
                    }
                }
                if (row_zero && structural[mode_index] == 0.0 &&
                    fric[mode_index] == 0.0 &&
                    fabs(x) <= 1.0e-12 * frequency_scale) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "稳态频响在无阻尼共振频率处奇异");
                    status = error->code;
                    goto cleanup;
                }
            }
            for (row = 0; row < mode_count_size; ++row) {
                double lambda = modes->eigenvalues[row];

                for (col = 0; col < mode_count_size; ++col) {
                    double real_value = 0.0;
                    double imag_value;

                    if (row == col) {
                        real_value = lambda - omega * omega;
                    }
                    imag_value =
                        omega * c_modal[row * mode_count_size + col];
                    if (row == col) {
                        imag_value += structural[row] + fric[row] * omega;
                    }
                    matrix_real[row * mode_count_size + col] = real_value;
                    matrix_imag[row * mode_count_size + col] = imag_value;
                }
                rhs_real[row] = forces[row];
                rhs_imag[row] =
                    has_rhs_imag ? forces_imag[row] : 0.0;
            }
            status = steady_complex_solve(
                modes->mode_count, matrix_real, matrix_imag, rhs_real,
                rhs_imag,
                &result->modal_factor_real[factor_base],
                &result->modal_factor_imag[factor_base], error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (mode_index = 0; mode_index < modes->mode_count;
                 ++mode_index) {
                const double *shape =
                    &modes->mode_shapes[(size_t)mode_index *
                                        global_dof_count];
                double q_real = result->modal_factor_real[
                    factor_base + (size_t)mode_index];
                double q_imag = result->modal_factor_imag[
                    factor_base + (size_t)mode_index];
                size_t d;

                for (d = 0; d < global_dof_count; ++d) {
                    result->displacements_real[disp_base + d] +=
                        shape[d] * q_real;
                    result->displacements_imag[disp_base + d] +=
                        shape[d] * q_imag;
                }
            }
        }
        if (has_boundary) {
            for (i = 0; i < global_dof_count; ++i) {
                result->displacements_real[disp_base + i] +=
                    boundary_static_total[i];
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
            if (has_imaginary_load) {
                result->reactions_imag[disp_base + i] -=
                    load_imag_global[i];
            }
        }
    }
    status = CCX_OK;

cleanup:
    ccx_steady_boundary_bases_free(&boundary_bases);
    free(boundary_c_projection);
    free(boundary_a_projection);
    free(boundary_static_total);
    free(boundary_coefficients);
    free(global_dof);
    free(stiffness);
    free(forces_imag);
    free(forces);
    free(load_imag_global);
    free(load_global);
    free(rhs_imag);
    free(rhs_real);
    free(matrix_imag);
    free(matrix_real);
    free(c_modal);
    free(fric);
    free(structural);
    free(frequencies_rad);
    dyn_load_set_free(&imaginary_loads);
    dyn_system_free(&system);
    if (status != CCX_OK) {
        ccx_steady_state_result_free(result);
        ccx_eigen_result_free(modes);
    }
    return status;
}
