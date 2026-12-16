/*
 * 稳态频响非简谐周期响应（*STEADY STATE DYNAMICS,HARMONIC=NO）：
 * 对时间周期指定位移与外载按周期采样、实数离散傅里叶变换、逐谐波复用
 * 稳态复频响模态叠加求解，再按旧程序相位约定重构各时间点位移/反力。
 */

#include "analysis_steady_internal.h"
#include "analysis_steady_boundary.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* 圆周率，用于角频率与时间采样换算。 */
static const double steady_nh_pi = 3.14159265358979323846;

/*
 * 对长度 n 的实序列做与旧程序 SLATEC drfftf 一致排列和归一化的实数
 * 离散傅里叶变换：输出 coeff[0] 为直流均值；m>=1 时 coeff[2m-1] 为第 m
 * 谐波余弦系数、coeff[2m] 为对应负正弦系数；n 为偶数时 coeff[n-1] 为
 * Nyquist 项。非直流项乘 2/n，直流项除 2 后为均值。
 * samples：实序列；n：序列长度；coeff：输出长度 n 的系数数组；
 * error：错误对象。返回值：成功返回 CCX_OK，非有限返回 CCX_ERR_SOLVER。
 */
static int steady_nh_dft(const double *samples, size_t n, double *coeff,
                         CcxError *error)
{
    size_t i;
    size_t m;
    double sum = 0.0;

    if (n == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "非简谐周期响应 DFT 采样点数必须为正");
        return error->code;
    }
    for (i = 0; i < n; ++i) {
        sum += samples[i];
    }
    coeff[0] = sum;
    for (m = 1; 2 * m < n; ++m) {
        double cosine = 0.0;
        double sine = 0.0;
        double base_angle = 2.0 * steady_nh_pi * (double)m / (double)n;

        for (i = 0; i < n; ++i) {
            double angle = base_angle * (double)i;

            cosine += samples[i] * cos(angle);
            sine += samples[i] * sin(angle);
        }
        coeff[2 * m - 1] = cosine;
        coeff[2 * m] = -sine;
    }
    if (n % 2 == 0) {
        double alternating = 0.0;

        for (i = 0; i < n; ++i) {
            alternating += (i % 2 == 0) ? samples[i] : -samples[i];
        }
        coeff[n - 1] = alternating;
    }
    for (i = 0; i < n; ++i) {
        coeff[i] = coeff[i] / (double)n * 2.0;
        if (!isfinite(coeff[i])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非简谐周期响应 DFT 系数非有限");
            return error->code;
        }
    }
    coeff[0] /= 2.0;
    return CCX_OK;
}

/*
 * 在给定时间更新并求解一个谐波分量的复响应，然后把该分量对时间历程
 * 位移与反力的贡献按旧程序幅值/相位规则累加到结果数组。
 * model：模型；spec：分析请求；modes：存储模态；result：结果数组；
 * bases/basis_coefficients/boundary_*：边界基与系数及投影缓存；
 * external_load：该谐波分量的整体外载系数向量（长度 global_dof_count）；
 * omega：该谐波角频率（rad/time）；component_index：谐波序号 l；
 * basic_index：基础频率序号 ii；nfour：时间点数；global_dof_count：整体
 * 自由度数；mode_count_size：模态数；has_boundary：是否存在边界基；
 * has_dashpot_elements/dashpot_frequency_dependent/c_modal_nonzero：阻尼器
 * 状态；c_modal/matrix_real/matrix_imag/rhs_real/rhs_imag/q_re/q_im：矩阵
 * 求解缓存；fric/structural/forces/forces_imag：模态阻尼与等效力缓存；
 * stiffness/global_dof：单元刚度内力缓存；disp_re/...：分量响应缓存；
 * boundary_direct_damping/boundary_alpha_damping：边界阻尼约定参数；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int steady_nh_solve_component(
    const CcxModel *model, const CcxEigenResult *modes,
    CcxSteadyStateResult *result,
    const CcxSteadyBoundaryBases *bases,
    const double *basis_coefficients, double *boundary_coefficients,
    double *boundary_static_total, double *boundary_a_projection,
    double *boundary_c_projection, const double *external_load,
    double omega, size_t component_index, size_t basic_index, size_t nfour,
    size_t global_dof_count, size_t mode_count_size, int has_boundary,
    int has_dashpot_elements, int dashpot_frequency_dependent,
    int c_modal_nonzero, double *c_modal, double *matrix_real,
    double *matrix_imag, double *rhs_real, double *rhs_imag, double *q_re,
    double *q_im, const double *fric, const double *structural,
    double *forces, double *forces_imag, double *stiffness,
    ccx_int *global_dof, double *disp_re, double *disp_im,
    double *react_re, double *react_im, int boundary_direct_damping,
    double boundary_alpha_damping, CcxError *error)
{
    double frequency_cycles = omega / (2.0 * steady_nh_pi);
    ccx_int mode_index;
    size_t g;
    size_t i;
    int status;
    double sine_phase = 0.0;

    if (has_boundary) {
        for (i = 0; i < (size_t)bases->count; ++i) {
            boundary_coefficients[i] =
                basis_coefficients[i * nfour + component_index];
        }
        status = ccx_steady_combine_boundary_bases(
            bases, boundary_coefficients, global_dof_count, mode_count_size,
            has_dashpot_elements, boundary_static_total,
            boundary_a_projection, boundary_c_projection, error);
        if (status != CCX_OK) {
            return status;
        }
        if (has_dashpot_elements && dashpot_frequency_dependent) {
            status = ccx_steady_dashpot_displacement_vector(
                model, modes, boundary_static_total, frequency_cycles,
                boundary_c_projection, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    steady_project_forces(modes, external_load, modes->mode_count,
                          global_dof_count, forces);
    memset(forces_imag, 0, mode_count_size * sizeof(*forces_imag));
    if (has_boundary) {
        double omega_squared = omega * omega;

        for (mode_index = 0; mode_index < modes->mode_count; ++mode_index) {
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
                              "非简谐周期响应指定位移等效力非有限");
                return error->code;
            }
        }
    }
    memset(disp_re, 0, global_dof_count * sizeof(*disp_re));
    memset(disp_im, 0, global_dof_count * sizeof(*disp_im));
    memset(react_re, 0, global_dof_count * sizeof(*react_re));
    memset(react_im, 0, global_dof_count * sizeof(*react_im));
    if (!has_dashpot_elements || !c_modal_nonzero) {
        for (mode_index = 0; mode_index < modes->mode_count; ++mode_index) {
            double lambda = modes->eigenvalues[mode_index];
            double x = lambda - omega * omega;
            double y = structural[mode_index] + fric[mode_index] * omega;
            double denominator = x * x + y * y;
            double f_re = forces[mode_index];
            double f_im = forces_imag[mode_index];
            double q_real;
            double q_imag;
            const double *shape =
                &modes->mode_shapes[(size_t)mode_index * global_dof_count];
            double frequency_scale = fabs(lambda) + fabs(omega * omega);

            if (frequency_scale <= 0.0) {
                frequency_scale = 1.0;
            }
            if (!isfinite(x) || !isfinite(y)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "非简谐周期响应分母实部或虚部非有限");
                return error->code;
            }
            if (y == 0.0 && fabs(x) <= 1.0e-12 * frequency_scale) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "非简谐周期响应在无阻尼共振频率处奇异");
                return error->code;
            }
            if (!isfinite(denominator) || !(denominator > 0.0)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "非简谐周期响应分母为零或溢出");
                return error->code;
            }
            q_real = (f_re * x + f_im * y) / denominator;
            q_imag = (f_im * x - f_re * y) / denominator;
            if (!isfinite(q_real) || !isfinite(q_imag)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "非简谐周期响应模态坐标非有限");
                return error->code;
            }
            for (g = 0; g < global_dof_count; ++g) {
                disp_re[g] += shape[g] * q_real;
                disp_im[g] += shape[g] * q_imag;
            }
        }
    } else {
        size_t row;
        size_t col;
        size_t matrix_size = mode_count_size * mode_count_size;

        for (mode_index = 0; mode_index < modes->mode_count; ++mode_index) {
            double lambda = modes->eigenvalues[mode_index];
            double x = lambda - omega * omega;
            double frequency_scale = fabs(lambda) + fabs(omega * omega);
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
                              "非简谐周期响应在无阻尼共振频率处奇异");
                return error->code;
            }
        }
        for (row = 0; row < mode_count_size; ++row) {
            double lambda = modes->eigenvalues[row];

            for (col = 0; col < mode_count_size; ++col) {
                double real_value =
                    (row == col) ? (lambda - omega * omega) : 0.0;
                double imag_value =
                    omega * c_modal[row * mode_count_size + col];

                if (row == col) {
                    imag_value += structural[row] + fric[row] * omega;
                }
                matrix_real[row * mode_count_size + col] = real_value;
                matrix_imag[row * mode_count_size + col] = imag_value;
            }
            rhs_real[row] = forces[row];
            rhs_imag[row] = forces_imag[row];
        }
        status = steady_complex_solve(modes->mode_count, matrix_real,
                                      matrix_imag, rhs_real, rhs_imag,
                                      q_re, q_im, error);
        if (status != CCX_OK) {
            return status;
        }
        (void)matrix_size;
        for (mode_index = 0; mode_index < modes->mode_count; ++mode_index) {
            const double *shape =
                &modes->mode_shapes[(size_t)mode_index * global_dof_count];

            for (g = 0; g < global_dof_count; ++g) {
                disp_re[g] += shape[g] * q_re[mode_index];
                disp_im[g] += shape[g] * q_im[mode_index];
            }
        }
    }
    if (has_boundary) {
        for (g = 0; g < global_dof_count; ++g) {
            disp_re[g] += boundary_static_total[g];
        }
    }
    status = steady_add_internal_force(model, disp_re, react_re, stiffness,
                                       global_dof, error);
    if (status != CCX_OK) {
        return status;
    }
    status = steady_add_internal_force(model, disp_im, react_im, stiffness,
                                       global_dof, error);
    if (status != CCX_OK) {
        return status;
    }
    for (g = 0; g < global_dof_count; ++g) {
        react_re[g] -= external_load[g];
        if (!isfinite(react_re[g]) || !isfinite(react_im[g])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非简谐周期响应反力非有限");
            return error->code;
        }
    }
    if (component_index != 0 && component_index % 2 == 0) {
        sine_phase = steady_nh_pi / 2.0;
    }
    for (g = 0; g < global_dof_count; ++g) {
        double disp_phase;
        double react_phase;
        double disp_mag;
        double react_mag;
        double disp_real_part = disp_re[g];
        double react_real_part = react_re[g];
        size_t j;

        disp_mag = sqrt(disp_re[g] * disp_re[g] + disp_im[g] * disp_im[g]);
        if (fabs(disp_real_part) < 1.0e-10) {
            disp_phase = (disp_im[g] > 0.0) ? steady_nh_pi / 2.0
                                            : -steady_nh_pi / 2.0;
        } else {
            disp_phase = atan(disp_im[g] / disp_real_part);
            if (disp_real_part < 0.0) {
                disp_phase += steady_nh_pi;
            }
        }
        disp_phase += sine_phase;
        react_mag = sqrt(react_re[g] * react_re[g] +
                         react_im[g] * react_im[g]);
        if (fabs(react_real_part) < 1.0e-10) {
            react_phase = (react_im[g] > 0.0) ? steady_nh_pi / 2.0
                                              : -steady_nh_pi / 2.0;
        } else {
            react_phase = atan(react_im[g] / react_real_part);
            if (react_real_part < 0.0) {
                react_phase += steady_nh_pi;
            }
        }
        react_phase += sine_phase;
        if (!isfinite(disp_mag) || !isfinite(disp_phase) ||
            !isfinite(react_mag) || !isfinite(react_phase)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非简谐周期响应幅值或相位非有限");
            return error->code;
        }
        for (j = 0; j < nfour; ++j) {
            size_t block = basic_index * nfour + j;
            size_t base = block * global_dof_count;
            double time = result->frequencies[block];
            double disp_value =
                disp_mag * cos(omega * time + disp_phase);
            double react_value =
                react_mag * cos(omega * time + react_phase);

            if (!isfinite(disp_value) || !isfinite(react_value)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "非简谐周期响应时间重构非有限");
                return error->code;
            }
            result->displacements_real[base + g] += disp_value;
            result->reactions_real[base + g] += react_value;
        }
    }
    return CCX_OK;
}

/*
 * 执行非简谐周期响应分析（*STEADY STATE DYNAMICS,HARMONIC=NO）。
 * 复用前一 *FREQUENCY,STORAGE=YES 步的特征模态、模态阻尼与边界静态场，
 * 对时间周期 *BOUNDARY,AMPLITUDE 指定位移与外载采样并做 DFT，逐基础频率
 * 逐谐波求解复响应后重构全部时间点位移/反力块。
 * model：模型；spec：分析请求；result：输出非简谐结果；modes：输出特征
 * 模态；error：错误对象。返回值：成功返回 CCX_OK，失败时释放 result 与
 * modes 并返回相应错误码。
 */
int ccx_analyze_steady_state_nonharmonic(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         CcxSteadyStateResult *result,
                                         CcxEigenResult *modes,
                                         CcxError *error)
{
    CcxDynamicSystem system;
    CcxAnalysisSpec frequency_spec;
    CcxModel frequency_model;
    CcxSteadyBoundaryBases bases;
    double *frequencies_rad = NULL;
    ccx_int basic_count = 0;
    double *fric = NULL;
    double *structural = NULL;
    double *load_global = NULL;
    double *load_coeff = NULL;
    double *forces = NULL;
    double *forces_imag = NULL;
    double *stiffness = NULL;
    ccx_int *global_dof = NULL;
    double *disp_re = NULL;
    double *disp_im = NULL;
    double *react_re = NULL;
    double *react_im = NULL;
    double *q_re = NULL;
    double *q_im = NULL;
    double *basis_coeffs = NULL;
    double *boundary_coefficients = NULL;
    double *boundary_static_total = NULL;
    double *boundary_a_projection = NULL;
    double *boundary_c_projection = NULL;
    double *c_modal = NULL;
    double *matrix_real = NULL;
    double *matrix_imag = NULL;
    double *rhs_real = NULL;
    double *rhs_imag = NULL;
    size_t global_dof_count = (size_t)model->node_count * 6;
    size_t mode_count_size;
    size_t nfour;
    size_t total_blocks;
    size_t basic_index_size;
    int has_boundary = 0;
    int has_dashpot_elements = 0;
    int dashpot_frequency_dependent = 0;
    int c_modal_nonzero = 0;
    int has_external_load = 0;
    int boundary_direct_damping = 0;
    double boundary_alpha_damping = 0.0;
    double tmin;
    double tmax;
    ccx_int effective_points;
    double effective_bias;
    int status = CCX_OK;
    ccx_int ii;
    ccx_int ll;

    memset(&system, 0, sizeof(system));
    ccx_steady_boundary_bases_init(&bases);
    if (model == NULL || spec == NULL || result == NULL || modes == NULL ||
        error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "非简谐周期响应分析参数为空");
        return error->code;
    }
    if (spec->steady_state_harmonic != 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "当前请求不是 HARMONIC=NO 非简谐周期响应");
        return error->code;
    }
    if (spec->steady_base_motion_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*STEADY STATE DYNAMICS,HARMONIC=NO 暂不支持 *BASE MOTION");
        status = error->code;
        goto cleanup;
    }
    if (spec->node_file_u || spec->node_file_rot || spec->node_file_rf ||
        spec->node_file_pu || spec->el_file_s || spec->el_file_e ||
        spec->el_file_phs || spec->el_print_s || spec->el_print_e ||
        steady_model_has_imaginary_load(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*STEADY STATE DYNAMICS,HARMONIC=NO 暂不支持文件输出、"
                      "*EL PRINT 或 LOAD CASE=2 复载荷");
        status = error->code;
        goto cleanup;
    }
    nfour = (size_t)spec->steady_state_time_points;
    if (nfour == 0 || nfour > 100000) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "非简谐周期响应时间采样点数 nfour 无效");
        status = error->code;
        goto cleanup;
    }
    tmin = spec->steady_state_tmin;
    tmax = spec->steady_state_tmax;
    if (!isfinite(tmin) || !isfinite(tmax) || !(tmax > tmin)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "非简谐周期响应时间范围无效");
        status = error->code;
        goto cleanup;
    }
    if (!isfinite(spec->steady_state_frequency_lower) ||
        !isfinite(spec->steady_state_frequency_upper) ||
        spec->steady_state_frequency_lower < 0.0 ||
        spec->steady_state_frequency_upper <
            spec->steady_state_frequency_lower ||
        spec->steady_state_frequency_points < 1) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "非简谐周期响应频率范围无效");
        status = error->code;
        goto cleanup;
    }
    effective_points = spec->steady_state_frequency_points;
    if (effective_points < 2) {
        effective_points = 2;
    }
    effective_bias = spec->steady_state_bias;
    if (!isfinite(effective_bias) || !(effective_bias > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "非简谐周期响应频率 bias 无效");
        status = error->code;
        goto cleanup;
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
    status = steady_build_frequency_list(
        modes, spec->steady_state_frequency_lower,
        spec->steady_state_frequency_upper, effective_points,
        effective_bias, &frequencies_rad, &basic_count, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    basic_index_size = (size_t)basic_count;
    if (basic_index_size > SIZE_MAX / nfour) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "非简谐周期响应时间块数量溢出");
        status = error->code;
        goto cleanup;
    }
    total_blocks = basic_index_size * nfour;
    has_dashpot_elements = steady_model_has_dashpot(model);
    dashpot_frequency_dependent =
        ccx_model_has_frequency_dependent_dashpot(model);
    status = ccx_steady_build_nonharmonic_boundary_bases(
        model, spec, &system, modes, global_dof_count, mode_count_size,
        has_dashpot_elements, dashpot_frequency_dependent, &bases, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    has_boundary = (bases.count > 0) ? 1 : 0;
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
        if ((size_t)bases.count > SIZE_MAX / nfour) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "非简谐周期响应边界系数数组大小溢出");
            status = error->code;
            goto cleanup;
        }
        basis_coeffs = (double *)calloc((size_t)bases.count * nfour,
                                        sizeof(*basis_coeffs));
        boundary_coefficients = (double *)calloc(
            (size_t)bases.count, sizeof(*boundary_coefficients));
        boundary_static_total = (double *)calloc(
            global_dof_count > 0 ? global_dof_count : 1,
            sizeof(*boundary_static_total));
        boundary_a_projection = (double *)calloc(
            mode_count_size > 0 ? mode_count_size : 1,
            sizeof(*boundary_a_projection));
        if (has_dashpot_elements) {
            boundary_c_projection = (double *)calloc(
                mode_count_size > 0 ? mode_count_size : 1,
                sizeof(*boundary_c_projection));
        }
        if (basis_coeffs == NULL || boundary_coefficients == NULL ||
            boundary_static_total == NULL ||
            boundary_a_projection == NULL ||
            (has_dashpot_elements && boundary_c_projection == NULL)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配非简谐周期响应边界系数数组失败");
            status = error->code;
            goto cleanup;
        }
        for (int b = 0; b < bases.count; ++b) {
            ccx_int amp = bases.items[b].amplitude_index;

            if (amp < 0) {
                basis_coeffs[(size_t)b * nfour] = 1.0;
            } else {
                double *seq = (double *)malloc(nfour * sizeof(*seq));
                double *coeff = (double *)malloc(nfour * sizeof(*coeff));

                if (seq == NULL || coeff == NULL) {
                    free(seq);
                    free(coeff);
                    ccx_error_set(error, CCX_ERR_MEMORY, 0,
                                  "分配非简谐边界振幅采样数组失败");
                    status = error->code;
                    goto cleanup;
                }
                for (size_t l = 0; l < nfour; ++l) {
                    double time =
                        tmin + (tmax - tmin) * (double)l / (double)nfour;

                    seq[l] = ccx_model_amplitude_value_time(
                        model, amp, time, 0.0);
                    if (!isfinite(seq[l])) {
                        free(seq);
                        free(coeff);
                        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                      "边界振幅时间采样非有限");
                        status = error->code;
                        goto cleanup;
                    }
                }
                status = steady_nh_dft(seq, nfour, coeff, error);
                free(seq);
                if (status != CCX_OK) {
                    free(coeff);
                    goto cleanup;
                }
                for (size_t l = 0; l < nfour; ++l) {
                    basis_coeffs[(size_t)b * nfour + l] = coeff[l];
                }
                free(coeff);
            }
        }
    }
    has_external_load = (model->load_count > 0 || model->dload_count > 0);
    if (has_external_load) {
        size_t count = nfour * global_dof_count;
        double *samples;
        double *seq;
        double *coeff;

        if (global_dof_count > 0 &&
            nfour > SIZE_MAX / global_dof_count) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "非简谐周期响应载荷采样数组大小溢出");
            status = error->code;
            goto cleanup;
        }
        samples = (double *)calloc(count > 0 ? count : 1,
                                   sizeof(*samples));
        seq = (double *)malloc(nfour * sizeof(*seq));
        coeff = (double *)malloc(nfour * sizeof(*coeff));
        load_coeff = (double *)calloc(count > 0 ? count : 1,
                                      sizeof(*load_coeff));
        if (samples == NULL || seq == NULL || coeff == NULL ||
            load_coeff == NULL) {
            free(samples);
            free(seq);
            free(coeff);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配非简谐周期响应载荷采样数组失败");
            status = error->code;
            goto cleanup;
        }
        for (size_t l = 0; l < nfour; ++l) {
            double time =
                tmin + (tmax - tmin) * (double)l / (double)nfour;

            dyn_evaluate_load_vector(
                model, &system.loads, time, system.free_count,
                system.global_dof_count, NULL,
                &samples[l * global_dof_count]);
        }
        for (size_t g = 0; g < global_dof_count; ++g) {
            for (size_t l = 0; l < nfour; ++l) {
                seq[l] = samples[l * global_dof_count + g];
            }
            status = steady_nh_dft(seq, nfour, coeff, error);
            if (status != CCX_OK) {
                free(samples);
                free(seq);
                free(coeff);
                goto cleanup;
            }
            for (size_t l = 0; l < nfour; ++l) {
                load_coeff[l * global_dof_count + g] = coeff[l];
            }
        }
        free(samples);
        free(seq);
        free(coeff);
    }
    if (total_blocks > SIZE_MAX / (global_dof_count > 0 ? global_dof_count
                                                        : 1)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "非简谐周期响应结果数组大小溢出");
        status = error->code;
        goto cleanup;
    }
    result->is_nonharmonic = 1;
    result->frequency_count = (ccx_int)total_blocks;
    result->mode_count = modes->mode_count;
    result->node_count = model->node_count;
    result->frequencies = (double *)calloc(
        total_blocks > 0 ? total_blocks : 1,
        sizeof(*result->frequencies));
    result->omegas = (double *)calloc(
        total_blocks > 0 ? total_blocks : 1, sizeof(*result->omegas));
    result->displacements_real = (double *)calloc(
        total_blocks * global_dof_count > 0
            ? total_blocks * global_dof_count
            : 1,
        sizeof(*result->displacements_real));
    result->reactions_real = (double *)calloc(
        total_blocks * global_dof_count > 0
            ? total_blocks * global_dof_count
            : 1,
        sizeof(*result->reactions_real));
    if (result->frequencies == NULL || result->omegas == NULL ||
        result->displacements_real == NULL ||
        result->reactions_real == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配非简谐周期响应结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (ii = 0; ii < basic_count; ++ii) {
        double omega_basic = frequencies_rad[ii];
        double period;

        if (!isfinite(omega_basic) || omega_basic < 0.0) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非简谐周期响应基础频率无效");
            status = error->code;
            goto cleanup;
        }
        period = (omega_basic > 1.0e-12)
                     ? (2.0 * steady_nh_pi / omega_basic)
                     : (tmax - tmin);
        for (ll = 0; ll < (ccx_int)nfour; ++ll) {
            size_t block = (size_t)ii * nfour + (size_t)ll;

            result->frequencies[block] =
                tmin + period * (double)ll / (double)nfour;
            result->omegas[block] = omega_basic;
        }
    }
    fric = (double *)calloc(mode_count_size, sizeof(*fric));
    structural = (double *)calloc(mode_count_size, sizeof(*structural));
    load_global = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*load_global));
    forces = (double *)calloc(mode_count_size, sizeof(*forces));
    forces_imag = (double *)calloc(mode_count_size, sizeof(*forces_imag));
    stiffness = (double *)malloc(
        (size_t)CCX_MAX_ELEMENT_DOFS * (size_t)CCX_MAX_ELEMENT_DOFS *
        sizeof(*stiffness));
    global_dof = (ccx_int *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                   sizeof(*global_dof));
    disp_re = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*disp_re));
    disp_im = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*disp_im));
    react_re = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*react_re));
    react_im = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*react_im));
    q_re = (double *)calloc(mode_count_size, sizeof(*q_re));
    q_im = (double *)calloc(mode_count_size, sizeof(*q_im));
    if (fric == NULL || structural == NULL || load_global == NULL ||
        forces == NULL || forces_imag == NULL || stiffness == NULL ||
        global_dof == NULL || disp_re == NULL || disp_im == NULL ||
        react_re == NULL || react_im == NULL || q_re == NULL ||
        q_im == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配非简谐周期响应工作数组失败");
        status = error->code;
        goto cleanup;
    }
    status = steady_build_damping(spec, modes, fric, structural, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    if (has_dashpot_elements) {
        size_t matrix_size = mode_count_size * mode_count_size;

        if (mode_count_size > SIZE_MAX / mode_count_size ||
            matrix_size > SIZE_MAX / sizeof(*matrix_real)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "非简谐周期响应阻尼器矩阵大小溢出");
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
                          "分配非简谐周期响应阻尼器模态矩阵失败");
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
    for (ii = 0; ii < basic_count; ++ii) {
        double omega_basic = frequencies_rad[ii];

        for (ll = 0; ll < (ccx_int)nfour; ++ll) {
            size_t component_index = (size_t)ll;
            double harmonic_order =
                floor((double)(ll + 1) / 2.0 + 0.1);
            double omega = omega_basic * harmonic_order;
            int current_nonzero = c_modal_nonzero;

            if (!isfinite(omega)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "非简谐周期响应谐波频率非有限");
                status = error->code;
                goto cleanup;
            }
            if (load_coeff != NULL) {
                memcpy(load_global,
                       &load_coeff[(size_t)ll * global_dof_count],
                       global_dof_count * sizeof(*load_global));
            } else {
                memset(load_global, 0,
                       global_dof_count * sizeof(*load_global));
            }
            if (has_dashpot_elements && dashpot_frequency_dependent) {
                double frequency_cycles = omega / (2.0 * steady_nh_pi);

                memset(c_modal, 0,
                       mode_count_size * mode_count_size * sizeof(*c_modal));
                status = steady_dashpot_modal_matrix(
                    model, modes, frequency_cycles, c_modal, &c_modal_nonzero,
                    error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                current_nonzero = c_modal_nonzero;
            }
            status = steady_nh_solve_component(
                model, modes, result, &bases, basis_coeffs,
                boundary_coefficients, boundary_static_total,
                boundary_a_projection, boundary_c_projection, load_global,
                omega, component_index, (size_t)ii, nfour, global_dof_count,
                mode_count_size, has_boundary, has_dashpot_elements,
                dashpot_frequency_dependent, current_nonzero, c_modal,
                matrix_real, matrix_imag, rhs_real, rhs_imag, q_re, q_im,
                fric, structural, forces, forces_imag, stiffness, global_dof,
                disp_re, disp_im, react_re, react_im, boundary_direct_damping,
                boundary_alpha_damping, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    status = CCX_OK;

cleanup:
    ccx_steady_boundary_bases_free(&bases);
    free(rhs_imag);
    free(rhs_real);
    free(matrix_imag);
    free(matrix_real);
    free(c_modal);
    free(boundary_c_projection);
    free(boundary_a_projection);
    free(boundary_static_total);
    free(boundary_coefficients);
    free(basis_coeffs);
    free(q_im);
    free(q_re);
    free(react_im);
    free(react_re);
    free(disp_im);
    free(disp_re);
    free(global_dof);
    free(stiffness);
    free(forces_imag);
    free(forces);
    free(load_coeff);
    free(load_global);
    free(structural);
    free(fric);
    free(frequencies_rad);
    dyn_system_free(&system);
    if (status != CCX_OK) {
        ccx_steady_state_result_free(result);
        ccx_eigen_result_free(modes);
    }
    return status;
}
