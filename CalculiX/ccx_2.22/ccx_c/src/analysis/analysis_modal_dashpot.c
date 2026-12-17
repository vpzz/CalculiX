/*
 * 模态动力阻尼器投影与耦合模态方程积分源文件。
 * 本模块按既有连接单元阻尼矩阵构造常值阻尼器物理阻尼矩阵在存储模态
 * 空间的投影 C_modal，并用状态空间矩阵指数对耦合模态方程做精确步进。
 */

#include "analysis_modal_internal.h"
#include "connection.h"

/*
 * 计算两个 n 阶方阵的乘积 out = a*b（行主序）。
 * a、b：输入矩阵，长度 n*n；n：矩阵阶数；out：输出矩阵，长度 n*n，
 * 不得与 a 或 b 重叠。无返回值。
 */
static void modal_dashpot_matrix_multiply(const double *a, const double *b,
                                          size_t n, double *out)
{
    size_t i;
    size_t j;
    size_t k;

    for (i = 0; i < n; ++i) {
        for (j = 0; j < n; ++j) {
            double sum = 0.0;

            for (k = 0; k < n; ++k) {
                sum += a[i * n + k] * b[k * n + j];
            }
            out[i * n + j] = sum;
        }
    }
}

/*
 * 用缩放平方泰勒级数计算 n 阶方阵的矩阵指数 exp(a)。
 * a：输入矩阵，长度 n*n（行主序）；n：矩阵阶数；result：输出矩阵，
 * 长度 n*n；error：错误对象。先将矩阵范数缩放到不超过 0.5，再用 24 项
 * 泰勒级数求和并逐次平方；输入或中间结果非有限、内存不足返回错误码。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int modal_dashpot_matrix_exp(const double *a, size_t n,
                                    double *result, CcxError *error)
{
    double *scaled = NULL;
    double *term = NULL;
    double *next = NULL;
    double *sum = NULL;
    size_t total;
    double norm = 0.0;
    int scale = 0;
    size_t i;
    size_t j;
    size_t k;
    int status = CCX_OK;

    if (n == 0 || n > SIZE_MAX / n) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "模态动力矩阵指数阶数无效");
        return error->code;
    }
    total = n * n;
    if (total > SIZE_MAX / sizeof(double)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "模态动力矩阵指数尺寸溢出");
        return error->code;
    }
    for (k = 0; k < total; ++k) {
        if (!isfinite(a[k])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "模态动力状态矩阵包含非有限值");
            return error->code;
        }
    }
    for (j = 0; j < n; ++j) {
        double column_sum = 0.0;

        for (i = 0; i < n; ++i) {
            column_sum += fabs(a[i * n + j]);
        }
        if (column_sum > norm) {
            norm = column_sum;
        }
    }
    if (!isfinite(norm)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "模态动力状态矩阵范数非有限");
        return error->code;
    }
    while (norm > 0.5 && scale < 1074) {
        norm *= 0.5;
        ++scale;
    }
    scaled = (double *)calloc(total, sizeof(*scaled));
    term = (double *)calloc(total, sizeof(*term));
    next = (double *)calloc(total, sizeof(*next));
    sum = (double *)calloc(total, sizeof(*sum));
    if (scaled == NULL || term == NULL || next == NULL || sum == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配模态动力矩阵指数数组失败");
        status = error->code;
        goto cleanup;
    }
    for (k = 0; k < total; ++k) {
        scaled[k] = ldexp(a[k], -scale);
    }
    for (i = 0; i < n; ++i) {
        term[i * n + i] = 1.0;
        sum[i * n + i] = 1.0;
    }
    for (k = 1; k <= 24; ++k) {
        double factor = 1.0 / (double)k;

        modal_dashpot_matrix_multiply(term, scaled, n, next);
        for (i = 0; i < total; ++i) {
            next[i] *= factor;
            if (!isfinite(next[i])) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "模态动力矩阵指数级数非有限");
                status = error->code;
                goto cleanup;
            }
            sum[i] += next[i];
        }
        {
            double *swap = term;

            term = next;
            next = swap;
        }
    }
    for (i = 0; i < (size_t)scale; ++i) {
        modal_dashpot_matrix_multiply(sum, sum, n, next);
        for (j = 0; j < total; ++j) {
            if (!isfinite(next[j])) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "模态动力矩阵指数平方非有限");
                status = error->code;
                goto cleanup;
            }
        }
        {
            double *swap = sum;

            sum = next;
            next = swap;
        }
    }
    for (k = 0; k < total; ++k) {
        if (!isfinite(sum[k])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "模态动力矩阵指数结果非有限");
            status = error->code;
            goto cleanup;
        }
        result[k] = sum[k];
    }
    status = CCX_OK;

cleanup:
    free(sum);
    free(next);
    free(term);
    free(scaled);
    return status;
}

/*
 * 构造常值阻尼器单元的模态投影阻尼矩阵 C_modal,ij = phi_i^T C phi_j。
 * model：模型；modes：质量归一化存储模态；c_modal：输出 mode_count 阶
 * 行主序矩阵（函数内先清零再累加）；nonzero：输出是否存在非零元素；
 * error：错误对象。支持 DASHPOTA/DASHPOT1/DASHPOT2 的既有连接阻尼矩阵
 * 路径，使用自由/依赖展开后的整体模态振型做投影；频率相关阻尼器表明确
 * 报错。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_modal_dashpot_matrix(const CcxModel *model,
                             const CcxEigenResult *modes,
                             double *c_modal, int *nonzero, CcxError *error)
{
    size_t element_index;
    size_t global_dof_count;
    size_t mode_count;
    ccx_int global_dof[12];
    size_t total;
    size_t k;

    if (model == NULL || modes == NULL || c_modal == NULL ||
        nonzero == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "模态动力阻尼器投影参数为空");
        return error->code;
    }
    *nonzero = 0;
    if (modes->mode_count <= 0 || modes->mode_shapes == NULL) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "模态动力阻尼器投影缺少模态");
        return error->code;
    }
    global_dof_count = (size_t)model->node_count * 6;
    mode_count = (size_t)modes->mode_count;
    if (mode_count > SIZE_MAX / mode_count) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "模态动力阻尼矩阵尺寸溢出");
        return error->code;
    }
    total = mode_count * mode_count;
    memset(c_modal, 0, total * sizeof(*c_modal));
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        double coordinates[CCX_MAX_ELEMENT_NODES][3];
        double local_damping[12 * 12];
        int local_count;
        int node_index;
        size_t i;
        size_t j;
        int status;

        if (info == NULL || info->category != CCX_CATEGORY_DASHPOT) {
            continue;
        }
        if (element->dashpot_table_index != CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "模态动力不支持频率相关阻尼器表：%" PRId64,
                          element->id);
            return error->code;
        }
        local_count = element->node_count * info->dof_per_node;
        if (local_count <= 0 || local_count > 12 ||
            element->node_count > CCX_MAX_ELEMENT_NODES) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "阻尼器单元局部自由度数量无效");
            return error->code;
        }
        for (node_index = 0; node_index < element->node_count;
             ++node_index) {
            ccx_int node = element->node_index[node_index];

            if (node < 0 || node >= model->node_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "阻尼器单元节点索引无效：%" PRId64,
                              element->id);
                return error->code;
            }
            coordinates[node_index][0] = model->nodes[node].xyz[0];
            coordinates[node_index][1] = model->nodes[node].xyz[1];
            coordinates[node_index][2] = model->nodes[node].xyz[2];
        }
        status = ccx_connection_damping(element,
                                        (const double (*)[3])coordinates,
                                        local_damping, error);
        if (status != CCX_OK) {
            return status;
        }
        dyn_element_global_dofs(element, global_dof);
        for (i = 0; i < (size_t)local_count; ++i) {
            if (global_dof[i] < 0 ||
                (size_t)global_dof[i] >= global_dof_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "阻尼器单元自由度索引越界");
                return error->code;
            }
        }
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
                                  "模态动力阻尼器模态阻尼矩阵非有限");
                    return error->code;
                }
                c_modal[i * mode_count + j] += sum;
                if (i != j) {
                    c_modal[j * mode_count + i] += sum;
                }
            }
        }
    }
    for (k = 0; k < total; ++k) {
        if (!isfinite(c_modal[k])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "模态动力阻尼器模态阻尼矩阵非有限");
            return error->code;
        }
        if (c_modal[k] != 0.0) {
            *nonzero = 1;
        }
    }
    return CCX_OK;
}

/*
 * 在一个时间增量内积分耦合模态阻尼方程
 * q'' + (diag(2*zeta_i*omega_i) + C_modal) q' + diag(omega_i^2) q = f(t)。
 * mode_count：模态数；omega、zeta：各阶角频率和模态阻尼比；c_modal：
 * mode_count 阶阻尼器投影矩阵；h：时间增量；f0、f1：增量起点/终点广义力，
 * 增量内力按线性插值；q、v：输入为增量起点模态位移/速度，输出为终点值；
 * a：输出终点模态加速度；error：错误对象。采用含常数/线性输入增广状态的
 * 矩阵指数精确步进，支持非对角阻尼、刚体模态、临界/过阻尼和大阻尼稳定
 * 衰减。返回值：成功返回 CCX_OK，输入/数值/内存错误返回相应错误码。
 */
int ccx_modal_integrate_coupled(ccx_int mode_count, const double *omega,
                                const double *zeta, const double *c_modal,
                                double h, const double *f0, const double *f1,
                                double *q, double *v, double *a,
                                CcxError *error)
{
    size_t n;
    size_t m;
    size_t total;
    double *matrix = NULL;
    double *exponential = NULL;
    double *state = NULL;
    double *next_state = NULL;
    double *diagonal = NULL;
    size_t i;
    size_t j;
    int status = CCX_OK;

    if (mode_count <= 0 || omega == NULL || zeta == NULL ||
        c_modal == NULL || f0 == NULL || f1 == NULL || q == NULL ||
        v == NULL || a == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "耦合模态积分参数为空");
        return error->code;
    }
    if (!isfinite(h) || !(h > 0.0)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "耦合模态积分时间增量无效");
        return error->code;
    }
    n = (size_t)mode_count;
    if (n > (SIZE_MAX - 2) / 2 || n > SIZE_MAX / n) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "耦合模态状态矩阵尺寸溢出");
        return error->code;
    }
    m = 2 * n + 2;
    if (m > SIZE_MAX / m) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "耦合模态状态矩阵尺寸溢出");
        return error->code;
    }
    total = m * m;
    if (total > SIZE_MAX / sizeof(double)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "耦合模态状态矩阵尺寸溢出");
        return error->code;
    }
    for (i = 0; i < n; ++i) {
        if (!isfinite(omega[i]) || omega[i] < 0.0 ||
            !isfinite(zeta[i]) || zeta[i] < 0.0 ||
            !isfinite(f0[i]) || !isfinite(f1[i]) ||
            !isfinite(q[i]) || !isfinite(v[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "耦合模态积分输入无效或非有限");
            return error->code;
        }
        for (j = 0; j < n; ++j) {
            if (!isfinite(c_modal[i * n + j])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "耦合模态阻尼矩阵包含非有限值");
                return error->code;
            }
        }
    }
    matrix = (double *)calloc(total, sizeof(*matrix));
    exponential = (double *)calloc(total, sizeof(*exponential));
    state = (double *)calloc(m, sizeof(*state));
    next_state = (double *)calloc(m, sizeof(*next_state));
    diagonal = (double *)calloc(n * n, sizeof(*diagonal));
    if (matrix == NULL || exponential == NULL || state == NULL ||
        next_state == NULL || diagonal == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配耦合模态积分数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < n; ++i) {
        double lambda = omega[i] * omega[i];

        diagonal[i * n + i] = 2.0 * zeta[i] * omega[i] + c_modal[i * n + i];
        for (j = 0; j < n; ++j) {
            if (i != j) {
                diagonal[i * n + j] = c_modal[i * n + j];
            }
        }
        matrix[i * m + (n + i)] = 1.0;
        matrix[(n + i) * m + i] = -lambda;
        for (j = 0; j < n; ++j) {
            matrix[(n + i) * m + (n + j)] = -diagonal[i * n + j];
        }
        matrix[(n + i) * m + (2 * n)] = f0[i];
        matrix[(n + i) * m + (2 * n + 1)] = (f1[i] - f0[i]) / h;
    }
    matrix[(2 * n + 1) * m + (2 * n)] = 1.0;
    for (i = 0; i < total; ++i) {
        matrix[i] *= h;
        if (!isfinite(matrix[i])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "耦合模态状态矩阵非有限");
            status = error->code;
            goto cleanup;
        }
    }
    for (i = 0; i < n; ++i) {
        state[i] = q[i];
        state[n + i] = v[i];
    }
    state[2 * n] = 1.0;
    state[2 * n + 1] = 0.0;
    status = modal_dashpot_matrix_exp(matrix, m, exponential, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (i = 0; i < m; ++i) {
        double sum = 0.0;

        for (j = 0; j < m; ++j) {
            sum += exponential[i * m + j] * state[j];
        }
        if (!isfinite(sum)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "耦合模态状态积分结果非有限");
            status = error->code;
            goto cleanup;
        }
        next_state[i] = sum;
    }
    for (i = 0; i < n; ++i) {
        double acceleration = f1[i] - omega[i] * omega[i] * next_state[i];

        for (j = 0; j < n; ++j) {
            acceleration -= diagonal[i * n + j] * next_state[n + j];
        }
        if (!isfinite(acceleration)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "耦合模态积分加速度非有限");
            status = error->code;
            goto cleanup;
        }
        a[i] = acceleration;
    }
    for (i = 0; i < n; ++i) {
        q[i] = next_state[i];
        v[i] = next_state[n + i];
    }
    status = CCX_OK;

cleanup:
    free(diagonal);
    free(next_state);
    free(state);
    free(exponential);
    free(matrix);
    return status;
}
