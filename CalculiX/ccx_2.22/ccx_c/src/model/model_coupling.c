/*
 * 模型数据：model_coupling 源文件。
 * 实现 *COUPLING 定义登记与 *DISTRIBUTING 分布耦合的几何权重、
 * 主惯量轴和等效节点载荷分配系数计算。
 */

#include "model_internal.h"
#include "../elements/solid_face.h"

/*
 * 计算两个三维向量的点积。
 * a、b：长度为 3 的向量。
 * 返回值：点积。
 */
static double coupling_dot3(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/*
 * 计算两个三维向量的叉积。
 * a、b：输入向量；result：输出叉积向量，允许与输入重叠。
 */
static void coupling_cross3(const double a[3], const double b[3],
                            double result[3])
{
    result[0] = a[1] * b[2] - a[2] * b[1];
    result[1] = a[2] * b[0] - a[0] * b[2];
    result[2] = a[0] * b[1] - a[1] * b[0];
}

/*
 * 计算三维向量欧氏长度。
 * vector：长度为 3 的向量。
 * 返回值：欧氏范数。
 */
static double coupling_norm3(const double vector[3])
{
    return sqrt(coupling_dot3(vector, vector));
}

/*
 * 对 3x3 实对称矩阵作 Jacobi 相似变换，求升序特征值和对应单位特征向量。
 * matrix：输入对称矩阵；eval：输出按升序排列的特征值；
 * vectors：输出特征向量，vectors[k][g] 为第 k 个特征值对应单位向量的
 * 整体分量 g；error：错误对象。
 * 返回值：收敛且结果有限返回 CCX_OK，否则返回相应错误码。
 */
static int coupling_jacobi_eigen(double matrix[3][3], double eval[3],
                                 double vectors[3][3], CcxError *error)
{
    double a[3][3];
    double v[3][3];
    int i;
    int j;
    int p;
    int q;
    int sweep;
    double scale;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            a[i][j] = matrix[i][j];
            v[i][j] = (i == j) ? 1.0 : 0.0;
            if (!isfinite(a[i][j])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "分布耦合主惯量矩阵含非有限值");
                return error->code;
            }
        }
    }
    for (p = 0; p < 3; ++p) {
        for (q = p + 1; q < 3; ++q) {
            a[p][q] = 0.5 * (a[p][q] + a[q][p]);
            a[q][p] = a[p][q];
        }
    }
    scale = fabs(a[0][0]) + fabs(a[1][1]) + fabs(a[2][2]) + 1.0;
    for (sweep = 0; sweep < 64; ++sweep) {
        double max_off = 0.0;
        double theta;
        double t;
        double c;
        double s;
        double tau;
        double h;

        p = 0;
        q = 1;
        for (i = 0; i < 3; ++i) {
            for (j = i + 1; j < 3; ++j) {
                double value = fabs(a[i][j]);
                if (value > max_off) {
                    max_off = value;
                    p = i;
                    q = j;
                }
            }
        }
        if (max_off <= 1.0e-15 * scale) {
            break;
        }
        if (a[p][q] == 0.0) {
            break;
        }
        theta = 0.5 * (a[q][q] - a[p][p]) / a[p][q];
        t = (theta >= 0.0 ? 1.0 : -1.0) /
            (fabs(theta) + sqrt(theta * theta + 1.0));
        c = 1.0 / sqrt(t * t + 1.0);
        s = t * c;
        tau = s / (1.0 + c);
        h = t * a[p][q];
        a[p][p] -= h;
        a[q][q] += h;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        for (i = 0; i < 3; ++i) {
            double g;
            double h2;

            if (i == p || i == q) {
                continue;
            }
            g = a[i][p];
            h2 = a[i][q];
            a[i][p] = g - s * (h2 + g * tau);
            a[i][q] = h2 + s * (g - h2 * tau);
            a[p][i] = a[i][p];
            a[q][i] = a[i][q];
        }
        for (i = 0; i < 3; ++i) {
            double g = v[i][p];
            double h2 = v[i][q];

            v[i][p] = g - s * (h2 + g * tau);
            v[i][q] = h2 + s * (g - h2 * tau);
        }
    }
    for (i = 0; i < 3; ++i) {
        eval[i] = a[i][i];
        for (j = 0; j < 3; ++j) {
            vectors[i][j] = v[j][i];
            if (!isfinite(eval[i]) || !isfinite(vectors[i][j])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "分布耦合主惯量特征分解结果非有限");
                return error->code;
            }
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = i + 1; j < 3; ++j) {
            if (eval[j] < eval[i]) {
                double swap_value = eval[i];
                double swap_vector[3];

                eval[i] = eval[j];
                eval[j] = swap_value;
                for (p = 0; p < 3; ++p) {
                    swap_vector[p] = vectors[i][p];
                    vectors[i][p] = vectors[j][p];
                    vectors[j][p] = swap_vector[p];
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 归一化三维向量，长度过小或非有限时报错。
 * vector：待归一化向量；context：错误信息说明；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int coupling_normalize(double vector[3], const char *context,
                              CcxError *error)
{
    double norm = coupling_norm3(vector);

    if (!isfinite(norm) || !(norm > 1.0e-14)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "分布耦合%s向量退化", context);
        return error->code;
    }
    vector[0] /= norm;
    vector[1] /= norm;
    vector[2] /= norm;
    return CCX_OK;
}

/*
 * 在耦合节点索引数组中查找指定节点位置。
 * coupling_nodes：节点索引数组；node_count：数组长度；node_index：目标节点。
 * 返回值：找到返回位置，找不到返回 CCX_INDEX_NONE。
 */
static ccx_int coupling_find_node_position(const ccx_int *coupling_nodes,
                                           ccx_int node_count,
                                           ccx_int node_index)
{
    ccx_int i;

    for (i = 0; i < node_count; ++i) {
        if (coupling_nodes[i] == node_index) {
            return i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 计算任意点处的方向坐标基，按旧 transformatrix 语义返回方向矩阵。
 * model：模型；orientation_index：方向索引；point：整体坐标点；
 * axes：输出 axes[local][g]，第 local 个局部轴在整体方向 g 的分量；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；方向索引无效、方向引用分布、数值非有限或
 * 坐标系不支持返回相应错误码。矩形方向直接返回存储的方向余弦；圆柱方向
 * 按 point 坐标构造径向、环向、轴向局部基，点位于轴上时按旧规则选取
 * 与轴向垂直的任意单位向量。
 */
static int coupling_orientation_axes_for_point(const CcxModel *model,
                                               ccx_int orientation_index,
                                               const double point[3],
                                               double axes[3][3],
                                               CcxError *error)
{
    const CcxOrientation *orientation;
    double e1[3];
    double e2[3];
    double e3[3];
    double dot;
    double length;
    int local;
    int g;

    if (orientation_index < 0 ||
        orientation_index >= model->orientation_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "耦合方向索引无效");
        return error->code;
    }
    orientation = &model->orientations[orientation_index];
    if (orientation->distribution_index != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*COUPLING 的 ORIENTATION 不支持引用 *DISTRIBUTION 的方向：%s",
                      orientation->name);
        return error->code;
    }
    if (orientation->system == 1) {
        for (local = 0; local < 3; ++local) {
            for (g = 0; g < 3; ++g) {
                axes[local][g] = orientation->axes[g * 3 + local];
                if (!isfinite(axes[local][g])) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "耦合方向余弦非有限");
                    return error->code;
                }
            }
        }
        return CCX_OK;
    }
    if (orientation->system != 2) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "耦合方向坐标系类型不支持：%d", orientation->system);
        return error->code;
    }
    for (g = 0; g < 3; ++g) {
        e3[g] = orientation->cylindrical_axis[g];
        e1[g] = point[g] - orientation->cylindrical_origin[g];
        if (!isfinite(e1[g]) || !isfinite(e3[g])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "耦合圆柱方向数据非有限");
            return error->code;
        }
    }
    dot = e1[0] * e3[0] + e1[1] * e3[1] + e1[2] * e3[2];
    for (g = 0; g < 3; ++g) {
        e1[g] -= dot * e3[g];
    }
    length = sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
    if (!(length >= 1.0e-10) || !isfinite(length)) {
        if (fabs(e3[0]) > 1.0e-10) {
            e1[0] = -e3[1] / e3[0];
            e1[1] = 1.0;
            e1[2] = 0.0;
        } else if (fabs(e3[1]) > 1.0e-10) {
            e1[0] = 0.0;
            e1[1] = -e3[2] / e3[1];
            e1[2] = 1.0;
        } else {
            e1[0] = 1.0;
            e1[1] = 0.0;
            e1[2] = -e3[0] / e3[2];
        }
        length = sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
    }
    if (!(length > 1.0e-12) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "耦合圆柱方向径向基退化");
        return error->code;
    }
    for (g = 0; g < 3; ++g) {
        e1[g] /= length;
    }
    e2[0] = e3[1] * e1[2] - e1[1] * e3[2];
    e2[1] = e3[2] * e1[0] - e1[2] * e3[0];
    e2[2] = e3[0] * e1[1] - e1[0] * e3[1];
    for (g = 0; g < 3; ++g) {
        axes[0][g] = e1[g];
        axes[1][g] = e2[g];
        axes[2][g] = e3[g];
    }
    return CCX_OK;
}

/*
 * 计算参考节点处的方向坐标基，供分布耦合与方向载荷投影使用。
 * model：模型；orientation_index：方向索引；ref_node_index：参考节点索引；
 * axes：输出 axes[local][g]，第 local 个局部轴在整体方向 g 的分量；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；参考节点索引无效或方向基计算失败返回相应
 * 错误码。
 */
static int coupling_orientation_axes_at(const CcxModel *model,
                                        ccx_int orientation_index,
                                        ccx_int ref_node_index,
                                        double axes[3][3], CcxError *error)
{
    if (ref_node_index < 0 || ref_node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "耦合参考节点索引无效");
        return error->code;
    }
    return coupling_orientation_axes_for_point(
        model, orientation_index, model->nodes[ref_node_index].xyz, axes,
        error);
}

/*
 * 计算 3x3 矩阵指定行列位置的代数余子式。
 * matrix：3x3 矩阵；row、col：待删除的行列索引。
 * 返回值：代数余子式值。
 */
static double coupling_cofactor3(double matrix[3][3], int row,
                                 int col)
{
    int rows[2];
    int cols[2];
    int ri = 0;
    int ci = 0;
    double minor;
    int i;

    for (i = 0; i < 3; ++i) {
        if (i != row) {
            rows[ri++] = i;
        }
        if (i != col) {
            cols[ci++] = i;
        }
    }
    minor = matrix[rows[0]][cols[0]] * matrix[rows[1]][cols[1]] -
            matrix[rows[0]][cols[1]] * matrix[rows[1]][cols[0]];
    return ((row + col) % 2 == 0) ? minor : -minor;
}

/*
 * 为选定的局部平动自由度集合选择非奇异依赖全局分量并计算伴随矩阵。
 * rows：k 个局部轴在整体坐标中的分量，rows[i][g]；k：局部自由度数 1～3；
 * pivots：输出依赖全局分量索引（0～2），按局部行顺序；det：输出子矩阵
 * 行列式；adj：输出伴随矩阵，adj[j][i] 作用于第 i 个局部方向的行；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；局部基退化或非有限返回 CCX_ERR_MODEL。
 * 单自由度选择绝对值最大的全局分量；两自由度在三个列对中选择行列式
 * 绝对值最大的列对；三自由度使用全部三个列。局部轴正交时所得依赖
 * 方程组互不引用，避免在原节点上形成循环依赖。
 */
static int coupling_kinematic_pivots(double rows[3][3], int k,
                                     int pivots[3], double *det,
                                     double adj[3][3], CcxError *error)
{
    int i;
    int j;
    int g;

    for (i = 0; i < 3; ++i) {
        pivots[i] = 0;
        for (j = 0; j < 3; ++j) {
            adj[i][j] = 0.0;
        }
    }
    *det = 0.0;
    if (k == 1) {
        int best = 0;
        double best_value = fabs(rows[0][0]);

        for (g = 1; g < 3; ++g) {
            double value = fabs(rows[0][g]);
            if (value > best_value) {
                best_value = value;
                best = g;
            }
        }
        if (!(best_value > 1.0e-12) || !isfinite(best_value)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "方向运动耦合局部基退化");
            return error->code;
        }
        pivots[0] = best;
        *det = rows[0][best];
        adj[0][0] = 1.0;
        return CCX_OK;
    }
    if (k == 2) {
        static const int pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
        int best_pair = -1;
        double best_det = 0.0;
        double best_abs = 0.0;

        for (i = 0; i < 3; ++i) {
            int p0 = pairs[i][0];
            int p1 = pairs[i][1];
            double d = rows[0][p0] * rows[1][p1] -
                       rows[0][p1] * rows[1][p0];
            double magnitude = fabs(d);
            if (magnitude > best_abs) {
                best_abs = magnitude;
                best_det = d;
                best_pair = i;
            }
        }
        if (best_pair < 0 || !(best_abs > 1.0e-12) ||
            !isfinite(best_abs)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "方向运动耦合局部基退化");
            return error->code;
        }
        pivots[0] = pairs[best_pair][0];
        pivots[1] = pairs[best_pair][1];
        *det = best_det;
        adj[0][0] = rows[1][pivots[1]];
        adj[0][1] = -rows[0][pivots[1]];
        adj[1][0] = -rows[1][pivots[0]];
        adj[1][1] = rows[0][pivots[0]];
        return CCX_OK;
    }
    if (k == 3) {
        double matrix[3][3];
        double c00;
        double c01;
        double c02;

        for (i = 0; i < 3; ++i) {
            pivots[i] = i;
            for (g = 0; g < 3; ++g) {
                matrix[i][g] = rows[i][g];
                if (!isfinite(matrix[i][g])) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "方向运动耦合局部基非有限");
                    return error->code;
                }
            }
        }
        c00 = coupling_cofactor3(matrix, 0, 0);
        c01 = coupling_cofactor3(matrix, 0, 1);
        c02 = coupling_cofactor3(matrix, 0, 2);
        *det = matrix[0][0] * c00 + matrix[0][1] * c01 +
               matrix[0][2] * c02;
        if (!(fabs(*det) > 1.0e-12) || !isfinite(*det)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "方向运动耦合局部基退化");
            return error->code;
        }
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                adj[j][i] = coupling_cofactor3(matrix, i, j);
            }
        }
        return CCX_OK;
    }
    ccx_error_set(error, CCX_ERR_INPUT, 0,
                  "方向运动耦合局部自由度数量必须位于 1 到 3");
    return error->code;
}

/*
 * 为 *COUPLING,*KINEMATIC,ORIENTATION= 生成局部方向投影 MPC 方程。
 * model：模型；ref_node_index：参考节点数组索引；surface_index：耦合表面
 * 索引；orientation_index：方向索引；local_dof_mask：位 0～2 表示选中的
 * 局部平动自由度 1～3；error：错误对象。
 * 返回值：成功返回 CCX_OK；参数无效、方向基退化、方程添加失败返回相应
 * 错误码。
 * 对每个非参考表面节点按该节点坐标求局部正交基，对所选局部方向 i
 * 建立投影约束 e_i·(u_node - u_ref - θ_ref×r)=0；多方向选择时对局部
 * 行矩阵作列主元消去并生成等价无循环依赖方程，仍然只约束所选局部
 * 组合而保持未选方向自由度自由。方程直接加在原节点与参考节点自由度上，
 * 不复制节点；参考节点位于表面时与既有运动耦合同样跳过自身。
 */
int ccx_model_add_kinematic_orientation_equations(
    CcxModel *model, ccx_int ref_node_index, ccx_int surface_index,
    ccx_int orientation_index, int local_dof_mask, CcxError *error)
{
    const CcxSurface *surface;
    const CcxNode *ref_node;
    int selected[3];
    int selected_count = 0;
    ccx_int node_pos;
    int local;
    int g;
    int i;
    int j;
    int status;

    if (model == NULL || error == NULL) {
        return CCX_ERR_MODEL;
    }
    if (ref_node_index < 0 || ref_node_index >= model->node_count ||
        surface_index < 0 || surface_index >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "方向运动耦合参考节点或表面索引无效");
        return error->code;
    }
    if (orientation_index < 0 ||
        orientation_index >= model->orientation_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "耦合方向索引无效");
        return error->code;
    }
    if (local_dof_mask <= 0 || (local_dof_mask & ~7) != 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "方向运动耦合局部平动自由度掩码无效");
        return error->code;
    }
    for (local = 0; local < 3; ++local) {
        if ((local_dof_mask & (1 << local)) != 0) {
            selected[selected_count++] = local;
        }
    }
    surface = &model->surfaces[surface_index];
    ref_node = &model->nodes[ref_node_index];
    for (node_pos = 0; node_pos < surface->node_count; ++node_pos) {
        ccx_int node_index = surface->node_indices[node_pos];
        const CcxNode *node;
        double axes[3][3];
        double rows[3][3];
        double r[3];
        double rxe[3][3];
        int pivots[3];
        double det;
        double adj[3][3];

        if (node_index == ref_node_index) {
            continue;
        }
        node = &model->nodes[node_index];
        status = coupling_orientation_axes_for_point(
            model, orientation_index, node->xyz, axes, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < selected_count; ++i) {
            for (g = 0; g < 3; ++g) {
                rows[i][g] = axes[selected[i]][g];
                if (!isfinite(rows[i][g])) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "方向运动耦合局部轴非有限");
                    return error->code;
                }
            }
        }
        for (g = 0; g < 3; ++g) {
            r[g] = node->xyz[g] - ref_node->xyz[g];
        }
        for (i = 0; i < selected_count; ++i) {
            rxe[i][0] = r[1] * rows[i][2] - r[2] * rows[i][1];
            rxe[i][1] = r[2] * rows[i][0] - r[0] * rows[i][2];
            rxe[i][2] = r[0] * rows[i][1] - r[1] * rows[i][0];
        }
        status = coupling_kinematic_pivots(rows, selected_count, pivots,
                                           &det, adj, error);
        if (status != CCX_OK) {
            return status;
        }
        for (j = 0; j < selected_count; ++j) {
            double coefficients[9];
            int coefficient_count = 0;
            double max_abs = fabs(det);
            double cutoff;
            CcxMpcTerm terms[9];
            int term_count = 0;
            int is_pivot;

            coefficients[coefficient_count++] = det;
            for (g = 0; g < 3; ++g) {
                is_pivot = 0;
                for (i = 0; i < selected_count; ++i) {
                    if (pivots[i] == g) {
                        is_pivot = 1;
                    }
                }
                if (is_pivot) {
                    continue;
                }
                {
                    double value = 0.0;
                    for (i = 0; i < selected_count; ++i) {
                        value += adj[j][i] * rows[i][g];
                    }
                    coefficients[coefficient_count++] = value;
                    if (fabs(value) > max_abs) {
                        max_abs = fabs(value);
                    }
                }
            }
            for (g = 0; g < 3; ++g) {
                double value = 0.0;
                for (i = 0; i < selected_count; ++i) {
                    value -= adj[j][i] * rows[i][g];
                }
                coefficients[coefficient_count++] = value;
                if (fabs(value) > max_abs) {
                    max_abs = fabs(value);
                }
            }
            for (g = 0; g < 3; ++g) {
                double value = 0.0;
                for (i = 0; i < selected_count; ++i) {
                    value -= adj[j][i] * rxe[i][g];
                }
                coefficients[coefficient_count++] = value;
                if (fabs(value) > max_abs) {
                    max_abs = fabs(value);
                }
            }
            if (!isfinite(max_abs)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "方向运动耦合方程系数非有限");
                return error->code;
            }
            cutoff = 1.0e-12 * (max_abs > 1.0 ? max_abs : 1.0);
            terms[term_count].node_index = node_index;
            terms[term_count].dof = pivots[j] + 1;
            terms[term_count].coefficient = det;
            ++term_count;
            coefficient_count = 1;
            for (g = 0; g < 3; ++g) {
                is_pivot = 0;
                for (i = 0; i < selected_count; ++i) {
                    if (pivots[i] == g) {
                        is_pivot = 1;
                    }
                }
                if (is_pivot) {
                    continue;
                }
                if (fabs(coefficients[coefficient_count]) > cutoff) {
                    terms[term_count].node_index = node_index;
                    terms[term_count].dof = g + 1;
                    terms[term_count].coefficient =
                        coefficients[coefficient_count];
                    ++term_count;
                }
                ++coefficient_count;
            }
            for (g = 0; g < 3; ++g) {
                if (fabs(coefficients[coefficient_count]) > cutoff) {
                    terms[term_count].node_index = ref_node_index;
                    terms[term_count].dof = g + 1;
                    terms[term_count].coefficient =
                        coefficients[coefficient_count];
                    ++term_count;
                }
                ++coefficient_count;
            }
            for (g = 0; g < 3; ++g) {
                if (fabs(coefficients[coefficient_count]) > cutoff) {
                    terms[term_count].node_index = ref_node_index;
                    terms[term_count].dof = 4 + g;
                    terms[term_count].coefficient =
                        coefficients[coefficient_count];
                    ++term_count;
                }
                ++coefficient_count;
            }
            if (term_count < 2) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "方向运动耦合方程项数不足");
                return error->code;
            }
            status = ccx_model_add_equation(model, terms, term_count,
                                            error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    return CCX_OK;
}

/*
 * 向模型登记一条耦合定义并检查参考节点与约束名冲突。
 * model：模型；name：约束名，可为空串；ref_node_index：参考节点数组索引；
 * distributing：1 表示分布耦合，0 表示运动耦合；error：错误对象。
 * 返回值：成功返回 CCX_OK，重复或内存不足返回相应错误码。
 */
int ccx_model_add_coupling_definition(CcxModel *model, const char *name,
                                      ccx_int ref_node_index,
                                      int distributing, CcxError *error)
{
    ccx_int i;
    int status;
    CcxCouplingDefinition *record;

    if (ref_node_index < 0 || ref_node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "耦合参考节点索引无效");
        return error->code;
    }
    for (i = 0; i < model->coupling_definition_count; ++i) {
        const CcxCouplingDefinition *existing =
            &model->coupling_definitions[i];

        if (existing->ref_node_index == ref_node_index) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "耦合参考节点重复定义：节点 %" PRId64,
                          model->nodes[ref_node_index].id);
            return error->code;
        }
        if (name != NULL && name[0] != '\0' &&
            existing->name[0] != '\0' &&
            ccx_names_equal(existing->name, name)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "耦合约束名重复定义：%s", name);
            return error->code;
        }
    }
    status = reserve_array((void **)&model->coupling_definitions,
                           &model->coupling_definition_capacity,
                           (size_t)model->coupling_definition_count + 1,
                           sizeof(*model->coupling_definitions),
                           "耦合定义数组", error);
    if (status != CCX_OK) {
        return status;
    }
    record = &model->coupling_definitions[model->coupling_definition_count++];
    memset(record, 0, sizeof(*record));
    if (name != NULL) {
        snprintf(record->name, sizeof(record->name), "%s", name);
    }
    record->ref_node_index = ref_node_index;
    record->distributing = distributing ? 1 : 0;
    return CCX_OK;
}

/*
 * 计算一个分布耦合表面的节点权重、主惯量轴和全部载荷分配系数，
 * 校验几何与冲突条件并保存到模型。
 * model：模型；name：约束名；ref_node_index：参考节点数组索引；
 * surface_index：ELEMENT 表面索引；rotational_mask：转动自由度 4～6
 * 选择位掩码；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入或几何无效返回相应错误码。
 */
int ccx_model_add_distributing_coupling(CcxModel *model, const char *name,
                                        ccx_int ref_node_index,
                                        ccx_int surface_index,
                                        int rotational_mask,
                                        CcxError *error)
{
    return ccx_model_add_distributing_coupling_oriented(
        model, name, ref_node_index, surface_index, rotational_mask,
        CCX_INDEX_NONE, error);
}

/*
 * 在分布耦合定义中保存参考节点方向索引并建立载荷分配系数。
 * model：模型；name：约束名；ref_node_index：参考节点数组索引；
 * surface_index：表面索引；rotational_mask：转动自由度 4～6 选择位掩码；
 * orientation_index：参考节点方向索引，-1 表示整体坐标轴；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入、方向或几何无效返回相应错误码。
 * 方向仅允许常量矩形或圆柱方向；引用 *DISTRIBUTION 的方向明确拒绝。
 */
int ccx_model_add_distributing_coupling_oriented(
    CcxModel *model, const char *name, ccx_int ref_node_index,
    ccx_int surface_index, int rotational_mask, ccx_int orientation_index,
    CcxError *error)
{
    const CcxSurface *surface;
    ccx_int node_count;
    ccx_int *node_indices = NULL;
    double *nodal_area = NULL;
    double *weights = NULL;
    double *rp_values = NULL;
    double *coefficients = NULL;
    double center[3] = {0.0, 0.0, 0.0};
    double matrix[3][3] = {{0.0, 0.0, 0.0},
                           {0.0, 0.0, 0.0},
                           {0.0, 0.0, 0.0}};
    double eval[3];
    double eigenvectors[3][3];
    double e[3][3];
    double axes[3][3];
    double pcl[3];
    double sum_k[3] = {0.0, 0.0, 0.0};
    double area = 0.0;
    double pcg[3];
    ccx_int face_index;
    ccx_int i;
    int g;
    int k;
    int status;
    CcxDistributingCoupling *coupling;

    if (name != NULL && strlen(name) >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "耦合约束名过长");
        return error->code;
    }
    if (rotational_mask < 0 || (rotational_mask & ~7) != 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布耦合转动自由度掩码无效");
        return error->code;
    }
    if (ref_node_index < 0 || ref_node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "分布耦合参考节点索引无效");
        return error->code;
    }
    if (orientation_index != CCX_INDEX_NONE) {
        double orientation_axes[3][3];

        status = coupling_orientation_axes_at(
            model, orientation_index, ref_node_index, orientation_axes,
            error);
        if (status != CCX_OK) {
            return status;
        }
    }
    status = ccx_model_validate_solid_face_surface(
        model, surface_index, "*DISTRIBUTING", error);
    if (status != CCX_OK) {
        return status;
    }
    surface = &model->surfaces[surface_index];
    node_count = surface->node_count;
    if (node_count < 3) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布耦合表面节点数量不足：%s", surface->name);
        return error->code;
    }
    for (i = 0; i < node_count; ++i) {
        if (surface->node_indices[i] == ref_node_index) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "分布耦合参考节点不能属于耦合表面：节点 %" PRId64,
                          model->nodes[ref_node_index].id);
            return error->code;
        }
    }
    node_indices = (ccx_int *)malloc((size_t)node_count *
                                     sizeof(*node_indices));
    nodal_area = (double *)calloc((size_t)node_count, sizeof(*nodal_area));
    weights = (double *)malloc((size_t)node_count * sizeof(*weights));
    rp_values = (double *)malloc((size_t)node_count * 9 *
                                 sizeof(*rp_values));
    coefficients = (double *)calloc((size_t)node_count * 18,
                                    sizeof(*coefficients));
    if (node_indices == NULL || nodal_area == NULL || weights == NULL ||
        rp_values == NULL || coefficients == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配分布耦合系数数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < node_count; ++i) {
        node_indices[i] = surface->node_indices[i];
    }
    for (face_index = 0; face_index < surface->face_count; ++face_index) {
        const CcxSurfaceFace *face = &surface->faces[face_index];
        const CcxElement *element = &model->elements[face->element_index];
        const CcxSolidFacePoint *rule_points = NULL;
        double coordinates[8][3];
        double face_area[8];
        int rule_count = 0;
        int n;
        int point;

        if (face->node_count < 3 || face->node_count > 8) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "分布耦合不支持该面节点数量：%s", surface->name);
            status = error->code;
            goto cleanup;
        }
        status = ccx_solid_face_rule(element->type, face->node_count,
                                     &rule_points, &rule_count,
                                     "*DISTRIBUTING", error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (n = 0; n < face->node_count; ++n) {
            const CcxNode *node = &model->nodes[face->node_indices[n]];
            int c;

            face_area[n] = 0.0;
            for (c = 0; c < 3; ++c) {
                coordinates[n][c] = node->xyz[c];
                if (!isfinite(coordinates[n][c])) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "分布耦合表面节点坐标非有限");
                    status = error->code;
                    goto cleanup;
                }
            }
        }
        for (point = 0; point < rule_count; ++point) {
            double shape[8];
            double dshape_r[8];
            double dshape_s[8];
            double dxdr[3] = {0.0, 0.0, 0.0};
            double dxds[3] = {0.0, 0.0, 0.0};
            double normal[3];
            double xsj;
            int c;

            if (!ccx_solid_face_shape(face->node_count,
                                      rule_points[point].r,
                                      rule_points[point].s, shape,
                                      dshape_r, dshape_s)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "分布耦合面形函数不受支持");
                status = error->code;
                goto cleanup;
            }
            for (n = 0; n < face->node_count; ++n) {
                for (c = 0; c < 3; ++c) {
                    dxdr[c] += dshape_r[n] * coordinates[n][c];
                    dxds[c] += dshape_s[n] * coordinates[n][c];
                }
            }
            coupling_cross3(dxdr, dxds, normal);
            xsj = rule_points[point].weight * coupling_norm3(normal);
            if (!isfinite(xsj) || xsj < 0.0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "分布耦合表面面积积分为非有限或负值");
                status = error->code;
                goto cleanup;
            }
            area += xsj;
            for (n = 0; n < face->node_count; ++n) {
                face_area[n] += xsj * shape[n];
            }
        }
        for (n = 0; n < face->node_count; ++n) {
            ccx_int position = coupling_find_node_position(
                node_indices, node_count, face->node_indices[n]);
            if (position == CCX_INDEX_NONE) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "分布耦合面节点不在表面节点列表中");
                status = error->code;
                goto cleanup;
            }
            nodal_area[position] += face_area[n];
        }
    }
    if (!isfinite(area) || !(area > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "分布耦合表面总面积非正或非有限");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < node_count; ++i) {
        weights[i] = nodal_area[i] / area;
        if (!isfinite(weights[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "分布耦合节点权重非有限");
            status = error->code;
            goto cleanup;
        }
        for (g = 0; g < 3; ++g) {
            const double *xyz = model->nodes[node_indices[i]].xyz;
            center[g] += weights[i] * xyz[g];
        }
    }
    for (g = 0; g < 3; ++g) {
        if (!isfinite(center[g])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "分布耦合重心非有限");
            status = error->code;
            goto cleanup;
        }
    }
    for (i = 0; i < node_count; ++i) {
        const double *xyz = model->nodes[node_indices[i]].xyz;
        double r[3];

        for (g = 0; g < 3; ++g) {
            r[g] = xyz[g] - center[g];
        }
        for (k = 0; k < 3; ++k) {
            for (g = 0; g <= k; ++g) {
                matrix[k][g] += weights[i] * r[k] * r[g];
            }
        }
    }
    matrix[0][1] = matrix[1][0];
    matrix[0][2] = matrix[2][0];
    matrix[1][2] = matrix[2][1];
    status = coupling_jacobi_eigen(matrix, eval, eigenvectors, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    /* 最大特征值对应 e1（轴 0），次大对应 e2（轴 1），右手系构造 e3。 */
    for (g = 0; g < 3; ++g) {
        e[0][g] = eigenvectors[2][g];
        e[1][g] = eigenvectors[1][g];
    }
    status = coupling_normalize(e[0], "第一主惯量轴", error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = coupling_normalize(e[1], "第二主惯量轴", error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    coupling_cross3(e[0], e[1], e[2]);
    status = coupling_normalize(e[2], "第三主惯量轴", error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (k = 0; k < 3; ++k) {
        for (g = 0; g < 3; ++g) {
            axes[k][g] = e[k][g];
        }
    }
    for (i = 0; i < node_count; ++i) {
        const double *xyz = model->nodes[node_indices[i]].xyz;
        double r[3];

        for (g = 0; g < 3; ++g) {
            r[g] = xyz[g] - center[g];
        }
        for (k = 0; k < 3; ++k) {
            double dd = coupling_dot3(r, e[k]);
            double rp[3];
            int c;

            for (c = 0; c < 3; ++c) {
                rp[c] = r[c] - dd * e[k][c];
                rp_values[(size_t)i * 9 + (size_t)k * 3 + (size_t)c] = rp[c];
            }
            sum_k[k] += weights[i] * coupling_dot3(rp, rp);
        }
    }
    for (k = 0; k < 3; ++k) {
        if (!isfinite(sum_k[k]) || !(sum_k[k] > 1.0e-12)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "分布耦合表面退化：主惯量矩过小或共线（轴 %d）",
                          k + 1);
            status = error->code;
            goto cleanup;
        }
    }
    {
        const double *ref_xyz = model->nodes[ref_node_index].xyz;

        for (g = 0; g < 3; ++g) {
            pcg[g] = ref_xyz[g] - center[g];
            if (!isfinite(pcg[g])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "分布耦合参考节点相对重心向量非有限");
                status = error->code;
                goto cleanup;
            }
        }
        for (k = 0; k < 3; ++k) {
            pcl[k] = coupling_dot3(pcg, e[k]);
        }
    }
    for (i = 0; i < node_count; ++i) {
        const double *rpx = &rp_values[(size_t)i * 9];
        for (g = 0; g < 3; ++g) {
            double c[3];
            double m[3];
            double *target = &coefficients[
                ((size_t)i * 3 + (size_t)g) * 6];

            for (k = 0; k < 3; ++k) {
                const double *rp = &rpx[(size_t)k * 3];

                c[k] = e[k][g] * weights[i];
                m[k] = (e[k][(g + 1) % 3] * rp[(g + 2) % 3] -
                        e[k][(g + 2) % 3] * rp[(g + 1) % 3]) *
                       weights[i] / sum_k[k];
            }
            c[0] += m[1] * pcl[2] - m[2] * pcl[1];
            c[1] += m[2] * pcl[0] - m[0] * pcl[2];
            c[2] += m[0] * pcl[1] - m[1] * pcl[0];
            target[0] = c[0];
            target[1] = c[1];
            target[2] = c[2];
            target[3] = m[0];
            target[4] = m[1];
            target[5] = m[2];
            for (k = 0; k < 6; ++k) {
                if (!isfinite(target[k])) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "分布耦合分配系数非有限");
                    status = error->code;
                    goto cleanup;
                }
            }
        }
    }
    status = reserve_array((void **)&model->distributing_couplings,
                           &model->distributing_coupling_capacity,
                           (size_t)model->distributing_coupling_count + 1,
                           sizeof(*model->distributing_couplings),
                           "分布耦合数组", error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = ccx_model_add_coupling_definition(model, name, ref_node_index,
                                               1, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    coupling = &model->distributing_couplings[
        model->distributing_coupling_count++];
    memset(coupling, 0, sizeof(*coupling));
    if (name != NULL) {
        snprintf(coupling->name, sizeof(coupling->name), "%s", name);
    }
    coupling->ref_node_index = ref_node_index;
    coupling->surface_index = surface_index;
    coupling->rotational_mask = rotational_mask;
    coupling->node_count = node_count;
    coupling->node_indices = node_indices;
    coupling->weights = weights;
    for (g = 0; g < 3; ++g) {
        coupling->center[g] = center[g];
        for (k = 0; k < 3; ++k) {
            coupling->axes[k][g] = axes[k][g];
        }
    }
    coupling->coefficients = coefficients;
    coupling->orientation_index = orientation_index;
    node_indices = NULL;
    weights = NULL;
    coefficients = NULL;
    status = CCX_OK;

cleanup:
    free(node_indices);
    free(nodal_area);
    free(weights);
    free(rp_values);
    free(coefficients);
    return status;
}

/*
 * 按名称查找分布耦合定义。
 * model：模型；name：约束名，大小写不敏感且非空。
 * 返回值：找到返回索引，否则返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_distributing_coupling(const CcxModel *model,
                                             const char *name)
{
    ccx_int i;

    if (name == NULL || name[0] == '\0') {
        return CCX_INDEX_NONE;
    }
    for (i = 0; i < model->distributing_coupling_count; ++i) {
        if (ccx_names_equal(model->distributing_couplings[i].name, name)) {
            return i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 按参考节点索引查找分布耦合定义。
 * model：模型；ref_node_index：参考节点数组索引。
 * 返回值：找到返回索引，否则返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_distributing_coupling_by_ref(
    const CcxModel *model, ccx_int ref_node_index)
{
    ccx_int i;

    for (i = 0; i < model->distributing_coupling_count; ++i) {
        if (model->distributing_couplings[i].ref_node_index ==
            ref_node_index) {
            return i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 将作用于分布耦合参考节点的集中载荷转换为表面节点上的等效集中力。
 * model：模型；coupling_index：分布耦合索引；dof：参考节点自由度 1～6；
 * value：载荷值；amplitude_index：振幅索引，-1 表示无振幅；
 * load_case：载荷工况；error：错误对象。
 * 返回值：成功返回 CCX_OK；转动自由度未选择、索引无效或内存不足返回
 * 相应错误码。转换后载荷追加到 model->loads，保留振幅与载荷工况。
 */
int ccx_model_expand_distributing_load(CcxModel *model,
                                       ccx_int coupling_index, int dof,
                                       double value, ccx_int amplitude_index,
                                       int load_case, CcxError *error)
{
    const CcxDistributingCoupling *coupling;
    double direction[3];
    double local_load[3];
    ccx_int i;
    int g;
    int k;
    int status;

    if (coupling_index < 0 ||
        coupling_index >= model->distributing_coupling_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "分布耦合索引无效");
        return error->code;
    }
    coupling = &model->distributing_couplings[coupling_index];
    if (dof < 1 || dof > 6) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布耦合载荷自由度必须为 1 到 6");
        return error->code;
    }
    if (!isfinite(value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布耦合载荷值必须为有限数");
        return error->code;
    }
    if (amplitude_index < -1 ||
        amplitude_index >= model->amplitude_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布耦合载荷振幅索引无效");
        return error->code;
    }
    if (dof >= 4) {
        int bit = 1 << (dof - 4);

        if ((coupling->rotational_mask & bit) == 0) {
            ccx_error_set(
                error, CCX_ERR_INPUT, 0,
                "*CLOAD 使用了未被 *DISTRIBUTING 选择的参考节点转动自由度 %d",
                dof);
            return error->code;
        }
    }
    for (g = 0; g < 3; ++g) {
        direction[g] = 0.0;
    }
    if (coupling->orientation_index != CCX_INDEX_NONE) {
        double orientation_axes[3][3];
        int local_axis = (dof <= 3) ? dof - 1 : dof - 4;

        status = coupling_orientation_axes_at(
            model, coupling->orientation_index, coupling->ref_node_index,
            orientation_axes, error);
        if (status != CCX_OK) {
            return status;
        }
        for (g = 0; g < 3; ++g) {
            direction[g] = orientation_axes[local_axis][g];
        }
    } else {
        direction[(dof <= 3) ? dof - 1 : dof - 4] = 1.0;
    }
    for (k = 0; k < 3; ++k) {
        local_load[k] = coupling_dot3(coupling->axes[k], direction);
        if (!isfinite(local_load[k])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "分布耦合载荷方向投影非有限");
            return error->code;
        }
    }
    for (i = 0; i < coupling->node_count; ++i) {
        for (g = 0; g < 3; ++g) {
            const double *coeff = &coupling->coefficients[
                ((size_t)i * 3 + (size_t)g) * 6];
            double force = 0.0;

            if (dof <= 3) {
                for (k = 0; k < 3; ++k) {
                    force += local_load[k] * coeff[k];
                }
            } else {
                for (k = 0; k < 3; ++k) {
                    force += local_load[k] * coeff[3 + k];
                }
            }
            force *= value;
            if (!isfinite(force)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "分布耦合等效节点力非有限");
                return error->code;
            }
            status = ccx_model_add_load_case(
                model, coupling->node_indices[i], g + 1, force, load_case,
                error);
            if (status != CCX_OK) {
                return status;
            }
            model->loads[model->load_count - 1].amplitude_index =
                amplitude_index;
        }
    }
    return CCX_OK;
}

/*
 * 校验全部分布耦合定义在模型中的使用一致性：
 * 参考节点不得连接单元、属于任何表面、参与刚性体或 MPC 方程、
 * 受 *BOUNDARY 约束、具有初始温度或残留未转换集中载荷。
 * model：模型；error：错误对象。
 * 返回值：全部有效返回 CCX_OK，否则返回明确错误码。
 */
int ccx_model_validate_distributing_couplings(const CcxModel *model,
                                              CcxError *error)
{
    ccx_int c;
    size_t i;

    for (c = 0; c < model->distributing_coupling_count; ++c) {
        const CcxDistributingCoupling *coupling =
            &model->distributing_couplings[c];
        ccx_int ref = coupling->ref_node_index;
        ccx_int node_id;

        if (ref < 0 || ref >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "分布耦合参考节点索引无效");
            return error->code;
        }
        node_id = model->nodes[ref].id;
        if (ccx_model_validate_solid_face_surface(
                model, coupling->surface_index, "*DISTRIBUTING",
                error) != CCX_OK) {
            return error->code;
        }
        if (coupling->node_count <= 0 ||
            coupling->node_indices == NULL ||
            coupling->weights == NULL ||
            coupling->coefficients == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "分布耦合数据不完整：节点 %" PRId64, node_id);
            return error->code;
        }
        for (i = 0; i < (size_t)model->element_count; ++i) {
            const CcxElement *element = &model->elements[i];
            int n;

            for (n = 0; n < element->node_count; ++n) {
                if (element->node_index[n] == ref) {
                    ccx_error_set(
                        error, CCX_ERR_UNSUPPORTED, 0,
                        "分布耦合参考节点不能连接单元：节点 %" PRId64,
                        node_id);
                    return error->code;
                }
            }
        }
        for (i = 0; i < (size_t)model->surface_count; ++i) {
            const CcxSurface *surface = &model->surfaces[i];
            ccx_int n;

            for (n = 0; n < surface->node_count; ++n) {
                if (surface->node_indices[n] == ref) {
                    ccx_error_set(
                        error, CCX_ERR_UNSUPPORTED, 0,
                        "分布耦合参考节点不能属于表面：节点 %" PRId64,
                        node_id);
                    return error->code;
                }
            }
        }
        for (i = 0; i < (size_t)model->constraint_count; ++i) {
            if (model->constraints[i].node_index == ref) {
                ccx_error_set(
                    error, CCX_ERR_UNSUPPORTED, 0,
                    "*BOUNDARY 不能作用于分布耦合参考节点：节点 %" PRId64,
                    node_id);
                return error->code;
            }
        }
        if (model->nodes[ref].initial_temperature_defined ||
            model->nodes[ref].initial_temperature != 0.0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "初始温度不能作用于分布耦合参考节点：节点 %" PRId64,
                          node_id);
            return error->code;
        }
        for (i = 0; i < (size_t)model->equation_count; ++i) {
            const CcxMpcEquation *equation = &model->equations[i];
            int t;

            for (t = 0; t < equation->term_count; ++t) {
                if (equation->terms[t].node_index == ref) {
                    ccx_error_set(
                        error, CCX_ERR_UNSUPPORTED, 0,
                        "多点约束或运动耦合不能引用分布耦合参考节点：节点 %"
                        PRId64, node_id);
                    return error->code;
                }
            }
        }
        for (i = 0; i < (size_t)model->rigid_body_count; ++i) {
            const CcxRigidBody *body = &model->rigid_bodies[i];
            ccx_int n;
            int found = (body->ref_node_index == ref ||
                         body->rot_node_index == ref);

            for (n = 0; n < body->node_count && !found; ++n) {
                if (body->node_indices[n] == ref) {
                    found = 1;
                }
            }
            if (found) {
                ccx_error_set(
                    error, CCX_ERR_UNSUPPORTED, 0,
                    "刚性体不能包含分布耦合参考节点：节点 %" PRId64,
                    node_id);
                return error->code;
            }
        }
        for (i = 0; i < (size_t)model->load_count; ++i) {
            if (model->loads[i].node_index == ref) {
                ccx_error_set(
                    error, CCX_ERR_MODEL, 0,
                    "分布耦合参考节点上存在未转换的集中载荷：节点 %" PRId64,
                    node_id);
                return error->code;
            }
        }
    }
    return CCX_OK;
}
