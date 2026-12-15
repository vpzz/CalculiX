#include "beam.h"

#include "beam_section.h"
#include "material.h"

#include <math.h>
#include <string.h>

#define CCX_BEAM_GAUSS_POINT 0.57735026918962576451
#define CCX_BEAM_MAX_DOFS 18

/*
 * 计算截面几何性质：面积、两个方向的惯性矩、扭转常数和剪切面积。
 * section：梁截面；material：材料；area、inertia1、inertia2、torsion、shear_area：
 * 输出面积、绕 n1 的惯性矩、绕 n2 的惯性矩、扭转常数和有效剪切面积；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int beam_section_properties(const CcxSection *section,
                                   const CcxMaterial *material,
                                   double *area, double *inertia1,
                                   double *inertia2, double *torsion,
                                   double *shear_area, CcxError *error)
{
    CcxBeamSectionProperties properties;
    double parameters[6];
    int i;
    int status;

    if (section == NULL || section->kind != CCX_SECTION_BEAM) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁单元缺少有效的梁截面");
        return error->code;
    }
    for (i = 0; i < 6; ++i) {
        parameters[i] = section->beam_params[i];
    }
    if (section->beam_shape == CCX_BEAM_SECTION_RECT ||
        section->beam_shape == CCX_BEAM_SECTION_CIRC) {
        parameters[0] = section->beam_dim1;
        parameters[1] = section->beam_dim2;
    }
    status = ccx_beam_section_properties(
        (CcxBeamSectionShape)section->beam_shape, parameters, &properties,
        error);
    if (status != CCX_OK) {
        return error->code;
    }
    (void)material;
    *area = properties.area;
    *inertia1 = properties.inertia1;
    *inertia2 = properties.inertia2;
    *torsion = properties.torsion;
    *shear_area = properties.shear_area;
    return CCX_OK;
}

/*
 * 计算梁截面重心相对参考轴在局部 1、2 方向的偏移坐标。
 * section：梁截面，可为 NULL 表示零偏移；r1、r2：输出重心沿局部 1、2 方向
 * 相对参考轴的坐标分量；error：错误对象。
 * 返回值：成功返回 CCX_OK，非有限偏移或非零偏移的 PIPE/BOX 返回相应错误码。
 * 按旧程序展开约定 r1 = -OFFSET1*d1、r2 = -OFFSET2*d2，其中 d1、d2 为
 * 截面前两项尺寸（RECT/CIRC）。
 */
static int beam_centroid_offset(const CcxSection *section, double *r1,
                                double *r2, CcxError *error)
{
    *r1 = 0.0;
    *r2 = 0.0;
    if (section == NULL) {
        return CCX_OK;
    }
    if (section->kind != CCX_SECTION_BEAM) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁截面类别无效");
        return error->code;
    }
    if (!isfinite(section->beam_offset1) ||
        !isfinite(section->beam_offset2)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁截面 OFFSET1 和 OFFSET2 必须为有限数");
        return error->code;
    }
    if ((section->beam_shape == CCX_BEAM_SECTION_PIPE ||
         section->beam_shape == CCX_BEAM_SECTION_BOX) &&
        (section->beam_offset1 != 0.0 || section->beam_offset2 != 0.0)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "PIPE/BOX 梁截面暂不支持非零 OFFSET1/OFFSET2");
        return error->code;
    }
    if (section->beam_shape == CCX_BEAM_SECTION_RECT ||
        section->beam_shape == CCX_BEAM_SECTION_CIRC) {
        *r1 = -section->beam_offset1 * section->beam_dim1;
        *r2 = -section->beam_offset2 * section->beam_dim2;
    }
    return CCX_OK;
}

/*
 * 把梁局部无偏移矩阵变换为参考轴自由度下的矩阵。
 * section：梁截面；node_count：梁节点数；matrix：输入输出 6*node_count 阶
 * 局部扁平矩阵，函数原位写入 T^T*matrix*T；error：错误对象。
 * 返回值：成功返回 CCX_OK，截面偏移无效返回相应错误码。
 * 每节点映射为 u_c = u + r2*theta_1 - r1*theta_2、v_c = v - r2*theta_t、
 * w_c = w + r1*theta_t，转角保持不变。
 */
static int beam_apply_offset_matrix(const CcxSection *section, int node_count,
                                    double *matrix, CcxError *error)
{
    double r1;
    double r2;
    double transform[CCX_BEAM_MAX_DOFS * CCX_BEAM_MAX_DOFS];
    double middle[CCX_BEAM_MAX_DOFS * CCX_BEAM_MAX_DOFS];
    int dof_count;
    int node;
    int i;
    int j;
    int k;
    int status;

    status = beam_centroid_offset(section, &r1, &r2, error);
    if (status != CCX_OK) {
        return status;
    }
    if (r1 == 0.0 && r2 == 0.0) {
        return CCX_OK;
    }
    dof_count = node_count * 6;
    memset(transform, 0, sizeof(transform));
    for (i = 0; i < dof_count; ++i) {
        transform[i * dof_count + i] = 1.0;
    }
    for (node = 0; node < node_count; ++node) {
        int base = node * 6;
        transform[(base + 0) * dof_count + base + 4] = r2;
        transform[(base + 0) * dof_count + base + 5] = -r1;
        transform[(base + 1) * dof_count + base + 3] = -r2;
        transform[(base + 2) * dof_count + base + 3] = r1;
    }
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += matrix[i * dof_count + k] *
                         transform[k * dof_count + j];
            }
            middle[i * dof_count + j] = value;
        }
    }
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += transform[k * dof_count + i] *
                         middle[k * dof_count + j];
            }
            matrix[i * dof_count + j] = value;
        }
    }
    return CCX_OK;
}

/*
 * 把梁重心轴局部载荷向量变换为参考轴自由度下的广义载荷。
 * section：梁截面；node_count：梁节点数；load：输入输出长度 6*node_count 的
 * 局部载荷向量，函数原位写入 T^T*load；error：错误对象。
 * 返回值：成功返回 CCX_OK，截面偏移无效返回相应错误码。
 * 平移分量不变，转角广义力叠加重心偏移产生的附加力矩。
 */
static int beam_apply_offset_load(const CcxSection *section, int node_count,
                                  double *load, CcxError *error)
{
    double r1;
    double r2;
    int node;
    int status;

    status = beam_centroid_offset(section, &r1, &r2, error);
    if (status != CCX_OK) {
        return status;
    }
    if (r1 == 0.0 && r2 == 0.0) {
        return CCX_OK;
    }
    for (node = 0; node < node_count; ++node) {
        int base = node * 6;
        double fu = load[base + 0];
        double fv = load[base + 1];
        double fw = load[base + 2];
        double mt = load[base + 3];
        double m1 = load[base + 4];
        double m2 = load[base + 5];

        load[base + 3] = mt - r2 * fv + r1 * fw;
        load[base + 4] = m1 + r2 * fu;
        load[base + 5] = m2 - r1 * fu;
    }
    return CCX_OK;
}

/*
 * 计算梁单元局部坐标轴和长度。
 * type：B31 或 B32；coordinates：节点整体坐标；node_count：节点数；
 * axis1：截面局部 1 方向参考向量；geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_beam_geometry(CcxElementType type, const double coordinates[][3],
                      int node_count, const double axis1[3],
                      CcxBeamGeometry *geometry, CcxError *error)
{
    const CcxElementTypeInfo *info;
    double dx[3];
    double length;
    double dot;
    double norm;
    double perpendicular;
    int i;

    info = ccx_element_type_info(type);
    if (info == NULL || info->category != CCX_CATEGORY_BEAM) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是支持的梁单元类型");
        return error->code;
    }
    if (node_count != info->node_count || coordinates == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁单元节点数量与类型不符");
        return error->code;
    }
    memset(geometry, 0, sizeof(*geometry));
    geometry->node_count = node_count;
    for (i = 0; i < 3; ++i) {
        dx[i] = coordinates[node_count - 1][i] - coordinates[0][i];
    }
    length = sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]);
    if (!(length > 0.0) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁单元长度必须为正");
        return error->code;
    }
    geometry->length = length;
    for (i = 0; i < 3; ++i) {
        geometry->axes[0][i] = dx[i] / length;
    }
    if (node_count == 3) {
        double mid_dx[3] = {coordinates[1][0] - coordinates[0][0],
                            coordinates[1][1] - coordinates[0][1],
                            coordinates[1][2] - coordinates[0][2]};
        double projection = mid_dx[0] * geometry->axes[0][0] +
                            mid_dx[1] * geometry->axes[0][1] +
                            mid_dx[2] * geometry->axes[0][2];
        double residual[3];
        double off_axis;
        for (i = 0; i < 3; ++i) {
            residual[i] = mid_dx[i] - projection * geometry->axes[0][i];
        }
        off_axis = sqrt(residual[0] * residual[0] +
                        residual[1] * residual[1] +
                        residual[2] * residual[2]);
        if (fabs(projection - 0.5 * length) > 1.0e-4 * length ||
            off_axis > 1.0e-4 * length) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "B32 只支持直梁且中间节点位于两端中点");
            return error->code;
        }
    }
    dot = axis1[0] * geometry->axes[0][0] +
          axis1[1] * geometry->axes[0][1] +
          axis1[2] * geometry->axes[0][2];
    for (i = 0; i < 3; ++i) {
        geometry->axes[1][i] = axis1[i] - dot * geometry->axes[0][i];
    }
    norm = sqrt(geometry->axes[1][0] * geometry->axes[1][0] +
                geometry->axes[1][1] * geometry->axes[1][1] +
                geometry->axes[1][2] * geometry->axes[1][2]);
    if (!(norm > 1.0e-12)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "梁截面局部 1 方向与梁轴线平行");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        geometry->axes[1][i] /= norm;
    }
    geometry->axes[2][0] = geometry->axes[0][1] * geometry->axes[1][2] -
                           geometry->axes[0][2] * geometry->axes[1][1];
    geometry->axes[2][1] = geometry->axes[0][2] * geometry->axes[1][0] -
                           geometry->axes[0][0] * geometry->axes[1][2];
    geometry->axes[2][2] = geometry->axes[0][0] * geometry->axes[1][1] -
                           geometry->axes[0][1] * geometry->axes[1][0];
    perpendicular = sqrt(geometry->axes[2][0] * geometry->axes[2][0] +
                         geometry->axes[2][1] * geometry->axes[2][1] +
                         geometry->axes[2][2] * geometry->axes[2][2]);
    for (i = 0; i < 3; ++i) {
        geometry->axes[2][i] /= perpendicular;
    }
    return CCX_OK;
}

/*
 * 把梁节点局部自由度向量转换为整体自由度向量。
 * geometry：梁几何；local_values：长度 6*node_count 的局部向量；
 * global_values：输出同长度整体向量，按 ux、uy、uz、rx、ry、rz 排列。
 */
static void ccx_beam_local_to_global(const CcxBeamGeometry *geometry,
                                     const double *local_values,
                                     double *global_values)
{
    int node;
    int j;
    int k;
    int block;

    for (node = 0; node < geometry->node_count; ++node) {
        for (block = 0; block < 2; ++block) {
            for (j = 0; j < 3; ++j) {
                double value = 0.0;
                for (k = 0; k < 3; ++k) {
                    value += geometry->axes[k][j] *
                             local_values[node * 6 + block * 3 + k];
                }
                global_values[node * 6 + block * 3 + j] = value;
            }
        }
    }
}

/*
 * 把梁节点整体自由度向量转换为局部自由度向量。
 * geometry：梁几何；global_values：长度 6*node_count 的整体向量；
 * local_values：输出同长度局部向量。
 */
void ccx_beam_global_to_local(const CcxBeamGeometry *geometry,
                              const double *global_values, double *local_values)
{
    int node;
    int j;
    int k;
    int block;

    for (node = 0; node < geometry->node_count; ++node) {
        for (block = 0; block < 2; ++block) {
            for (j = 0; j < 3; ++j) {
                double value = 0.0;
                for (k = 0; k < 3; ++k) {
                    value += geometry->axes[j][k] *
                             global_values[node * 6 + block * 3 + k];
                }
                local_values[node * 6 + block * 3 + j] = value;
            }
        }
    }
}

/*
 * 计算梁单元整体坐标下的线性静力刚度矩阵。
 * type：B31/B32；geometry：梁几何；section：梁截面；material：线弹性材料；
 * stiffness：输出 6*node_count 阶扁平矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_beam_stiffness(CcxElementType type, const CcxBeamGeometry *geometry,
                       const CcxSection *section, const CcxMaterial *material,
                       double *stiffness, CcxError *error)
{
    const CcxElementTypeInfo *info;
    double area = 0.0;
    double inertia1 = 0.0;
    double inertia2 = 0.0;
    double torsion = 0.0;
    double shear_area = 0.0;
    double young;
    double poisson;
    double shear_modulus;
    double local[18 * 18];
    double transform[18 * 18];
    double middle[18 * 18];
    double diag[6];
    double b_matrix[6][18];
    double shape[3];
    double dshape[3];
    double gauss[2] = {-CCX_BEAM_GAUSS_POINT, CCX_BEAM_GAUSS_POINT};
    int dof_count;
    int n;
    int i;
    int j;
    int k;
    int g;
    int status;

    info = ccx_element_type_info(type);
    if (info == NULL || info->category != CCX_CATEGORY_BEAM) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是支持的梁单元类型");
        return error->code;
    }
    if (material == NULL || !material->elastic_defined ||
        !(material->young > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁单元材料缺少有效弹性常数");
        return error->code;
    }
    status = beam_section_properties(section, material, &area, &inertia1,
                                     &inertia2, &torsion, &shear_area, error);
    if (status != CCX_OK) {
        return status;
    }
    young = material->young;
    poisson = material->poisson;
    shear_modulus = young / (2.0 * (1.0 + poisson));
    diag[0] = young * area;
    diag[1] = shear_modulus * torsion;
    diag[2] = young * inertia2;
    diag[3] = shear_modulus * shear_area;
    diag[4] = young * inertia1;
    diag[5] = shear_modulus * shear_area;
    dof_count = geometry->node_count * 6;
    memset(local, 0, sizeof(local));
    n = geometry->node_count;
    if (n == 2) {
        double ea_over_l = young * area / geometry->length;
        double gj_over_l = shear_modulus * torsion / geometry->length;
        double length = geometry->length;
        double shear_stiffness = shear_modulus * shear_area;
        double phi;
        double factor;
        int idx[4];
        double mat[4][4];
        int row;
        int col;

        local[0 * dof_count + 0] = ea_over_l;
        local[0 * dof_count + 6] = -ea_over_l;
        local[6 * dof_count + 0] = -ea_over_l;
        local[6 * dof_count + 6] = ea_over_l;
        local[3 * dof_count + 3] = gj_over_l;
        local[3 * dof_count + 9] = -gj_over_l;
        local[9 * dof_count + 3] = -gj_over_l;
        local[9 * dof_count + 9] = gj_over_l;

        phi = 12.0 * young * inertia2 /
              (shear_stiffness * length * length);
        factor = young * inertia2 /
                 (length * length * length * (1.0 + phi));
        idx[0] = 1; idx[1] = 5; idx[2] = 7; idx[3] = 11;
        mat[0][0] = 12.0;
        mat[0][1] = 6.0 * length;
        mat[0][2] = -12.0;
        mat[0][3] = 6.0 * length;
        mat[1][0] = 6.0 * length;
        mat[1][1] = (4.0 + phi) * length * length;
        mat[1][2] = -6.0 * length;
        mat[1][3] = (2.0 - phi) * length * length;
        mat[2][0] = -12.0;
        mat[2][1] = -6.0 * length;
        mat[2][2] = 12.0;
        mat[2][3] = -6.0 * length;
        mat[3][0] = 6.0 * length;
        mat[3][1] = (2.0 - phi) * length * length;
        mat[3][2] = -6.0 * length;
        mat[3][3] = (4.0 + phi) * length * length;
        for (row = 0; row < 4; ++row) {
            for (col = 0; col < 4; ++col) {
                local[idx[row] * dof_count + idx[col]] += factor * mat[row][col];
            }
        }

        phi = 12.0 * young * inertia1 /
              (shear_stiffness * length * length);
        factor = young * inertia1 /
                 (length * length * length * (1.0 + phi));
        idx[0] = 2; idx[1] = 4; idx[2] = 8; idx[3] = 10;
        mat[0][0] = 12.0;
        mat[0][1] = -6.0 * length;
        mat[0][2] = -12.0;
        mat[0][3] = -6.0 * length;
        mat[1][0] = -6.0 * length;
        mat[1][1] = (4.0 + phi) * length * length;
        mat[1][2] = 6.0 * length;
        mat[1][3] = (2.0 - phi) * length * length;
        mat[2][0] = -12.0;
        mat[2][1] = 6.0 * length;
        mat[2][2] = 12.0;
        mat[2][3] = 6.0 * length;
        mat[3][0] = -6.0 * length;
        mat[3][1] = (2.0 - phi) * length * length;
        mat[3][2] = 6.0 * length;
        mat[3][3] = (4.0 + phi) * length * length;
        for (row = 0; row < 4; ++row) {
            for (col = 0; col < 4; ++col) {
                local[idx[row] * dof_count + idx[col]] += factor * mat[row][col];
            }
        }
    } else {
        for (g = 0; g < 2; ++g) {
            double xi = gauss[g];
            double jacobian = 0.5 * geometry->length;
            shape[0] = 0.5 * xi * (xi - 1.0);
            shape[1] = 1.0 - xi * xi;
            shape[2] = 0.5 * xi * (xi + 1.0);
            dshape[0] = (xi - 0.5) / jacobian;
            dshape[1] = -2.0 * xi / jacobian;
            dshape[2] = (xi + 0.5) / jacobian;
            memset(b_matrix, 0, sizeof(b_matrix));
            for (i = 0; i < n; ++i) {
                int base = i * 6;
                b_matrix[0][base + 0] = dshape[i];
                b_matrix[1][base + 3] = dshape[i];
                b_matrix[2][base + 5] = dshape[i];
                b_matrix[4][base + 4] = dshape[i];
            }
            for (i = 0; i < dof_count; ++i) {
                for (j = 0; j < dof_count; ++j) {
                    double value = b_matrix[0][i] * diag[0] * b_matrix[0][j] +
                                   b_matrix[1][i] * diag[1] * b_matrix[1][j] +
                                   b_matrix[2][i] * diag[2] * b_matrix[2][j] +
                                   b_matrix[4][i] * diag[4] * b_matrix[4][j];
                    local[i * dof_count + j] += value * jacobian;
                }
            }
        }
        for (g = 0; g < 2; ++g) {
            double xi = gauss[g];
            double jacobian = 0.5 * geometry->length;
            shape[0] = 0.5 * xi * (xi - 1.0);
            shape[1] = 1.0 - xi * xi;
            shape[2] = 0.5 * xi * (xi + 1.0);
            dshape[0] = (xi - 0.5) / jacobian;
            dshape[1] = -2.0 * xi / jacobian;
            dshape[2] = (xi + 0.5) / jacobian;
            memset(b_matrix, 0, sizeof(b_matrix));
            for (i = 0; i < n; ++i) {
                int base = i * 6;
                b_matrix[3][base + 1] = dshape[i];
                b_matrix[3][base + 5] = -shape[i];
                b_matrix[5][base + 2] = dshape[i];
                b_matrix[5][base + 4] = shape[i];
            }
            for (i = 0; i < dof_count; ++i) {
                for (j = 0; j < dof_count; ++j) {
                    double value = b_matrix[3][i] * diag[3] * b_matrix[3][j] +
                                   b_matrix[5][i] * diag[5] * b_matrix[5][j];
                    local[i * dof_count + j] += value * jacobian;
                }
            }
        }
    }
    status = beam_apply_offset_matrix(section, n, local, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(transform, 0, sizeof(transform));
    for (i = 0; i < n; ++i) {
        for (k = 0; k < 3; ++k) {
            for (j = 0; j < 3; ++j) {
                transform[(i * 6 + k) * dof_count + (i * 6 + j)] =
                    geometry->axes[k][j];
                transform[(i * 6 + 3 + k) * dof_count + (i * 6 + 3 + j)] =
                    geometry->axes[k][j];
            }
        }
    }
    memset(middle, 0, sizeof(middle));
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += local[i * dof_count + k] *
                         transform[k * dof_count + j];
            }
            middle[i * dof_count + j] = value;
        }
    }
    memset(stiffness, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*stiffness));
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += transform[k * dof_count + i] *
                         middle[k * dof_count + j];
            }
            stiffness[i * dof_count + j] = value;
        }
    }
    return CCX_OK;
}

/*
 * 把梁单元局部矩阵按几何方向余弦矩阵变换到整体坐标。
 * geometry：梁几何；dof_count：局部自由度数；local：局部矩阵；
 * global：输出同阶整体矩阵。
 */
static void beam_transform_matrix(const CcxBeamGeometry *geometry,
                                  int dof_count, const double *local,
                                  double *global)
{
    double transform[18 * 18];
    double middle[18 * 18];
    int i;
    int j;
    int k;

    memset(transform, 0, sizeof(transform));
    for (i = 0; i < geometry->node_count; ++i) {
        for (k = 0; k < 3; ++k) {
            for (j = 0; j < 3; ++j) {
                transform[(i * 6 + k) * dof_count + (i * 6 + j)] =
                    geometry->axes[k][j];
                transform[(i * 6 + 3 + k) * dof_count + (i * 6 + 3 + j)] =
                    geometry->axes[k][j];
            }
        }
    }
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += local[i * dof_count + k] *
                         transform[k * dof_count + j];
            }
            middle[i * dof_count + j] = value;
        }
    }
    memset(global, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*global));
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = 0.0;
            for (k = 0; k < dof_count; ++k) {
                value += transform[k * dof_count + i] *
                         middle[k * dof_count + j];
            }
            global[i * dof_count + j] = value;
        }
    }
}

/*
 * 计算梁单元的一致质量矩阵。
 * type：B31/B32；geometry：梁几何；section：梁截面；material：含密度材料；
 * mass：输出 6*node_count 阶整体质量矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效返回相应错误码。
 * B31 使用 Euler-Bernoulli 弯曲形函数和线性轴/扭形函数，B32 使用二次形函数；
 * 扭转转动惯量使用极惯性矩，B32 弯曲转动惯量按局部截面惯性矩计入。
 */
int ccx_beam_mass(CcxElementType type, const CcxBeamGeometry *geometry,
                  const CcxSection *section, const CcxMaterial *material,
                  double *mass, CcxError *error)
{
    double area = 0.0;
    double inertia1 = 0.0;
    double inertia2 = 0.0;
    double torsion = 0.0;
    double shear_area = 0.0;
    double local[18 * 18];
    double length;
    double rho;
    double axial_factor;
    double bending_factor;
    int dof_count;
    int status;

    if (geometry == NULL || section == NULL || material == NULL ||
        mass == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁质量矩阵输入为空");
        return error->code;
    }
    if (!material->density_defined || !(material->density > 0.0) ||
        !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "质量矩阵需要材料定义正的 *DENSITY：%s",
                      material->name);
        return error->code;
    }
    status = beam_section_properties(section, material, &area, &inertia1,
                                     &inertia2, &torsion, &shear_area, error);
    if (status != CCX_OK) {
        return status;
    }
    (void)torsion;
    (void)shear_area;
    (void)type;
    length = geometry->length;
    rho = material->density;
    dof_count = geometry->node_count * 6;
    memset(local, 0, sizeof(local));
    axial_factor = rho * area * length / 6.0;
    if (geometry->node_count == 2) {
        int plane;
        static const int idx_v[4] = {1, 5, 7, 11};
        static const int idx_w[4] = {2, 4, 8, 10};
        int sign;
        int row;
        int col;

        local[0 * dof_count + 0] = 2.0 * axial_factor;
        local[0 * dof_count + 6] = axial_factor;
        local[6 * dof_count + 0] = axial_factor;
        local[6 * dof_count + 6] = 2.0 * axial_factor;
        local[3 * dof_count + 3] =
            2.0 * rho * (inertia1 + inertia2) * length / 6.0;
        local[3 * dof_count + 9] =
            rho * (inertia1 + inertia2) * length / 6.0;
        local[9 * dof_count + 3] =
            rho * (inertia1 + inertia2) * length / 6.0;
        local[9 * dof_count + 9] =
            2.0 * rho * (inertia1 + inertia2) * length / 6.0;
        bending_factor = rho * area * length / 420.0;
        for (plane = 0; plane < 2; ++plane) {
            const int *index = (plane == 0) ? idx_v : idx_w;
            sign = (plane == 0) ? 1 : -1;
            for (row = 0; row < 4; ++row) {
                for (col = 0; col < 4; ++col) {
                    static const double mass_coefficient[4][4] = {
                        {156.0, 22.0, 54.0, -13.0},
                        {22.0, 4.0, 13.0, -3.0},
                        {54.0, 13.0, 156.0, -22.0},
                        {-13.0, -3.0, -22.0, 4.0}
                    };
                    double row_sign = (row == 1 || row == 3) ? sign : 1.0;
                    double col_sign = (col == 1 || col == 3) ? sign : 1.0;
                    double value = bending_factor * row_sign * col_sign *
                                   mass_coefficient[row][col];
                    if ((row == 1 || row == 3) &&
                        (col == 1 || col == 3)) {
                        value *= length * length;
                    } else if (row == 1 || row == 3 || col == 1 ||
                               col == 3) {
                        value *= length;
                    }
                    local[index[row] * dof_count + index[col]] += value;
                }
            }
        }
    } else {
        static const double quadratic_mass[3][3] = {
            {4.0, 2.0, -1.0},
            {2.0, 16.0, 2.0},
            {-1.0, 2.0, 4.0}
        };
        double rotational[4];
        int node_i;
        int node_j;
        int component;

        rotational[0] = rho * area;
        rotational[1] = rho * (inertia1 + inertia2);
        rotational[2] = rho * inertia1;
        rotational[3] = rho * inertia2;
        for (node_i = 0; node_i < 3; ++node_i) {
            for (node_j = 0; node_j < 3; ++node_j) {
                double shape_mass = length / 30.0 *
                                    quadratic_mass[node_i][node_j];
                for (component = 0; component < 6; ++component) {
                    double density_weight =
                        (component < 3) ? rotational[0] : rotational[component - 2];
                    local[(node_i * 6 + component) * dof_count +
                          (node_j * 6 + component)] +=
                        shape_mass * density_weight;
                }
            }
        }
    }
    status = beam_apply_offset_matrix(section, geometry->node_count, local,
                                      error);
    if (status != CCX_OK) {
        return status;
    }
    beam_transform_matrix(geometry, dof_count, local, mass);
    return CCX_OK;
}

/*
 * 计算梁单元由轴力产生的几何刚度矩阵。
 * type：B31/B32；geometry：梁几何；section：截面；material：材料；
 * stress：整体坐标六分量应力；stiffness：输出整体几何刚度矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，输入无效返回相应错误码。
 */
int ccx_beam_geometric_stiffness(CcxElementType type,
                                 const CcxBeamGeometry *geometry,
                                 const CcxSection *section,
                                 const CcxMaterial *material,
                                 const double stress[6], double *stiffness,
                                 CcxError *error)
{
    double area = 0.0;
    double inertia1 = 0.0;
    double inertia2 = 0.0;
    double torsion = 0.0;
    double shear_area = 0.0;
    double local[18 * 18];
    double axial_stress = 0.0;
    double axial_force;
    double length;
    int dof_count;
    int n;
    int status;

    if (geometry == NULL || section == NULL || material == NULL ||
        stress == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁几何刚度输入为空");
        return error->code;
    }
    status = beam_section_properties(section, material, &area, &inertia1,
                                     &inertia2, &torsion, &shear_area, error);
    if (status != CCX_OK) {
        return status;
    }
    (void)inertia1;
    (void)inertia2;
    (void)torsion;
    (void)shear_area;
    axial_stress =
        geometry->axes[0][0] * geometry->axes[0][0] * stress[0] +
        geometry->axes[0][1] * geometry->axes[0][1] * stress[1] +
        geometry->axes[0][2] * geometry->axes[0][2] * stress[2] +
        2.0 * geometry->axes[0][0] * geometry->axes[0][1] * stress[3] +
        2.0 * geometry->axes[0][0] * geometry->axes[0][2] * stress[4] +
        2.0 * geometry->axes[0][1] * geometry->axes[0][2] * stress[5];
    axial_force = axial_stress * area;
    length = geometry->length;
    dof_count = geometry->node_count * 6;
    n = geometry->node_count;
    memset(local, 0, sizeof(local));
    if (n == 2) {
        double factor = axial_force / (30.0 * length);
        static const double geo_coefficient[4][4] = {
            {36.0, 3.0, -36.0, 3.0},
            {3.0, 4.0, -3.0, -1.0},
            {-36.0, -3.0, 36.0, -3.0},
            {3.0, -1.0, -3.0, 4.0}
        };
        static const int idx_v[4] = {1, 5, 7, 11};
        static const int idx_w[4] = {2, 4, 8, 10};
        int plane;
        int row;
        int col;

        for (plane = 0; plane < 2; ++plane) {
            const int *index = (plane == 0) ? idx_v : idx_w;
            for (row = 0; row < 4; ++row) {
                for (col = 0; col < 4; ++col) {
                    double value = geo_coefficient[row][col];
                    int row_rot = (row == 1 || row == 3);
                    int col_rot = (col == 1 || col == 3);
                    if (plane == 1 && (row_rot != col_rot)) {
                        value = -value;
                    }
                    if (row_rot && col_rot) {
                        value *= length * length;
                    } else if (row_rot != col_rot) {
                        value *= length;
                    }
                    local[index[row] * dof_count + index[col]] +=
                        factor * value;
                }
            }
        }
    } else {
        static const double gauss[2] = {-CCX_BEAM_GAUSS_POINT,
                                        CCX_BEAM_GAUSS_POINT};
        int g;
        int i;
        int j;

        for (g = 0; g < 2; ++g) {
            double xi = gauss[g];
            double jacobian = 0.5 * length;
            double dshape[3];
            dshape[0] = (xi - 0.5) / jacobian;
            dshape[1] = -2.0 * xi / jacobian;
            dshape[2] = (xi + 0.5) / jacobian;
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    double value = axial_force * dshape[i] * dshape[j] *
                                   jacobian;
                    local[(i * 6 + 1) * dof_count + (j * 6 + 1)] += value;
                    local[(i * 6 + 2) * dof_count + (j * 6 + 2)] += value;
                }
            }
        }
    }
    (void)type;
    status = beam_apply_offset_matrix(section, geometry->node_count, local,
                                      error);
    if (status != CCX_OK) {
        return status;
    }
    beam_transform_matrix(geometry, dof_count, local, stiffness);
    return CCX_OK;
}

/*
 * 计算梁单元重心轴上沿局部 1 或 2 方向的均布载荷等效节点力。
 * type：B31/B32/B31R/B32R；geometry：梁几何；section：梁截面，可为 NULL 表示
 * 零偏移；local_axis：1 或 2，表示局部 n1 或 n2 方向；magnitude：单位长度载荷，
 * 正号沿该局部轴正方向；load：输出整体节点载荷（累加），长度 6*node_count；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 载荷施加在重心轴后经 T^T 变换到参考轴自由度，产生附加节点力矩。
 */
static int beam_distributed_load_internal(CcxElementType type,
                                          const CcxBeamGeometry *geometry,
                                          const CcxSection *section,
                                          int local_axis, double magnitude,
                                          double *load, CcxError *error)
{
    double local[18];
    double global[18];
    double shape[3];
    double gauss[2] = {-CCX_BEAM_GAUSS_POINT, CCX_BEAM_GAUSS_POINT};
    int n = geometry->node_count;
    int g;
    int i;
    int slot;
    int status;

    (void)type;
    if (local_axis != 1 && local_axis != 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁分布载荷方向必须为 1 或 2");
        return error->code;
    }
    if (!isfinite(magnitude)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁分布载荷必须为有限数");
        return error->code;
    }
    memset(local, 0, sizeof(local));
    for (g = 0; g < 2; ++g) {
        double xi = gauss[g];
        double jacobian = 0.5 * geometry->length;
        if (n == 2) {
            shape[0] = 0.5 * (1.0 - xi);
            shape[1] = 0.5 * (1.0 + xi);
        } else {
            shape[0] = 0.5 * xi * (xi - 1.0);
            shape[1] = 1.0 - xi * xi;
            shape[2] = 0.5 * xi * (xi + 1.0);
        }
        for (i = 0; i < n; ++i) {
            slot = i * 6 + (local_axis == 1 ? 1 : 2);
            local[slot] += shape[i] * magnitude * jacobian;
        }
    }
    status = beam_apply_offset_load(section, n, local, error);
    if (status != CCX_OK) {
        return status;
    }
    ccx_beam_local_to_global(geometry, local, global);
    for (i = 0; i < n * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算零偏移梁单元沿局部 1 或 2 方向的均布载荷等效节点力。
 * type：B31/B32；geometry：梁几何；local_axis：1 或 2，表示局部 n1 或 n2 方向；
 * magnitude：单位长度载荷；load：输出整体节点载荷（累加）；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_beam_distributed_load(CcxElementType type,
                              const CcxBeamGeometry *geometry, int local_axis,
                              double magnitude, double *load, CcxError *error)
{
    return beam_distributed_load_internal(type, geometry, NULL, local_axis,
                                          magnitude, load, error);
}

/*
 * 计算给定梁截面（含重心偏移）沿局部 1 或 2 方向的均布载荷等效节点力。
 * type：B31/B32/B31R/B32R；geometry：梁几何；section：梁截面；
 * local_axis：1 或 2，表示局部 n1 或 n2 方向；magnitude：单位长度载荷；
 * load：输出整体节点载荷（累加）；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_beam_distributed_load_section(CcxElementType type,
                                      const CcxBeamGeometry *geometry,
                                      const CcxSection *section,
                                      int local_axis, double magnitude,
                                      double *load, CcxError *error)
{
    return beam_distributed_load_internal(type, geometry, section, local_axis,
                                          magnitude, load, error);
}

/*
 * 计算梁单元重力体力等效节点力。
 * type：B31/B32；geometry：梁几何；section：梁截面；density：材料密度；
 * acceleration：整体坐标加速度向量（已含幅值和方向）；load：输出整体节点载荷；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_beam_gravity_load(CcxElementType type, const CcxBeamGeometry *geometry,
                          const CcxSection *section, double density,
                          const double acceleration[3], double *load,
                          CcxError *error)
{
    double local_acceleration[3] = {0.0, 0.0, 0.0};
    double line_force[3] = {0.0, 0.0, 0.0};
    double local[18];
    double global[18];
    double shape[3];
    double gauss[2] = {-CCX_BEAM_GAUSS_POINT, CCX_BEAM_GAUSS_POINT};
    double area = section->area;
    int n = geometry->node_count;
    int g;
    int i;
    int k;

    (void)type;
    if (!(area > 0.0) || !(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁重力需要有效的截面面积和密度");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        local_acceleration[k] =
            geometry->axes[k][0] * acceleration[0] +
            geometry->axes[k][1] * acceleration[1] +
            geometry->axes[k][2] * acceleration[2];
        line_force[k] = density * area * local_acceleration[k];
    }
    memset(local, 0, sizeof(local));
    for (g = 0; g < 2; ++g) {
        double xi = gauss[g];
        double jacobian = 0.5 * geometry->length;
        if (n == 2) {
            shape[0] = 0.5 * (1.0 - xi);
            shape[1] = 0.5 * (1.0 + xi);
        } else {
            shape[0] = 0.5 * xi * (xi - 1.0);
            shape[1] = 1.0 - xi * xi;
            shape[2] = 0.5 * xi * (xi + 1.0);
        }
        for (i = 0; i < n; ++i) {
            for (k = 0; k < 3; ++k) {
                local[i * 6 + k] += shape[i] * line_force[k] * jacobian;
            }
        }
    }
    {
        int status = beam_apply_offset_load(section, n, local, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    ccx_beam_local_to_global(geometry, local, global);
    for (i = 0; i < n * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算梁单元离心体力对应的整体一致等效节点力。
 * type：B31/B32/B31R/B32R；geometry：梁几何；section：梁截面；
 * node_coordinates：梁节点整体参考坐标；density：材料密度；
 * omega_squared：角速度平方 ω²；center：旋转轴上参考点；
 * axis：旋转轴方向向量，函数内部归一化；load：输出整体节点载荷（累加）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，几何、面积、密度、ω² 或轴向无效返回错误码。
 * 沿梁重心轴按与既有分布载荷/重力相同的形函数和两点高斯积分得到一致节点力
 * ∫ N_i (ρ A ω² r_perp) ds；积分点位置计入重心相对参考轴的偏移向量，
 * 再经 T^T 变换为参考轴自由度载荷；零偏移时退化为只装配平移自由度载荷。
 */
int ccx_beam_centrifugal_load(CcxElementType type,
                              const CcxBeamGeometry *geometry,
                              const CcxSection *section,
                              const double node_coordinates[][3],
                              double density, double omega_squared,
                              const double center[3], const double axis[3],
                              double *load, CcxError *error)
{
    double local[18];
    double global[18];
    double normalized[3];
    double shape[3];
    double gauss[2] = {-CCX_BEAM_GAUSS_POINT, CCX_BEAM_GAUSS_POINT};
    double area;
    double norm;
    double point[3];
    double relative[3];
    double projection;
    double body_force[3];
    double local_force[3];
    double r1 = 0.0;
    double r2 = 0.0;
    double centroid_shift[3] = {0.0, 0.0, 0.0};
    int n;
    int g;
    int i;
    int k;
    int status;

    (void)type;
    if (geometry == NULL || section == NULL || node_coordinates == NULL ||
        center == NULL || axis == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁离心载荷输入为空");
        return error->code;
    }
    area = section->area;
    if (!(area > 0.0) || !isfinite(area) ||
        !(geometry->length > 0.0) || !isfinite(geometry->length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "梁离心载荷需要有效的截面面积和梁长度");
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "梁离心载荷需要正的材料密度");
        return error->code;
    }
    if (!isfinite(omega_squared) || !(omega_squared > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁离心载荷的 ω² 必须为正的有限数");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(center[i]) || !isfinite(axis[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "梁离心载荷的轴上点和轴向分量必须为有限数");
            return error->code;
        }
    }
    norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    if (!isfinite(norm) || !(norm > CCX_CENTRIF_AXIS_NORM_TOL)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁离心载荷的旋转轴向量长度必须大于 1e-14");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        normalized[i] = axis[i] / norm;
    }
    n = geometry->node_count;
    if (n != 2 && n != 3) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁节点数量无效");
        return error->code;
    }
    status = beam_centroid_offset(section, &r1, &r2, error);
    if (status != CCX_OK) {
        return status;
    }
    for (k = 0; k < 3; ++k) {
        centroid_shift[k] = r1 * geometry->axes[1][k] +
                            r2 * geometry->axes[2][k];
    }
    memset(local, 0, sizeof(local));
    for (g = 0; g < 2; ++g) {
        double xi = gauss[g];
        double jacobian = 0.5 * geometry->length;
        if (n == 2) {
            shape[0] = 0.5 * (1.0 - xi);
            shape[1] = 0.5 * (1.0 + xi);
        } else {
            shape[0] = 0.5 * xi * (xi - 1.0);
            shape[1] = 1.0 - xi * xi;
            shape[2] = 0.5 * xi * (xi + 1.0);
        }
        for (k = 0; k < 3; ++k) {
            point[k] = 0.0;
        }
        for (i = 0; i < n; ++i) {
            for (k = 0; k < 3; ++k) {
                point[k] += shape[i] * node_coordinates[i][k];
            }
        }
        for (k = 0; k < 3; ++k) {
            point[k] += centroid_shift[k];
        }
        projection = 0.0;
        for (k = 0; k < 3; ++k) {
            relative[k] = point[k] - center[k];
            projection += relative[k] * normalized[k];
        }
        for (k = 0; k < 3; ++k) {
            body_force[k] = density * area * omega_squared *
                            (relative[k] - projection * normalized[k]);
        }
        for (k = 0; k < 3; ++k) {
            local_force[k] = geometry->axes[k][0] * body_force[0] +
                             geometry->axes[k][1] * body_force[1] +
                             geometry->axes[k][2] * body_force[2];
        }
        for (i = 0; i < n; ++i) {
            for (k = 0; k < 3; ++k) {
                local[i * 6 + k] +=
                    shape[i] * local_force[k] * jacobian;
            }
        }
    }
    status = beam_apply_offset_load(section, n, local, error);
    if (status != CCX_OK) {
        return status;
    }
    ccx_beam_local_to_global(geometry, local, global);
    for (i = 0; i < n * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算梁单元由节点温度变化产生的等效轴向热载荷。
 * type：B31/B32/B31R/B32R；geometry：梁几何；section：梁截面；
 * material：含热膨胀系数的材料；nodal_temperature_change：节点温差；
 * load：输出整体节点载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入或材料无效返回相应错误码。
 * 温度沿单元按形函数加权平均；只有轴向热膨胀产生等效节点力。
 */
int ccx_beam_thermal_load(CcxElementType type,
                          const CcxBeamGeometry *geometry,
                          const CcxSection *section,
                          const CcxMaterial *material,
                          const double nodal_temperature_change[],
                          double *load, CcxError *error)
{
    double delta_temperature;
    double thermal_strain[6];
    double local[18];
    double area = 0.0;
    double inertia1 = 0.0;
    double inertia2 = 0.0;
    double torsion = 0.0;
    double shear_area = 0.0;
    double axial_force;
    int n;
    int status;

    (void)type;
    if (geometry == NULL || section == NULL || material == NULL ||
        nodal_temperature_change == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁温度载荷输入为空");
        return error->code;
    }
    status = beam_section_properties(section, material, &area, &inertia1,
                                     &inertia2, &torsion, &shear_area, error);
    if (status != CCX_OK) {
        return status;
    }
    (void)inertia1;
    (void)inertia2;
    (void)torsion;
    (void)shear_area;
    n = geometry->node_count;
    if (n == 2) {
        delta_temperature = 0.5 * (nodal_temperature_change[0] +
                                   nodal_temperature_change[1]);
    } else {
        delta_temperature = (nodal_temperature_change[0] +
                             4.0 * nodal_temperature_change[1] +
                             nodal_temperature_change[2]) / 6.0;
    }
    status = ccx_elastic_thermal_strain(material, delta_temperature,
                                        thermal_strain, error);
    if (status != CCX_OK) {
        return status;
    }
    axial_force = material->young * area * thermal_strain[0];
    memset(local, 0, sizeof(local));
    if (n == 2) {
        local[0] = -axial_force;
        local[6] = axial_force;
    } else {
        local[0] = -axial_force;
        local[6] = 0.0;
        local[12] = axial_force;
    }
    status = beam_apply_offset_load(section, n, local, error);
    if (status != CCX_OK) {
        return status;
    }
    ccx_beam_local_to_global(geometry, local, load);
    return CCX_OK;
}

/*
 * 计算梁单元中点轴向应力与应变并转换到整体六分量格式。
 * type：B31/B32；geometry：梁几何；section：梁截面；material：材料；
 * local_displacement：局部节点位移；thermal_strain：轴向热应变；
 * stress、strain：输出整体应力、应变六分量；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_beam_axial_results(CcxElementType type, const CcxBeamGeometry *geometry,
                           const CcxSection *section,
                           const CcxMaterial *material,
                           const double *local_displacement,
                           double thermal_strain,
                           double stress[6], double strain[6],
                           CcxError *error)
{
    double dshape[3];
    double axial_strain = 0.0;
    double axial_stress;
    double r1 = 0.0;
    double r2 = 0.0;
    int n = geometry->node_count;
    int i;
    int j;
    int k;
    int status;

    (void)type;
    if (material == NULL || !material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁单元材料无效");
        return error->code;
    }
    status = beam_centroid_offset(section, &r1, &r2, error);
    if (status != CCX_OK) {
        return status;
    }
    if (n == 2) {
        dshape[0] = -1.0 / geometry->length;
        dshape[1] = 1.0 / geometry->length;
    } else {
        dshape[0] = -0.5 / (0.5 * geometry->length);
        dshape[1] = 0.0;
        dshape[2] = 0.5 / (0.5 * geometry->length);
    }
    for (i = 0; i < n; ++i) {
        double centroid_axial = local_displacement[i * 6 + 0] +
                                r2 * local_displacement[i * 6 + 4] -
                                r1 * local_displacement[i * 6 + 5];
        axial_strain += dshape[i] * centroid_axial;
    }
    axial_stress = material->young * (axial_strain - thermal_strain);
    memset(stress, 0, 6 * sizeof(*stress));
    memset(strain, 0, 6 * sizeof(*strain));
    for (j = 0; j < 3; ++j) {
        for (k = 0; k < 3; ++k) {
            int pair_component;
            if (j == 0 && k == 0) {
                pair_component = 0;
            } else if (j == 1 && k == 1) {
                pair_component = 1;
            } else if (j == 2 && k == 2) {
                pair_component = 2;
            } else if ((j == 0 && k == 1) || (j == 1 && k == 0)) {
                pair_component = 3;
            } else if ((j == 0 && k == 2) || (j == 2 && k == 0)) {
                pair_component = 4;
            } else {
                pair_component = 5;
            }
            stress[pair_component] +=
                axial_stress * geometry->axes[0][j] * geometry->axes[0][k];
            strain[pair_component] +=
                axial_strain * geometry->axes[0][j] * geometry->axes[0][k];
        }
    }
    return CCX_OK;
}
