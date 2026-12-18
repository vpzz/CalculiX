/*
 * 梁单元：beam 源文件。
 */

#include "beam_internal.h"

/*
 * 计算截面几何性质：面积、两个方向的惯性矩、扭转常数和剪切面积。
 * section：梁截面；material：材料；area、inertia1、inertia2、torsion、shear_area：
 * 输出面积、绕 n1 的惯性矩、绕 n2 的惯性矩、扭转常数和有效剪切面积；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int beam_section_properties(const CcxSection *section,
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
 * 返回值：成功返回 CCX_OK，截面类别、形状或偏移无效返回相应错误码。
 * 按旧程序展开约定 r1 = -OFFSET1*d1、r2 = -OFFSET2*d2。RECT 使用 d1、d2；
 * CIRC 使用两个直径；PIPE 按旧程序父截面尺寸取 d1=d2=2*外半径（外径）；
 * BOX 使用外尺寸 d1=a、d2=b。因此 PIPE/BOX 的偏移同样是相应截面尺寸的比例。
 */
int beam_centroid_offset(const CcxSection *section, double *r1,
                                double *r2, CcxError *error)
{
    double d1 = 0.0;
    double d2 = 0.0;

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
    switch (section->beam_shape) {
    case CCX_BEAM_SECTION_RECT:
    case CCX_BEAM_SECTION_CIRC:
        d1 = section->beam_dim1;
        d2 = section->beam_dim2;
        break;
    case CCX_BEAM_SECTION_PIPE:
        d1 = 2.0 * section->beam_params[0];
        d2 = d1;
        break;
    case CCX_BEAM_SECTION_BOX:
        d1 = section->beam_params[0];
        d2 = section->beam_params[1];
        break;
    default:
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "梁截面形状不支持偏移计算");
        return error->code;
    }
    if (!(d1 > 0.0) || !(d2 > 0.0) || !isfinite(d1) || !isfinite(d2)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "梁截面偏移使用的截面尺寸必须为有限正数");
        return error->code;
    }
    *r1 = -section->beam_offset1 * d1;
    *r2 = -section->beam_offset2 * d2;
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
int beam_apply_offset_load(const CcxSection *section, int node_count,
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
void ccx_beam_local_to_global(const CcxBeamGeometry *geometry,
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

/*
 * 由梁单元整体节点内力计算旧程序 SECTION FORCES 语义的节点截面力。
 * geometry：梁局部几何；section：梁截面（含重心偏移）；global_internal_forces：
 * 长度 6*node_count 的整体节点内力（刚度乘整体位移并已扣除热载荷）；
 * section_forces：输出长度 6*node_count 的节点截面力，内部顺序沿用旧程序
 * 的 [F1,F2,Fax,Mt,M2,M1]；error：错误对象。
 * 返回值：成功返回 CCX_OK；节点数、截面偏移或输入无效返回相应错误码。
 * 首节点截面力取负的局部重心节点内力，末节点取正的局部重心节点内力，
 * B32 中间节点取两端截面力的平均值，与旧程序 map3dto1d2d 的映射和
 * FRD STRESS 块分量顺序一致。
 */
int ccx_beam_section_forces(const CcxBeamGeometry *geometry,
                            const CcxSection *section,
                            const double *global_internal_forces,
                            double *section_forces, CcxError *error)
{
    double local_force[CCX_BEAM_MAX_DOFS];
    double raw[6];
    double r1 = 0.0;
    double r2 = 0.0;
    int node_count;
    int node;
    int c;
    int status;

    if (geometry == NULL || section == NULL ||
        global_internal_forces == NULL || section_forces == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁截面力计算输入为空");
        return error->code;
    }
    node_count = geometry->node_count;
    if (node_count != 2 && node_count != 3) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "梁截面力仅支持二节点或三节点梁单元");
        return error->code;
    }
    status = beam_centroid_offset(section, &r1, &r2, error);
    if (status != CCX_OK) {
        return status;
    }
    ccx_beam_global_to_local(geometry, global_internal_forces, local_force);
    memset(section_forces, 0,
           (size_t)(node_count * 6) * sizeof(*section_forces));
    for (node = 0; node < node_count; ++node) {
        double axial = local_force[node * 6 + 0];
        double force1 = local_force[node * 6 + 1];
        double force2 = local_force[node * 6 + 2];
        double torsion = local_force[node * 6 + 3] +
                         r2 * force1 - r1 * force2;
        double moment1 = local_force[node * 6 + 4] - r2 * axial;
        double moment2 = local_force[node * 6 + 5] + r1 * axial;

        raw[0] = force1;
        raw[1] = force2;
        raw[2] = axial;
        raw[3] = torsion;
        raw[4] = moment2;
        raw[5] = moment1;
        if (node == 0) {
            for (c = 0; c < 6; ++c) {
                section_forces[c] = -raw[c];
            }
        } else if (node == node_count - 1) {
            for (c = 0; c < 6; ++c) {
                section_forces[node * 6 + c] = raw[c];
            }
        }
    }
    if (node_count == 3) {
        for (c = 0; c < 6; ++c) {
            section_forces[6 + c] =
                0.5 * (section_forces[c] + section_forces[12 + c]);
        }
    }
    return CCX_OK;
}
