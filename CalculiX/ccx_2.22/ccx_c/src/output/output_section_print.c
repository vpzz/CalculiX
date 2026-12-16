/*
 * 结果输出：*SECTION PRINT 截面力/力矩统计 DAT 输出源文件。
 */

#include "output_internal.h"
#include <math.h>

/*
 * 截面统计输出中间结果。
 * force/moment_origin 为对表面外法向积分得到的合力与对整体坐标原点的力矩；
 * center/normal 为面积加权重心与平均法向（旧程序约定，不额外归一化）；
 * moment_center 为绕重心的力矩；area 与 normal_force/shear_force/torque/
 * bending_moment 为面积和分解统计量。
 */
typedef struct CcxSectionStatistics {
    double force[3];                  /* 总截面力 (fx,fy,fz)。 */
    double moment_origin[3];          /* 对原点总力矩 (mx,my,mz)。 */
    double center[3];                 /* 面积加权重心。 */
    double normal[3];                 /* 面积加权平均法向向量。 */
    double moment_center[3];          /* 绕重心力矩。 */
    double area;                      /* 总表面积。 */
    double normal_force;              /* 法向力（+ 为拉伸）。 */
    double shear_force;               /* 剪力大小。 */
    double torque;                    /* 扭矩（绕平均法向分量）。 */
    double bending_moment;            /* 弯矩大小。 */
} CcxSectionStatistics;

/*
 * 单个面高斯积分点数据。
 * r、s 为面自然坐标；weight 为高斯权重。
 */
typedef struct CcxSectionFacePoint {
    double r;                         /* 面自然坐标 r。 */
    double s;                         /* 面自然坐标 s。 */
    double weight;                    /* 高斯积分权重。 */
} CcxSectionFacePoint;

/*
 * 计算两个三维向量的点积。
 * a、b：长度为 3 的向量。
 * 返回值：点积。
 */
static double section_dot3(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/*
 * 计算两个三维向量的叉积。
 * a、b：输入向量；result：输出叉积向量，允许与输入重叠。
 */
static void section_cross3(const double a[3], const double b[3],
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
static double section_norm3(const double vector[3])
{
    return sqrt(section_dot3(vector, vector));
}

/*
 * 计算三、四、六或八节点面形函数及对自然坐标的导数。
 * node_count：面节点数量，只接受 3、4、6、8；
 * r、s：自然坐标；shape：输出形函数，长度至少 8；
 * dshape_r、dshape_s：输出对 r、s 的导数，长度至少 8。
 * 返回值：节点数量受支持返回 1，否则返回 0。
 */
static int section_face_shape(int node_count, double r, double s,
                              double shape[8], double dshape_r[8],
                              double dshape_s[8])
{
    int i;

    memset(shape, 0, 8 * sizeof(*shape));
    memset(dshape_r, 0, 8 * sizeof(*dshape_r));
    memset(dshape_s, 0, 8 * sizeof(*dshape_s));
    if (node_count == 3) {
        shape[0] = 1.0 - r - s;
        shape[1] = r;
        shape[2] = s;
        dshape_r[0] = -1.0;
        dshape_r[1] = 1.0;
        dshape_s[0] = -1.0;
        dshape_s[2] = 1.0;
        return 1;
    }
    if (node_count == 6) {
        double l1 = 1.0 - r - s;
        double l2 = r;
        double l3 = s;

        shape[0] = l1 * (2.0 * l1 - 1.0);
        shape[1] = l2 * (2.0 * l2 - 1.0);
        shape[2] = l3 * (2.0 * l3 - 1.0);
        shape[3] = 4.0 * l1 * l2;
        shape[4] = 4.0 * l2 * l3;
        shape[5] = 4.0 * l3 * l1;
        dshape_r[0] = -(4.0 * l1 - 1.0);
        dshape_r[1] = 4.0 * l2 - 1.0;
        dshape_r[2] = 0.0;
        dshape_r[3] = 4.0 * (l1 - l2);
        dshape_r[4] = 4.0 * l3;
        dshape_r[5] = -4.0 * l3;
        dshape_s[0] = -(4.0 * l1 - 1.0);
        dshape_s[1] = 0.0;
        dshape_s[2] = 4.0 * l3 - 1.0;
        dshape_s[3] = -4.0 * l2;
        dshape_s[4] = 4.0 * l2;
        dshape_s[5] = 4.0 * (l1 - l3);
        return 1;
    }
    if (node_count == 4) {
        static const double sign[4][2] = {
            {-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}};

        for (i = 0; i < 4; ++i) {
            shape[i] = 0.25 * (1.0 + sign[i][0] * r) *
                       (1.0 + sign[i][1] * s);
            dshape_r[i] = 0.25 * sign[i][0] *
                          (1.0 + sign[i][1] * s);
            dshape_s[i] = 0.25 * sign[i][1] *
                          (1.0 + sign[i][0] * r);
        }
        return 1;
    }
    if (node_count == 8) {
        static const double sign[4][2] = {
            {-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}};

        for (i = 0; i < 4; ++i) {
            double ri = sign[i][0];
            double si = sign[i][1];

            shape[i] = 0.25 * (1.0 + ri * r) * (1.0 + si * s) *
                       (ri * r + si * s - 1.0);
            dshape_r[i] = 0.25 * ri * (1.0 + si * s) *
                          (2.0 * ri * r + si * s);
            dshape_s[i] = 0.25 * si * (1.0 + ri * r) *
                          (ri * r + 2.0 * si * s);
        }
        shape[4] = 0.5 * (1.0 - r * r) * (1.0 - s);
        shape[5] = 0.5 * (1.0 + r) * (1.0 - s * s);
        shape[6] = 0.5 * (1.0 - r * r) * (1.0 + s);
        shape[7] = 0.5 * (1.0 - r) * (1.0 - s * s);
        dshape_r[4] = -r * (1.0 - s);
        dshape_r[5] = 0.5 * (1.0 - s * s);
        dshape_r[6] = -r * (1.0 + s);
        dshape_r[7] = -0.5 * (1.0 - s * s);
        dshape_s[4] = -0.5 * (1.0 - r * r);
        dshape_s[5] = -s * (1.0 + r);
        dshape_s[6] = 0.5 * (1.0 - r * r);
        dshape_s[7] = -s * (1.0 - r);
        return 1;
    }
    return 0;
}

/*
 * 选择单元面高斯积分规则，按旧程序 printoutface 的各单元类型规则区分
 * 完全/减缩积分和楔形三角/四边形面。
 * type：父实体单元类型；node_count：面节点数量；
 * points：输出积分点数组指针；count：输出积分点数量；error：错误对象。
 * 返回值：面类型受支持返回 CCX_OK，否则返回 CCX_ERR_UNSUPPORTED。
 */
static int section_face_rule(CcxElementType type, int node_count,
                             const CcxSectionFacePoint **points, int *count,
                             CcxError *error)
{
    static const CcxSectionFacePoint quad1[1] = {
        {0.0, 0.0, 4.0}
    };
    static const CcxSectionFacePoint quad2[4] = {
        {-0.57735026918962576451, -0.57735026918962576451, 1.0},
        {0.57735026918962576451, -0.57735026918962576451, 1.0},
        {-0.57735026918962576451, 0.57735026918962576451, 1.0},
        {0.57735026918962576451, 0.57735026918962576451, 1.0}
    };
    static const CcxSectionFacePoint quad3[9] = {
        {-0.77459666924148337704, -0.77459666924148337704,
         0.30864197530864196},
        {0.0, -0.77459666924148337704, 0.49382716049382713},
        {0.77459666924148337704, -0.77459666924148337704,
         0.30864197530864196},
        {-0.77459666924148337704, 0.0, 0.49382716049382713},
        {0.0, 0.0, 0.7901234567901234},
        {0.77459666924148337704, 0.0, 0.49382716049382713},
        {-0.77459666924148337704, 0.77459666924148337704,
         0.30864197530864196},
        {0.0, 0.77459666924148337704, 0.49382716049382713},
        {0.77459666924148337704, 0.77459666924148337704,
         0.30864197530864196}
    };
    static const CcxSectionFacePoint tri1[1] = {
        {0.33333333333333333333, 0.33333333333333333333, 0.5}
    };
    static const CcxSectionFacePoint tri3[3] = {
        {0.16666666666666666667, 0.16666666666666666667,
         0.16666666666666666667},
        {0.66666666666666666667, 0.16666666666666666667,
         0.16666666666666666667},
        {0.16666666666666666667, 0.66666666666666666667,
         0.16666666666666666667}
    };

    *points = NULL;
    *count = 0;
    switch (type) {
    case CCX_ELEMENT_C3D4:
        if (node_count == 3) {
            *points = tri1;
            *count = 1;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D6:
        if (node_count == 3) {
            *points = tri1;
            *count = 1;
            return CCX_OK;
        }
        if (node_count == 4) {
            *points = quad1;
            *count = 1;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D8:
        if (node_count == 4) {
            *points = quad2;
            *count = 4;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D8R:
        if (node_count == 4) {
            *points = quad1;
            *count = 1;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D10:
        if (node_count == 6) {
            *points = tri3;
            *count = 3;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D15:
        if (node_count == 6) {
            *points = tri3;
            *count = 3;
            return CCX_OK;
        }
        if (node_count == 8) {
            *points = quad2;
            *count = 4;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D20:
        if (node_count == 8) {
            *points = quad3;
            *count = 9;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D20R:
        if (node_count == 8) {
            *points = quad2;
            *count = 4;
            return CCX_OK;
        }
        break;
    default:
        break;
    }
    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                  "*SECTION PRINT 不支持该实体单元面类型或节点数量");
    return error->code;
}

/*
 * 计算一个 *SECTION PRINT 请求所引用表面的完整截面统计量。
 * model：模型；spec：分析请求（nlgeom 决定是否采用参考坐标加位移的当前构型）；
 * result：静力结果（提供位移与节点平均应力）；request：截面打印请求；
 * stats：输出统计量；error：错误对象。
 * 返回值：成功返回 CCX_OK；缺少节点应力、不支持的单元/面、几何退化或
 * 数值非有限返回相应错误码。
 */
static int section_print_compute(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *result, const CcxSectionPrintRequest *request,
    CcxSectionStatistics *stats, CcxError *error)
{
    const CcxSurface *surface;
    double force[3] = {0.0, 0.0, 0.0};
    double moment_origin[3] = {0.0, 0.0, 0.0};
    double center_sum[3] = {0.0, 0.0, 0.0};
    double normal_sum[3] = {0.0, 0.0, 0.0};
    double area = 0.0;
    ccx_int face_index;
    int status;
    int i;

    memset(stats, 0, sizeof(*stats));
    if (result->nodal_stress == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "*SECTION PRINT 缺少节点平均应力结果");
        return error->code;
    }
    if (spec->nlgeom && result->displacements == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "*SECTION PRINT 的几何非线性结果缺少节点位移");
        return error->code;
    }
    status = ccx_model_validate_section_print_surface(
        model, request->surface_index, error);
    if (status != CCX_OK) {
        return status;
    }
    surface = &model->surfaces[request->surface_index];
    for (face_index = 0; face_index < surface->face_count; ++face_index) {
        const CcxSurfaceFace *face = &surface->faces[face_index];
        const CcxElement *element = &model->elements[face->element_index];
        const CcxSectionFacePoint *rule_points = NULL;
        double coordinates[8][3];
        double nodal_stress[8][6];
        double orientation;
        int rule_count = 0;
        int node;
        int point;

        if (face->orientation != 1 && face->orientation != -1) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "*SECTION PRINT 面外法向方向标志无效");
            return error->code;
        }
        orientation = (face->orientation < 0) ? -1.0 : 1.0;
        status = section_face_rule(element->type, face->node_count,
                                   &rule_points, &rule_count, error);
        if (status != CCX_OK) {
            return status;
        }
        for (node = 0; node < face->node_count; ++node) {
            ccx_int node_index = face->node_indices[node];
            int c;

            for (c = 0; c < 3; ++c) {
                double value = model->nodes[node_index].xyz[c];

                if (spec->nlgeom) {
                    value += result->displacements[(size_t)node_index * 3 +
                                                   (size_t)c];
                }
                if (!isfinite(value)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "*SECTION PRINT 截面坐标或位移非有限");
                    return error->code;
                }
                coordinates[node][c] = value;
            }
            for (c = 0; c < 6; ++c) {
                double value = result->nodal_stress[
                    (size_t)node_index * 6 + (size_t)c];

                if (!isfinite(value)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "*SECTION PRINT 节点应力非有限");
                    return error->code;
                }
                nodal_stress[node][c] = value;
            }
        }
        for (point = 0; point < rule_count; ++point) {
            double shape[8];
            double dshape_r[8];
            double dshape_s[8];
            double dxdr[3] = {0.0, 0.0, 0.0};
            double dxds[3] = {0.0, 0.0, 0.0};
            double vector[3];
            double coords[3] = {0.0, 0.0, 0.0};
            double tensor[3][3] = {{0.0, 0.0, 0.0},
                                   {0.0, 0.0, 0.0},
                                   {0.0, 0.0, 0.0}};
            double df[3];
            double dd;
            double weight = rule_points[point].weight;

            if (!section_face_shape(face->node_count, rule_points[point].r,
                                    rule_points[point].s, shape, dshape_r,
                                    dshape_s)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "*SECTION PRINT 面形函数不受支持");
                return error->code;
            }
            for (node = 0; node < face->node_count; ++node) {
                for (i = 0; i < 3; ++i) {
                    dxdr[i] += dshape_r[node] * coordinates[node][i];
                    dxds[i] += dshape_s[node] * coordinates[node][i];
                    coords[i] += shape[node] * coordinates[node][i];
                }
                tensor[0][0] += shape[node] * nodal_stress[node][0];
                tensor[1][1] += shape[node] * nodal_stress[node][1];
                tensor[2][2] += shape[node] * nodal_stress[node][2];
                tensor[0][1] += shape[node] * nodal_stress[node][3];
                tensor[0][2] += shape[node] * nodal_stress[node][4];
                tensor[1][2] += shape[node] * nodal_stress[node][5];
            }
            tensor[1][0] = tensor[0][1];
            tensor[2][0] = tensor[0][2];
            tensor[2][1] = tensor[1][2];
            section_cross3(dxdr, dxds, vector);
            for (i = 0; i < 3; ++i) {
                vector[i] *= orientation;
            }
            dd = section_norm3(vector);
            if (!isfinite(dd) || !(dd > 1.0e-30)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "*SECTION PRINT 截面面几何退化");
                return error->code;
            }
            for (i = 0; i < 3; ++i) {
                df[i] = (tensor[i][0] * vector[0] +
                         tensor[i][1] * vector[1] +
                         tensor[i][2] * vector[2]) * weight;
            }
            if (!isfinite(coords[0]) || !isfinite(coords[1]) ||
                !isfinite(coords[2]) || !isfinite(df[0]) ||
                !isfinite(df[1]) || !isfinite(df[2]) ||
                !isfinite(vector[0]) || !isfinite(vector[1]) ||
                !isfinite(vector[2])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "*SECTION PRINT 积分量非有限");
                return error->code;
            }
            {
                double area_weight = dd * weight;

                area += area_weight;
                for (i = 0; i < 3; ++i) {
                    force[i] += df[i];
                    moment_origin[i] += coords[(i + 1) % 3] *
                                            df[(i + 2) % 3] -
                                        coords[(i + 2) % 3] *
                                            df[(i + 1) % 3];
                    center_sum[i] += coords[i] * area_weight;
                    normal_sum[i] += vector[i] * weight;
                }
            }
        }
    }
    if (!isfinite(area) || !(area > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "*SECTION PRINT 截面总面积非正或非有限");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        stats->force[i] = force[i];
        stats->moment_origin[i] = moment_origin[i];
        stats->center[i] = center_sum[i] / area;
        stats->normal[i] = normal_sum[i] / area;
    }
    stats->area = area;
    stats->moment_center[0] = stats->moment_origin[0] -
                              stats->center[1] * stats->force[2] +
                              stats->center[2] * stats->force[1];
    stats->moment_center[1] = stats->moment_origin[1] -
                              stats->center[2] * stats->force[0] +
                              stats->center[0] * stats->force[2];
    stats->moment_center[2] = stats->moment_origin[2] -
                              stats->center[0] * stats->force[1] +
                              stats->center[1] * stats->force[0];
    stats->normal_force = section_dot3(stats->force, stats->normal);
    {
        double residual[3];

        for (i = 0; i < 3; ++i) {
            residual[i] = stats->force[i] -
                          stats->normal_force * stats->normal[i];
        }
        stats->shear_force = section_norm3(residual);
    }
    stats->torque = section_dot3(stats->moment_center, stats->normal);
    {
        double residual[3];

        for (i = 0; i < 3; ++i) {
            residual[i] = stats->moment_center[i] -
                          stats->torque * stats->normal[i];
        }
        stats->bending_moment = section_norm3(residual);
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(stats->force[i]) ||
            !isfinite(stats->moment_origin[i]) ||
            !isfinite(stats->center[i]) ||
            !isfinite(stats->normal[i]) ||
            !isfinite(stats->moment_center[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "*SECTION PRINT 统计量非有限");
            return error->code;
        }
    }
    if (!isfinite(stats->area) || !isfinite(stats->normal_force) ||
        !isfinite(stats->shear_force) || !isfinite(stats->torque) ||
        !isfinite(stats->bending_moment)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "*SECTION PRINT 统计量非有限");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 按旧程序 Fortran 格式写出一行截面统计数值：两个前导空格后跟
 * count 个“空格 + %13.6E”字段，并在行末换行。
 * file：输出文件；values：数值数组；count：数值个数；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_section_print_values(FILE *file, const double *values,
                                      int count, CcxError *error)
{
    int i;

    if (write_text(file, "  ") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入截面统计数值行失败");
        return error->code;
    }
    for (i = 0; i < count; ++i) {
        if (write_text(file, " %13.6E", values[i]) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入截面统计数值行失败");
            return error->code;
        }
    }
    if (write_text(file, "\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入截面统计数值行失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出单个 *SECTION PRINT 请求的完整统计块，格式对齐旧程序
 * printoutface 的 statistics for surface set 块。
 * model：模型；spec：分析请求；result：静力结果；request：请求；
 * blank_count：块前空行数量（旧程序首块 4 空行，后续块 3 空行）；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，计算或写入失败返回相应错误码。
 */
static int write_section_print_block(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *result, const CcxSectionPrintRequest *request,
    int blank_count, FILE *file, CcxError *error)
{
    CcxSectionStatistics stats;
    char time_buffer[32];
    double six[6];
    double three[3];
    double five[5];
    int k;
    int status;

    status = section_print_compute(model, spec, result, request, &stats,
                                   error);
    if (status != CCX_OK) {
        return status;
    }
    if (!isfinite(spec->step_time)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "*SECTION PRINT 分析步时间非有限");
        return error->code;
    }
    format_fortran_e14_7(spec->step_time, time_buffer, sizeof(time_buffer));
    for (k = 0; k < blank_count; ++k) {
        if (write_text(file, "\n") == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入截面统计块空行失败");
            return error->code;
        }
    }
    if (write_text(file,
                   " statistics for surface set %s and time %s\n\n",
                   request->surface, time_buffer) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入截面统计块标题失败");
        return error->code;
    }
    if (write_text(file,
                   "   total surface force (fx,fy,fz) and moment about the "
                   "origin(mx,my,mz)\n\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入截面统计块标题失败");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        six[k] = stats.force[k];
        six[3 + k] = stats.moment_origin[k];
    }
    status = write_section_print_values(file, six, 6, error);
    if (status != CCX_OK) {
        return status;
    }
    if (write_text(file, "\n   center of gravity and mean normal\n\n") ==
        EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入截面统计块标题失败");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        six[k] = stats.center[k];
        six[3 + k] = stats.normal[k];
    }
    status = write_section_print_values(file, six, 6, error);
    if (status != CCX_OK) {
        return status;
    }
    if (write_text(file,
                   "\n   moment about the center of gravity(mx,my,mz)\n\n")
        == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入截面统计块标题失败");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        three[k] = stats.moment_center[k];
    }
    status = write_section_print_values(file, three, 3, error);
    if (status != CCX_OK) {
        return status;
    }
    if (write_text(file,
                   "\n   area, normal force (+ = tension), shear force "
                   "(size), torque and bending moment (size)\n\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入截面统计块标题失败");
        return error->code;
    }
    five[0] = stats.area;
    five[1] = stats.normal_force;
    five[2] = stats.shear_force;
    five[3] = stats.torque;
    five[4] = stats.bending_moment;
    status = write_section_print_values(file, five, 5, error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;
}

/*
 * 按分析请求中 *SECTION PRINT 请求的出现顺序写出全部截面统计块。
 * model：模型；spec：分析请求；result：静力结果；preceding_block：同一 DAT
 * 写出流程中此前是否已写出其他节点/单元打印块；file：输出文件；
 * error：错误对象。旧程序首块前含 resultsprint 的额外空行，故首个请求前
 * 写 4 个空行（有前置块时为 3 个），后续请求前写 3 个空行。
 * 返回值：成功返回 CCX_OK，请求无效、计算或写入失败返回相应错误码。
 */
int write_dat_section_prints(const CcxModel *model,
                             const CcxAnalysisSpec *spec,
                             const CcxStaticResult *result,
                             int preceding_block, FILE *file,
                             CcxError *error)
{
    ccx_int i;

    if (spec->section_print_count <= 0) {
        return CCX_OK;
    }
    if (spec->section_prints == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "*SECTION PRINT 请求数组为空");
        return error->code;
    }
    for (i = 0; i < spec->section_print_count; ++i) {
        const CcxSectionPrintRequest *request = &spec->section_prints[i];
        int blank_count = (i == 0 && !preceding_block) ? 4 : 3;
        int status;

        if (request->name[0] == '\0' || request->surface[0] == '\0' ||
            (!request->sof && !request->som)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*SECTION PRINT 请求内容无效");
            return error->code;
        }
        status = write_section_print_block(model, spec, result, request,
                                           blank_count, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}
