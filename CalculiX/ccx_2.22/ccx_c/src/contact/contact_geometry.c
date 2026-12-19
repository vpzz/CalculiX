/*
 * 接触与绑定：contact_geometry 源文件。
 */

#include "contact_internal.h"

/*
 * 计算两向量点积。
 * a、b：长度为 3 的向量。
 * 返回值：点积。
 */
static double contact_dot3(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/*
 * 计算两向量叉积。
 * a、b：输入向量；result：输出叉积向量，允许与输入不同。
 */
static void contact_cross3(const double a[3], const double b[3],
                           double result[3])
{
    result[0] = a[1] * b[2] - a[2] * b[1];
    result[1] = a[2] * b[0] - a[0] * b[2];
    result[2] = a[0] * b[1] - a[1] * b[0];
}

/*
 * 由主面自然切向和单位法向构造投影点处的局部正交切向基。
 * 三维面接触按旧程序约定仅由主面法向构造基向量（优先整体 x 轴在切平面
 * 的投影，法向接近 x 轴时改用整体 z 轴），使局部切向应力/位移方向与官方
 * 参考一致；二维线接触仍沿切线取 tangent1。
 * line：1 表示二维线接触，0 表示三维面接触；
 * tangent_r、tangent_s：主面形函数对自然坐标的导数向量；
 * normal：主面单位法向；tangent1、tangent2：输出单位正交切向向量，
 * 满足 tangent2 = normal × tangent1。优先取 tangent_r 方向，退化时依次
 * 回退到 tangent_s 和与法向最不平行的整体坐标轴。
 */
static void contact_tangent_basis(int line,
                                  const double tangent_r[3],
                                  const double tangent_s[3],
                                  const double normal[3],
                                  double tangent1[3],
                                  double tangent2[3])
{
    double candidate[3];
    double axis[3];
    double length;
    double projection;
    int a;

    if (!line) {
        if (1.0 - fabs(normal[0]) < 1.5231e-6) {
            tangent1[0] = -normal[2] * normal[0];
            tangent1[1] = -normal[2] * normal[1];
            tangent1[2] = 1.0 - normal[2] * normal[2];
        } else {
            tangent1[0] = 1.0 - normal[0] * normal[0];
            tangent1[1] = -normal[0] * normal[1];
            tangent1[2] = -normal[0] * normal[2];
        }
        length = contact_norm3(tangent1);
        if (length > 1.0e-20) {
            for (a = 0; a < 3; ++a) {
                tangent1[a] /= length;
            }
            contact_cross3(normal, tangent1, tangent2);
            length = contact_norm3(tangent2);
            if (length > 1.0e-20) {
                for (a = 0; a < 3; ++a) {
                    tangent2[a] /= length;
                }
                return;
            }
        }
    }
    for (a = 0; a < 3; ++a) {
        candidate[a] = tangent_r[a];
    }
    length = contact_norm3(candidate);
    if (!(length > 1.0e-20)) {
        for (a = 0; a < 3; ++a) {
            candidate[a] = tangent_s[a];
        }
        length = contact_norm3(candidate);
    }
    if (length > 1.0e-20) {
        projection = contact_dot3(candidate, normal);
        for (a = 0; a < 3; ++a) {
            candidate[a] -= projection * normal[a];
        }
        length = contact_norm3(candidate);
    }
    if (!(length > 1.0e-20)) {
        axis[0] = 0.0;
        axis[1] = 0.0;
        axis[2] = 0.0;
        if (fabs(normal[0]) < 0.9) {
            axis[0] = 1.0;
        } else if (fabs(normal[1]) < 0.9) {
            axis[1] = 1.0;
        } else {
            axis[2] = 1.0;
        }
        contact_cross3(axis, normal, candidate);
        length = contact_norm3(candidate);
    }
    for (a = 0; a < 3; ++a) {
        tangent1[a] = candidate[a] / length;
    }
    contact_cross3(normal, tangent1, tangent2);
    length = contact_norm3(tangent2);
    for (a = 0; a < 3; ++a) {
        tangent2[a] /= length;
    }
}

/*
 * 计算三维向量长度。
 * vector：长度为 3 的向量。
 * 返回值：欧氏范数。
 */
double contact_norm3(const double vector[3])
{
    return sqrt(contact_dot3(vector, vector));
}

/*
 * 计算面或线边的形函数及导数。
 * node_count：面节点数量；line：1 表示二维实体的 2 或 3 节点线边，
 * 0 表示三维面；r、s：自然坐标（线边只用 r，范围 [-1,1]）；
 * weights：输出形函数数组，长度 8；dr、ds：输出导数数组。
 * 返回值：支持该节点数量和类型返回 1，否则返回 0。
 * 二维线边节点顺序为两个端点后跟中点（线性边只有两个端点），形函数在
 * r=-1、+1 的端点取 1、在 r=0 的中点取 1。
 */
static int contact_face_shape(int node_count, int line, double r, double s,
                              double weights[CCX_CONTACT_MAX_FACE_NODES],
                              double dr[CCX_CONTACT_MAX_FACE_NODES],
                              double ds[CCX_CONTACT_MAX_FACE_NODES])
{
    int i;

    memset(weights, 0, CCX_CONTACT_MAX_FACE_NODES * sizeof(*weights));
    memset(dr, 0, CCX_CONTACT_MAX_FACE_NODES * sizeof(*dr));
    memset(ds, 0, CCX_CONTACT_MAX_FACE_NODES * sizeof(*ds));
    if (line) {
        if (node_count == 2) {
            weights[0] = 0.5 * (1.0 - r);
            weights[1] = 0.5 * (1.0 + r);
            dr[0] = -0.5;
            dr[1] = 0.5;
            return 1;
        }
        if (node_count == 3) {
            weights[0] = 0.5 * r * (r - 1.0);
            weights[1] = 0.5 * r * (r + 1.0);
            weights[2] = 1.0 - r * r;
            dr[0] = r - 0.5;
            dr[1] = r + 0.5;
            dr[2] = -2.0 * r;
            return 1;
        }
        return 0;
    }
    if (node_count == 3) {
        weights[0] = 1.0 - r - s;
        weights[1] = r;
        weights[2] = s;
        dr[0] = -1.0;
        dr[1] = 1.0;
        ds[0] = -1.0;
        ds[2] = 1.0;
        return 1;
    }
    if (node_count == 6) {
        double l1 = 1.0 - r - s;
        double l2 = r;
        double l3 = s;
        weights[0] = l1 * (2.0 * l1 - 1.0);
        weights[1] = l2 * (2.0 * l2 - 1.0);
        weights[2] = l3 * (2.0 * l3 - 1.0);
        weights[3] = 4.0 * l1 * l2;
        weights[4] = 4.0 * l2 * l3;
        weights[5] = 4.0 * l3 * l1;
        dr[0] = -(4.0 * l1 - 1.0);
        dr[1] = 4.0 * l2 - 1.0;
        dr[2] = 0.0;
        dr[3] = 4.0 * (l1 - l2);
        dr[4] = 4.0 * l3;
        dr[5] = -4.0 * l3;
        ds[0] = -(4.0 * l1 - 1.0);
        ds[1] = 0.0;
        ds[2] = 4.0 * l3 - 1.0;
        ds[3] = -4.0 * l2;
        ds[4] = 4.0 * l2;
        ds[5] = 4.0 * (l1 - l3);
        return 1;
    }
    if (node_count == 4) {
        static const double sign[4][2] = {
            {-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}};
        for (i = 0; i < 4; ++i) {
            weights[i] = 0.25 * (1.0 + sign[i][0] * r) *
                         (1.0 + sign[i][1] * s);
            dr[i] = 0.25 * sign[i][0] * (1.0 + sign[i][1] * s);
            ds[i] = 0.25 * sign[i][1] * (1.0 + sign[i][0] * r);
        }
        return 1;
    }
    if (node_count == 8) {
        static const double sign[4][2] = {
            {-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}};
        for (i = 0; i < 4; ++i) {
            double ri = sign[i][0];
            double si = sign[i][1];
            weights[i] = 0.25 * (1.0 + ri * r) * (1.0 + si * s) *
                         (ri * r + si * s - 1.0);
            dr[i] = 0.25 * ri * (1.0 + si * s) *
                    (2.0 * ri * r + si * s);
            ds[i] = 0.25 * si * (1.0 + ri * r) *
                    (ri * r + 2.0 * si * s);
        }
        weights[4] = 0.5 * (1.0 - r * r) * (1.0 - s);
        weights[5] = 0.5 * (1.0 + r) * (1.0 - s * s);
        weights[6] = 0.5 * (1.0 - r * r) * (1.0 + s);
        weights[7] = 0.5 * (1.0 - r) * (1.0 - s * s);
        dr[4] = -r * (1.0 - s);
        dr[5] = 0.5 * (1.0 - s * s);
        dr[6] = -r * (1.0 + s);
        dr[7] = -0.5 * (1.0 - s * s);
        ds[4] = -0.5 * (1.0 - r * r);
        ds[5] = -s * (1.0 + r);
        ds[6] = 0.5 * (1.0 - r * r);
        ds[7] = -s * (1.0 - r);
        return 1;
    }
    return 0;
}

/*
 * 计算三维接触从面或主面在自然坐标处的形函数及导数（对外封装）。
 * node_count：面节点数量（3、4、6、8）；r、s：自然坐标；
 * weights：输出形函数数组；dr、ds：输出对 r、s 的导数数组。
 * 返回值：该节点数量受支持返回 1，否则返回 0。
 */
int contact_surface_face_shape(int node_count, double r, double s,
                               double weights[CCX_CONTACT_MAX_FACE_NODES],
                               double dr[CCX_CONTACT_MAX_FACE_NODES],
                               double ds[CCX_CONTACT_MAX_FACE_NODES])
{
    return contact_face_shape(node_count, 0, r, s, weights, dr, ds);
}

/*
 * 计算二维实体接触线边在自然坐标处的形函数及导数（对外封装）。
 * node_count：线边节点数量（2 或 3）；r：线边自然坐标，范围 [-1,1]；
 * weights：输出形函数数组；dr：输出对 r 的导数数组。
 * 返回值：受支持返回 1，否则返回 0。节点顺序为两端点后跟中点。
 */
int contact_surface_line_shape(int node_count, double r,
                               double weights[CCX_CONTACT_MAX_FACE_NODES],
                               double dr[CCX_CONTACT_MAX_FACE_NODES])
{
    double ds[CCX_CONTACT_MAX_FACE_NODES];

    return contact_face_shape(node_count, 1, r, 0.0, weights, dr, ds);
}

/*
 * 把自然坐标限制到三角形或四边形参考域内。
 * node_count：面节点数量；r、s：待限制坐标地址，函数就地修改。
 */
static void contact_clamp_natural(int node_count, int line, double *r,
                                  double *s)
{
    if (line) {
        if (*r < -1.0) {
            *r = -1.0;
        }
        if (*r > 1.0) {
            *r = 1.0;
        }
        *s = 0.0;
        return;
    }
    if (node_count == 3 || node_count == 6) {
        double value_r = *r;
        double value_s = *s;
        if (value_r < 0.0) {
            value_r = 0.0;
        }
        if (value_s < 0.0) {
            value_s = 0.0;
        }
        if (value_r + value_s > 1.0) {
            double projected_r = 0.5 * (value_r - value_s + 1.0);
            double projected_s = 1.0 - projected_r;
            if (projected_r < 0.0) {
                projected_r = 0.0;
                projected_s = 1.0;
            }
            if (projected_s < 0.0) {
                projected_s = 0.0;
                projected_r = 1.0;
            }
            value_r = projected_r;
            value_s = projected_s;
        }
        *r = value_r;
        *s = value_s;
    } else {
        if (*r < -1.0) {
            *r = -1.0;
        }
        if (*r > 1.0) {
            *r = 1.0;
        }
        if (*s < -1.0) {
            *s = -1.0;
        }
        if (*s > 1.0) {
            *s = 1.0;
        }
    }
}

/*
 * 判断面记录是否为二维平面/轴对称实体的 2 或 3 节点线边。
 * model：模型；face：面记录。返回值：是二维线边返回 1，否则返回 0。
 */
static int contact_face_is_2d_line(const CcxModel *model,
                                   const CcxSurfaceFace *face)
{
    const CcxElement *element;
    const CcxElementTypeInfo *info;

    if (model == NULL || face == NULL || face->element_index < 0 ||
        (size_t)face->element_index >= (size_t)model->element_count) {
        return 0;
    }
    if (face->node_count != 2 && face->node_count != 3) {
        return 0;
    }
    element = &model->elements[face->element_index];
    info = ccx_element_type_info(element->type);
    return (info != NULL && info->category == CCX_CATEGORY_SOLID &&
            info->dimension == 2) ? 1 : 0;
}

/*
 * 计算单元面上一点的整体坐标及两个自然切向向量。
 * face：面记录；coordinates：面各节点坐标；line：1 表示二维线边；
 * r、s：自然坐标；point：输出整体坐标；tangent_r、tangent_s：输出导数向量。
 * 返回值：面形状受支持返回 1，否则返回 0。
 */
static int contact_face_point(const CcxSurfaceFace *face,
                              double coordinates[][3],
                              int line, double r, double s,
                              double point[3],
                              double tangent_r[3],
                              double tangent_s[3])
{
    double weights[CCX_CONTACT_MAX_FACE_NODES];
    double dr[CCX_CONTACT_MAX_FACE_NODES];
    double ds[CCX_CONTACT_MAX_FACE_NODES];
    int i;
    int c;

    if (!contact_face_shape(face->node_count, line, r, s, weights, dr, ds)) {
        return 0;
    }
    for (c = 0; c < 3; ++c) {
        point[c] = 0.0;
        tangent_r[c] = 0.0;
        tangent_s[c] = 0.0;
        for (i = 0; i < face->node_count; ++i) {
            point[c] += weights[i] * coordinates[i][c];
            tangent_r[c] += dr[i] * coordinates[i][c];
            tangent_s[c] += ds[i] * coordinates[i][c];
        }
    }
    return 1;
}

/*
 * 在单个面上迭代求空间点的最近投影自然坐标。
 * face：面记录；coordinates：面节点坐标；point：目标点；
 * best_r、best_s：输出最优自然坐标；best_distance_squared：输出最小距离平方。
 * 返回值：面形状受支持且找到有效投影返回 1，否则返回 0。
 */
static int contact_closest_face_candidate(const CcxSurfaceFace *face,
                                          double coordinates[][3],
                                          int line,
                                          const double point[3],
                                          double *best_r, double *best_s,
                                          double *best_distance_squared)
{
    double candidates[9][2];
    int candidate_count;
    int candidate;
    int found = 0;
    double best_value = 0.0;

    if (line) {
        static const double line_candidates[5] = {-1.0, -0.5, 0.0, 0.5, 1.0};
        int candidate;

        for (candidate = 0; candidate < 5; ++candidate) {
            double r = line_candidates[candidate];
            double x[3];
            double tangent_r[3];
            double tangent_s[3];
            double distance_squared;
            int iteration;

            for (iteration = 0; iteration < 24; ++iteration) {
                double g;
                double h;
                double delta;
                int c;

                if (!contact_face_point(face, coordinates, line, r, 0.0, x,
                                        tangent_r, tangent_s)) {
                    break;
                }
                g = 0.0;
                h = 0.0;
                for (c = 0; c < 3; ++c) {
                    g += (point[c] - x[c]) * tangent_r[c];
                    h += tangent_r[c] * tangent_r[c];
                }
                if (!(h > 1.0e-24)) {
                    break;
                }
                delta = g / h;
                if (delta > 1.0) {
                    delta = 1.0;
                } else if (delta < -1.0) {
                    delta = -1.0;
                }
                r += delta;
                if (r < -1.0) {
                    r = -1.0;
                } else if (r > 1.0) {
                    r = 1.0;
                }
                if (fabs(delta) < 1.0e-13) {
                    break;
                }
            }
            if (!contact_face_point(face, coordinates, line, r, 0.0, x,
                                    tangent_r, tangent_s)) {
                continue;
            }
            distance_squared = 0.0;
            {
                int c;
                for (c = 0; c < 3; ++c) {
                    double difference = point[c] - x[c];
                    distance_squared += difference * difference;
                }
            }
            if (!found || distance_squared < best_value) {
                found = 1;
                best_value = distance_squared;
                *best_r = r;
                *best_s = 0.0;
            }
        }
        if (found) {
            *best_distance_squared = best_value;
        }
        return found;
    }
    if (face->node_count == 3 || face->node_count == 6) {
        candidates[0][0] = 1.0 / 3.0;
        candidates[0][1] = 1.0 / 3.0;
        candidates[1][0] = 0.0;
        candidates[1][1] = 0.0;
        candidates[2][0] = 1.0;
        candidates[2][1] = 0.0;
        candidates[3][0] = 0.0;
        candidates[3][1] = 1.0;
        candidates[4][0] = 0.5;
        candidates[4][1] = 0.0;
        candidates[5][0] = 0.5;
        candidates[5][1] = 0.5;
        candidates[6][0] = 0.0;
        candidates[6][1] = 0.5;
        candidate_count = 7;
    } else if (face->node_count == 4 || face->node_count == 8) {
        candidates[0][0] = 0.0;
        candidates[0][1] = 0.0;
        candidates[1][0] = -1.0;
        candidates[1][1] = -1.0;
        candidates[2][0] = 1.0;
        candidates[2][1] = -1.0;
        candidates[3][0] = 1.0;
        candidates[3][1] = 1.0;
        candidates[4][0] = -1.0;
        candidates[4][1] = 1.0;
        candidates[5][0] = 0.0;
        candidates[5][1] = -1.0;
        candidates[6][0] = 1.0;
        candidates[6][1] = 0.0;
        candidates[7][0] = 0.0;
        candidates[7][1] = 1.0;
        candidates[8][0] = -1.0;
        candidates[8][1] = 0.0;
        candidate_count = 9;
    } else {
        return 0;
    }
    for (candidate = 0; candidate < candidate_count; ++candidate) {
        double r = candidates[candidate][0];
        double s = candidates[candidate][1];
        double x[3];
        double tangent_r[3];
        double tangent_s[3];
        double distance_squared;
        int iteration;

        for (iteration = 0; iteration < 24; ++iteration) {
            double g1;
            double g2;
            double h11;
            double h12;
            double h22;
            double determinant;
            double delta_r;
            double delta_s;
            int c;

            if (!contact_face_point(face, coordinates, 0, r, s, x, tangent_r,
                                    tangent_s)) {
                break;
            }
            for (c = 0; c < 3; ++c) {
                x[c] = point[c] - x[c];
            }
            g1 = contact_dot3(x, tangent_r);
            g2 = contact_dot3(x, tangent_s);
            h11 = contact_dot3(tangent_r, tangent_r);
            h12 = contact_dot3(tangent_r, tangent_s);
            h22 = contact_dot3(tangent_s, tangent_s);
            determinant = h11 * h22 - h12 * h12;
            if (fabs(determinant) <= 1.0e-24) {
                break;
            }
            delta_r = (g1 * h22 - g2 * h12) / determinant;
            delta_s = (h11 * g2 - h12 * g1) / determinant;
            if (fabs(delta_r) + fabs(delta_s) > 1.0) {
                double scale = 1.0 / (fabs(delta_r) + fabs(delta_s));
                delta_r *= scale;
                delta_s *= scale;
            }
            r += delta_r;
            s += delta_s;
            contact_clamp_natural(face->node_count, 0, &r, &s);
            if (fabs(delta_r) + fabs(delta_s) < 1.0e-13) {
                break;
            }
        }
        if (!contact_face_point(face, coordinates, 0, r, s, x, tangent_r,
                                tangent_s)) {
            continue;
        }
        distance_squared = 0.0;
        {
            int c;
            for (c = 0; c < 3; ++c) {
                double difference = point[c] - x[c];
                distance_squared += difference * difference;
            }
        }
        if (!found || distance_squared < best_value) {
            found = 1;
            best_value = distance_squared;
            *best_r = r;
            *best_s = s;
        }
    }
    if (found) {
        *best_distance_squared = best_value;
    }
    return found;
}

/*
 * 在一组单元面中求空间点的最近投影。
 * surface：主面；model：模型；u_global：整体位移向量，允许为 NULL 表示参考构型；
 * point：目标点；projection：输出投影结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，面退化或无有效单元面返回相应错误码。
 */
int contact_project_surface(const CcxSurface *surface,
                                   const CcxModel *model,
                                   const double *u_global,
                                   const double point[3],
                                   CcxContactProjection *projection,
                                   CcxError *error)
{
    int face_index;
    int found = 0;
    double best_distance_squared = 0.0;

    if (surface == NULL || surface->face_count <= 0 ||
        surface->faces == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "主面没有可用单元面");
        return error->code;
    }
    memset(projection, 0, sizeof(*projection));
    for (face_index = 0; face_index < (int)surface->face_count; ++face_index) {
        const CcxSurfaceFace *face = &surface->faces[face_index];
        double coordinates[CCX_CONTACT_MAX_FACE_NODES][3];
        double r = 0.0;
        double s = 0.0;
        double distance_squared = 0.0;
        int i;
        int c;
        int line;

        line = contact_face_is_2d_line(model, face);
        if (face->node_count < (line ? 2 : 3) ||
            face->node_count > CCX_CONTACT_MAX_FACE_NODES) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "接触主面包含不支持的 %d 节点面",
                          face->node_count);
            return error->code;
        }
        for (i = 0; i < face->node_count; ++i) {
            ccx_int node_index = face->node_indices[i];
            const double *xyz = model->nodes[node_index].xyz;
            for (c = 0; c < 3; ++c) {
                coordinates[i][c] = xyz[c];
                if (u_global != NULL) {
                    coordinates[i][c] += u_global[node_index * 6 + c];
                }
            }
        }
        if (!contact_closest_face_candidate(face, coordinates, line, point,
                                             &r, &s,
                                             &distance_squared)) {
            continue;
        }
        if (!found || distance_squared < best_distance_squared) {
            double weights[CCX_CONTACT_MAX_FACE_NODES];
            double dr[CCX_CONTACT_MAX_FACE_NODES];
            double ds[CCX_CONTACT_MAX_FACE_NODES];
            double tangent_r[3];
            double tangent_s[3];
            double normal[3];
            double normal_length;
            int scan;

            found = 1;
            best_distance_squared = distance_squared;
            memset(projection, 0, sizeof(*projection));
            projection->face_index = face_index;
            projection->xi = r;
            projection->eta = s;
            projection->distance = sqrt(distance_squared);
            projection->master_node_count = face->node_count;
            if (!contact_face_point(face, coordinates, line, r, s,
                                    projection->point, tangent_r,
                                    tangent_s) ||
                !contact_face_shape(face->node_count, line, r, s, weights,
                                    dr, ds)) {
                found = 0;
                continue;
            }
            if (line) {
                normal[0] = tangent_r[1];
                normal[1] = -tangent_r[0];
                normal[2] = 0.0;
            } else {
                contact_cross3(tangent_r, tangent_s, normal);
            }
            normal_length = contact_norm3(normal);
            if (!(normal_length > 1.0e-20)) {
                found = 0;
                continue;
            }
            for (scan = 0; scan < 3; ++scan) {
                projection->normal[scan] =
                    (double)face->orientation * normal[scan] / normal_length;
            }
            contact_tangent_basis(line, tangent_r, tangent_s,
                                  projection->normal,
                                  projection->tangent1,
                                  projection->tangent2);
            for (scan = 0; scan < face->node_count; ++scan) {
                projection->master_nodes[scan] = face->node_indices[scan];
                projection->weights[scan] = weights[scan];
            }
        }
    }
    if (!found) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "接触主面没有有效或未退化的单元面");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算空间点到主面的最近投影，供接触搜索和绑定初始化调用。
 * surface：主面；model：模型；u_global：整体位移向量，允许为 NULL 表示参考构型；
 * point：空间点；projection：输出投影结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，主面无效返回相应错误码。
 */
int ccx_contact_project_point(const CcxSurface *surface,
                              const CcxModel *model,
                              const double *u_global,
                              const double point[3],
                              CcxContactProjection *projection,
                              CcxError *error)
{
    return contact_project_surface(surface, model, u_global, point, projection,
                                   error);
}

/*
 * 计算主面参考包围盒对角线长度，用于自动绑定容差。
 * surface：主面；model：模型。
 * 返回值：包围盒对角线长度，没有节点时返回 0。
 */
static double contact_surface_diagonal(const CcxSurface *surface,
                                       const CcxModel *model)
{
    double minimum[3] = {0.0, 0.0, 0.0};
    double maximum[3] = {0.0, 0.0, 0.0};
    int initialized = 0;
    ccx_int i;
    int c;

    for (i = 0; i < surface->node_count; ++i) {
        const double *xyz =
            model->nodes[surface->node_indices[i]].xyz;
        if (!initialized) {
            for (c = 0; c < 3; ++c) {
                minimum[c] = xyz[c];
                maximum[c] = xyz[c];
            }
            initialized = 1;
        } else {
            for (c = 0; c < 3; ++c) {
                if (xyz[c] < minimum[c]) {
                    minimum[c] = xyz[c];
                }
                if (xyz[c] > maximum[c]) {
                    maximum[c] = xyz[c];
                }
            }
        }
    }
    if (!initialized) {
        return 0.0;
    }
    return sqrt((maximum[0] - minimum[0]) * (maximum[0] - minimum[0]) +
                (maximum[1] - minimum[1]) * (maximum[1] - minimum[1]) +
                (maximum[2] - minimum[2]) * (maximum[2] - minimum[2]));
}

/*
 * 校验面参与接触或绑定的类型并检查主面单元面形状。
 * model：模型；surface：待检查面；is_master：是否为主动面；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int contact_validate_surface(const CcxModel *model,
                                    const CcxSurface *surface,
                                    int is_master, CcxError *error)
{
    ccx_int i;
    double weights[CCX_CONTACT_MAX_FACE_NODES];
    double dr[CCX_CONTACT_MAX_FACE_NODES];
    double ds[CCX_CONTACT_MAX_FACE_NODES];

    if (surface->node_count <= 0 || surface->node_indices == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触或绑定面没有节点：%s",
                      surface->name);
        return error->code;
    }
    if (!is_master) {
        return CCX_OK;
    }
    if (surface->type != CCX_SURFACE_ELEMENT) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "接触或绑定的主面必须为单元面：%s", surface->name);
        return error->code;
    }
    if (surface->face_count <= 0 || surface->faces == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触或绑定的主面没有单元面：%s",
                      surface->name);
        return error->code;
    }
    for (i = 0; i < surface->face_count; ++i) {
        const CcxSurfaceFace *face = &surface->faces[i];
        ccx_int j;
        if (!contact_face_shape(face->node_count,
                                contact_face_is_2d_line(model, face),
                                0.0, 0.0, weights, dr, ds)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "主面 %s 包含不支持的 %d 节点面",
                          surface->name, face->node_count);
            return error->code;
        }
        for (j = 0; j < face->node_count; ++j) {
            if (face->node_indices[j] < 0 ||
                face->node_indices[j] >= model->node_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "主面 %s 引用了不存在的节点", surface->name);
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 沿二维实体线边积分长度和接触面积测度，并计算线边朝外单位法向。
 * model：模型；face：二维实体 2 或 3 节点线边记录；u_global：整体位移向量，
 * 非 NULL 时按参考坐标加位移的当前构型计算，NULL 表示参考构型；
 * length：输出边线长度；area：输出面积测度（平面为 ∫厚度 dl，
 * 轴对称为 ∫2*pi*r dl，r 取当前构型插值半径）；normal：输出面内单位法向；
 * error：错误对象。
 * 返回值：几何有效返回 1，退化或节点数不支持返回 0。
 * 形函数按节点顺序为两端点后跟中点，采用 2 点或 3 点 Gauss 积分。
 */
static int contact_2d_edge_integrate(const CcxSurfaceFace *face,
                                     const CcxModel *model,
                                     const double *u_global,
                                     double *length, double *area,
                                     double normal[3], CcxError *error)
{
    double coordinates[CCX_CONTACT_MAX_FACE_NODES][3];
    double points[3];
    double weights[3];
    double total_length = 0.0;
    double total_area = 0.0;
    const CcxElement *element;
    const CcxSection *section;
    int axisymmetric;
    int nodal_thickness;
    int point_count;
    int i;
    int c;

    if (face->element_index < 0 ||
        (size_t)face->element_index >= (size_t)model->element_count) {
        return 0;
    }
    element = &model->elements[face->element_index];
    if (element->section_index < 0 ||
        (size_t)element->section_index >= (size_t)model->section_count) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "二维接触线边单元缺少截面定义");
        }
        return 0;
    }
    section = &model->sections[element->section_index];
    axisymmetric = ccx_element_type_is_axisymmetric(element->type);
    nodal_thickness = (!axisymmetric && section->nodal_thickness) ? 1 : 0;
    if (!axisymmetric && !nodal_thickness &&
        (!(section->area > 0.0) || !isfinite(section->area))) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "二维接触线边单元厚度必须为正的有限数");
        }
        return 0;
    }
    for (i = 0; i < face->node_count; ++i) {
        ccx_int node_index = face->node_indices[i];
        for (c = 0; c < 3; ++c) {
            coordinates[i][c] =
                model->nodes[node_index].xyz[c];
            if (u_global != NULL) {
                coordinates[i][c] += u_global[node_index * 6 + c];
            }
        }
    }
    if (face->node_count == 2) {
        const double r = 1.0 / sqrt(3.0);
        points[0] = -r;
        points[1] = r;
        weights[0] = 1.0;
        weights[1] = 1.0;
        point_count = 2;
    } else if (face->node_count == 3) {
        const double r = sqrt(3.0 / 5.0);
        points[0] = -r;
        points[1] = 0.0;
        points[2] = r;
        weights[0] = 5.0 / 9.0;
        weights[1] = 8.0 / 9.0;
        weights[2] = 5.0 / 9.0;
        point_count = 3;
    } else {
        return 0;
    }
    for (i = 0; i < point_count; ++i) {
        double shape_weights[CCX_CONTACT_MAX_FACE_NODES];
        double shape_dr[CCX_CONTACT_MAX_FACE_NODES];
        double shape_ds[CCX_CONTACT_MAX_FACE_NODES];
        double point[3];
        double tangent_r[3];
        double tangent_s[3];
        double dl_dr;
        int node;

        if (!contact_face_shape(face->node_count, 1, points[i], 0.0,
                                shape_weights, shape_dr, shape_ds) ||
            !contact_face_point(face, coordinates, 1, points[i], 0.0,
                                point, tangent_r, tangent_s)) {
            return 0;
        }
        dl_dr = sqrt(tangent_r[0] * tangent_r[0] +
                     tangent_r[1] * tangent_r[1]);
        if (!(dl_dr > 1.0e-20) || !isfinite(dl_dr)) {
            return 0;
        }
        total_length += weights[i] * dl_dr;
        if (axisymmetric) {
            double radius = point[0];
            if (!(radius >= 0.0) || !isfinite(radius)) {
                if (error != NULL) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "轴对称接触线边半径必须为非负有限数");
                }
                return 0;
            }
            total_area += weights[i] * dl_dr * 2.0 * 3.14159265358979323846 *
                          radius;
        } else if (nodal_thickness) {
            double thickness = 0.0;
            for (node = 0; node < face->node_count; ++node) {
                thickness += shape_weights[node] *
                             model->nodes[face->node_indices[node]]
                                 .nodal_thickness;
            }
            if (!(thickness > 0.0) || !isfinite(thickness)) {
                if (error != NULL) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "二维接触线边节点插值厚度必须为正的有限数");
                }
                return 0;
            }
            total_area += weights[i] * dl_dr * thickness;
        } else {
            total_area += weights[i] * dl_dr * section->area;
        }
    }
    {
        double point[3];
        double tangent_r[3];
        double tangent_s[3];
        double normal_length;

        if (!contact_face_point(face, coordinates, 1, 0.0, 0.0, point,
                                tangent_r, tangent_s)) {
            return 0;
        }
        normal[0] = tangent_r[1];
        normal[1] = -tangent_r[0];
        normal[2] = 0.0;
        normal_length = contact_norm3(normal);
        if (!(normal_length > 1.0e-20)) {
            return 0;
        }
        for (c = 0; c < 3; ++c) {
            normal[c] = (double)face->orientation * normal[c] /
                        normal_length;
        }
    }
    *length = total_length;
    *area = total_area;
    return 1;
}

/*
 * 计算单元面的面积和朝外单位法向。
 * face：面记录，orientation 已给出法向符号；model：模型；
 * u_global：整体位移向量，非 NULL 时按当前构型计算，NULL 表示参考构型；
 * area：输出面积（二维平面/轴对称线边为长度乘厚度或 2*pi*r 积分）；
 * normal：输出单位法向；error：错误对象。
 * 返回值：几何有效返回 1，退化面返回 0。
 */
static int contact_reference_face_geometry(const CcxSurfaceFace *face,
                                           const CcxModel *model,
                                           const double *u_global,
                                           double *area, double normal[3],
                                           CcxError *error)
{
    double coordinates[CCX_CONTACT_MAX_FACE_NODES][3];
    double point[3];
    double tangent_r[3];
    double tangent_s[3];
    double jacobian[3];
    double total_area = 0.0;
    int i;
    int c;

    if (contact_face_is_2d_line(model, face)) {
        double length;
        return contact_2d_edge_integrate(face, model, u_global, &length, area,
                                         normal, error);
    }
    for (i = 0; i < face->node_count; ++i) {
        ccx_int node_index = face->node_indices[i];
        for (c = 0; c < 3; ++c) {
            coordinates[i][c] =
                model->nodes[node_index].xyz[c];
            if (u_global != NULL) {
                coordinates[i][c] += u_global[node_index * 6 + c];
            }
        }
    }
    if (face->node_count == 3 || face->node_count == 6) {
        static const double points[3][2] = {
            {1.0 / 6.0, 1.0 / 6.0}, {2.0 / 3.0, 1.0 / 6.0},
            {1.0 / 6.0, 2.0 / 3.0}};
        static const double weights[3] = {1.0 / 6.0, 1.0 / 6.0, 1.0 / 6.0};
        for (i = 0; i < 3; ++i) {
            if (!contact_face_point(face, coordinates, 0, points[i][0],
                                    points[i][1], point, tangent_r,
                                    tangent_s)) {
                return 0;
            }
            contact_cross3(tangent_r, tangent_s, jacobian);
            total_area += weights[i] * contact_norm3(jacobian);
        }
    } else if (face->node_count == 4 || face->node_count == 8) {
        static const double gauss[3] = {-0.7745966692414834, 0.0,
                                        0.7745966692414834};
        static const double weights[3] = {5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0};
        int j;
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                if (!contact_face_point(face, coordinates, 0, gauss[i],
                                        gauss[j],
                                        point, tangent_r, tangent_s)) {
                    return 0;
                }
                contact_cross3(tangent_r, tangent_s, jacobian);
                total_area += weights[i] * weights[j] *
                              contact_norm3(jacobian);
            }
        }
    } else {
        return 0;
    }
    {
        double r = (face->node_count == 3 || face->node_count == 6)
                       ? 1.0 / 3.0
                       : 0.0;
        double s = r;
        double length;
        if (!contact_face_point(face, coordinates, 0, r, s, point, tangent_r,
                                tangent_s)) {
            return 0;
        }
        contact_cross3(tangent_r, tangent_s, normal);
        length = contact_norm3(normal);
        if (!(length > 1.0e-20) || !(total_area > 0.0)) {
            return 0;
        }
        for (c = 0; c < 3; ++c) {
            normal[c] = (double)face->orientation * normal[c] / length;
        }
    }
    *area = total_area;
    return 1;
}

/*
 * 计算单元面的面积和朝外单位法向（对外封装）。
 * face：面记录；model：模型；u_global：整体位移向量，非 NULL 时按
 * 当前构型计算，NULL 表示参考构型；area：输出面积；normal：输出单位
 * 法向；error：错误对象。
 * 返回值：几何有效返回 1，退化面或退化二维线边返回 0。
 */
int contact_face_area_geometry(const CcxSurfaceFace *face,
                               const CcxModel *model, const double *u_global,
                               double *area, double normal[3],
                               CcxError *error)
{
    return contact_reference_face_geometry(face, model, u_global, area,
                                           normal, error);
}

/*
 * 判断节点索引是否在节点数组中。
 * node_indices、count：节点索引数组与长度；node：待查节点索引。
 * 返回值：存在返回 1，否则返回 0。
 */
static int contact_array_contains(const ccx_int *node_indices, int count,
                                  ccx_int node)
{
    int i;

    for (i = 0; i < count; ++i) {
        if (node_indices[i] == node) {
            return 1;
        }
    }
    return 0;
}

/*
 * 计算单元面相对单元质心的朝外法向符号。
 * model：模型；element_index：单元索引；face_node_indices：面节点；
 * face_node_count：面节点数量；u_global：整体位移向量，非 NULL 时按当前
 * 构型计算，NULL 表示参考构型。返回值：+1 或 -1。
 */
static int contact_solid_face_orientation(const CcxModel *model,
                                          ccx_int element_index,
                                          const ccx_int *face_node_indices,
                                          int face_node_count,
                                          const double *u_global)
{
    const CcxElement *element = &model->elements[element_index];
    const CcxElementTypeInfo *info =
        ccx_element_type_info(element->type);
    double face_center[3] = {0.0, 0.0, 0.0};
    double element_center[3] = {0.0, 0.0, 0.0};
    double p0[3];
    double p1[3];
    double p2[3];
    double e1[3];
    double e2[3];
    double normal[3];
    double outward[3];
    double dot;
    int i;
    int c;

    for (i = 0; i < face_node_count; ++i) {
        ccx_int node_index = face_node_indices[i];
        for (c = 0; c < 3; ++c) {
            face_center[c] +=
                model->nodes[node_index].xyz[c];
            if (u_global != NULL) {
                face_center[c] += u_global[node_index * 6 + c];
            }
        }
    }
    for (i = 0; i < element->node_count; ++i) {
        ccx_int node_index = element->node_index[i];
        for (c = 0; c < 3; ++c) {
            element_center[c] +=
                model->nodes[node_index].xyz[c];
            if (u_global != NULL) {
                element_center[c] += u_global[node_index * 6 + c];
            }
        }
    }
    for (c = 0; c < 3; ++c) {
        face_center[c] /= (double)face_node_count;
        element_center[c] /= (double)element->node_count;
        outward[c] = face_center[c] - element_center[c];
        p0[c] = model->nodes[face_node_indices[0]].xyz[c];
        p1[c] = model->nodes[face_node_indices[1]].xyz[c];
        if (u_global != NULL) {
            p0[c] += u_global[face_node_indices[0] * 6 + c];
            p1[c] += u_global[face_node_indices[1] * 6 + c];
        }
        e1[c] = p1[c] - p0[c];
        if (face_node_count >= 3) {
            p2[c] = model->nodes[face_node_indices[2]].xyz[c];
            if (u_global != NULL) {
                p2[c] += u_global[face_node_indices[2] * 6 + c];
            }
            e2[c] = p2[c] - p0[c];
        } else {
            p2[c] = 0.0;
            e2[c] = 0.0;
        }
    }
    if (info != NULL && info->category == CCX_CATEGORY_SOLID &&
        info->dimension == 2) {
        double line_normal[3];

        line_normal[0] = e1[1];
        line_normal[1] = -e1[0];
        line_normal[2] = 0.0;
        dot = line_normal[0] * outward[0] + line_normal[1] * outward[1];
        return dot < 0.0 ? -1 : 1;
    }
    contact_cross3(e1, e2, normal);
    dot = contact_dot3(normal, outward);
    return dot < 0.0 ? -1 : 1;
}

/*
 * 计算二维接触从节点单位 tributary 长度的面积权重。
 * model：模型；element：从节点相邻的二维实体单元；node_index：从节点索引；
 * u_global：整体位移向量，非 NULL 时轴对称半径取当前半径，NULL 表示参考构型；
 * weight：输出单位长度代表面积（平面为节点厚度或截面厚度，轴对称为
 * 2*pi*r，r 取当前构型节点半径）；error：错误对象。
 * 返回值：成功返回 CCX_OK，厚度或半径无效返回相应错误码。
 */
static int contact_2d_node_area_weight(const CcxModel *model,
                                       const CcxElement *element,
                                       ccx_int node_index,
                                       const double *u_global,
                                       double *weight,
                                       CcxError *error)
{
    const CcxSection *section;

    if (element->section_index < 0 ||
        (size_t)element->section_index >= (size_t)model->section_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "二维接触从节点单元缺少截面定义");
        return error->code;
    }
    section = &model->sections[element->section_index];
    if (ccx_element_type_is_axisymmetric(element->type)) {
        double radius = model->nodes[node_index].xyz[0];
        if (u_global != NULL) {
            radius += u_global[node_index * 6];
        }
        if (!(radius > 0.0) || !isfinite(radius)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "轴对称接触从节点半径必须为正的有限数");
            return error->code;
        }
        *weight = 2.0 * 3.14159265358979323846 * radius;
        return CCX_OK;
    }
    if (section->nodal_thickness) {
        double thickness = model->nodes[node_index].nodal_thickness;
        if (!(thickness > 0.0) || !isfinite(thickness)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "二维接触从节点厚度必须为正的有限数");
            return error->code;
        }
        *weight = thickness;
        return CCX_OK;
    }
    if (!(section->area > 0.0) || !isfinite(section->area)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "二维接触从节点截面厚度必须为正的有限数");
        return error->code;
    }
    *weight = section->area;
    return CCX_OK;
}

/*
 * 在指定构型下计算接触对每个从节点的代表面积。
 * model：模型；cache：已绑定从面和主面的接触对缓存；
 * u_global：整体位移向量，非 NULL 时按参考坐标加位移的当前构型计算，
 * NULL 表示参考构型；error：错误对象。
 * 三维接触对委托 contact_compute_slave_areas_3d 按旧程序外部面/单元面
 * 权重规则计算并允许零面积回退；二维平面/轴对称接触对保持既有约定：
 * 单元从面按线边长度在节点间分配，节点从面优先取与主面相对一侧的
 * 相邻二维线边并按节点厚度或 2*pi*r 加权，找不到时按主面总面积在
 * 从节点间均分。函数修改 cache->slave_areas 指向的数组并返回状态。
 * 返回值：成功返回 CCX_OK，几何无效返回相应错误码。
 */
static int contact_compute_slave_areas_internal(const CcxModel *model,
                                                CcxContactPairCache *cache,
                                                const double *u_global,
                                                CcxError *error)
{
    ccx_int i;
    double master_area = 0.0;
    double fallback;

    if (cache->slave_areas == NULL) {
        cache->slave_areas = (double *)calloc(
            (size_t)cache->slave_count, sizeof(*cache->slave_areas));
        if (cache->slave_areas == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配从节点接触面积失败");
            return error->code;
        }
    } else {
        memset(cache->slave_areas, 0,
               (size_t)cache->slave_count * sizeof(*cache->slave_areas));
    }
    if (!cache->dimension2) {
        return contact_compute_slave_areas_3d(model, cache, u_global, error);
    }
    for (i = 0; i < cache->master_surface->face_count; ++i) {
        double area;
        double normal[3];
        if (!contact_reference_face_geometry(
                &cache->master_surface->faces[i], model, u_global, &area,
                normal, error)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "主面 %s 存在退化单元面",
                          cache->master_surface->name);
            return error->code;
        }
        master_area += area;
    }
    if (!(master_area > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "主面总面积必须为正");
        return error->code;
    }
    if (cache->slave_surface->type == CCX_SURFACE_ELEMENT) {
        for (i = 0; i < cache->slave_surface->face_count; ++i) {
            const CcxSurfaceFace *face = &cache->slave_surface->faces[i];
            const CcxElement *element =
                &model->elements[face->element_index];
            double area;
            double length = 0.0;
            double edge_normal[3];
            ccx_int j;
            if (!contact_2d_edge_integrate(face, model, u_global, &length,
                                           &area, edge_normal, error)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "从面 %s 存在退化的二维线边",
                              cache->slave_surface->name);
                return error->code;
            }
            (void)area;
            for (j = 0; j < cache->slave_count; ++j) {
                double weight;
                if (!contact_array_contains(face->node_indices,
                                            face->node_count,
                                            cache->slave_nodes[j])) {
                    continue;
                }
                if (contact_2d_node_area_weight(
                        model, element, cache->slave_nodes[j], u_global,
                        &weight, error) != CCX_OK) {
                    return error->code;
                }
                cache->slave_areas[j] +=
                    length / (double)face->node_count * weight;
            }
        }
    } else {
        for (i = 0; i < cache->slave_count; ++i) {
            ccx_int slave_node = cache->slave_nodes[i];
            CcxContactProjection projection;
            size_t element_index;
            double assigned = 0.0;
            double slave_point[3];
            int component;

            for (component = 0; component < 3; ++component) {
                slave_point[component] =
                    model->nodes[slave_node].xyz[component];
                if (u_global != NULL) {
                    slave_point[component] +=
                        u_global[slave_node * 6 + component];
                }
            }
            if (contact_project_surface(cache->master_surface, model,
                                        u_global, slave_point,
                                        &projection, error) != CCX_OK) {
                return error->code;
            }
            for (element_index = 0;
                 element_index < (size_t)model->element_count;
                 ++element_index) {
                const CcxElement *element = &model->elements[element_index];
                const CcxElementTypeInfo *info =
                    ccx_element_type_info(element->type);
                int face;
                if (info == NULL ||
                    info->category != CCX_CATEGORY_SOLID ||
                    info->dimension != 2) {
                    continue;
                }
                for (face = 1; face <= info->face_count; ++face) {
                    ccx_int face_nodes[CCX_MAX_ELEMENT_NODES];
                    int node_count;
                    CcxSurfaceFace temporary;
                    double area = 0.0;
                    double edge_normal[3];
                    double length = 0.0;
                    double weight;
                    double dot;
                    int c;

                    if (ccx_model_element_face_nodes(
                            model, element, face, face_nodes, &node_count,
                            error) != CCX_OK) {
                        return error->code;
                    }
                    if (!contact_array_contains(face_nodes, node_count,
                                                slave_node)) {
                        continue;
                    }
                    memset(&temporary, 0, sizeof(temporary));
                    temporary.element_index = (ccx_int)element_index;
                    temporary.face = face;
                    temporary.node_count = node_count;
                    for (c = 0; c < node_count; ++c) {
                        temporary.node_indices[c] = face_nodes[c];
                    }
                    temporary.orientation = contact_solid_face_orientation(
                        model, (ccx_int)element_index, face_nodes,
                        node_count, u_global);
                    if (!contact_2d_edge_integrate(&temporary, model,
                                                   u_global, &length,
                                                   &area,
                                                   edge_normal,
                                                   error)) {
                        ccx_error_set(error, CCX_ERR_MODEL, 0,
                                      "主面 %s 存在退化的二维线边",
                                      cache->master_surface->name);
                        return error->code;
                    }
                    dot = contact_dot3(edge_normal, projection.normal);
                    if (dot < -0.5) {
                        if (contact_2d_node_area_weight(
                                model, element, slave_node, u_global,
                                &weight, error) != CCX_OK) {
                            return error->code;
                        }
                        assigned += length / (double)node_count * weight;
                    }
                }
            }
            cache->slave_areas[i] = assigned;
        }
    }
    fallback = master_area / (double)cache->slave_count;
    for (i = 0; i < cache->slave_count; ++i) {
        if (!(cache->slave_areas[i] > 0.0)) {
            cache->slave_areas[i] = fallback;
        }
    }
    return CCX_OK;
}

/*
 * 在参考构型下计算接触对每个从节点的代表面积。
 * model：模型；cache：已绑定从面和主面的接触对缓存；error：错误对象。
 * 函数修改 cache->slave_areas 指向的数组并返回状态。
 * 返回值：成功返回 CCX_OK，几何无效返回相应错误码。
 */
int contact_compute_slave_areas(const CcxModel *model,
                                CcxContactPairCache *cache,
                                CcxError *error)
{
    return contact_compute_slave_areas_internal(model, cache, NULL, error);
}

/*
 * 按当前位移构型刷新接触对每个从节点的代表面积。
 * model：模型；cache：已绑定从面和主面的接触对缓存；u_global：整体位移
 * 向量，非 NULL 时按参考坐标加位移的当前构型计算；error：错误对象。
 * 函数修改 cache->slave_areas 指向的数组；用于 NLGEOM 下二维/轴对称
 * 接触面积随当前边长和当前 2*pi*r 测度的更新。
 * 返回值：成功返回 CCX_OK，几何无效返回相应错误码。
 */
int contact_update_slave_areas(const CcxModel *model,
                               CcxContactPairCache *cache,
                               const double *u_global, CcxError *error)
{
    return contact_compute_slave_areas_internal(model, cache, u_global, error);
}

/*
 * 由从面和主面构造绑定求解缓存及参考构型锚点。
 * cache：待填充的绑定缓存；model：模型；slave_surface：从面；
 * master_surface：主面；tolerance：允许的初始投影距离，非正时自动取主面
 * 包围盒对角线的 1e-3；adjust_offset：非零时把锚点偏移设为投影点减从节点
 * 参考坐标；error：错误对象。二维平面/轴对称实体使用 2/3 节点线边形函数，
 * 三维实体保持既有 3/4/6/8 节点面形函数；二维缓存仅装配 x/y 自由度。
 * 返回值：成功返回 CCX_OK，面无效、投影超差或内存不足返回相应错误码。
 */
int contact_build_tie_cache(CcxTieCache *cache, const CcxModel *model,
                                   const CcxSurface *slave_surface,
                                   const CcxSurface *master_surface,
                                   double tolerance, int adjust_offset,
                                   CcxError *error)
{
    double diagonal;
    double weights[CCX_CONTACT_MAX_FACE_NODES];
    double dr[CCX_CONTACT_MAX_FACE_NODES];
    double ds[CCX_CONTACT_MAX_FACE_NODES];
    int master_planar = 0;
    int master_axisymmetric = 0;
    int master_determined = 0;
    int slave_planar = 0;
    int slave_axisymmetric = 0;
    int slave_determined = 0;
    ccx_int i;
    int status;

    cache->slave_surface = slave_surface;
    cache->master_surface = master_surface;
    cache->dimension2 = 0;
    cache->axisymmetric = 0;
    if (contact_validate_surface(model, slave_surface, 0, error) != CCX_OK ||
        contact_validate_surface(model, master_surface, 1, error) != CCX_OK) {
        return error->code;
    }
    status = contact_surface_planar_dimension(
        model, slave_surface, &slave_planar, &slave_axisymmetric,
        &slave_determined, error);
    if (status != CCX_OK) {
        return status;
    }
    status = contact_surface_planar_dimension(
        model, master_surface, &master_planar, &master_axisymmetric,
        &master_determined, error);
    if (status != CCX_OK) {
        return status;
    }
    if (master_determined && slave_determined &&
        master_planar != slave_planar) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "绑定从面和主面不能混合二维和三维单元");
        return error->code;
    }
    if (master_planar && slave_planar &&
        master_axisymmetric != slave_axisymmetric) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "绑定从面和主面不能混合平面和轴对称单元");
        return error->code;
    }
    cache->dimension2 = (master_planar || slave_planar) ? 1 : 0;
    cache->axisymmetric =
        cache->dimension2
            ? (master_planar ? master_axisymmetric : slave_axisymmetric)
            : 0;
    diagonal = contact_surface_diagonal(master_surface, model);
    if (!(tolerance > 0.0)) {
        tolerance = diagonal > 0.0 ? 1.0e-3 * diagonal : 1.0e-12;
    }
    cache->anchor_count = slave_surface->node_count;
    cache->anchors = (CcxTieAnchor *)calloc(
        (size_t)cache->anchor_count, sizeof(*cache->anchors));
    if (cache->anchors == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配绑定锚点失败");
        return error->code;
    }
    for (i = 0; i < cache->anchor_count; ++i) {
        CcxTieAnchor *anchor = &cache->anchors[i];
        ccx_int slave_node = slave_surface->node_indices[i];
        CcxContactProjection projection;
        int scan;

        anchor->slave_node = slave_node;
        status = contact_project_surface(
            master_surface, model, NULL, model->nodes[slave_node].xyz,
            &projection, error);
        if (status != CCX_OK) {
            return status;
        }
        if (projection.distance > tolerance) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "绑定从节点 %" PRId64 " 超出主面位置容差",
                          model->nodes[slave_node].id);
            return error->code;
        }
        if (!contact_face_shape(projection.master_node_count,
                                cache->dimension2,
                                projection.xi, projection.eta, weights, dr,
                                ds)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "绑定主面面形状不受支持");
            return error->code;
        }
        anchor->master_node_count = projection.master_node_count;
        for (scan = 0; scan < projection.master_node_count; ++scan) {
            anchor->master_nodes[scan] = projection.master_nodes[scan];
            anchor->weights[scan] = weights[scan];
        }
        for (scan = 0; scan < 3; ++scan) {
            anchor->offset[scan] = 0.0;
        }
        if (adjust_offset) {
            double projected[3] = {0.0, 0.0, 0.0};
            int component;
            for (scan = 0; scan < projection.master_node_count; ++scan) {
                for (component = 0; component < 3; ++component) {
                    projected[component] +=
                        weights[scan] *
                        model->nodes[anchor->master_nodes[scan]]
                            .xyz[component];
                }
            }
            for (component = 0; component < 3; ++component) {
                anchor->offset[component] =
                    projected[component] -
                    model->nodes[slave_node].xyz[component];
            }
        }
    }
    return CCX_OK;
}
