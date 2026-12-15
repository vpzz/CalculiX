#include "contact.h"

#include "analysis.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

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
 * 计算三维向量长度。
 * vector：长度为 3 的向量。
 * 返回值：欧氏范数。
 */
static double contact_norm3(const double vector[3])
{
    return sqrt(contact_dot3(vector, vector));
}

/*
 * 计算四节点或八节点面、三节点或六节点三角形面的形函数及导数。
 * node_count：面节点数量，只接受 3、4、6、8；r、s：面自然坐标；
 * weights：输出形函数数组，长度 8；dr、ds：输出对 r、s 的导数数组。
 * 返回值：支持该面节点数量返回 1，否则返回 0。
 */
static int contact_face_shape(int node_count, double r, double s,
                              double weights[CCX_CONTACT_MAX_FACE_NODES],
                              double dr[CCX_CONTACT_MAX_FACE_NODES],
                              double ds[CCX_CONTACT_MAX_FACE_NODES])
{
    int i;

    memset(weights, 0, CCX_CONTACT_MAX_FACE_NODES * sizeof(*weights));
    memset(dr, 0, CCX_CONTACT_MAX_FACE_NODES * sizeof(*dr));
    memset(ds, 0, CCX_CONTACT_MAX_FACE_NODES * sizeof(*ds));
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
 * 把自然坐标限制到三角形或四边形参考域内。
 * node_count：面节点数量；r、s：待限制坐标地址，函数就地修改。
 */
static void contact_clamp_natural(int node_count, double *r, double *s)
{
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
 * 计算单元面上一点的整体坐标及两个自然切向向量。
 * face：面记录；coordinates：主面各节点坐标；r、s：自然坐标；
 * point：输出整体坐标；tangent_r、tangent_s：输出对自然坐标的导数向量。
 * 返回值：面节点数量受支持返回 1，否则返回 0。
 */
static int contact_face_point(const CcxSurfaceFace *face,
                              double coordinates[][3],
                              double r, double s,
                              double point[3],
                              double tangent_r[3],
                              double tangent_s[3])
{
    double weights[CCX_CONTACT_MAX_FACE_NODES];
    double dr[CCX_CONTACT_MAX_FACE_NODES];
    double ds[CCX_CONTACT_MAX_FACE_NODES];
    int i;
    int c;

    if (!contact_face_shape(face->node_count, r, s, weights, dr, ds)) {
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
                                          const double point[3],
                                          double *best_r, double *best_s,
                                          double *best_distance_squared)
{
    double candidates[9][2];
    int candidate_count;
    int candidate;
    int found = 0;
    double best_value = 0.0;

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

            if (!contact_face_point(face, coordinates, r, s, x, tangent_r,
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
            contact_clamp_natural(face->node_count, &r, &s);
            if (fabs(delta_r) + fabs(delta_s) < 1.0e-13) {
                break;
            }
        }
        if (!contact_face_point(face, coordinates, r, s, x, tangent_r,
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
static int contact_project_surface(const CcxSurface *surface,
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

        if (face->node_count < 3 ||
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
        if (!contact_closest_face_candidate(face, coordinates, point, &r, &s,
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
            if (!contact_face_point(face, coordinates, r, s,
                                    projection->point, tangent_r,
                                    tangent_s) ||
                !contact_face_shape(face->node_count, r, s, weights, dr, ds)) {
                found = 0;
                continue;
            }
            contact_cross3(tangent_r, tangent_s, normal);
            normal_length = contact_norm3(normal);
            if (!(normal_length > 1.0e-20)) {
                found = 0;
                continue;
            }
            for (scan = 0; scan < 3; ++scan) {
                projection->normal[scan] =
                    (double)face->orientation * normal[scan] / normal_length;
            }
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
 * 初始化空的接触求解工作区。
 * workspace：待初始化工作区。
 */
static void ccx_contact_workspace_init(CcxContactWorkspace *workspace)
{
    if (workspace != NULL) {
        memset(workspace, 0, sizeof(*workspace));
    }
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
 * 释放接触求解工作区拥有的全部缓存并清零。
 * workspace：待释放工作区。
 */
void ccx_contact_workspace_free(CcxContactWorkspace *workspace)
{
    int i;

    if (workspace == NULL) {
        return;
    }
    if (workspace->pairs != NULL) {
        for (i = 0; i < workspace->pair_count; ++i) {
            free(workspace->pairs[i].slave_nodes);
            free(workspace->pairs[i].slave_areas);
            free(workspace->pairs[i].slave_gap_shift);
            free(workspace->pairs[i].committed);
            free(workspace->pairs[i].trial);
        }
        free(workspace->pairs);
    }
    if (workspace->ties != NULL) {
        for (i = 0; i < workspace->tie_count; ++i) {
            free(workspace->ties[i].anchors);
        }
        free(workspace->ties);
    }
    memset(workspace, 0, sizeof(*workspace));
}

/*
 * 校验面参与接触或绑定的类型并检查主面单元面形状。
 * model：模型；surface：待检查面；is_master：是否为主动面；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int contact_validate_surface(const CcxModel *model,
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
        if (!contact_face_shape(face->node_count, 0.0, 0.0, weights, dr, ds)) {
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
 * 计算参考构型单元面的面积和朝外单位法向。
 * face：面记录，orientation 已给出法向符号；model：模型；
 * area：输出面积；normal：输出单位法向。
 * 返回值：几何有效返回 1，退化面返回 0。
 */
static int contact_reference_face_geometry(const CcxSurfaceFace *face,
                                           const CcxModel *model,
                                           double *area, double normal[3])
{
    double coordinates[CCX_CONTACT_MAX_FACE_NODES][3];
    double point[3];
    double tangent_r[3];
    double tangent_s[3];
    double jacobian[3];
    double total_area = 0.0;
    int i;
    int c;

    for (i = 0; i < face->node_count; ++i) {
        for (c = 0; c < 3; ++c) {
            coordinates[i][c] =
                model->nodes[face->node_indices[i]].xyz[c];
        }
    }
    if (face->node_count == 3 || face->node_count == 6) {
        static const double points[3][2] = {
            {1.0 / 6.0, 1.0 / 6.0}, {2.0 / 3.0, 1.0 / 6.0},
            {1.0 / 6.0, 2.0 / 3.0}};
        static const double weights[3] = {1.0 / 6.0, 1.0 / 6.0, 1.0 / 6.0};
        for (i = 0; i < 3; ++i) {
            if (!contact_face_point(face, coordinates, points[i][0],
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
                if (!contact_face_point(face, coordinates, gauss[i], gauss[j],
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
        if (!contact_face_point(face, coordinates, r, s, point, tangent_r,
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
 * face_node_count：面节点数量。返回值：+1 或 -1。
 */
static int contact_solid_face_orientation(const CcxModel *model,
                                          ccx_int element_index,
                                          const ccx_int *face_node_indices,
                                          int face_node_count)
{
    const CcxElement *element = &model->elements[element_index];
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
        for (c = 0; c < 3; ++c) {
            face_center[c] +=
                model->nodes[face_node_indices[i]].xyz[c];
        }
    }
    for (i = 0; i < element->node_count; ++i) {
        for (c = 0; c < 3; ++c) {
            element_center[c] +=
                model->nodes[element->node_index[i]].xyz[c];
        }
    }
    for (c = 0; c < 3; ++c) {
        face_center[c] /= (double)face_node_count;
        element_center[c] /= (double)element->node_count;
        outward[c] = face_center[c] - element_center[c];
        p0[c] = model->nodes[face_node_indices[0]].xyz[c];
        p1[c] = model->nodes[face_node_indices[1]].xyz[c];
        p2[c] = model->nodes[face_node_indices[2]].xyz[c];
        e1[c] = p1[c] - p0[c];
        e2[c] = p2[c] - p0[c];
    }
    contact_cross3(e1, e2, normal);
    dot = contact_dot3(normal, outward);
    return dot < 0.0 ? -1 : 1;
}

/*
 * 计算接触对每个从节点的代表面积。
 * model：模型；cache：已绑定从面和主面的接触对缓存；error：错误对象。
 * 单元从面按单元面面积在面节点间均分；节点从面优先取与主面相对一侧的
 * 相邻单元面面积，找不到时按主面总面积在从节点间均分。
 * 函数修改 cache->slave_areas 指向的数组并返回状态。
 * 返回值：成功返回 CCX_OK，几何无效返回相应错误码。
 */
static int contact_compute_slave_areas(const CcxModel *model,
                                       CcxContactPairCache *cache,
                                       CcxError *error)
{
    ccx_int i;
    double master_area = 0.0;
    double fallback;

    cache->slave_areas = (double *)calloc(
        (size_t)cache->slave_count, sizeof(*cache->slave_areas));
    if (cache->slave_areas == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配从节点接触面积失败");
        return error->code;
    }
    for (i = 0; i < cache->master_surface->face_count; ++i) {
        double area;
        double normal[3];
        if (!contact_reference_face_geometry(
                &cache->master_surface->faces[i], model, &area, normal)) {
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
            double area;
            double normal[3];
            ccx_int j;
            if (!contact_reference_face_geometry(face, model, &area,
                                                 normal)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "从面 %s 存在退化单元面",
                              cache->slave_surface->name);
                return error->code;
            }
            for (j = 0; j < cache->slave_count; ++j) {
                if (contact_array_contains(face->node_indices,
                                           face->node_count,
                                           cache->slave_nodes[j])) {
                    cache->slave_areas[j] += area / (double)face->node_count;
                }
            }
        }
    } else {
        for (i = 0; i < cache->slave_count; ++i) {
            ccx_int slave_node = cache->slave_nodes[i];
            CcxContactProjection projection;
            size_t element_index;
            double assigned = 0.0;

            if (contact_project_surface(cache->master_surface, model, NULL,
                                        model->nodes[slave_node].xyz,
                                        &projection, error) != CCX_OK) {
                return error->code;
            }
            for (element_index = 0;
                 element_index < (size_t)model->element_count;
                 ++element_index) {
                const CcxElement *element = &model->elements[element_index];
                const CcxElementTypeInfo *info =
                    ccx_element_type_info(element->type);
                int face_count;
                int face;
                if (info == NULL ||
                    (info->category != CCX_CATEGORY_SOLID &&
                     info->category != CCX_CATEGORY_SHELL)) {
                    continue;
                }
                face_count = (info->category == CCX_CATEGORY_SHELL)
                                 ? 2
                                 : info->face_count;
                for (face = 1; face <= face_count; ++face) {
                    ccx_int face_nodes[CCX_MAX_ELEMENT_NODES];
                    int node_count;
                    CcxSurfaceFace temporary;
                    double area;
                    double normal[3];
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
                    temporary.orientation =
                        info->category == CCX_CATEGORY_SOLID
                            ? contact_solid_face_orientation(
                                  model, (ccx_int)element_index, face_nodes,
                                  node_count)
                            : 1;
                    if (!contact_reference_face_geometry(&temporary, model,
                                                         &area, normal)) {
                        continue;
                    }
                    dot = contact_dot3(normal, projection.normal);
                    if (dot < -0.5) {
                        assigned += area / (double)node_count;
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
 * 由从面和主面构造绑定求解缓存及参考构型锚点。
 * cache：待填充的绑定缓存；model：模型；slave_surface：从面；
 * master_surface：主面；tolerance：允许的初始投影距离，非正时自动取主面
 * 包围盒对角线的 1e-3；adjust_offset：非零时把锚点偏移设为投影点减从节点
 * 参考坐标；error：错误对象。
 * 返回值：成功返回 CCX_OK，面无效、投影超差或内存不足返回相应错误码。
 */
static int contact_build_tie_cache(CcxTieCache *cache, const CcxModel *model,
                                   const CcxSurface *slave_surface,
                                   const CcxSurface *master_surface,
                                   double tolerance, int adjust_offset,
                                   CcxError *error)
{
    double diagonal;
    double weights[CCX_CONTACT_MAX_FACE_NODES];
    double dr[CCX_CONTACT_MAX_FACE_NODES];
    double ds[CCX_CONTACT_MAX_FACE_NODES];
    ccx_int i;
    int status;

    cache->slave_surface = slave_surface;
    cache->master_surface = master_surface;
    if (contact_validate_surface(model, slave_surface, 0, error) != CCX_OK ||
        contact_validate_surface(model, master_surface, 1, error) != CCX_OK) {
        return error->code;
    }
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

/*
 * 根据模型建立接触对与绑定求解缓存。
 * workspace：待构建工作区；model：模型；finite_sliding：是否按当前构型更新接触几何；
 * tie_stiffness：绑定罚刚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，面、相互作用或内存无效返回相应错误码。
 */
int ccx_contact_workspace_build(CcxContactWorkspace *workspace,
                                const CcxModel *model, int finite_sliding,
                                double tie_stiffness, CcxError *error)
{
    int pair_index;
    int tie_index;
    int tied_pair_count = 0;
    int total_tie_count;

    ccx_contact_workspace_free(workspace);
    ccx_contact_workspace_init(workspace);
    workspace->model = model;
    workspace->finite_sliding = finite_sliding ? 1 : 0;
    workspace->tie_stiffness = tie_stiffness;
    if (model->contact_pair_count > 0) {
        workspace->pairs = (CcxContactPairCache *)calloc(
            (size_t)model->contact_pair_count, sizeof(*workspace->pairs));
        if (workspace->pairs == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配接触对缓存失败");
            return error->code;
        }
        workspace->pair_count = (int)model->contact_pair_count;
    }
    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        CcxContactPairCache *cache = &workspace->pairs[pair_index];
        const CcxContactPair *pair = &model->contact_pairs[pair_index];
        ccx_int interaction_index;
        ccx_int i;

        cache->pair = pair;
        cache->slave_surface = &model->surfaces[pair->slave_surface];
        cache->master_surface = &model->surfaces[pair->master_surface];
        if (contact_validate_surface(model, cache->slave_surface, 0, error) !=
                CCX_OK ||
            contact_validate_surface(model, cache->master_surface, 1, error) !=
                CCX_OK) {
            goto failed;
        }
        interaction_index =
            ccx_model_find_interaction(model, pair->interaction);
        if (interaction_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "接触对引用了未定义的相互作用：%s",
                          pair->interaction);
            goto failed;
        }
        cache->interaction = &model->interactions[interaction_index];
        if (!cache->interaction->behavior_defined ||
            (!cache->interaction->behavior_linear &&
             !cache->interaction->behavior_hard &&
             !cache->interaction->behavior_exponential &&
             !cache->interaction->behavior_tied)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "接触相互作用缺少 *SURFACE BEHAVIOR：%s",
                          pair->interaction);
            goto failed;
        }
        cache->tied = cache->interaction->behavior_tied ? 1 : 0;
        if (cache->tied) {
            if (cache->interaction->friction_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "TIED 接触不支持 *FRICTION：%s",
                              pair->interaction);
                goto failed;
            }
            if (pair->clearance_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "TIED 接触暂不支持 *CLEARANCE：%s",
                              pair->interaction);
                goto failed;
            }
            ++tied_pair_count;
            continue;
        }
        cache->normal_stiffness = cache->interaction->normal_stiffness;
        cache->pressure_law = 0;
        cache->exponential_c0 = 0.0;
        cache->exponential_p0 = 0.0;
        cache->exponential_beta = 0.0;
        if (cache->interaction->behavior_hard &&
            !(cache->normal_stiffness > 0.0)) {
            ccx_int material_index;
            for (material_index = 0;
                 material_index < model->material_count; ++material_index) {
                const CcxMaterial *material =
                    &model->materials[material_index];
                if (material->elastic_defined &&
                    material->young > 0.0 &&
                    isfinite(material->young)) {
                    cache->normal_stiffness = 50.0 * material->young;
                    break;
                }
            }
            if (!(cache->normal_stiffness > 0.0)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "HARD 接触无法从弹性材料确定默认法向刚度");
                goto failed;
            }
        }
        if (cache->interaction->behavior_exponential) {
            cache->pressure_law = 1;
            cache->exponential_c0 =
                cache->interaction->exponential_c0;
            cache->exponential_p0 =
                cache->interaction->exponential_p0;
            cache->exponential_beta =
                log(100.0) / cache->exponential_c0;
            cache->normal_stiffness =
                cache->exponential_beta * cache->exponential_p0;
        }
        cache->friction_enabled =
            cache->interaction->friction_defined ? 1 : 0;
        cache->friction_coefficient =
            cache->interaction->friction_coefficient;
        cache->friction_stiffness =
            cache->interaction->friction_stiffness > 0.0
                ? cache->interaction->friction_stiffness
                : cache->normal_stiffness;
        cache->slave_count = cache->slave_surface->node_count;
        cache->slave_nodes = (ccx_int *)malloc(
            (size_t)cache->slave_count * sizeof(*cache->slave_nodes));
        cache->committed = (CcxContactNodeState *)calloc(
            (size_t)cache->slave_count, sizeof(*cache->committed));
        cache->trial = (CcxContactNodeState *)calloc(
            (size_t)cache->slave_count, sizeof(*cache->trial));
        if (cache->slave_nodes == NULL || cache->committed == NULL ||
            cache->trial == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配接触节点状态失败");
            goto failed;
        }
        for (i = 0; i < cache->slave_count; ++i) {
            cache->slave_nodes[i] = cache->slave_surface->node_indices[i];
            cache->committed[i].face_index = CCX_INDEX_NONE;
            cache->trial[i].face_index = CCX_INDEX_NONE;
        }
        if (contact_compute_slave_areas(model, cache, error) != CCX_OK) {
            goto failed;
        }
        if (pair->clearance_defined) {
            cache->slave_gap_shift = (double *)calloc(
                (size_t)cache->slave_count,
                sizeof(*cache->slave_gap_shift));
            if (cache->slave_gap_shift == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配接触间隙调整数组失败");
                goto failed;
            }
            for (i = 0; i < cache->slave_count; ++i) {
                ccx_int slave_node = cache->slave_nodes[i];
                CcxContactProjection projection;
                double initial_gap;
                int component;
                if (contact_project_surface(
                        cache->master_surface, model, NULL,
                        model->nodes[slave_node].xyz, &projection,
                        error) != CCX_OK) {
                    goto failed;
                }
                initial_gap = 0.0;
                for (component = 0; component < 3; ++component) {
                    initial_gap +=
                        (model->nodes[slave_node].xyz[component] -
                         projection.point[component]) *
                        projection.normal[component];
                }
                cache->slave_gap_shift[i] =
                    pair->clearance - initial_gap;
            }
        }
    }
    total_tie_count = (int)model->tie_count + tied_pair_count;
    if (total_tie_count > 0) {
        workspace->ties = (CcxTieCache *)calloc(
            (size_t)total_tie_count, sizeof(*workspace->ties));
        if (workspace->ties == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配绑定缓存失败");
            goto failed;
        }
        workspace->tie_count = total_tie_count;
    }
    if (workspace->tie_count > 0 &&
        (!isfinite(tie_stiffness) || !(tie_stiffness > 0.0))) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "绑定罚刚度必须为正数");
        goto failed;
    }
    tie_index = 0;
    for (; tie_index < (int)model->tie_count; ++tie_index) {
        CcxTieCache *cache = &workspace->ties[tie_index];
        const CcxTie *tie = &model->ties[tie_index];
        int status;

        cache->tie = tie;
        status = contact_build_tie_cache(
            cache, model, &model->surfaces[tie->slave_surface],
            &model->surfaces[tie->master_surface], tie->position_tolerance,
            tie->adjust, error);
        if (status != CCX_OK) {
            goto failed;
        }
    }
    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        const CcxContactPairCache *pair = &workspace->pairs[pair_index];
        CcxTieCache *cache;
        int status;
        if (!pair->tied) {
            continue;
        }
        cache = &workspace->ties[tie_index++];
        cache->tie = NULL;
        status = contact_build_tie_cache(
            cache, model, pair->slave_surface, pair->master_surface, 0.0, 1,
            error);
        if (status != CCX_OK) {
            goto failed;
        }
    }
    return CCX_OK;

failed:
    ccx_contact_workspace_free(workspace);
    return error->code;
}

/*
 * 计算单个从节点在指定法向压力-过盈规律下的接触与库仑摩擦贡献。
 * model：模型；master_surface：主面；slave_node：从节点索引；
 * u_global：整体位移向量；committed：已提交接触状态；finite_sliding：
 * 是否按当前构型搜索主面；slave_area：从节点代表面积；normal_stiffness：
 * 线性法向罚刚度；pressure_law：0 线性，1 指数；exponential_beta：
 * 指数衰减系数 ln(100)/c0；exponential_p0：零间隙压力；exponential_c0：
 * 指数关系作用距离；gap_shift：附加到原始法向间隙上的初始间隙调整量；
 * friction_enabled：
 * 是否启用摩擦；friction_coefficient：摩擦系数；friction_stiffness：切向罚刚度；
 * symmetric_tangent：是否把局部切线对称化；trial：输出试验状态；
 * local_node_count：输出局部节点数；local_nodes：输出从节点加主面节点索引；
 * force：输出各局部节点的三个残差内力分量；tangent：输出局部切线矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，主面投影失败返回相应错误码。
 */
static int contact_evaluate_node_law(
    const CcxModel *model,
    const CcxSurface *master_surface,
    ccx_int slave_node,
    const double *u_global,
    const CcxContactNodeState *committed,
    int finite_sliding,
    double slave_area,
    double normal_stiffness,
    int pressure_law,
    double exponential_beta,
    double exponential_p0,
    double exponential_c0,
    double gap_shift,
    int friction_enabled,
    double friction_coefficient,
    double friction_stiffness,
    int symmetric_tangent,
    CcxContactNodeState *trial,
    ccx_int *local_node_count,
    ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES],
    double force[CCX_CONTACT_MAX_LOCAL_NODES][3],
    double tangent[CCX_CONTACT_LOCAL_DOFS]
                   [CCX_CONTACT_LOCAL_DOFS],
    CcxError *error)
{
    CcxContactProjection projection;
    double slave_position[3];
    double master_position[3];
    double master_displacement[3] = {0.0, 0.0, 0.0};
    double slave_displacement[3];
    double relative_displacement[3];
    double gap;
    int i;
    int a;
    int b;

    *local_node_count = 0;
    memset(force, 0, CCX_CONTACT_MAX_LOCAL_NODES * sizeof(*force));
    memset(tangent, 0,
           CCX_CONTACT_LOCAL_DOFS * CCX_CONTACT_LOCAL_DOFS *
               sizeof(**tangent));
    if (!(slave_area > 0.0) || !isfinite(slave_area)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触从节点面积必须为正");
        return error->code;
    }
    for (a = 0; a < 3; ++a) {
        slave_displacement[a] = u_global[slave_node * 6 + a];
        slave_position[a] = model->nodes[slave_node].xyz[a] +
                            slave_displacement[a];
    }
    if (finite_sliding) {
        if (contact_project_surface(master_surface, model, u_global,
                                    slave_position, &projection, error) !=
            CCX_OK) {
            return error->code;
        }
        for (a = 0; a < 3; ++a) {
            master_position[a] = projection.point[a];
        }
    } else {
        if (contact_project_surface(master_surface, model, NULL,
                                    slave_position, &projection, error) !=
            CCX_OK) {
            return error->code;
        }
        for (a = 0; a < 3; ++a) {
            master_position[a] = projection.point[a];
        }
    }
    for (i = 0; i < projection.master_node_count; ++i) {
        ccx_int node = projection.master_nodes[i];
        for (a = 0; a < 3; ++a) {
            double displacement = u_global[node * 6 + a];
            master_displacement[a] +=
                projection.weights[i] * displacement;
            if (!finite_sliding) {
                master_position[a] +=
                    projection.weights[i] * displacement;
            }
        }
    }
    for (a = 0; a < 3; ++a) {
        relative_displacement[a] =
            slave_displacement[a] - master_displacement[a];
    }
    gap = (slave_position[0] - master_position[0]) *
              projection.normal[0] +
          (slave_position[1] - master_position[1]) *
              projection.normal[1] +
          (slave_position[2] - master_position[2]) *
              projection.normal[2];
    gap += gap_shift;
    *trial = *committed;
    trial->face_index = projection.face_index;
    trial->xi = projection.xi;
    trial->eta = projection.eta;
    trial->gap = gap;
    for (a = 0; a < 3; ++a) {
        trial->normal[a] = projection.normal[a];
    }
    {
        double activation_tolerance =
            1.0e-10 * (1.0 + contact_norm3(slave_position));
        if (pressure_law == 1) {
            activation_tolerance = exponential_c0;
        }
        if (gap > activation_tolerance) {
        trial->active = 0;
        trial->stick = 0;
        trial->pressure = 0.0;
        trial->traction[0] = 0.0;
        trial->traction[1] = 0.0;
        trial->traction[2] = 0.0;
        for (a = 0; a < 3; ++a) {
            trial->relative_displacement[a] = relative_displacement[a];
        }
        return CCX_OK;
        }
    }
    {
        double active_gap = gap < 0.0 ? gap : 0.0;
        double pressure;
        double tangent_stiffness;
        double residual_traction[3] = {0.0, 0.0, 0.0};
        double tangent_relative[3][3] = {{0.0}};
        double projection_tangent[3][3] = {{0.0}};
        int stick = 1;

        if (pressure_law == 1) {
            pressure = exponential_p0 *
                       exp(-exponential_beta * gap);
            tangent_stiffness = exponential_beta * pressure;
        } else {
            pressure = -normal_stiffness * active_gap;
            tangent_stiffness = normal_stiffness;
        }

        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                projection_tangent[a][b] =
                    (a == b ? 1.0 : 0.0) -
                    projection.normal[a] * projection.normal[b];
            }
        }
        if (friction_enabled) {
            double delta_relative[3];
            double delta_tangent[3];
            double trial_residual[3] = {0.0, 0.0, 0.0};
            double dot_normal = 0.0;
            double trial_norm;
            double capacity = friction_coefficient * pressure;

            for (a = 0; a < 3; ++a) {
                delta_relative[a] =
                    relative_displacement[a] -
                    committed->relative_displacement[a];
                dot_normal += delta_relative[a] * projection.normal[a];
            }
            for (a = 0; a < 3; ++a) {
                delta_tangent[a] =
                    delta_relative[a] - dot_normal * projection.normal[a];
                trial_residual[a] =
                    -committed->traction[a] +
                    friction_stiffness * delta_tangent[a];
            }
            trial_norm = contact_norm3(trial_residual);
            if (trial_norm > capacity && trial_norm > 1.0e-30) {
                double direction[3];
                double slip_increment =
                    (trial_norm - capacity) / friction_stiffness;
                stick = 0;
                for (a = 0; a < 3; ++a) {
                    direction[a] = trial_residual[a] / trial_norm;
                    residual_traction[a] = capacity * direction[a];
                }
                trial->slip += slip_increment;
                for (a = 0; a < 3; ++a) {
                    for (b = 0; b < 3; ++b) {
                        double tangent_part =
                            friction_coefficient * pressure *
                            friction_stiffness / trial_norm *
                            (projection_tangent[a][b] -
                             direction[a] * direction[b]);
                        double coupling =
                            -friction_coefficient * tangent_stiffness *
                            direction[a] * projection.normal[b];
                        tangent_relative[a][b] =
                            tangent_stiffness * projection.normal[a] *
                                projection.normal[b] +
                            tangent_part + coupling;
                    }
                }
            } else {
                for (a = 0; a < 3; ++a) {
                    residual_traction[a] = trial_residual[a];
                }
                for (a = 0; a < 3; ++a) {
                    for (b = 0; b < 3; ++b) {
                        tangent_relative[a][b] =
                            tangent_stiffness * projection.normal[a] *
                                projection.normal[b] +
                            friction_stiffness *
                                projection_tangent[a][b];
                    }
                }
            }
        } else {
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) {
                    tangent_relative[a][b] =
                        tangent_stiffness * projection.normal[a] *
                            projection.normal[b];
                }
            }
        }
        if (symmetric_tangent) {
            for (a = 0; a < 3; ++a) {
                for (b = a + 1; b < 3; ++b) {
                    double average =
                        0.5 * (tangent_relative[a][b] +
                               tangent_relative[b][a]);
                    tangent_relative[a][b] = average;
                    tangent_relative[b][a] = average;
                }
            }
        }
        trial->active = 1;
        trial->stick = stick;
        trial->pressure = pressure;
        for (a = 0; a < 3; ++a) {
            trial->traction[a] = -residual_traction[a];
            trial->relative_displacement[a] = relative_displacement[a];
        }
        *local_node_count = projection.master_node_count + 1;
        local_nodes[0] = slave_node;
        for (i = 0; i < projection.master_node_count; ++i) {
            local_nodes[i + 1] = projection.master_nodes[i];
        }
        {
            double residual[3];
            double signs[CCX_CONTACT_MAX_LOCAL_NODES];
            for (a = 0; a < 3; ++a) {
                residual[a] =
                    -pressure * projection.normal[a] +
                    residual_traction[a];
            }
            signs[0] = 1.0;
            for (i = 0; i < projection.master_node_count; ++i) {
                signs[i + 1] = -projection.weights[i];
            }
            for (i = 0; i < *local_node_count; ++i) {
                for (a = 0; a < 3; ++a) {
                    force[i][a] = slave_area * signs[i] * residual[a];
                }
            }
            for (i = 0; i < *local_node_count; ++i) {
                for (b = 0; b < *local_node_count; ++b) {
                    double block_scale = signs[i] * signs[b];
                    for (a = 0; a < 3; ++a) {
                        int c;
                        for (c = 0; c < 3; ++c) {
                            tangent[i * 3 + a][b * 3 + c] =
                                slave_area * block_scale *
                                tangent_relative[a][c];
                        }
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算单个从节点的线性法向罚接触与库仑摩擦贡献。
 * 参数含义与 contact_evaluate_node_law 相同，压力-过盈关系固定为线性。
 * 返回值：成功返回 CCX_OK，主面投影失败返回相应错误码。
 */
int ccx_contact_evaluate_node(const CcxModel *model,
                              const CcxSurface *master_surface,
                              ccx_int slave_node,
                              const double *u_global,
                              const CcxContactNodeState *committed,
                              int finite_sliding,
                              double slave_area,
                              double normal_stiffness,
                              int friction_enabled,
                              double friction_coefficient,
                              double friction_stiffness,
                              int symmetric_tangent,
                              CcxContactNodeState *trial,
                              ccx_int *local_node_count,
                              ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES],
                              double force[CCX_CONTACT_MAX_LOCAL_NODES][3],
                              double tangent[CCX_CONTACT_LOCAL_DOFS]
                                             [CCX_CONTACT_LOCAL_DOFS],
                              CcxError *error)
{
    return contact_evaluate_node_law(
        model, master_surface, slave_node, u_global, committed,
        finite_sliding, slave_area, normal_stiffness, 0, 0.0, 0.0, 0.0,
        0.0, friction_enabled, friction_coefficient, friction_stiffness,
        symmetric_tangent, trial, local_node_count, local_nodes, force,
        tangent, error);
}

/*
 * 计算并累加单个绑定锚点的罚函数贡献。
 * workspace：接触工作区；anchor：绑定锚点；u_global：整体位移向量；
 * tangent_needed：是否需要切线；force_sink、entry_sink：装配回调；
 * sink_context：回调上下文；error：错误对象。
 * 返回值：成功返回 CCX_OK。
 */
static int contact_assemble_tie_anchor(const CcxContactWorkspace *workspace,
                                       const CcxTieAnchor *anchor,
                                       const double *u_global,
                                       int tangent_needed,
                                       CcxContactForceSink force_sink,
                                       CcxContactEntrySink entry_sink,
                                       void *sink_context, CcxError *error)
{
    ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES];
    double force[CCX_CONTACT_MAX_LOCAL_NODES][3];
    double signs[CCX_CONTACT_MAX_LOCAL_NODES];
    double difference[3];
    ccx_int node_count;
    ccx_int i;
    int a;
    int b;
    int c;

    (void)error;
    node_count = anchor->master_node_count + 1;
    local_nodes[0] = anchor->slave_node;
    signs[0] = 1.0;
    for (a = 0; a < 3; ++a) {
        difference[a] = u_global[anchor->slave_node * 6 + a] -
                        anchor->offset[a];
    }
    for (i = 0; i < (ccx_int)anchor->master_node_count; ++i) {
        local_nodes[i + 1] = anchor->master_nodes[i];
        signs[i + 1] = -anchor->weights[i];
        for (a = 0; a < 3; ++a) {
            difference[a] -= anchor->weights[i] *
                              u_global[anchor->master_nodes[i] * 6 + a];
        }
    }
    memset(force, 0, sizeof(force));
    for (i = 0; i < node_count; ++i) {
        for (a = 0; a < 3; ++a) {
            force[i][a] = signs[i] * workspace->tie_stiffness * difference[a];
            force_sink(sink_context, local_nodes[i] * 6 + a, force[i][a]);
        }
    }
    if (tangent_needed && entry_sink != NULL) {
        for (i = 0; i < node_count; ++i) {
            for (b = 0; b < node_count; ++b) {
                double scale = workspace->tie_stiffness * signs[i] * signs[b];
                for (a = 0; a < 3; ++a) {
                    for (c = 0; c < 3; ++c) {
                        double value = (a == c) ? scale : 0.0;
                        if (value != 0.0) {
                            entry_sink(sink_context, local_nodes[i] * 6 + a,
                                       local_nodes[b] * 6 + c, value);
                        }
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 装配全部接触对与绑定在当前位移下的残差内力和切线贡献。
 * workspace：接触工作区；u_global：整体位移向量；tangent_needed：是否需要切线；
 * force_sink：内力累加回调；entry_sink：切线条目累加回调；sink_context：
 * 回调上下文；error：错误对象。函数同时更新所有接触从节点的试验状态。
 * 返回值：成功返回 CCX_OK，接触投影失败返回相应错误码。
 */
int ccx_contact_assemble(CcxContactWorkspace *workspace,
                         const double *u_global, int tangent_needed,
                         CcxContactForceSink force_sink,
                         CcxContactEntrySink entry_sink, void *sink_context,
                         CcxError *error)
{
    int pair_index;
    int tie_index;

    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        CcxContactPairCache *cache = &workspace->pairs[pair_index];
        ccx_int slave_index;
        if (cache->tied) {
            continue;
        }
        for (slave_index = 0; slave_index < cache->slave_count;
             ++slave_index) {
            ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES];
            double force[CCX_CONTACT_MAX_LOCAL_NODES][3];
            double tangent[CCX_CONTACT_LOCAL_DOFS]
                          [CCX_CONTACT_LOCAL_DOFS];
            ccx_int local_node_count = 0;
            int status;
            ccx_int i;

            status = contact_evaluate_node_law(
                workspace->model, cache->master_surface,
                cache->slave_nodes[slave_index], u_global,
                &cache->committed[slave_index],
                workspace->finite_sliding, cache->slave_areas[slave_index],
                cache->normal_stiffness,
                cache->pressure_law, cache->exponential_beta,
                cache->exponential_p0, cache->exponential_c0,
                cache->slave_gap_shift != NULL
                    ? cache->slave_gap_shift[slave_index]
                    : 0.0,
                cache->friction_enabled, cache->friction_coefficient,
                cache->friction_stiffness,
                workspace->symmetric_tangent,
                &cache->trial[slave_index], &local_node_count, local_nodes,
                force, tangent, error);
            if (status != CCX_OK) {
                return status;
            }
            for (i = 0; i < local_node_count; ++i) {
                int c;
                for (c = 0; c < 3; ++c) {
                    if (force[i][c] != 0.0) {
                        force_sink(sink_context, local_nodes[i] * 6 + c,
                                   force[i][c]);
                    }
                }
            }
            if (tangent_needed && entry_sink != NULL &&
                local_node_count > 0) {
                ccx_int local_dof_count = local_node_count * 3;
                ccx_int row;
                ccx_int col;
                for (row = 0; row < local_dof_count; ++row) {
                    for (col = 0; col < local_dof_count; ++col) {
                        double value = tangent[row][col];
                        if (value != 0.0) {
                            entry_sink(sink_context,
                                       local_nodes[row / 3] * 6 + (row % 3),
                                       local_nodes[col / 3] * 6 + (col % 3),
                                       value);
                        }
                    }
                }
            }
        }
    }
    for (tie_index = 0; tie_index < workspace->tie_count; ++tie_index) {
        const CcxTieCache *cache = &workspace->ties[tie_index];
        ccx_int anchor_index;
        for (anchor_index = 0; anchor_index < cache->anchor_count;
             ++anchor_index) {
            contact_assemble_tie_anchor(workspace,
                                        &cache->anchors[anchor_index],
                                        u_global, tangent_needed, force_sink,
                                        entry_sink, sink_context, error);
        }
    }
    return CCX_OK;
}

/*
 * 把全部接触从节点的试验状态提交为已提交状态。
 * workspace：接触工作区；每个增量收敛完成装配后调用，修改已提交状态数组。
 */
void ccx_contact_commit(CcxContactWorkspace *workspace)
{
    int pair_index;

    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        CcxContactPairCache *cache = &workspace->pairs[pair_index];
        if (cache->tied || cache->slave_count <= 0) {
            continue;
        }
        memcpy(cache->committed, cache->trial,
               (size_t)cache->slave_count * sizeof(*cache->committed));
    }
}

/*
 * 把接触工作区的已提交状态写入静力结果结构。
 * workspace：接触工作区；result：已初始化的静力结果；error：错误对象。
 * 函数为 result 分配并填写接触状态数组。返回值：成功返回 CCX_OK，
 * 内存不足返回 CCX_ERR_MEMORY。
 */
int ccx_contact_fill_result(const CcxContactWorkspace *workspace,
                            struct CcxStaticResult *result, CcxError *error)
{
    ccx_int total = 0;
    ccx_int offset = 0;
    int pair_index;
    int slave_index;

    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        total += workspace->pairs[pair_index].slave_count;
    }
    result->contact_status_count = total;
    result->contact_statuses = NULL;
    if (total <= 0) {
        return CCX_OK;
    }
    result->contact_statuses = (CcxContactStatus *)calloc(
        (size_t)total, sizeof(*result->contact_statuses));
    if (result->contact_statuses == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配接触状态结果失败");
        return error->code;
    }
    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        const CcxContactPairCache *cache = &workspace->pairs[pair_index];
        for (slave_index = 0; slave_index < (int)cache->slave_count;
             ++slave_index) {
            const CcxContactNodeState *state =
                &cache->committed[slave_index];
            CcxContactStatus *status =
                &result->contact_statuses[offset++];
            status->pair_index = pair_index;
            status->slave_node_index = cache->slave_nodes[slave_index];
            status->active = state->active;
            status->stick = state->stick;
            status->gap = state->gap;
            status->pressure = state->pressure;
            status->traction[0] = state->traction[0];
            status->traction[1] = state->traction[1];
            status->traction[2] = state->traction[2];
            status->slip = state->slip;
            status->xi = state->xi;
            status->eta = state->eta;
            status->master_face_index = state->face_index;
        }
    }
    return CCX_OK;
}
