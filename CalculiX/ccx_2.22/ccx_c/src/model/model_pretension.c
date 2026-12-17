/*
 * 模型数据：model_pretension 源文件。
 * 实现 *PRE-TENSION SECTION 预紧截面的节点复制、单元面连接替换、
 * 法向/切向多点约束生成、表面测度计算和复制节点映射。
 */

#include "model_internal.h"
#include "../elements/solid_face.h"

#define PRET_PI 3.14159265358979323846

/*
 * 预紧表面单元局部节点替换记录。
 * element_index 为单元索引；local_index 为单元节点数组位置；
 * original_node 为被替换的原节点索引。
 */
typedef struct CcxPretensionReplacement {
    ccx_int element_index;
    int local_index;
    ccx_int original_node;
} CcxPretensionReplacement;

/*
 * 计算二维线边的两节点或三节点形函数及对自然坐标的导数。
 * node_count：线边节点数量，只接受 2 或 3；r：自然坐标；
 * shape：输出形函数，长度至少 3；dshape：输出导数，长度至少 3。
 * 节点顺序为“端点 1、端点 2、中点”，与项目二维压力载荷约定一致。
 */
static void pret_line_shape(int node_count, double r, double shape[3],
                            double dshape[3])
{
    memset(shape, 0, 3 * sizeof(*shape));
    memset(dshape, 0, 3 * sizeof(*dshape));
    if (node_count == 2) {
        shape[0] = 0.5 * (1.0 - r);
        shape[1] = 0.5 * (1.0 + r);
        dshape[0] = -0.5;
        dshape[1] = 0.5;
    } else {
        shape[0] = 0.5 * r * (r - 1.0);
        shape[1] = 0.5 * r * (r + 1.0);
        shape[2] = 1.0 - r * r;
        dshape[0] = r - 0.5;
        dshape[1] = r + 0.5;
        dshape[2] = -2.0 * r;
    }
}

/*
 * 判断二维实体单元是否为减缩积分类型。
 * type：二维实体单元类型。
 * 返回值：CPE4R/CPS4R/CAX4R/CPE8R/CPS8R/CAX8R 返回 1，其他返回 0。
 */
static int pret_is_reduced_2d(CcxElementType type)
{
    return type == CCX_ELEMENT_CPE4R || type == CCX_ELEMENT_CPS4R ||
           type == CCX_ELEMENT_CAX4R || type == CCX_ELEMENT_CPE8R ||
           type == CCX_ELEMENT_CPS8R || type == CCX_ELEMENT_CAX8R;
}

/*
 * 判断二维实体单元是否属于平面应力/平面应变/轴对称实体的全部支持类型。
 * type：单元类型。
 * 返回值：支持返回 1，否则返回 0。
 */
static int pret_supported_2d(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_CPE3:
    case CCX_ELEMENT_CPS3:
    case CCX_ELEMENT_CPE4:
    case CCX_ELEMENT_CPS4:
    case CCX_ELEMENT_CPE4R:
    case CCX_ELEMENT_CPS4R:
    case CCX_ELEMENT_CPE6:
    case CCX_ELEMENT_CPS6:
    case CCX_ELEMENT_CPE8:
    case CCX_ELEMENT_CPS8:
    case CCX_ELEMENT_CPE8R:
    case CCX_ELEMENT_CPS8R:
    case CCX_ELEMENT_CAX3:
    case CCX_ELEMENT_CAX4:
    case CCX_ELEMENT_CAX4R:
    case CCX_ELEMENT_CAX6:
    case CCX_ELEMENT_CAX8:
    case CCX_ELEMENT_CAX8R:
        return 1;
    default:
        return 0;
    }
}

/*
 * 计算一个单元面的尺寸与面法向。
 * model：模型；face：模型表面面记录；raw_normal：输出该面按面节点顺序的
 * 单位法向（未乘以 orientation）；measure：输出面面积（三维）或线边长度
 * （二维），轴对称线边不含 2*pi*r 因子；dimension：输出几何维数 2 或 3；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，面类型、节点顺序或几何退化返回错误码。
 */
static int pret_face_measure_once(const CcxModel *model,
                                  const CcxSurfaceFace *face,
                                  double raw_normal[3], double *measure,
                                  int *dimension, CcxError *error)
{
    const CcxElement *element = &model->elements[face->element_index];
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    int n = face->node_count;

    memset(raw_normal, 0, 3 * sizeof(*raw_normal));
    *measure = 0.0;
    if (info == NULL || info->category != CCX_CATEGORY_SOLID) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "预紧截面仅支持三维/二维实体单元面");
        return error->code;
    }
    if (info->dimension == 3) {
        const CcxSolidFacePoint *points = NULL;
        int point_count = 0;
        double center_r;
        double center_s;
        double shape[8];
        double dshape_r[8];
        double dshape_s[8];
        double tangent_r[3] = {0.0, 0.0, 0.0};
        double tangent_s[3] = {0.0, 0.0, 0.0};
        double normal[3];
        int i;
        int point;
        int status;

        if (!ccx_solid_face_element_supported(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "预紧截面不支持该三维实体单元类型");
            return error->code;
        }
        status = ccx_solid_face_rule(element->type, n, &points,
                                     &point_count, "*PRE-TENSION SECTION",
                                     error);
        if (status != CCX_OK) {
            return status;
        }
        center_r = (n == 3 || n == 6) ? (1.0 / 3.0) : 0.0;
        center_s = center_r;
        if (!ccx_solid_face_shape(n, center_r, center_s, shape,
                                  dshape_r, dshape_s)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "预紧截面不支持该三维单元面节点数量");
            return error->code;
        }
        for (i = 0; i < n; ++i) {
            const CcxNode *node = &model->nodes[face->node_indices[i]];
            int c;

            for (c = 0; c < 3; ++c) {
                tangent_r[c] += dshape_r[i] * node->xyz[c];
                tangent_s[c] += dshape_s[i] * node->xyz[c];
            }
        }
        normal[0] = tangent_r[1] * tangent_s[2] -
                    tangent_r[2] * tangent_s[1];
        normal[1] = tangent_r[2] * tangent_s[0] -
                    tangent_r[0] * tangent_s[2];
        normal[2] = tangent_r[0] * tangent_s[1] -
                    tangent_r[1] * tangent_s[0];
        {
            double norm = sqrt(normal[0] * normal[0] +
                               normal[1] * normal[1] +
                               normal[2] * normal[2]);

            if (!(norm > 1.0e-14) || !isfinite(norm)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "预紧截面单元面几何退化");
                return error->code;
            }
            for (i = 0; i < 3; ++i) {
                raw_normal[i] = normal[i] / norm;
            }
        }
        for (point = 0; point < point_count; ++point) {
            double tr[3] = {0.0, 0.0, 0.0};
            double ts[3] = {0.0, 0.0, 0.0};
            double cross[3];
            double norm;

            if (!ccx_solid_face_shape(n, points[point].r, points[point].s,
                                      shape, dshape_r, dshape_s)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "预紧截面单元面形函数无效");
                return error->code;
            }
            for (i = 0; i < n; ++i) {
                const CcxNode *node = &model->nodes[face->node_indices[i]];
                int c;

                for (c = 0; c < 3; ++c) {
                    tr[c] += dshape_r[i] * node->xyz[c];
                    ts[c] += dshape_s[i] * node->xyz[c];
                }
            }
            cross[0] = tr[1] * ts[2] - tr[2] * ts[1];
            cross[1] = tr[2] * ts[0] - tr[0] * ts[2];
            cross[2] = tr[0] * ts[1] - tr[1] * ts[0];
            norm = sqrt(cross[0] * cross[0] + cross[1] * cross[1] +
                        cross[2] * cross[2]);
            if (!isfinite(norm)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "预紧截面单元面积分无效");
                return error->code;
            }
            *measure += points[point].weight * norm;
        }
        *dimension = 3;
        return CCX_OK;
    }
    if (info->dimension == 2 && pret_supported_2d(element->type)) {
        int axisymmetric = ccx_element_type_is_axisymmetric(element->type);
        int reduced = pret_is_reduced_2d(element->type);
        double tangent[2] = {0.0, 0.0};
        double shape[3];
        double dshape[3];
        double points_r[3];
        double points_w[3];
        int point_count;
        int i;
        int point;

        if (n != 2 && n != 3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "预紧截面二维线边只支持 2 或 3 个节点");
            return error->code;
        }
        pret_line_shape(n, 0.0, shape, dshape);
        for (i = 0; i < n; ++i) {
            const CcxNode *node = &model->nodes[face->node_indices[i]];

            tangent[0] += dshape[i] * node->xyz[0];
            tangent[1] += dshape[i] * node->xyz[1];
        }
        {
            double norm = sqrt(tangent[0] * tangent[0] +
                               tangent[1] * tangent[1]);

            if (!(norm > 1.0e-14) || !isfinite(norm)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "预紧截面二维线边几何退化");
                return error->code;
            }
            raw_normal[0] = tangent[1] / norm;
            raw_normal[1] = -tangent[0] / norm;
            raw_normal[2] = 0.0;
        }
        if (n == 2) {
            if (reduced) {
                points_r[0] = 0.0;
                points_w[0] = 2.0;
                point_count = 1;
            } else {
                points_r[0] = -0.57735026918962576451;
                points_r[1] = 0.57735026918962576451;
                points_w[0] = 1.0;
                points_w[1] = 1.0;
                point_count = 2;
            }
        } else if (reduced) {
            points_r[0] = -0.57735026918962576451;
            points_r[1] = 0.57735026918962576451;
            points_w[0] = 1.0;
            points_w[1] = 1.0;
            point_count = 2;
        } else {
            points_r[0] = -0.77459666924148337704;
            points_r[1] = 0.0;
            points_r[2] = 0.77459666924148337704;
            points_w[0] = 0.55555555555555555556;
            points_w[1] = 0.88888888888888888889;
            points_w[2] = 0.55555555555555555556;
            point_count = 3;
        }
        for (point = 0; point < point_count; ++point) {
            double tang[2] = {0.0, 0.0};
            double radius = 0.0;
            double norm;

            pret_line_shape(n, points_r[point], shape, dshape);
            for (i = 0; i < n; ++i) {
                const CcxNode *node = &model->nodes[face->node_indices[i]];

                tang[0] += dshape[i] * node->xyz[0];
                tang[1] += dshape[i] * node->xyz[1];
                radius += shape[i] * node->xyz[0];
            }
            norm = sqrt(tang[0] * tang[0] + tang[1] * tang[1]);
            if (!isfinite(norm)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "预紧截面二维线边积分无效");
                return error->code;
            }
            if (axisymmetric) {
                if (!(radius >= 0.0) || !isfinite(radius)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "预紧截面轴对称线边半径无效");
                    return error->code;
                }
                *measure += points_w[point] * norm * 2.0 * PRET_PI *
                            radius;
            } else {
                *measure += points_w[point] * norm;
            }
        }
        *dimension = 2;
        return CCX_OK;
    }
    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                  "预紧截面仅支持三维实体单元面和二维实体线边");
    return error->code;
}

/*
 * 在节点索引数组中查找指定节点索引的位置。
 * nodes：节点索引数组；count：数量；target：目标节点索引。
 * 返回值：找到返回位置索引，否则返回 -1。
 */
static int pret_find_index(const ccx_int *nodes, int count, ccx_int target)
{
    int i;

    for (i = 0; i < count; ++i) {
        if (nodes[i] == target) {
            return i;
        }
    }
    return -1;
}

/*
 * 在预紧截面复制节点并替换单元面连接后，按当前单元连接刷新模型中所有
 * ELEMENT 单元面的节点索引与去重节点列表，使先于 *PRE-TENSION SECTION
 * 定义的接触、绑定和载荷等表面引用分割后的复制节点（与旧程序在求解时
 * 从当前单元连接读取面节点的语义一致）。TYPE=NODE 节点面保留用户节点集。
 * model：模型；error：错误对象。
 * 返回值：成功返回 CCX_OK，单元面映射或内存错误返回相应错误码。
 */
static int pret_refresh_element_surfaces(CcxModel *model, CcxError *error)
{
    ccx_int surface_index;

    for (surface_index = 0; surface_index < model->surface_count;
         ++surface_index) {
        CcxSurface *surface = &model->surfaces[surface_index];
        ccx_int face_index;

        if (surface->type != CCX_SURFACE_ELEMENT) {
            continue;
        }
        for (face_index = 0; face_index < surface->face_count; ++face_index) {
            CcxSurfaceFace *face = &surface->faces[face_index];
            const CcxElement *element;
            ccx_int node_indices[CCX_MAX_ELEMENT_NODES];
            int node_count = 0;
            int status;
            int k;

            if (face->element_index < 0 ||
                face->element_index >= model->element_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "表面引用了不存在的单元");
                return error->code;
            }
            element = &model->elements[face->element_index];
            status = ccx_model_element_face_nodes(
                model, element, face->face, node_indices, &node_count,
                error);
            if (status != CCX_OK) {
                return status;
            }
            if (node_count != face->node_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "预紧刷新后表面面节点数量不一致");
                return error->code;
            }
            for (k = 0; k < node_count; ++k) {
                face->node_indices[k] = node_indices[k];
            }
        }
        surface->node_count = 0;
        for (face_index = 0; face_index < surface->face_count; ++face_index) {
            const CcxSurfaceFace *face = &surface->faces[face_index];
            int k;

            for (k = 0; k < face->node_count; ++k) {
                int status = ccx_model_add_surface_node(
                    model, surface_index, face->node_indices[k], error);

                if (status != CCX_OK) {
                    return status;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 生成一条切线或一般空间方向多点约束方程。
 * model：模型；copy_node、orig_node：复制与原节点索引；dep_dof：依赖自由度；
 * direction：方向向量；node_count：参与项写入数组的节点数；nodes：节点索引
 * 数组；signs：各节点系数符号数组；error：错误对象。
 * 返回：成功返回 CCX_OK，添加方程失败返回相应错误码。
 */
static int pret_add_direction_mpc(CcxModel *model, ccx_int copy_node,
                                  ccx_int orig_node, int dep_dof,
                                  const double direction[3],
                                  CcxError *error)
{
    CcxMpcTerm terms[16];
    int term_count = 0;
    int step;
    int phase;
    ccx_int nodes[2];
    double signs[2];

    nodes[0] = copy_node;
    nodes[1] = orig_node;
    signs[0] = -1.0;
    signs[1] = 1.0;
    for (phase = 0; phase < 2; ++phase) {
        for (step = 0; step < 3; ++step) {
            int dof = ((dep_dof - 1 + step) % 3) + 1;

            if (fabs(direction[dof - 1]) > 1.0e-10) {
                terms[term_count].node_index = nodes[phase];
                terms[term_count].dof = dof;
                terms[term_count].coefficient =
                    signs[phase] * direction[dof - 1];
                ++term_count;
            }
        }
    }
    return ccx_model_add_equation(model, terms, term_count, error);
}

/*
 * 计算旧程序预紧截面的法向与总测度，并校验二维法向位于平面内。
 * model：模型；surface：预紧表面；user_normal：用户给定法向，NULL 时按
 * 表面各单元面外向单位法向之和确定；normal：输出归一化法向；
 * area：输出总测度；dimension：输出几何维数 2 或 3；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int pret_section_geometry(const CcxModel *model,
                                 const CcxSurface *surface,
                                 const double *user_normal,
                                 double normal[3], double *area,
                                 int *dimension, CcxError *error)
{
    double sum[3] = {0.0, 0.0, 0.0};
    double total = 0.0;
    int section_dimension = 0;
    ccx_int i;

    for (i = 0; i < surface->face_count; ++i) {
        const CcxSurfaceFace *face = &surface->faces[i];
        double face_normal[3];
        double face_measure = 0.0;
        int face_dimension = 0;
        int status;
        double sign;

        if (face->element_index < 0 ||
            face->element_index >= model->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "预紧截面表面引用了不存在的单元");
            return error->code;
        }
        if (face->node_count < 2 ||
            face->node_count > CCX_MAX_ELEMENT_NODES) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "预紧截面表面面节点数量无效");
            return error->code;
        }
        for (int k = 0; k < face->node_count; ++k) {
            if (face->node_indices[k] < 0 ||
                face->node_indices[k] >= model->node_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "预紧截面表面引用了不存在的节点");
                return error->code;
            }
        }
        status = pret_face_measure_once(model, face, face_normal,
                                        &face_measure, &face_dimension,
                                        error);
        if (status != CCX_OK) {
            return status;
        }
        if (section_dimension == 0) {
            section_dimension = face_dimension;
        } else if (section_dimension != face_dimension) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "预紧截面不能混合二维与三维单元面");
            return error->code;
        }
        if (face->orientation != 1 && face->orientation != -1) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "预紧截面表面方向标记无效");
            return error->code;
        }
        sign = (face->orientation < 0) ? -1.0 : 1.0;
        for (int k = 0; k < 3; ++k) {
            sum[k] += sign * face_normal[k];
        }
        total += face_measure;
    }
    if (surface->face_count <= 0 || section_dimension == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "预紧截面表面为空");
        return error->code;
    }
    if (!(total > 0.0) || !isfinite(total)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "预紧截面总测度无效");
        return error->code;
    }
    if (user_normal != NULL) {
        double norm = sqrt(user_normal[0] * user_normal[0] +
                           user_normal[1] * user_normal[1] +
                           user_normal[2] * user_normal[2]);

        if (!(norm > 1.0e-14) || !isfinite(norm)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "预紧截面法向向量不能为零或非有限数");
            return error->code;
        }
        for (int k = 0; k < 3; ++k) {
            normal[k] = user_normal[k] / norm;
        }
    } else {
        double norm = sqrt(sum[0] * sum[0] + sum[1] * sum[1] +
                           sum[2] * sum[2]);

        if (!(norm > 1.0e-12) || !isfinite(norm)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "预紧截面平均法向退化");
            return error->code;
        }
        for (int k = 0; k < 3; ++k) {
            normal[k] = sum[k] / norm;
        }
    }
    if (section_dimension == 2 && fabs(normal[2]) > 1.0e-10) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "二维预紧截面法向必须位于平面内");
        return error->code;
    }
    *area = total;
    *dimension = section_dimension;
    return CCX_OK;
}

/*
 * 添加 *PRE-TENSION SECTION 预紧截面：计算法向/测度，按表面顺序复制节点，
 * 替换表面单元面连接，生成切向同步、法向平行与参考节点预紧方程，并保存
 * 原节点到复制节点的映射供温度与结果处理使用。
 * model：模型；surface_index：表面索引；ref_node_index：预紧参考节点索引；
 * normal：可选归一化或未归一化法向向量，NULL 表示按表面平均法向确定；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，校验、内存或约束生成失败返回相应错误码。
 */
int ccx_model_add_pretension_section(CcxModel *model, ccx_int surface_index,
                                     ccx_int ref_node_index,
                                     const double *normal, CcxError *error)
{
    static const int latin[6][3] = {
        {1, 2, 3}, {1, 3, 2}, {2, 1, 3},
        {2, 3, 1}, {3, 1, 2}, {3, 2, 1}
    };
    const CcxSurface *surface;
    ccx_int *unique_orig = NULL;
    ccx_int *copy_nodes = NULL;
    CcxPretensionReplacement *ops = NULL;
    size_t op_count = 0;
    size_t op_capacity = 0;
    int unique_count = 0;
    int max_face_nodes = 0;
    int section_dimension = 0;
    int status;
    double section_normal[3];
    double area = 0.0;
    double xt[3];
    double xd[3];
    int perm_index;
    int jn = 0;
    int jt = 0;
    int jd = 0;
    ccx_int max_id = 0;
    size_t i;
    int k;

    if (model == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "预紧截面参数为空");
        return error->code;
    }
    if (model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "同一模型只支持一个 *PRE-TENSION SECTION");
        return error->code;
    }
    if (surface_index < 0 || surface_index >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PRE-TENSION SECTION 引用了不存在的表面");
        return error->code;
    }
    if (ref_node_index < 0 || ref_node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PRE-TENSION SECTION 引用了不存在的参考节点");
        return error->code;
    }
    surface = &model->surfaces[surface_index];
    if (surface->type != CCX_SURFACE_ELEMENT ||
        surface->face_count <= 0 || surface->faces == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "预紧截面引用的表面不存在或不是单元面：%s",
                      surface->name);
        return error->code;
    }
    status = pret_section_geometry(model, surface, normal, section_normal,
                                   &area, &section_dimension, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < (size_t)surface->face_count; ++i) {
        if (surface->faces[i].node_count > max_face_nodes) {
            max_face_nodes = surface->faces[i].node_count;
        }
    }
    unique_orig = (ccx_int *)malloc(
        (size_t)surface->face_count * (size_t)max_face_nodes *
        sizeof(*unique_orig));
    if (unique_orig == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配预紧节点映射失败");
        return error->code;
    }
    for (i = 0; i < (size_t)surface->face_count; ++i) {
        const CcxSurfaceFace *face = &surface->faces[i];

        for (k = 0; k < face->node_count; ++k) {
            ccx_int node = face->node_indices[k];
            int existing = pret_find_index(unique_orig, unique_count, node);

            if (existing >= 0) {
                continue;
            }
            if (node == ref_node_index) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "预紧参考节点不能同时属于预紧表面节点");
                free(unique_orig);
                return error->code;
            }
            if (unique_count >=
                (int)((size_t)surface->face_count *
                      (size_t)max_face_nodes)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "预紧节点集合数量异常");
                free(unique_orig);
                return error->code;
            }
            unique_orig[unique_count++] = node;
        }
    }
    if (unique_count == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "预紧截面没有可复制节点");
        free(unique_orig);
        return error->code;
    }
    copy_nodes = (ccx_int *)calloc((size_t)unique_count,
                                   sizeof(*copy_nodes));
    if (copy_nodes == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配预紧复制节点映射失败");
        free(unique_orig);
        return error->code;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (model->nodes[i].id > max_id) {
            max_id = model->nodes[i].id;
        }
    }
    if (max_id > INT64_MAX - (ccx_int)unique_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "预紧复制节点号溢出");
        free(copy_nodes);
        free(unique_orig);
        return error->code;
    }
    for (k = 0; k < unique_count; ++k) {
        ccx_int orig = unique_orig[k];
        double xyz[3];
        double initial_temperature;
        int initial_defined;
        double nodal_thickness;
        int thickness_defined;
        ccx_int new_id = max_id + (ccx_int)k + 1;

        xyz[0] = model->nodes[orig].xyz[0];
        xyz[1] = model->nodes[orig].xyz[1];
        xyz[2] = model->nodes[orig].xyz[2];
        initial_temperature = model->nodes[orig].initial_temperature;
        initial_defined = model->nodes[orig].initial_temperature_defined;
        nodal_thickness = model->nodes[orig].nodal_thickness;
        thickness_defined = model->nodes[orig].nodal_thickness_defined;
        status = ccx_model_add_node(model, new_id, xyz, error);
        if (status != CCX_OK) {
            free(copy_nodes);
            free(unique_orig);
            return status;
        }
        copy_nodes[k] = model->node_count - 1;
        model->nodes[copy_nodes[k]].initial_temperature =
            initial_temperature;
        model->nodes[copy_nodes[k]].initial_temperature_defined =
            initial_defined;
        model->nodes[copy_nodes[k]].nodal_thickness = nodal_thickness;
        model->nodes[copy_nodes[k]].nodal_thickness_defined =
            thickness_defined;
    }
    /*
     * 记录所有需要替换的单元局部节点位置。先基于未修改的连接建立映射，
     * 避免共享节点在相邻单元面之间被重复处理。
     */
    for (i = 0; i < (size_t)surface->face_count; ++i) {
        const CcxSurfaceFace *face = &surface->faces[i];
        CcxElement *element = &model->elements[face->element_index];

        for (k = 0; k < face->node_count; ++k) {
            ccx_int orig = face->node_indices[k];
            int unique_pos = pret_find_index(unique_orig, unique_count, orig);
            int local_pos = pret_find_index(element->node_index,
                                            element->node_count, orig);

            if (unique_pos < 0 || local_pos < 0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "预紧表面节点与单元连接不一致");
                free(copy_nodes);
                free(unique_orig);
                return error->code;
            }
            if (op_count == op_capacity) {
                size_t new_capacity = (op_capacity == 0) ? 32 :
                                      op_capacity * 2;
                CcxPretensionReplacement *new_ops =
                    (CcxPretensionReplacement *)realloc(
                        ops, new_capacity * sizeof(*new_ops));

                if (new_ops == NULL) {
                    free(ops);
                    free(copy_nodes);
                    free(unique_orig);
                    ccx_error_set(error, CCX_ERR_MEMORY, 0,
                                  "分配预紧单元连接替换表失败");
                    return error->code;
                }
                ops = new_ops;
                op_capacity = new_capacity;
            }
            ops[op_count].element_index = face->element_index;
            ops[op_count].local_index = local_pos;
            ops[op_count].original_node = orig;
            ++op_count;
        }
    }
    for (i = 0; i < op_count; ++i) {
        CcxElement *element = &model->elements[ops[i].element_index];
        ccx_int orig = ops[i].original_node;
        int unique_pos = pret_find_index(unique_orig, unique_count, orig);
        ccx_int copy = copy_nodes[unique_pos];

        if (element->node_index[ops[i].local_index] == copy) {
            continue;
        }
        if (element->node_index[ops[i].local_index] != orig) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "预紧单元连接替换冲突");
            free(ops);
            free(copy_nodes);
            free(unique_orig);
            return error->code;
        }
        element->node_index[ops[i].local_index] = copy;
    }
    free(ops);
    status = pret_refresh_element_surfaces(model, error);
    if (status != CCX_OK) {
        free(copy_nodes);
        free(unique_orig);
        return status;
    }
    /*
     * 按旧程序算法构造法向切向基与拉丁超立方自由度选择。
     */
    if (fabs(section_normal[0]) < 0.95) {
        xt[0] = 1.0 - section_normal[0] * section_normal[0];
        xt[1] = -section_normal[0] * section_normal[1];
        xt[2] = -section_normal[0] * section_normal[2];
    } else {
        xt[0] = -section_normal[1] * section_normal[0];
        xt[1] = 1.0 - section_normal[1] * section_normal[1];
        xt[2] = -section_normal[1] * section_normal[2];
    }
    {
        double norm = sqrt(xt[0] * xt[0] + xt[1] * xt[1] + xt[2] * xt[2]);

        if (!(norm > 1.0e-14) || !isfinite(norm)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "预紧截面切向基退化");
            free(copy_nodes);
            free(unique_orig);
            return error->code;
        }
        for (k = 0; k < 3; ++k) {
            xt[k] /= norm;
        }
    }
    xd[0] = section_normal[1] * xt[2] -
            section_normal[2] * xt[1];
    xd[1] = section_normal[2] * xt[0] -
            section_normal[0] * xt[2];
    xd[2] = section_normal[0] * xt[1] -
            section_normal[1] * xt[0];
    for (perm_index = 0; perm_index < 6; ++perm_index) {
        jn = latin[perm_index][0];
        jt = latin[perm_index][1];
        jd = latin[perm_index][2];
        if (fabs(section_normal[jn - 1]) > 1.0e-3 &&
            fabs(xt[jt - 1]) > 1.0e-3 &&
            fabs(xd[jd - 1]) > 1.0e-3) {
            break;
        }
    }
    if (perm_index >= 6) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "无法为预紧截面选择独立法向/切向自由度");
        free(copy_nodes);
        free(unique_orig);
        return error->code;
    }
    if (section_dimension == 2 && (jn > 2 || jt > 2)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "二维预紧截面的法向或切向自由度超出平面范围");
        free(copy_nodes);
        free(unique_orig);
        return error->code;
    }
    /*
     * 为每个复制节点生成切向同步 MPC，并在首节点建立预紧控制方程，
     * 其余节点建立法向平行 MPC。
     */
    for (k = 0; k < unique_count; ++k) {
        ccx_int orig = unique_orig[k];
        ccx_int copy = copy_nodes[k];
        CcxMpcTerm terms[16];
        int term_count;

        status = pret_add_direction_mpc(model, copy, orig, jt, xt, error);
        if (status != CCX_OK) {
            free(copy_nodes);
            free(unique_orig);
            return status;
        }
        if (section_dimension == 3) {
            status = pret_add_direction_mpc(model, copy, orig, jd, xd,
                                            error);
            if (status != CCX_OK) {
                free(copy_nodes);
                free(unique_orig);
                return status;
            }
        }
        term_count = 0;
        if (k == 0) {
            for (int step = 0; step < 3; ++step) {
                int dof = ((jn - 1 + step) % 3) + 1;

                if (fabs(section_normal[dof - 1]) <= 1.0e-10) {
                    continue;
                }
                terms[term_count].node_index = copy;
                terms[term_count].dof = dof;
                terms[term_count].coefficient =
                    -section_normal[dof - 1] * area;
                ++term_count;
                terms[term_count].node_index = orig;
                terms[term_count].dof = dof;
                terms[term_count].coefficient =
                    section_normal[dof - 1] * area;
                ++term_count;
            }
            terms[term_count].node_index = ref_node_index;
            terms[term_count].dof = 1;
            terms[term_count].coefficient = area;
            ++term_count;
        } else {
            ccx_int nodes[4];
            double signs[4];
            int phase;

            nodes[0] = copy;
            nodes[1] = orig;
            nodes[2] = copy_nodes[0];
            nodes[3] = unique_orig[0];
            signs[0] = -1.0;
            signs[1] = 1.0;
            signs[2] = 1.0;
            signs[3] = -1.0;
            for (phase = 0; phase < 4; ++phase) {
                for (int step = 0; step < 3; ++step) {
                    int dof = ((jn - 1 + step) % 3) + 1;

                    if (fabs(section_normal[dof - 1]) <= 1.0e-10) {
                        continue;
                    }
                    terms[term_count].node_index = nodes[phase];
                    terms[term_count].dof = dof;
                    terms[term_count].coefficient =
                        signs[phase] * section_normal[dof - 1];
                    ++term_count;
                }
            }
        }
        status = ccx_model_add_equation(model, terms, term_count, error);
        if (status != CCX_OK) {
            free(copy_nodes);
            free(unique_orig);
            return status;
        }
    }
    model->pretension.defined = 1;
    model->pretension.is_beam = 0;
    model->pretension.surface_index = surface_index;
    model->pretension.beam_element_index = CCX_INDEX_NONE;
    model->pretension.beam_node1_index = CCX_INDEX_NONE;
    model->pretension.beam_node2_index = CCX_INDEX_NONE;
    model->pretension.ref_node_index = ref_node_index;
    model->pretension.normal[0] = section_normal[0];
    model->pretension.normal[1] = section_normal[1];
    model->pretension.normal[2] = section_normal[2];
    model->pretension.area = area;
    model->pretension.first_copy_node_index = copy_nodes[0];
    model->pretension.first_normal_dof = jn;
    model->pretension.first_normal_component = section_normal[jn - 1];
    model->pretension.first_dependent_node_index = copy_nodes[0];
    model->pretension.first_dependent_coefficient =
        -section_normal[jn - 1] * area;
    model->pretension.reference_coefficient = area;
    model->pretension.copy_original = unique_orig;
    model->pretension.copy_nodes = copy_nodes;
    model->pretension.copy_count = (ccx_int)unique_count;
    model->pretension.copy_capacity = (size_t)unique_count;
    return CCX_OK;
}

/*
 * 判断给定节点自由度是否已是现有方程的首项依赖自由度。
 * model：模型；node_index：节点索引；dof：自由度 1 到 6。
 * 返回值：已是某方程依赖自由度返回 1，否则返回 0。
 */
static int pret_dof_is_dependent(const CcxModel *model, ccx_int node_index,
                                 int dof)
{
    ccx_int i;

    for (i = 0; i < model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];

        if (equation->term_count > 0 && equation->terms != NULL &&
            equation->terms[0].node_index == node_index &&
            equation->terms[0].dof == dof) {
            return 1;
        }
    }
    return 0;
}

/*
 * 添加 *PRE-TENSION SECTION,ELEMENT= 梁单元预紧截面：校验线性梁单元
 * B31/B31R，确定法向（缺省为节点 1 到节点 2 方向），将梁单元从活动
 * 模型移除，并按旧程序梁预紧分支生成一条齐次预紧 MPC：
 * Σ xn_i*(u2_i-u1_i)+u_ref(自由度 1)=0，系数不乘面积。
 * 依赖自由度按法向分量绝对值降序选择，跳过已成为现有方程依赖的
 * 分量；必要时交换节点 1、2 并翻转方程符号。
 * model：模型；element_index：梁单元索引；ref_node_index：参考节点索引；
 * normal：可选未归一化法向向量，NULL 表示按梁节点 1 到 2 方向确定；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，校验、约束生成或内存失败返回相应错误码。
 */
int ccx_model_add_beam_pretension_section(CcxModel *model,
                                          ccx_int element_index,
                                          ccx_int ref_node_index,
                                          const double *normal,
                                          CcxError *error)
{
    const CcxElement *element;
    const CcxElementTypeInfo *info;
    ccx_int node1;
    ccx_int node2;
    double xn[3];
    double norm;
    int order[3] = {0, 1, 2};
    int chosen = -1;
    int chosen_dof = 0;
    int chosen_isign = 1;
    ccx_int chosen_dep = CCX_INDEX_NONE;
    ccx_int chosen_ind = CCX_INDEX_NONE;
    CcxMpcTerm terms[10];
    int term_count = 0;
    int i;
    int j;
    int k;
    int status;

    if (model == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁预紧截面参数为空");
        return error->code;
    }
    if (model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "同一模型只支持一个 *PRE-TENSION SECTION");
        return error->code;
    }
    if (element_index < 0 || element_index >= model->element_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁预紧截面引用了不存在的单元");
        return error->code;
    }
    element = &model->elements[element_index];
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_BEAM ||
        (element->type != CCX_ELEMENT_B31 &&
         element->type != CCX_ELEMENT_B31R)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*PRE-TENSION SECTION,ELEMENT= 仅支持线性梁单元 "
                      "B31/B31R：%" PRId64, element->id);
        return error->code;
    }
    if (element->node_count != 2 ||
        element->node_index[0] < 0 ||
        element->node_index[0] >= model->node_count ||
        element->node_index[1] < 0 ||
        element->node_index[1] >= model->node_count ||
        element->node_index[0] == element->node_index[1]) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "梁预紧单元节点定义无效：%" PRId64, element->id);
        return error->code;
    }
    node1 = element->node_index[0];
    node2 = element->node_index[1];
    if (ref_node_index < 0 || ref_node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "预紧截面引用了不存在的参考节点");
        return error->code;
    }
    if (ref_node_index == node1 || ref_node_index == node2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "预紧参考节点不能与梁预紧单元节点重合");
        return error->code;
    }
    if (normal != NULL) {
        for (i = 0; i < 3; ++i) {
            xn[i] = normal[i];
            if (!isfinite(xn[i])) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "预紧截面法向分量必须为有限实数");
                return error->code;
            }
        }
        norm = sqrt(xn[0] * xn[0] + xn[1] * xn[1] + xn[2] * xn[2]);
        if (!(norm > 1.0e-14) || !isfinite(norm)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "预紧截面法向向量不能为零");
            return error->code;
        }
    } else {
        for (i = 0; i < 3; ++i) {
            xn[i] = model->nodes[node2].xyz[i] -
                    model->nodes[node1].xyz[i];
        }
        norm = sqrt(xn[0] * xn[0] + xn[1] * xn[1] + xn[2] * xn[2]);
        if (!(norm > 1.0e-14) || !isfinite(norm)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "梁预紧单元节点 1 到节点 2 方向退化为零向量");
            return error->code;
        }
    }
    for (i = 0; i < 3; ++i) {
        xn[i] /= norm;
    }
    for (i = 0; i < 3; ++i) {
        for (j = i + 1; j < 3; ++j) {
            if (fabs(xn[order[j]]) > fabs(xn[order[i]])) {
                int swap = order[i];

                order[i] = order[j];
                order[j] = swap;
            }
        }
    }
    for (i = 0; i < 3; ++i) {
        int component = order[i];
        int dof;

        if (fabs(xn[component]) < 1.0e-10) {
            continue;
        }
        dof = component + 1;
        if (!pret_dof_is_dependent(model, node2, dof)) {
            chosen = component;
            chosen_dof = dof;
            chosen_isign = 1;
            chosen_dep = node2;
            chosen_ind = node1;
            break;
        }
        if (!pret_dof_is_dependent(model, node1, dof)) {
            chosen = component;
            chosen_dof = dof;
            chosen_isign = -1;
            chosen_dep = node1;
            chosen_ind = node2;
            break;
        }
    }
    if (chosen < 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁预紧单元全部法向自由度均已被现有方程占用");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        int dir = ((chosen + k) % 3) + 1;
        double component = xn[dir - 1];

        if (fabs(component) <= 1.0e-10) {
            continue;
        }
        terms[term_count].node_index = chosen_dep;
        terms[term_count].dof = dir;
        terms[term_count].coefficient = chosen_isign * component;
        ++term_count;
        terms[term_count].node_index = chosen_ind;
        terms[term_count].dof = dir;
        terms[term_count].coefficient = -chosen_isign * component;
        ++term_count;
    }
    terms[term_count].node_index = ref_node_index;
    terms[term_count].dof = 1;
    terms[term_count].coefficient = 1.0;
    ++term_count;
    status = ccx_model_add_equation(model, terms, term_count, error);
    if (status != CCX_OK) {
        return status;
    }
    model->elements[element_index].removed = 1;
    model->pretension.defined = 1;
    model->pretension.is_beam = 1;
    model->pretension.surface_index = CCX_INDEX_NONE;
    model->pretension.beam_element_index = element_index;
    model->pretension.beam_node1_index = node1;
    model->pretension.beam_node2_index = node2;
    model->pretension.ref_node_index = ref_node_index;
    model->pretension.normal[0] = xn[0];
    model->pretension.normal[1] = xn[1];
    model->pretension.normal[2] = xn[2];
    model->pretension.area = 0.0;
    model->pretension.first_copy_node_index = CCX_INDEX_NONE;
    model->pretension.first_normal_dof = chosen_dof;
    model->pretension.first_normal_component = xn[chosen];
    model->pretension.first_dependent_node_index = chosen_dep;
    model->pretension.first_dependent_coefficient =
        chosen_isign * xn[chosen];
    model->pretension.reference_coefficient = 1.0;
    model->pretension.copy_original = NULL;
    model->pretension.copy_nodes = NULL;
    model->pretension.copy_count = 0;
    model->pretension.copy_capacity = 0;
    return CCX_OK;
}

/*
 * 查询给定原节点的预紧复制节点索引。
 * model：模型；original_node_index：原节点数组索引。
 * 返回值：存在复制节点时返回其节点索引，否则返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_pretension_copy_node(const CcxModel *model,
                                       ccx_int original_node_index)
{
    ccx_int i;

    if (model == NULL || !model->pretension.defined) {
        return CCX_INDEX_NONE;
    }
    for (i = 0; i < model->pretension.copy_count; ++i) {
        if (model->pretension.copy_original[i] == original_node_index) {
            return model->pretension.copy_nodes[i];
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 校验模型中预紧截面记录的一致性：映射节点有效、复制节点不与原节点重合、
 * 参考节点不位于表面节点列表。
 * model：模型；error：错误对象。
 * 返回值：有效或未定义预紧截面返回 CCX_OK，否则返回错误码。
 */
int ccx_model_validate_pretension_section(const CcxModel *model,
                                          CcxError *error)
{
    ccx_int i;

    if (model == NULL || !model->pretension.defined) {
        return CCX_OK;
    }
    if (model->pretension.is_beam) {
        ccx_int elem_index = model->pretension.beam_element_index;
        const CcxElement *element;

        if (elem_index < 0 || elem_index >= model->element_count ||
            model->pretension.beam_node1_index < 0 ||
            model->pretension.beam_node1_index >= model->node_count ||
            model->pretension.beam_node2_index < 0 ||
            model->pretension.beam_node2_index >= model->node_count ||
            model->pretension.ref_node_index < 0 ||
            model->pretension.ref_node_index >= model->node_count ||
            model->pretension.first_dependent_node_index < 0 ||
            model->pretension.first_dependent_node_index >=
                model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "梁预紧截面记录无效");
            return error->code;
        }
        element = &model->elements[elem_index];
        if ((element->type != CCX_ELEMENT_B31 &&
             element->type != CCX_ELEMENT_B31R) ||
            element->node_count != 2 ||
            element->node_index[0] != model->pretension.beam_node1_index ||
            element->node_index[1] != model->pretension.beam_node2_index ||
            !element->removed) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "梁预紧单元移除状态或节点记录无效");
            return error->code;
        }
        if (model->pretension.ref_node_index ==
                model->pretension.beam_node1_index ||
            model->pretension.ref_node_index ==
                model->pretension.beam_node2_index ||
            model->pretension.first_dependent_node_index ==
                model->pretension.ref_node_index ||
            (model->pretension.first_dependent_node_index !=
                 model->pretension.beam_node1_index &&
             model->pretension.first_dependent_node_index !=
                 model->pretension.beam_node2_index)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "梁预紧参考节点或依赖节点记录无效");
            return error->code;
        }
        if (fabs(model->pretension.first_normal_component) <= 1.0e-12 ||
            model->pretension.first_normal_dof < 1 ||
            model->pretension.first_normal_dof > 3 ||
            fabs(model->pretension.first_dependent_coefficient) <= 1.0e-300 ||
            !isfinite(model->pretension.first_dependent_coefficient) ||
            fabs(model->pretension.reference_coefficient) <= 1.0e-300 ||
            !isfinite(model->pretension.reference_coefficient)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "梁预紧截面首方程系数无效");
            return error->code;
        }
        return CCX_OK;
    }
    if (model->pretension.surface_index < 0 ||
        model->pretension.surface_index >= model->surface_count ||
        model->pretension.ref_node_index < 0 ||
        model->pretension.ref_node_index >= model->node_count ||
        model->pretension.copy_count <= 0 ||
        model->pretension.copy_original == NULL ||
        model->pretension.copy_nodes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "预紧截面记录无效");
        return error->code;
    }
    for (i = 0; i < model->pretension.copy_count; ++i) {
        ccx_int orig = model->pretension.copy_original[i];
        ccx_int copy = model->pretension.copy_nodes[i];

        if (orig < 0 || orig >= model->node_count || copy < 0 ||
            copy >= model->node_count || orig == copy ||
            orig == model->pretension.ref_node_index ||
            copy == model->pretension.ref_node_index) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "预紧节点映射无效");
            return error->code;
        }
    }
    if (fabs(model->pretension.first_normal_component) <= 1.0e-12 ||
        model->pretension.first_normal_dof < 1 ||
        model->pretension.first_normal_dof > 3 ||
        !(model->pretension.area > 0.0) ||
        !isfinite(model->pretension.area)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "预紧截面首节点信息无效");
        return error->code;
    }
    return CCX_OK;
}
