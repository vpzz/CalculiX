/*
 * 接触与绑定：contact_surface 源文件，三维实体 SURFACE TO SURFACE 面面罚接触。
 */

#include "contact_internal.h"

/* 三角形七点 Gauss 积分自然坐标（重心坐标形式）与权重。 */
static const double s2s_gauss[7][2] = {
    {0.333333333333333, 0.333333333333333},
    {0.797426985353087, 0.101286507323456},
    {0.101286507323456, 0.797426985353087},
    {0.101286507323456, 0.101286507323456},
    {0.470142064105115, 0.059715871789770},
    {0.059715871789770, 0.470142064105115},
    {0.470142064105115, 0.470142064105115}
};
static const double s2s_weight[7] = {
    0.112500000000000, 0.062969590272413, 0.062969590272413,
    0.062969590272413, 0.066197076394253, 0.066197076394253,
    0.066197076394253
};

/* 四边形面自然域角点，与 contact_face_shape 的四节点顺序一致。 */
static const double s2s_quad_corner[4][2] = {
    {-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}
};

/* 二维线边 Gauss 积分自然坐标：线性二节点边两点、二次三节点边三点。 */
static const double s2s_line_gauss2[2] = {
    -0.57735026918962576451, 0.57735026918962576451
};
static const double s2s_line_weight2[2] = {1.0, 1.0};
static const double s2s_line_gauss3[3] = {
    -0.77459666924148337704, 0.0, 0.77459666924148337704
};
static const double s2s_line_weight3[3] = {
    0.55555555555555555556, 0.88888888888888888889,
    0.55555555555555555556
};

/*
 * 计算三维向量叉积。
 * a、b：输入向量；result：输出叉积向量。
 */
static void s2s_cross3(const double a[3], const double b[3], double result[3])
{
    result[0] = a[1] * b[2] - a[2] * b[1];
    result[1] = a[2] * b[0] - a[0] * b[2];
    result[2] = a[0] * b[1] - a[1] * b[0];
}

/*
 * 计算两个三维向量点积。
 * a、b：输入向量。返回值：点积。
 */
static double s2s_dot3(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/*
 * 判断节点号是否属于指定节点集。
 * model：模型；set_name：节点集名称；node_index：节点数组索引。
 * 返回值：节点集存在且包含该节点返回 1，否则返回 0。
 */
static int s2s_node_in_set(const CcxModel *model, const char *set_name,
                           ccx_int node_index)
{
    ccx_int set_index;
    size_t i;

    if (set_name == NULL || set_name[0] == '\0' || node_index < 0 ||
        (size_t)node_index >= (size_t)model->node_count) {
        return 0;
    }
    set_index = ccx_model_find_node_set(model, set_name);
    if (set_index == CCX_INDEX_NONE) {
        return 0;
    }
    for (i = 0; i < (size_t)model->node_sets[set_index].count; ++i) {
        if (model->node_sets[set_index].ids[i] ==
            model->nodes[node_index].id) {
            return 1;
        }
    }
    return 0;
}

/*
 * 校验面面接触从面与主面：均须为非空三维实体 ELEMENT 单元面，面节点数
 * 为 3、4、6 或 8 且形函数受支持。
 * model：模型；cache：接触对缓存（面字段已绑定）；error：错误对象。
 * 返回值：校验通过返回 CCX_OK，否则返回相应错误码。
 */
int contact_s2s_validate_pair(const CcxModel *model,
                              CcxContactPairCache *cache, CcxError *error)
{
    const CcxSurface *surfaces[2];
    const char *labels[2] = {"从面", "主面"};
    int side;
    int face_index;

    surfaces[0] = cache->slave_surface;
    surfaces[1] = cache->master_surface;
    for (side = 0; side < 2; ++side) {
        const CcxSurface *surface = surfaces[side];

        if (surface->type != CCX_SURFACE_ELEMENT) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "SURFACE TO SURFACE 接触%s必须为 TYPE=ELEMENT "
                          "单元面：%s",
                          labels[side], surface->name);
            return error->code;
        }
        if (surface->face_count <= 0 || surface->faces == NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "SURFACE TO SURFACE 接触%s没有单元面：%s",
                          labels[side], surface->name);
            return error->code;
        }
        for (face_index = 0; face_index < (int)surface->face_count;
             ++face_index) {
            const CcxSurfaceFace *face = &surface->faces[face_index];
            const CcxElement *element;
            const CcxElementTypeInfo *info;
            double weights[CCX_CONTACT_MAX_FACE_NODES];
            double dr[CCX_CONTACT_MAX_FACE_NODES];
            double ds[CCX_CONTACT_MAX_FACE_NODES];
            int k;

            if (cache->dimension2) {
                if (face->node_count != 2 && face->node_count != 3) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "SURFACE TO SURFACE 二维接触%s包含不支持的"
                                  " %d 节点线边：%s",
                                  labels[side], face->node_count,
                                  surface->name);
                    return error->code;
                }
            } else if (face->node_count != 3 && face->node_count != 4 &&
                       face->node_count != 6 && face->node_count != 8) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "SURFACE TO SURFACE 接触%s包含不支持的 %d "
                              "节点面：%s",
                              labels[side], face->node_count, surface->name);
                return error->code;
            }
            if (face->element_index < 0 ||
                (size_t)face->element_index >=
                    (size_t)model->element_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "SURFACE TO SURFACE 接触%s引用了不存在的单元：%s",
                              labels[side], surface->name);
                return error->code;
            }
            element = &model->elements[face->element_index];
            info = ccx_element_type_info(element->type);
            if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
                info->dimension != (cache->dimension2 ? 2 : 3)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              cache->dimension2
                                  ? "SURFACE TO SURFACE 二维接触%s只支持"
                                    "二维实体单元线边：%s"
                                  : "SURFACE TO SURFACE 接触%s只支持三维"
                                    "实体单元面：%s",
                              labels[side], surface->name);
                return error->code;
            }
            if (cache->dimension2) {
                if (!contact_surface_line_shape(face->node_count, 0.0,
                                                weights, dr)) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "SURFACE TO SURFACE 二维接触%s线边形函数"
                                  "不受支持：%s",
                                  labels[side], surface->name);
                    return error->code;
                }
            } else if (!contact_surface_face_shape(face->node_count, 0.0, 0.0,
                                                   weights, dr, ds)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "SURFACE TO SURFACE 接触%s面形状不受支持：%s",
                              labels[side], surface->name);
                return error->code;
            }
            for (k = 0; k < face->node_count; ++k) {
                if (face->node_indices[k] < 0 ||
                    (size_t)face->node_indices[k] >=
                        (size_t)model->node_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "SURFACE TO SURFACE 接触%s引用了不存在的"
                                  "节点：%s",
                                  labels[side], surface->name);
                    return error->code;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 向接触对缓存追加一个面面积分片。
 * cache：接触对缓存；face：从面记录；element_index：从面单元索引；
 * natural_r、natural_s：从面自然坐标；weight_factor：积分权重因子；
 * error：错误对象。函数扩展 cache->patches 数组并初始化新积分片几何。
 * 返回值：成功返回 CCX_OK，内存不足或形函数不支持返回相应错误码。
 */
static int s2s_add_patch(CcxContactPairCache *cache, const CcxSurfaceFace *face,
                         ccx_int element_index, double natural_r,
                         double natural_s, double weight_factor, int line,
                         CcxError *error)
{
    CcxContactPatch *new_patches;
    CcxContactPatch *patch;
    double dr[CCX_CONTACT_MAX_FACE_NODES];
    double ds[CCX_CONTACT_MAX_FACE_NODES];
    int k;

    new_patches = (CcxContactPatch *)realloc(
        cache->patches,
        (size_t)(cache->patch_count + 1) * sizeof(*cache->patches));
    if (new_patches == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配面面接触积分片数组失败");
        return error->code;
    }
    cache->patches = new_patches;
    patch = &cache->patches[cache->patch_count];
    memset(patch, 0, sizeof(*patch));
    patch->slave_element_index = element_index;
    patch->slave_face = face->face;
    patch->node_count = face->node_count;
    patch->natural_r = natural_r;
    patch->natural_s = natural_s;
    patch->weight_factor = weight_factor;
    if (line) {
        if (!contact_surface_line_shape(face->node_count, natural_r,
                                        patch->slave_weights, dr)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "SURFACE TO SURFACE 二维从面线边形函数不受支持");
            return error->code;
        }
    } else if (!contact_surface_face_shape(face->node_count, natural_r,
                                           natural_s, patch->slave_weights,
                                           dr, ds)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "SURFACE TO SURFACE 从面形函数不受支持");
        return error->code;
    }
    for (k = 0; k < face->node_count; ++k) {
        patch->slave_nodes[k] = face->node_indices[k];
    }
    patch->committed.face_index = CCX_INDEX_NONE;
    patch->trial.face_index = CCX_INDEX_NONE;
    ++cache->patch_count;
    return CCX_OK;
}

/*
 * 计算一个面面积分片的初始参考间隙调整量（*CLEARANCE 或 ADJUST）。
 * model：模型；cache：接触对缓存；patch：积分片（几何已填充）；
 * pair：接触对定义；error：错误对象。
 * 返回值：成功返回 CCX_OK，主面投影失败返回相应错误码。
 * 函数写入 patch->gap_shift；*CLEARANCE 优先按目标间隙平移，ADJUST 按节点
 * 初始间隙阈值或节点集选择对从面形函数加权的间隙进行移除。
 */
static int s2s_compute_gap_shift(const CcxModel *model,
                                 const CcxContactPairCache *cache,
                                 CcxContactPatch *patch,
                                 const CcxContactPair *pair,
                                 CcxError *error)
{
    double reference_point[3] = {0.0, 0.0, 0.0};
    int selected[CCX_CONTACT_MAX_FACE_NODES];
    CcxContactProjection projection;
    double initial_gap;
    int k;
    int c;

    if (!pair->clearance_defined && pair->adjust_mode == 0) {
        patch->gap_shift = 0.0;
        return CCX_OK;
    }
    for (k = 0; k < patch->node_count; ++k) {
        const double *xyz = model->nodes[patch->slave_nodes[k]].xyz;
        for (c = 0; c < 3; ++c) {
            reference_point[c] += patch->slave_weights[k] * xyz[c];
        }
    }
    if (contact_project_surface(cache->master_surface, model, NULL,
                                reference_point, &projection,
                                error) != CCX_OK) {
        return error->code;
    }
    initial_gap = 0.0;
    for (c = 0; c < 3; ++c) {
        initial_gap += (reference_point[c] - projection.point[c]) *
                       projection.normal[c];
    }
    if (pair->clearance_defined) {
        patch->gap_shift = pair->clearance - initial_gap;
        return CCX_OK;
    }
    {
        double weighted_gap = 0.0;

        for (k = 0; k < patch->node_count; ++k) {
            const double *xyz = model->nodes[patch->slave_nodes[k]].xyz;
            double gap_node = 0.0;

            if (contact_project_surface(cache->master_surface, model, NULL,
                                        xyz, &projection,
                                        error) != CCX_OK) {
                return error->code;
            }
            for (c = 0; c < 3; ++c) {
                gap_node += (xyz[c] - projection.point[c]) *
                            projection.normal[c];
            }
            if (pair->adjust_mode == 1) {
                selected[k] =
                    (gap_node <= pair->adjust_value) ? 1 : 0;
            } else {
                selected[k] = s2s_node_in_set(
                    model, pair->adjust_nset, patch->slave_nodes[k]);
            }
            if (selected[k]) {
                weighted_gap += patch->slave_weights[k] * gap_node;
            }
        }
        patch->gap_shift = -weighted_gap;
    }
    return CCX_OK;
}

/*
 * 为面面接触对建立全部从面积分片与初始间隙调整。
 * model：模型；cache：接触对缓存（面、相互作用与间隙参数已绑定）；
 * error：错误对象。函数分配并填充 cache->patches/cache->patch_count。
 * 返回值：成功返回 CCX_OK，面退化或内存不足返回相应错误码。
 * 四边形面按从面自然域中心划分为 4 个三角形，三角形面保持单一三角形，
 * 每个三角形采用 7 点 Gauss 积分以匹配旧程序接触弹簧面积分片语义。
 */
int contact_s2s_build_patches(const CcxModel *model,
                              CcxContactPairCache *cache, CcxError *error)
{
    const CcxSurface *slave_surface = cache->slave_surface;
    const CcxContactPair *pair = cache->pair;
    int face_index;
    ccx_int patch_index;
    int status;

    if (contact_s2s_validate_pair(model, cache, error) != CCX_OK) {
        return error->code;
    }
    cache->patch_count = 0;
    cache->patches = NULL;
    for (face_index = 0; face_index < (int)slave_surface->face_count;
         ++face_index) {
        const CcxSurfaceFace *face = &slave_surface->faces[face_index];
        ccx_int element_index = face->element_index;
        int point;

        if (cache->dimension2) {
            if (face->node_count == 2) {
                for (point = 0; point < 2; ++point) {
                    status = s2s_add_patch(
                        cache, face, element_index, s2s_line_gauss2[point],
                        0.0, s2s_line_weight2[point], 1, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                }
            } else if (face->node_count == 3) {
                for (point = 0; point < 3; ++point) {
                    status = s2s_add_patch(
                        cache, face, element_index, s2s_line_gauss3[point],
                        0.0, s2s_line_weight3[point], 1, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                }
            } else {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "SURFACE TO SURFACE 二维从面线边节点数量不受"
                              "支持");
                return error->code;
            }
        } else if (face->node_count == 3 || face->node_count == 6) {
            for (point = 0; point < 7; ++point) {
                status = s2s_add_patch(
                    cache, face, element_index, s2s_gauss[point][0],
                    s2s_gauss[point][1], s2s_weight[point], 0, error);
                if (status != CCX_OK) {
                    return status;
                }
            }
        } else {
            int triangle;

            for (triangle = 0; triangle < 4; ++triangle) {
                const double *corner_a = s2s_quad_corner[triangle];
                const double *corner_b =
                    s2s_quad_corner[(triangle + 1) % 4];

                for (point = 0; point < 7; ++point) {
                    double a = s2s_gauss[point][0];
                    double b = s2s_gauss[point][1];
                    double c = 1.0 - a - b;
                    double natural_r = b * corner_a[0] + c * corner_b[0];
                    double natural_s = b * corner_a[1] + c * corner_b[1];

                    status = s2s_add_patch(
                        cache, face, element_index, natural_r, natural_s,
                        2.0 * s2s_weight[point], 0, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                }
            }
        }
    }
    for (patch_index = 0; patch_index < cache->patch_count; ++patch_index) {
        status = s2s_compute_gap_shift(model, cache,
                                       &cache->patches[patch_index], pair,
                                       error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 计算面面积分片在当前构型下的从面点坐标、位移、面积和形函数。
 * model：模型；cache：接触对缓存；patch：积分片；u_global：整体位移向量；
 * finite_sliding：1 表示二维接触面积按当前构型计算，0 表示按参考构型；
 * point：输出从面当前坐标；displacement：输出从面插值位移；area：输出当前
 * 积分面积（二维平面为线长权重乘厚度或节点插值厚度，轴对称乘 2*pi*r）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，面或线边退化、厚度或半径无效返回相应错误码。
 * 三维面面积按当前构型面 Jacobian 计算；二维线边点数与形函数规则与既有
 * 二维接触线边积分一致。
 */
static int s2s_patch_geometry(const CcxModel *model,
                              const CcxContactPairCache *cache,
                              const CcxContactPatch *patch,
                              const double *u_global, int finite_sliding,
                              double point[3], double displacement[3],
                              double *area, CcxError *error)
{
    double weights[CCX_CONTACT_MAX_FACE_NODES];
    double dr[CCX_CONTACT_MAX_FACE_NODES];
    double ds[CCX_CONTACT_MAX_FACE_NODES];
    double tangent_r[3] = {0.0, 0.0, 0.0};
    int k;
    int c;

    if (cache->dimension2) {
        const CcxElement *element;
        const CcxSection *section;
        double measure_coordinates[CCX_CONTACT_MAX_FACE_NODES][2];
        double dl_dr;
        double weight;
        double measure;

        if (!contact_surface_line_shape(patch->node_count, patch->natural_r,
                                        weights, dr)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "SURFACE TO SURFACE 二维从面线边形函数不受支持");
            return error->code;
        }
        for (c = 0; c < 3; ++c) {
            point[c] = 0.0;
            displacement[c] = 0.0;
        }
        for (k = 0; k < patch->node_count; ++k) {
            ccx_int node = patch->slave_nodes[k];
            const double *xyz = model->nodes[node].xyz;

            for (c = 0; c < 2; ++c) {
                double u_value = u_global[node * 6 + c];

                point[c] += weights[k] * (xyz[c] + u_value);
                displacement[c] += weights[k] * u_value;
                measure_coordinates[k][c] =
                    xyz[c] + (finite_sliding ? u_value : 0.0);
            }
        }
        point[2] = 0.0;
        displacement[2] = 0.0;
        tangent_r[0] = 0.0;
        tangent_r[1] = 0.0;
        for (k = 0; k < patch->node_count; ++k) {
            tangent_r[0] += dr[k] * measure_coordinates[k][0];
            tangent_r[1] += dr[k] * measure_coordinates[k][1];
        }
        dl_dr = sqrt(tangent_r[0] * tangent_r[0] +
                     tangent_r[1] * tangent_r[1]);
        if (!(dl_dr > 1.0e-20) || !isfinite(dl_dr)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SURFACE TO SURFACE 二维从面线边退化");
            return error->code;
        }
        if (patch->slave_element_index < 0 ||
            (size_t)patch->slave_element_index >=
                (size_t)model->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SURFACE TO SURFACE 二维从面单元索引无效");
            return error->code;
        }
        element = &model->elements[patch->slave_element_index];
        if (element->section_index < 0 ||
            (size_t)element->section_index >= (size_t)model->section_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SURFACE TO SURFACE 二维从面单元缺少截面定义");
            return error->code;
        }
        section = &model->sections[element->section_index];
        if (ccx_element_type_is_axisymmetric(element->type)) {
            double radius = 0.0;

            for (k = 0; k < patch->node_count; ++k) {
                radius += weights[k] * measure_coordinates[k][0];
            }
            if (!(radius > 0.0) || !isfinite(radius)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "SURFACE TO SURFACE 轴对称从面线边半径必须为"
                              "正的有限数");
                return error->code;
            }
            measure = 2.0 * 3.14159265358979323846 * radius;
        } else if (section->nodal_thickness) {
            double thickness = 0.0;

            for (k = 0; k < patch->node_count; ++k) {
                thickness += weights[k] *
                             model->nodes[patch->slave_nodes[k]]
                                 .nodal_thickness;
            }
            if (!(thickness > 0.0) || !isfinite(thickness)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "SURFACE TO SURFACE 二维从面节点插值厚度必须为"
                              "正的有限数");
                return error->code;
            }
            measure = thickness;
        } else {
            if (!(section->area > 0.0) || !isfinite(section->area)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "SURFACE TO SURFACE 二维从面厚度必须为正的"
                              "有限数");
                return error->code;
            }
            measure = section->area;
        }
        weight = patch->weight_factor * dl_dr;
        *area = weight * measure;
        if (!(*area > 0.0) || !isfinite(*area)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SURFACE TO SURFACE 二维从面积分片面积无效");
            return error->code;
        }
        return CCX_OK;
    }
    if (!contact_surface_face_shape(patch->node_count, patch->natural_r,
                                    patch->natural_s, weights, dr, ds)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "SURFACE TO SURFACE 从面积分片形函数不受支持");
        return error->code;
    }
    {
        double reference_r[3] = {0.0, 0.0, 0.0};
        double reference_s[3] = {0.0, 0.0, 0.0};
        double reference_jacobian[3];
        double reference_norm;
        double current_r[3] = {0.0, 0.0, 0.0};
        double current_s[3] = {0.0, 0.0, 0.0};
        double current_jacobian[3];
        double current_norm;
        double selected_norm;

        /*
         * TIED 面面罚接触的积分片代表面积按初始构型确定并在后续增量保持
         * 不变；普通面面接触保持既有当前构型面积积分路径以维持阶段1-149
         * 算例回归。当前构型始终用于接触点位置、法向与间隙计算。
         */
        for (c = 0; c < 3; ++c) {
            point[c] = 0.0;
            displacement[c] = 0.0;
            for (k = 0; k < patch->node_count; ++k) {
                ccx_int node = patch->slave_nodes[k];
                const double *xyz = model->nodes[node].xyz;
                double current = xyz[c] + u_global[node * 6 + c];

                point[c] += weights[k] * current;
                displacement[c] += weights[k] * u_global[node * 6 + c];
                reference_r[c] += dr[k] * xyz[c];
                reference_s[c] += ds[k] * xyz[c];
                current_r[c] += dr[k] * current;
                current_s[c] += ds[k] * current;
            }
        }
        s2s_cross3(reference_r, reference_s, reference_jacobian);
        reference_norm = contact_norm3(reference_jacobian);
        s2s_cross3(current_r, current_s, current_jacobian);
        current_norm = contact_norm3(current_jacobian);
        if (!(reference_norm > 1.0e-20) || !isfinite(reference_norm)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SURFACE TO SURFACE 从面积分片退化");
            return error->code;
        }
        if (!(current_norm > 1.0e-20) || !isfinite(current_norm)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SURFACE TO SURFACE 当前构型从面积分片退化");
            return error->code;
        }
        selected_norm = cache->tied_patch ? reference_norm : current_norm;
        *area = patch->weight_factor * selected_norm;
        if (!(*area > 0.0) || !isfinite(*area)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SURFACE TO SURFACE 从面积分片面积无效");
            return error->code;
        }
        return CCX_OK;
    }
}

/*
 * 计算单个面面积分片的接触/摩擦响应并装配力与切线。
 * workspace：接触工作区；cache：接触对缓存；patch：当前积分片；
 * u_global：整体位移向量；tangent_needed：是否需要切线；
 * force_sink、entry_sink、sink_context：装配回调及上下文；error：错误对象。
 * 函数更新 patch->trial；对激活积分片按从面形函数和主面投影形函数分配
 * 节点力与切线，未激活积分片不产生力和切线。
 * 返回值：成功返回 CCX_OK，投影或几何失败返回相应错误码。
 */
static int s2s_evaluate_patch(CcxContactWorkspace *workspace,
                              const CcxContactPairCache *cache,
                              CcxContactPatch *patch,
                              const double *u_global, int tangent_needed,
                              double stiffness_scale,
                              CcxContactForceSink force_sink,
                              CcxContactEntrySink entry_sink,
                              void *sink_context, CcxError *error)
{
    double slave_point[3] = {0.0, 0.0, 0.0};
    double slave_displacement[3] = {0.0, 0.0, 0.0};
    double slave_area = 0.0;
    CcxContactProjection projection;
    double master_position[3];
    double master_displacement[3] = {0.0, 0.0, 0.0};
    double relative_displacement[3];
    double gap;
    CcxContactNodeState *trial = &patch->trial;
    const CcxContactNodeState *committed = &patch->committed;
    double activation_tolerance;
    double pressure;
    double tangent_stiffness;
    double energy_density;
    double normal_stiffness;
    double friction_stiffness;
    double residual_traction[3] = {0.0, 0.0, 0.0};
    double tangent_relative[3][3] = {{0.0}};
    double projection_tangent[3][3] = {{0.0}};
    double residual_force[3];
    ccx_int local_nodes[2 * CCX_CONTACT_MAX_FACE_NODES];
    double signs[2 * CCX_CONTACT_MAX_FACE_NODES];
    int local_node_count;
    int stick = 1;
    int dim;
    int i;
    int a;
    int b;
    int status;

    dim = cache->dimension2 ? 2 : 3;
    status = s2s_patch_geometry(workspace->model, cache, patch, u_global,
                                workspace->finite_sliding, slave_point,
                                slave_displacement, &slave_area, error);
    if (status != CCX_OK) {
        return status;
    }
    if (workspace->finite_sliding) {
        if (contact_project_surface(cache->master_surface, workspace->model,
                                    u_global, slave_point, &projection,
                                    error) != CCX_OK) {
            return error->code;
        }
        for (a = 0; a < 3; ++a) {
            master_position[a] = projection.point[a];
        }
    } else {
        if (contact_project_surface(cache->master_surface, workspace->model,
                                    NULL, slave_point, &projection,
                                    error) != CCX_OK) {
            return error->code;
        }
        for (a = 0; a < 3; ++a) {
            master_position[a] = projection.point[a];
        }
    }
    for (i = 0; i < projection.master_node_count; ++i) {
        ccx_int node = projection.master_nodes[i];
        for (a = 0; a < 3; ++a) {
            double value = u_global[node * 6 + a];
            master_displacement[a] += projection.weights[i] * value;
            if (!workspace->finite_sliding) {
                master_position[a] += projection.weights[i] * value;
            }
        }
    }
    for (a = 0; a < 3; ++a) {
        relative_displacement[a] =
            slave_displacement[a] - master_displacement[a];
    }
    if (cache->dimension2) {
        relative_displacement[2] = 0.0;
    }
    gap = 0.0;
    for (a = 0; a < 3; ++a) {
        gap += (slave_point[a] - master_position[a]) * projection.normal[a];
    }
    gap += patch->gap_shift;
    if (cache->activation_ramp) {
        double fraction = workspace->contact_ramp_fraction;

        if (fraction < 0.0) {
            fraction = 0.0;
        } else if (fraction > 1.0) {
            fraction = 1.0;
        }
        gap -= patch->ramp_start_gap * (1.0 - fraction);
    }
    *trial = *committed;
    trial->face_index = projection.face_index;
    trial->slave_area = slave_area;
    trial->xi = projection.xi;
    trial->eta = projection.eta;
    trial->gap = gap;
    for (a = 0; a < 3; ++a) {
        trial->normal[a] = projection.normal[a];
        trial->tangent1[a] = projection.tangent1[a];
        trial->tangent2[a] = projection.tangent2[a];
    }
    trial->local_relative[0] = 0.0;
    trial->local_relative[1] = 0.0;
    for (a = 0; a < 3; ++a) {
        trial->local_relative[0] +=
            relative_displacement[a] * trial->tangent1[a];
        trial->local_relative[1] +=
            relative_displacement[a] * trial->tangent2[a];
    }
    activation_tolerance = contact_normal_activation_tolerance(
        cache->pressure_law, cache->exponential_c0, cache->linear_c0,
        slave_area, contact_norm3(slave_point));
    if (!cache->tied_patch && gap > activation_tolerance) {
        trial->active = 0;
        trial->stick = 0;
        trial->pressure = 0.0;
        trial->contact_energy = 0.0;
        trial->traction[0] = 0.0;
        trial->traction[1] = 0.0;
        trial->traction[2] = 0.0;
        trial->local_traction[0] = 0.0;
        trial->local_traction[1] = 0.0;
        for (a = 0; a < 3; ++a) {
            trial->relative_displacement[a] = relative_displacement[a];
        }
        return CCX_OK;
    }
    normal_stiffness = cache->normal_stiffness * stiffness_scale;
    friction_stiffness = cache->friction_stiffness * stiffness_scale;
    if (cache->tied_patch) {
        /*
         * 带数据行罚刚度的 TIED 面面接触按旧程序双侧线性弹簧处理：
         * 法向和切向同时提供刚度，切向不产生滑移。
         */
        double overclosure = -gap;
        pressure = normal_stiffness * overclosure;
        tangent_stiffness = normal_stiffness;
        energy_density =
            0.5 * normal_stiffness * overclosure * overclosure;
    } else if (cache->pressure_law == 2) {
        /*
         * 旧程序面面接触（f2f）的 LINEAR 规律始终为纯线性 p=K*(-gap)，
         * 第二字段张拉截断仅用于节点-面接触；这里保持面面 LEGACY 语义，
         * 避免小过盈下 arctan 平滑因子改变接触刚度与参考结果。
         */
        double overclosure = -gap;
        pressure = normal_stiffness * overclosure;
        tangent_stiffness = normal_stiffness;
        energy_density =
            0.5 * normal_stiffness * overclosure * overclosure;
    } else {
        contact_normal_law_values(
            cache->pressure_law, normal_stiffness,
            cache->exponential_beta, cache->exponential_p0,
            cache->linear_epsilon, cache->tabular_points,
            cache->tabular_count, gap, &pressure, &tangent_stiffness,
            &energy_density);
    }
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            projection_tangent[a][b] =
                (a == b ? 1.0 : 0.0) -
                projection.normal[a] * projection.normal[b];
        }
    }
    if (cache->tied_patch) {
        double dot_normal = 0.0;
        double tangential_relative[3];

        for (a = 0; a < 3; ++a) {
            dot_normal +=
                relative_displacement[a] * projection.normal[a];
        }
        for (a = 0; a < 3; ++a) {
            tangential_relative[a] =
                relative_displacement[a] -
                dot_normal * projection.normal[a];
            residual_traction[a] =
                friction_stiffness * tangential_relative[a];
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
        stick = 1;
    } else if (cache->friction_enabled) {
        double delta_relative[3];
        double delta_tangent[3];
        double trial_residual[3] = {0.0, 0.0, 0.0};
        double dot_normal = 0.0;
        double trial_norm;
        int slip_branch;
        double capacity =
            cache->friction_coefficient * fabs(pressure);
        double pressure_sign = (pressure >= 0.0) ? 1.0 : -1.0;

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
        if (workspace->use_committed_stick_state && committed->active) {
            slip_branch = committed->stick ? 0 : 1;
        } else {
            slip_branch =
                (trial_norm > capacity && trial_norm > 1.0e-30) ? 1 : 0;
        }
        if (slip_branch) {
            double direction[3];
            double slip_increment =
                (trial_norm - capacity) / friction_stiffness;
            double direction_norm =
                (trial_norm > 1.0e-30) ? trial_norm : 0.0;

            stick = 0;
            for (a = 0; a < 3; ++a) {
                direction[a] = (direction_norm > 0.0)
                                   ? trial_residual[a] / direction_norm
                                   : 0.0;
                residual_traction[a] = capacity * direction[a];
            }
            trial->slip += slip_increment;
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) {
                    double tangent_part =
                        direction_norm > 0.0
                            ? capacity * friction_stiffness /
                                  direction_norm *
                                  (projection_tangent[a][b] -
                                   direction[a] * direction[b])
                            : 0.0;
                    double coupling =
                        -pressure_sign * cache->friction_coefficient *
                        tangent_stiffness * direction[a] *
                        projection.normal[b];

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
    if (cache->dimension2) {
        residual_traction[2] = 0.0;
        for (a = 0; a < 3; ++a) {
            tangent_relative[2][a] = 0.0;
            tangent_relative[a][2] = 0.0;
        }
    }
    if (workspace->symmetric_tangent) {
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
    trial->contact_energy = slave_area * energy_density;
    if (cache->friction_enabled && friction_stiffness > 0.0) {
        double shear_energy = 0.5 * slave_area *
            s2s_dot3(residual_traction, residual_traction) /
            friction_stiffness;

        if (isfinite(shear_energy) && shear_energy > 0.0) {
            trial->contact_energy += shear_energy;
        }
    }
    for (a = 0; a < 3; ++a) {
        trial->traction[a] = -residual_traction[a];
        trial->relative_displacement[a] = relative_displacement[a];
    }
    if (cache->dimension2) {
        trial->traction[2] = 0.0;
        trial->relative_displacement[2] = 0.0;
    }
    trial->local_traction[0] = 0.0;
    trial->local_traction[1] = 0.0;
    for (a = 0; a < 3; ++a) {
        trial->local_traction[0] +=
            trial->traction[a] * trial->tangent1[a];
        trial->local_traction[1] +=
            trial->traction[a] * trial->tangent2[a];
    }
    if (cache->dimension2) {
        trial->local_traction[1] = 0.0;
        trial->local_relative[1] = 0.0;
    }
    local_node_count = 0;
    for (i = 0; i < patch->node_count; ++i) {
        local_nodes[local_node_count] = patch->slave_nodes[i];
        signs[local_node_count] = patch->slave_weights[i];
        ++local_node_count;
    }
    for (i = 0; i < projection.master_node_count; ++i) {
        local_nodes[local_node_count] = projection.master_nodes[i];
        signs[local_node_count] = -projection.weights[i];
        ++local_node_count;
    }
    for (a = 0; a < 3; ++a) {
        residual_force[a] = -pressure * projection.normal[a] +
                            residual_traction[a];
    }
    for (i = 0; i < local_node_count; ++i) {
        for (a = 0; a < dim; ++a) {
            double value = slave_area * signs[i] * residual_force[a];

            if (value != 0.0) {
                force_sink(sink_context, local_nodes[i] * 6 + a, value);
            }
        }
    }
    if (tangent_needed && entry_sink != NULL) {
        for (i = 0; i < local_node_count; ++i) {
            int j;

            for (j = 0; j < local_node_count; ++j) {
                double block_scale = slave_area * signs[i] * signs[j];

                for (a = 0; a < dim; ++a) {
                    for (b = 0; b < dim; ++b) {
                        double value =
                            block_scale * tangent_relative[a][b];

                        if (value != 0.0) {
                            entry_sink(sink_context,
                                       local_nodes[i] * 6 + a,
                                       local_nodes[j] * 6 + b, value);
                        }
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 记录面面接触对在 ADD 激活步起始构型（给定位移）下各积分片的法向间隙，
 * 供分析步内按步时间线性释放初始过盈。
 * workspace：接触工作区；cache：接触对缓存；u_global：步起始整体位移；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或投影失败返回相应错误码。
 */
int contact_s2s_prepare_ramp(CcxContactWorkspace *workspace,
                             CcxContactPairCache *cache,
                             const double *u_global, CcxError *error)
{
    ccx_int patch_index;

    for (patch_index = 0; patch_index < cache->patch_count; ++patch_index) {
        CcxContactPatch *patch = &cache->patches[patch_index];
        double slave_point[3] = {0.0, 0.0, 0.0};
        double slave_displacement[3] = {0.0, 0.0, 0.0};
        double slave_area = 0.0;
        double master_position[3];
        double master_displacement[3] = {0.0, 0.0, 0.0};
        double gap = 0.0;
        CcxContactProjection projection;
        int i;
        int a;
        int status;

        status = s2s_patch_geometry(workspace->model, cache, patch,
                                    u_global, workspace->finite_sliding,
                                    slave_point, slave_displacement,
                                    &slave_area, error);
        if (status != CCX_OK) {
            return status;
        }
        if (workspace->finite_sliding) {
            status = contact_project_surface(
                cache->master_surface, workspace->model, u_global,
                slave_point, &projection, error);
        } else {
            status = contact_project_surface(
                cache->master_surface, workspace->model, NULL,
                slave_point, &projection, error);
        }
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < 3; ++a) {
            master_position[a] = projection.point[a];
        }
        for (i = 0; i < projection.master_node_count; ++i) {
            ccx_int node = projection.master_nodes[i];

            for (a = 0; a < 3; ++a) {
                double value = u_global[(size_t)node * 6 + (size_t)a];

                master_displacement[a] += projection.weights[i] * value;
                if (!workspace->finite_sliding) {
                    master_position[a] += projection.weights[i] * value;
                }
            }
        }
        for (a = 0; a < 3; ++a) {
            gap += (slave_point[a] - master_position[a]) *
                   projection.normal[a];
        }
        patch->ramp_start_gap = gap + patch->gap_shift;
    }
    return CCX_OK;
}

/*
 * 装配单个面面接触对在当前位移下的全部积分片贡献。
 * workspace：接触工作区；cache：接触对缓存；u_global：整体位移向量；
 * tangent_needed：是否需要切线；force_sink、entry_sink：装配回调；
 * sink_context：回调上下文；error：错误对象。
 * 返回值：成功返回 CCX_OK，积分片计算失败返回相应错误码。
 */
int contact_s2s_assemble_pair(CcxContactWorkspace *workspace,
                              CcxContactPairCache *cache,
                              const double *u_global, int tangent_needed,
                              CcxContactForceSink force_sink,
                              CcxContactEntrySink entry_sink,
                              void *sink_context, CcxError *error)
{
    ccx_int patch_index;

    for (patch_index = 0; patch_index < cache->patch_count; ++patch_index) {
        double stiffness_scale = (cache->patch_stiffness_scale != NULL)
                                     ? cache->patch_stiffness_scale[patch_index]
                                     : 1.0;
        int status = s2s_evaluate_patch(
            workspace, cache, &cache->patches[patch_index], u_global,
            tangent_needed, stiffness_scale, force_sink, entry_sink,
            sink_context, error);

        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}
