/*
 * 接触与绑定：contact_mortar 源文件，三维实体 TYPE=MORTAR 双基面面接触。
 * 实现从面分段积分、对偶基耦合、法向 HARD/LINEAR 压力-过盈规律及库仑摩擦，
 * 并装配整体残差内力与切线。
 */

#include "contact_internal.h"

/* 四边形面 4x4 Gauss 积分点与权重（精确积分至 7 次多项式）。 */
static const double mortar_quad_gauss[4] = {
    -0.8611363115940526, -0.3399810435848563,
    0.3399810435848563, 0.8611363115940526
};
static const double mortar_quad_weight[4] = {
    0.3478548451374538, 0.6521451548625461,
    0.6521451548625461, 0.3478548451374538
};
/* 三角形面 7 点 Gauss 积分自然坐标（重心坐标 r、s）与权重。 */
static const double mortar_tri_gauss[7][2] = {
    {0.333333333333333, 0.333333333333333},
    {0.797426985353087, 0.101286507323456},
    {0.101286507323456, 0.797426985353087},
    {0.101286507323456, 0.101286507323456},
    {0.470142064105115, 0.059715871789770},
    {0.059715871789770, 0.470142064105115},
    {0.470142064105115, 0.470142064105115}
};
static const double mortar_tri_weight[7] = {
    0.112500000000000, 0.062969590272413, 0.062969590272413,
    0.062969590272413, 0.066197076394253, 0.066197076394253,
    0.066197076394253
};
/* 单个积分点上的从面双基形函数与主面投影数据。 */
typedef struct MortarFacePoint {
    double r;                           /* 从面自然坐标 r。 */
    double s;                           /* 从面自然坐标 s。 */
    double area_weight;                 /* 含面积雅可比的积分权重。 */
    double tilde_shape[8];              /* 从面变换标准（tilde）形函数值。 */
    int master_count;                   /* 主面面节点数量。 */
    ccx_int master_nodes[8];            /* 主面面节点数组索引。 */
    double master_weights[8];           /* 主面标准形函数值。 */
} MortarFacePoint;

/*
 * 计算三维向量点积。
 * a、b：长度 3 的向量；返回值：点积。
 */
static double mortar_dot3(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/*
 * 计算三维向量叉积。
 * a、b：长度 3 的向量；result：输出叉积向量。
 */
static void mortar_cross3(const double a[3], const double b[3],
                          double result[3])
{
    result[0] = a[1] * b[2] - a[2] * b[1];
    result[1] = a[2] * b[0] - a[0] * b[2];
    result[2] = a[0] * b[1] - a[1] * b[0];
}

/*
 * 返回二次面（6、8 节点）tilde 基混合系数，线性面返回 0。
 * node_count：面节点数量；返回值：混合系数 alpha。
 */
static double mortar_face_alpha(int node_count)
{
    return (node_count == 6 || node_count == 8) ? 0.2 : 0.0;
}

/*
 * 由标准面形函数计算 tilde 变换形函数（四边形 8 节点/三角形 6 节点）。
 * node_count：面节点数量；standard：标准形函数值；tilde：输出 tilde 形函数值。
 * 线性面直接复制标准形函数；二次面角点叠加相邻边中点 alpha 倍，中点乘
 * (1-2*alpha)。函数不修改 standard。
 */
static void mortar_tilde_shape(int node_count, const double *standard,
                               double *tilde)
{
    double alpha = mortar_face_alpha(node_count);
    int i;
    int corner_count;
    int c1;
    int c2;

    if (alpha == 0.0) {
        for (i = 0; i < node_count; ++i) {
            tilde[i] = standard[i];
        }
        return;
    }
    corner_count = (node_count == 8) ? 4 : 3;
    for (i = 0; i < corner_count; ++i) {
        tilde[i] = standard[i];
    }
    for (i = corner_count; i < node_count; ++i) {
        tilde[i] = (1.0 - 2.0 * alpha) * standard[i];
    }
    for (i = 0; i < corner_count; ++i) {
        c1 = corner_count + i;
        c2 = corner_count + (i + corner_count - 1) % corner_count;
        tilde[i] += alpha * standard[c1] + alpha * standard[c2];
    }
}

/*
 * 返回面高斯积分点自然坐标与参考权重。
 * node_count：面节点数量；r、s、weight：输出数组，容量至少 16；
 * 返回值：积分点数量。四边形 4、8 节点返回 16 点，三角形 3、6 节点返回 7 点。
 */
static int mortar_quadrature(int node_count, double r[], double s[],
                             double weight[])
{
    int i;
    int j;
    int count = 0;

    if (node_count == 4 || node_count == 8) {
        for (i = 0; i < 4; ++i) {
            for (j = 0; j < 4; ++j) {
                r[count] = mortar_quad_gauss[i];
                s[count] = mortar_quad_gauss[j];
                weight[count] = mortar_quad_weight[i] *
                                mortar_quad_weight[j];
                ++count;
            }
        }
        return count;
    }
    for (i = 0; i < 7; ++i) {
        r[i] = mortar_tri_gauss[i][0];
        s[i] = mortar_tri_gauss[i][1];
        weight[i] = mortar_tri_weight[i];
    }
    return 7;
}

/*
 * 求小规模方阵逆矩阵（Gauss-Jordan 部分主元）。
 * n：阶数（1..8）；a：输入行优先方阵；inverse：输出逆矩阵。
 * 返回值：非奇异返回 1，奇异或参数无效返回 0。
 */
static int mortar_small_inverse(int n, const double *a, double *inverse)
{
    double work[8][16];
    int i;
    int j;
    int k;

    if (n <= 0 || n > 8) {
        return 0;
    }
    for (i = 0; i < n; ++i) {
        for (j = 0; j < n; ++j) {
            work[i][j] = a[i * n + j];
        }
        for (j = 0; j < n; ++j) {
            work[i][n + j] = (i == j) ? 1.0 : 0.0;
        }
    }
    for (k = 0; k < n; ++k) {
        int pivot = k;
        double maximum = fabs(work[k][k]);

        for (i = k + 1; i < n; ++i) {
            if (fabs(work[i][k]) > maximum) {
                maximum = fabs(work[i][k]);
                pivot = i;
            }
        }
        if (!(maximum > 1.0e-30)) {
            return 0;
        }
        if (pivot != k) {
            for (j = 0; j < 2 * n; ++j) {
                double temporary = work[k][j];

                work[k][j] = work[pivot][j];
                work[pivot][j] = temporary;
            }
        }
        {
            double diagonal = work[k][k];

            for (j = 0; j < 2 * n; ++j) {
                work[k][j] /= diagonal;
            }
        }
        for (i = 0; i < n; ++i) {
            double factor;

            if (i == k) {
                continue;
            }
            factor = work[i][k];
            if (factor == 0.0) {
                continue;
            }
            for (j = 0; j < 2 * n; ++j) {
                work[i][j] -= factor * work[k][j];
            }
        }
    }
    for (i = 0; i < n; ++i) {
        for (j = 0; j < n; ++j) {
            inverse[i * n + j] = work[i][n + j];
        }
    }
    return 1;
}

/*
 * 在节点索引数组中线性查找指定节点。
 * nodes：节点数组；count：数量；node：目标节点索引；返回值：下标或 -1。
 */
static ccx_int mortar_find_node(const ccx_int *nodes, ccx_int count,
                                ccx_int node)
{
    ccx_int i;

    for (i = 0; i < count; ++i) {
        if (nodes[i] == node) {
            return i;
        }
    }
    return -1;
}

/*
 * 判断节点号是否属于指定节点集。
 * model：模型；set_name：节点集合名称；node_index：节点数组索引。
 * 返回值：存在集合且包含该节点返回 1，否则返回 0。
 */
static int mortar_node_in_set(const CcxModel *model, const char *set_name,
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
 * 按参考主面法向构造 MORTAR 输出切向基（与 FRD 旧程序输出约定一致）。
 * normal：单位主面法向；t1、t2：输出单位正交切向向量。
 */
static void mortar_output_basis(const double normal[3], double t1[3],
                                double t2[3])
{
    double length;
    int a;

    if (1.0 - fabs(normal[0]) < 1.5231e-6) {
        t1[0] = -normal[2] * normal[0];
        t1[1] = -normal[2] * normal[1];
        t1[2] = 1.0 - normal[2] * normal[2];
    } else {
        t1[0] = 1.0 - normal[0] * normal[0];
        t1[1] = -normal[0] * normal[1];
        t1[2] = -normal[0] * normal[2];
    }
    length = contact_norm3(t1);
    if (!(length > 1.0e-20)) {
        t1[0] = 0.0;
        t1[1] = 1.0;
        t1[2] = 0.0;
        length = 1.0;
    }
    for (a = 0; a < 3; ++a) {
        t1[a] /= length;
    }
    mortar_cross3(normal, t1, t2);
    length = contact_norm3(t2);
    for (a = 0; a < 3; ++a) {
        t2[a] /= length;
    }
}

/*
 * 收集并排序接触对从面唯一节点（按节点号降序，与旧程序接触输出顺序一致）。
 * model：模型；surface：从面；nodes：输出节点数组地址，由函数 malloc；
 * count：输出数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足或面为空返回相应错误码。
 */
static int mortar_collect_nodes(const CcxModel *model,
                                const CcxSurface *surface,
                                ccx_int **nodes, ccx_int *count,
                                CcxError *error)
{
    ccx_int *list;
    ccx_int total = 0;
    ccx_int i;
    ccx_int j;
    int face_index;

    *nodes = NULL;
    *count = 0;
    if (surface->node_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "MORTAR 从面没有节点：%s", surface->name);
        return error->code;
    }
    list = (ccx_int *)malloc((size_t)surface->node_count * sizeof(*list));
    if (list == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配 MORTAR 节点数组失败");
        return error->code;
    }
    for (i = 0; i < surface->node_count; ++i) {
        ccx_int node = surface->node_indices[i];
        int seen = 0;

        for (j = 0; j < total; ++j) {
            if (list[j] == node) {
                seen = 1;
                break;
            }
        }
        if (!seen) {
            list[total++] = node;
        }
    }
    (void)face_index;
    for (i = 1; i < total; ++i) {
        ccx_int key = list[i];
        ccx_int key_id = model->nodes[key].id;

        j = i - 1;
        while (j >= 0 && model->nodes[list[j]].id < key_id) {
            list[j + 1] = list[j];
            --j;
        }
        list[j + 1] = key;
    }
    *nodes = list;
    *count = total;
    return CCX_OK;
}

/*
 * 校验 MORTAR 接触对并设置相互作用相关参数。
 * model：模型；cache：接触对缓存（slave/master/interaction 已绑定）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，几何、相互作用或组合不受支持返回相应错误码。
 * 仅支持三维实体单元面、LINEAR/HARD/默认 HARD 压力-过盈规律、可选摩擦；
 * TIED、指数、表格、二维及节点从面明确报错。
 */
int contact_mortar_prepare_pair(const CcxModel *model,
                                CcxContactPairCache *cache,
                                CcxError *error)
{
    const CcxSurfaceInteraction *interaction = cache->interaction;
    double max_young = 0.0;
    ccx_int material_index;
    int status;

    if (cache->dimension2) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "MORTAR 接触仅支持三维实体单元面");
        return error->code;
    }
    if (cache->slave_surface->type != CCX_SURFACE_ELEMENT) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "MORTAR 接触从面必须为 TYPE=ELEMENT 单元面：%s",
                      cache->slave_surface->name);
        return error->code;
    }
    status = contact_s2s_validate_pair(model, cache, error);
    if (status != CCX_OK) {
        return status;
    }
    if (interaction->behavior_defined) {
        if (interaction->behavior_tied) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "MORTAR 接触不支持 TIED 压力-过盈关系");
            return error->code;
        }
        if (!interaction->behavior_linear && !interaction->behavior_hard) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "MORTAR 接触仅支持 LINEAR、HARD 或默认 HARD 压力-过盈"
                          "关系");
            return error->code;
        }
        if (interaction->behavior_linear &&
            !(interaction->normal_stiffness > 0.0 &&
              isfinite(interaction->normal_stiffness))) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "MORTAR LINEAR 接触法向刚度必须为正的有限数");
            return error->code;
        }
    }
    cache->mortar = 1;
    cache->tied = 0;
    cache->surface_to_surface = 0;
    for (material_index = 0; material_index < model->material_count;
         ++material_index) {
        const CcxMaterial *material = &model->materials[material_index];

        if (material->elastic_defined && material->young > max_young) {
            max_young = material->young;
        }
    }
    cache->mortar_hard = (!interaction->behavior_defined ||
                          interaction->behavior_hard) ? 1 : 0;
    if (cache->mortar_hard) {
        cache->normal_stiffness = 1.0e12;
        if (1.0e3 * max_young > cache->normal_stiffness) {
            cache->normal_stiffness = 1.0e3 * max_young;
        }
    } else {
        cache->normal_stiffness = interaction->normal_stiffness;
    }
    cache->pressure_law = 0;
    cache->friction_enabled = interaction->friction_defined ? 1 : 0;
    cache->friction_coefficient = interaction->friction_coefficient;
    if (interaction->friction_stiffness > 0.0) {
        cache->friction_stiffness = interaction->friction_stiffness;
    } else {
        if (cache->friction_enabled) {
            for (material_index = 0;
                 material_index < model->material_count; ++material_index) {
                const CcxMaterial *material =
                    &model->materials[material_index];

                if (material->elastic_defined &&
                    material->young > max_young) {
                    max_young = material->young;
                }
            }
        }
        cache->friction_stiffness =
            (cache->mortar_hard && max_young > 0.0)
                ? 1.0e2 * max_young
                : cache->normal_stiffness;
    }
    if (!isfinite(cache->friction_stiffness) ||
        cache->friction_stiffness < 0.0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "MORTAR 接触切向罚刚度无效");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 在单个从面上计算 tilde 质量矩阵、对偶基系数、耦合矩阵 B 并累加到全局。
 * model：模型；cache：接触对缓存；face：从面记录；face_slave_index：该面
 * 各节点在全局从节点数组中的局部下标数组；slave_count：全局从节点数；
 * master_nodes：全局主节点数组；master_count：主节点数；b、d、a、c：
 * 待累加的全局稠密矩阵/向量；error：错误对象。
 * 返回值：成功返回 CCX_OK，面退化、投影失败或矩阵奇异返回相应错误码。
 */
static int mortar_build_face(const CcxModel *model,
                             const CcxContactPairCache *cache,
                             const CcxSurfaceFace *face,
                             const ccx_int *face_slave_index,
                             ccx_int slave_count,
                             const ccx_int *master_nodes,
                             ccx_int master_count,
                             double *b_matrix, double *d_vector,
                             double *a_matrix, double *c_matrix,
                             CcxError *error)
{
    double coordinates[8][3];
    double r[16];
    double s[16];
    double weight[16];
    MortarFacePoint points[16];
    double mass[8 * 8];
    double mass_inv[8 * 8];
    double dual_coeff[8 * 8];
    double diag[8];
    double standard[8];
    double dr[8];
    double ds[8];
    int npoints;
    int node_count = face->node_count;
    int point;
    int i;
    int j;
    int k;
    int corner_count;
    double alpha = mortar_face_alpha(node_count);

    if (node_count != 3 && node_count != 4 && node_count != 6 &&
        node_count != 8) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "MORTAR 从面包含不支持的 %d 节点面", node_count);
        return error->code;
    }
    for (i = 0; i < node_count; ++i) {
        const double *xyz = model->nodes[face->node_indices[i]].xyz;

        for (j = 0; j < 3; ++j) {
            coordinates[i][j] = xyz[j];
        }
    }
    memset(mass, 0, sizeof(mass));
    memset(diag, 0, sizeof(diag));
    npoints = mortar_quadrature(node_count, r, s, weight);
    for (point = 0; point < npoints; ++point) {
        double point_xyz[3] = {0.0, 0.0, 0.0};
        double tangent_r[3] = {0.0, 0.0, 0.0};
        double tangent_s[3] = {0.0, 0.0, 0.0};
        double jacobian[3];
        double area;
        double tilde[8];
        CcxContactProjection projection;

        if (!contact_surface_face_shape(node_count, r[point], s[point],
                                        standard, dr, ds)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "MORTAR 从面形函数不受支持");
            return error->code;
        }
        for (i = 0; i < node_count; ++i) {
            for (j = 0; j < 3; ++j) {
                point_xyz[j] += standard[i] * coordinates[i][j];
                tangent_r[j] += dr[i] * coordinates[i][j];
                tangent_s[j] += ds[i] * coordinates[i][j];
            }
        }
        mortar_cross3(tangent_r, tangent_s, jacobian);
        area = contact_norm3(jacobian);
        if (!(area > 1.0e-20) || !isfinite(area)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "MORTAR 从面单元面退化");
            return error->code;
        }
        mortar_tilde_shape(node_count, standard, tilde);
        points[point].r = r[point];
        points[point].s = s[point];
        points[point].area_weight = weight[point] * area;
        for (i = 0; i < node_count; ++i) {
            points[point].tilde_shape[i] = tilde[i];
            diag[i] += points[point].area_weight * tilde[i];
            for (j = 0; j < node_count; ++j) {
                mass[i * node_count + j] +=
                    points[point].area_weight * tilde[i] * tilde[j];
            }
        }
        if (contact_project_surface(cache->master_surface, model, NULL,
                                    point_xyz, &projection,
                                    error) != CCX_OK) {
            return error->code;
        }
        points[point].master_count = projection.master_node_count;
        for (i = 0; i < projection.master_node_count; ++i) {
            points[point].master_nodes[i] = projection.master_nodes[i];
            points[point].master_weights[i] = projection.weights[i];
        }
    }
    if (!mortar_small_inverse(node_count, mass, mass_inv)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "MORTAR 从面对偶质量矩阵奇异");
        return error->code;
    }
    for (i = 0; i < node_count; ++i) {
        ccx_int global_slave = face_slave_index[i];
        ccx_int local_master = -1;

        if (!(diag[i] > 0.0) || !isfinite(diag[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "MORTAR 从面对偶权重无效");
            return error->code;
        }
        d_vector[global_slave] += diag[i];
        for (j = 0; j < node_count; ++j) {
            dual_coeff[i * node_count + j] =
                diag[i] * mass_inv[i * node_count + j];
        }
        (void)local_master;
    }
    for (point = 0; point < npoints; ++point) {
        double dual_shape[8];

        for (i = 0; i < node_count; ++i) {
            double value = 0.0;

            for (j = 0; j < node_count; ++j) {
                value += dual_coeff[i * node_count + j] *
                         points[point].tilde_shape[j];
            }
            dual_shape[i] = value;
        }
        for (i = 0; i < node_count; ++i) {
            ccx_int row = face_slave_index[i];

            for (k = 0; k < points[point].master_count; ++k) {
                ccx_int master_local = mortar_find_node(
                    master_nodes, master_count,
                    points[point].master_nodes[k]);

                if (master_local < 0) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "MORTAR 主面节点未在缓存节点表中");
                    return error->code;
                }
                b_matrix[(size_t)row * (size_t)master_count +
                         (size_t)master_local] +=
                    points[point].area_weight * dual_shape[i] *
                    points[point].master_weights[k];
            }
        }
    }
    corner_count = (node_count == 6) ? 3 : ((node_count == 8) ? 4 : node_count);
    for (i = 0; i < node_count; ++i) {
        ccx_int row = face_slave_index[i];
        size_t base = (size_t)row * (size_t)slave_count;

        for (j = 0; j < slave_count; ++j) {
            a_matrix[base + (size_t)j] = 0.0;
            c_matrix[base + (size_t)j] = 0.0;
        }
    }
    for (i = 0; i < corner_count; ++i) {
        ccx_int row = face_slave_index[i];

        a_matrix[(size_t)row * (size_t)slave_count + (size_t)row] = 1.0;
        c_matrix[(size_t)row * (size_t)slave_count + (size_t)row] = 1.0;
    }
    if (alpha > 0.0) {
        double inv_c = 1.0 / (1.0 - 2.0 * alpha);

        for (i = 0; i < corner_count; ++i) {
            int mid = corner_count + i;
            int c1 = i;
            int c2 = (i + 1) % corner_count;
            ccx_int row = face_slave_index[mid];
            size_t base = (size_t)row * (size_t)slave_count;

            a_matrix[base + (size_t)row] = inv_c;
            c_matrix[base + (size_t)row] = 1.0 - 2.0 * alpha;
            a_matrix[base + (size_t)face_slave_index[c1]] =
                -alpha * inv_c;
            a_matrix[base + (size_t)face_slave_index[c2]] =
                -alpha * inv_c;
            c_matrix[base + (size_t)face_slave_index[c1]] = alpha;
            c_matrix[base + (size_t)face_slave_index[c2]] = alpha;
        }
    }
    return CCX_OK;
}

/*
 * 构建 TYPE=MORTAR 接触对的几何耦合数据与从节点状态数组。
 * model：模型；cache：已通过 contact_mortar_prepare_pair 校验的缓存；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存、几何或投影失败返回相应错误码。
 */
int contact_mortar_build_pair(const CcxModel *model,
                              CcxContactPairCache *cache,
                              CcxError *error)
{
    ccx_int *slave_nodes = NULL;
    ccx_int *master_nodes = NULL;
    ccx_int slave_count = 0;
    ccx_int master_count = 0;
    ccx_int i;
    int face_index;
    int status;

    status = mortar_collect_nodes(model, cache->slave_surface, &slave_nodes,
                                  &slave_count, error);
    if (status != CCX_OK) {
        return status;
    }
    {
        ccx_int *raw = (ccx_int *)malloc(
            (size_t)cache->master_surface->node_count * sizeof(*raw));
        ccx_int total = 0;

        if (raw == NULL) {
            free(slave_nodes);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 MORTAR 主节点数组失败");
            return error->code;
        }
        for (i = 0; i < cache->master_surface->node_count; ++i) {
            ccx_int node = cache->master_surface->node_indices[i];

            if (mortar_find_node(raw, total, node) < 0) {
                raw[total++] = node;
            }
        }
        master_nodes = raw;
        master_count = total;
    }
    cache->mortar_master_count = master_count;
    cache->mortar_master_nodes = master_nodes;
    cache->slave_count = slave_count;
    cache->slave_nodes = slave_nodes;
    cache->mortar_a = (double *)calloc(
        (size_t)slave_count * (size_t)slave_count,
        sizeof(*cache->mortar_a));
    cache->mortar_c = (double *)calloc(
        (size_t)slave_count * (size_t)slave_count,
        sizeof(*cache->mortar_c));
    cache->mortar_b = (double *)calloc(
        (size_t)slave_count * (size_t)master_count,
        sizeof(*cache->mortar_b));
    cache->mortar_d = (double *)calloc((size_t)slave_count,
                                       sizeof(*cache->mortar_d));
    cache->mortar_normal = (double *)calloc(
        (size_t)slave_count * 3, sizeof(*cache->mortar_normal));
    cache->mortar_tangent1 = (double *)calloc(
        (size_t)slave_count * 3, sizeof(*cache->mortar_tangent1));
    cache->mortar_tangent2 = (double *)calloc(
        (size_t)slave_count * 3, sizeof(*cache->mortar_tangent2));
    cache->mortar_gap_offset = (double *)calloc(
        (size_t)slave_count, sizeof(*cache->mortar_gap_offset));
    cache->slave_areas = (double *)calloc((size_t)slave_count,
                                          sizeof(*cache->slave_areas));
    cache->committed = (CcxContactNodeState *)calloc(
        (size_t)slave_count, sizeof(*cache->committed));
    cache->trial = (CcxContactNodeState *)calloc(
        (size_t)slave_count, sizeof(*cache->trial));
    if (cache->mortar_a == NULL || cache->mortar_c == NULL ||
        cache->mortar_b == NULL || cache->mortar_d == NULL ||
        cache->mortar_normal == NULL || cache->mortar_tangent1 == NULL ||
        cache->mortar_tangent2 == NULL || cache->mortar_gap_offset == NULL ||
        cache->slave_areas == NULL || cache->committed == NULL ||
        cache->trial == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配 MORTAR 接触缓存数组失败");
        return error->code;
    }
    for (face_index = 0; face_index < (int)cache->slave_surface->face_count;
         ++face_index) {
        const CcxSurfaceFace *face =
            &cache->slave_surface->faces[face_index];
        ccx_int face_slave_index[8];

        for (i = 0; i < face->node_count; ++i) {
            face_slave_index[i] = mortar_find_node(
                slave_nodes, slave_count, face->node_indices[i]);
            if (face_slave_index[i] < 0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "MORTAR 从面节点索引不一致");
                return error->code;
            }
        }
        status = mortar_build_face(model, cache, face, face_slave_index,
                                   slave_count, master_nodes, master_count,
                                   cache->mortar_b, cache->mortar_d,
                                   cache->mortar_a, cache->mortar_c, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    for (i = 0; i < slave_count; ++i) {
        ccx_int node = slave_nodes[i];
        CcxContactProjection projection;
        const double *xyz = model->nodes[node].xyz;
        double gap0;
        double offset;

        if (contact_project_surface(cache->master_surface, model, NULL, xyz,
                                    &projection, error) != CCX_OK) {
            return error->code;
        }
        for (face_index = 0; face_index < 3; ++face_index) {
            cache->mortar_normal[i * 3 + face_index] =
                projection.normal[face_index];
        }
        mortar_output_basis(projection.normal,
                            &cache->mortar_tangent1[i * 3],
                            &cache->mortar_tangent2[i * 3]);
        gap0 = (xyz[0] - projection.point[0]) * projection.normal[0] +
               (xyz[1] - projection.point[1]) * projection.normal[1] +
               (xyz[2] - projection.point[2]) * projection.normal[2];
        offset = gap0;
        if (cache->pair->clearance_defined) {
            offset = cache->pair->clearance;
        } else if (cache->pair->adjust_mode != 0) {
            int selected;

            if (cache->pair->adjust_mode == 1) {
                selected = (gap0 <= cache->pair->adjust_value) ? 1 : 0;
            } else {
                selected = mortar_node_in_set(
                    model, cache->pair->adjust_nset, node);
            }
            if (selected) {
                offset = 0.0;
            }
        }
        cache->mortar_gap_offset[i] = offset;
        cache->slave_areas[i] = cache->mortar_d[i];
        cache->committed[i].face_index = CCX_INDEX_NONE;
        cache->trial[i].face_index = CCX_INDEX_NONE;
    }
    return CCX_OK;
}

/*
 * 装配单个 MORTAR 接触对的法向/切向接触内力与切线。
 * workspace：接触工作区；cache：MORTAR 接触对缓存；u_global：整体位移；
 * tangent_needed：是否需要切线；force_sink、entry_sink、sink_context：
 * 装配回调及上下文；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存或数值错误返回相应错误码。
 * 法向采用双基投影间隙与高罚/HARD 约束；可选摩擦按增量库仑粘着/滑动
 * 更新，输出接触量按旧程序 AUT 变换转换回标准节点基。
 */
int contact_mortar_assemble_pair(CcxContactWorkspace *workspace,
                                 CcxContactPairCache *cache,
                                 const double *u_global, int tangent_needed,
                                 CcxContactForceSink force_sink,
                                 CcxContactEntrySink entry_sink,
                                 void *sink_context, CcxError *error)
{
    ccx_int slave_count = cache->slave_count;
    ccx_int master_count = cache->mortar_master_count;
    double *tilde = NULL;
    double *delta_vec = NULL;
    double *lambda_n = NULL;
    double *lambda_t = NULL;
    double *normal_gap = NULL;
    double *out_normal = NULL;
    double *out_tangent = NULL;
    double *cmat = NULL;
    double *slip_factor = NULL;
    ccx_int *qlists = NULL;
    ccx_int *klists = NULL;
    int *qcount = NULL;
    int *kcount = NULL;
    unsigned char *active = NULL;
    unsigned char *stick = NULL;
    ccx_int p;
    int status = CCX_OK;

    (void)workspace;
    if (slave_count <= 0 || master_count <= 0) {
        return CCX_OK;
    }
    tilde = (double *)calloc((size_t)slave_count * 3, sizeof(*tilde));
    delta_vec = (double *)calloc((size_t)slave_count * 3,
                                 sizeof(*delta_vec));
    lambda_n = (double *)calloc((size_t)slave_count, sizeof(*lambda_n));
    lambda_t = (double *)calloc((size_t)slave_count * 3,
                                sizeof(*lambda_t));
    normal_gap = (double *)calloc((size_t)slave_count,
                                  sizeof(*normal_gap));
    out_normal = (double *)calloc((size_t)slave_count,
                                  sizeof(*out_normal));
    out_tangent = (double *)calloc((size_t)slave_count * 3,
                                   sizeof(*out_tangent));
    cmat = (double *)calloc((size_t)slave_count * 9, sizeof(*cmat));
    slip_factor = (double *)calloc((size_t)slave_count,
                                   sizeof(*slip_factor));
    qlists = (ccx_int *)malloc((size_t)slave_count * 3 * sizeof(*qlists));
    klists = (ccx_int *)malloc(
        (size_t)slave_count * (size_t)master_count * sizeof(*klists));
    qcount = (int *)calloc((size_t)slave_count, sizeof(*qcount));
    kcount = (int *)calloc((size_t)slave_count, sizeof(*kcount));
    active = (unsigned char *)calloc((size_t)slave_count,
                                     sizeof(*active));
    stick = (unsigned char *)calloc((size_t)slave_count,
                                    sizeof(*stick));
    if (tilde == NULL || delta_vec == NULL || lambda_n == NULL ||
        lambda_t == NULL || normal_gap == NULL || out_normal == NULL ||
        out_tangent == NULL || cmat == NULL || slip_factor == NULL ||
        qlists == NULL ||
        klists == NULL || qcount == NULL || kcount == NULL ||
        active == NULL || stick == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配 MORTAR 接触装配临时数组失败");
        status = error->code;
        goto cleanup;
    }
    /* 计算双基投影位移 tilde_u = A * u_global（三分量独立）。 */
    for (p = 0; p < slave_count; ++p) {
        const double *arow = &cache->mortar_a[(size_t)p *
                                              (size_t)slave_count];
        ccx_int q;

        for (q = 0; q < slave_count; ++q) {
            double coefficient = arow[q];
            ccx_int node;
            int c;

            if (coefficient == 0.0) {
                continue;
            }
            node = cache->slave_nodes[q];
            for (c = 0; c < 3; ++c) {
                tilde[p * 3 + c] +=
                    coefficient * u_global[(size_t)node * 6 + (size_t)c];
            }
        }
    }
    for (p = 0; p < slave_count; ++p) {
        const double *brow = &cache->mortar_b[(size_t)p *
                                              (size_t)master_count];
        double d = cache->mortar_d[p];
        double master_disp[3] = {0.0, 0.0, 0.0};
        double n[3];
        double tangent[3];
        double delta_dot_n;
        double delta_t[3];
        double pressure_scale;
        int c;

        if (!(d > 0.0) || !isfinite(d)) {
            active[p] = 0;
            continue;
        }
        for (ccx_int k = 0; k < master_count; ++k) {
            double coefficient = brow[k];
            ccx_int node;
            int component;

            if (coefficient == 0.0) {
                continue;
            }
            node = cache->mortar_master_nodes[k];
            for (component = 0; component < 3; ++component) {
                master_disp[component] +=
                    (coefficient / d) *
                    u_global[(size_t)node * 6 + (size_t)component];
            }
        }
        for (c = 0; c < 3; ++c) {
            delta_vec[p * 3 + c] = tilde[p * 3 + c] - master_disp[c];
            n[c] = cache->mortar_normal[p * 3 + (size_t)c];
        }
        delta_dot_n = mortar_dot3(&delta_vec[p * 3], n);
        normal_gap[p] = delta_dot_n + cache->mortar_gap_offset[p];
        if (normal_gap[p] <= 1.0e-12) {
            active[p] = 1;
        } else {
            active[p] = 0;
        }
        if (!active[p]) {
            lambda_n[p] = 0.0;
            lambda_t[p * 3] = 0.0;
            lambda_t[p * 3 + 1] = 0.0;
            lambda_t[p * 3 + 2] = 0.0;
            stick[p] = 0;
            continue;
        }
        pressure_scale = cache->normal_stiffness *
                         (cache->slave_stiffness_scale != NULL
                              ? cache->slave_stiffness_scale[p]
                              : 1.0);
        lambda_n[p] = pressure_scale * (-normal_gap[p]);
        for (c = 0; c < 3; ++c) {
            delta_t[c] = delta_vec[p * 3 + c] - delta_dot_n * n[c];
        }
        if (cache->friction_enabled) {
            double kt = cache->friction_stiffness;
            const CcxContactNodeState *committed = &cache->committed[p];
            double trial[3];
            double trial_norm;
            double capacity = cache->friction_coefficient *
                              (lambda_n[p] > 0.0 ? lambda_n[p] : 0.0);

            for (c = 0; c < 3; ++c) {
                double previous_t = committed->active
                                        ? committed->mortar_traction[c]
                                        : 0.0;
                double previous_delta =
                    committed->relative_displacement[c];
                double increment = delta_t[c] - previous_delta;

                trial[c] = previous_t - kt * increment;
            }
            /* 去掉法向数值噪声，确保切向牵引位于切平面内。 */
            for (c = 0; c < 3; ++c) {
                /* 切向增量已投影，这里仅保留既有实现。 */
                (void)tangent;
            }
            trial_norm = sqrt(mortar_dot3(trial, trial));
            if (trial_norm > capacity && trial_norm > 1.0e-30) {
                double factor = capacity / trial_norm;

                for (c = 0; c < 3; ++c) {
                    lambda_t[p * 3 + c] = trial[c] * factor;
                }
                slip_factor[p] = factor;
                stick[p] = 0;
            } else {
                for (c = 0; c < 3; ++c) {
                    lambda_t[p * 3 + c] = trial[c];
                }
                stick[p] = 1;
            }
        } else {
            stick[p] = 1;
        }
    }
    /* 将双基接触量变换为标准节点输出（C * lambda）。 */
    for (p = 0; p < slave_count; ++p) {
        const double *crow = &cache->mortar_c[(size_t)p *
                                              (size_t)slave_count];
        ccx_int q;

        for (q = 0; q < slave_count; ++q) {
            double coefficient = crow[q];
            int c;

            if (coefficient == 0.0) {
                continue;
            }
            out_normal[p] += coefficient * lambda_n[q];
            for (c = 0; c < 3; ++c) {
                out_tangent[p * 3 + c] +=
                    coefficient * lambda_t[q * 3 + (size_t)c];
            }
        }
    }
    /* 更新试验状态并计算输出接触量。 */
    for (p = 0; p < slave_count; ++p) {
        CcxContactNodeState *trial_state = &cache->trial[p];
        const CcxContactNodeState *committed = &cache->committed[p];
        const double *n = &cache->mortar_normal[p * 3];
        const double *t1 = &cache->mortar_tangent1[p * 3];
        const double *t2 = &cache->mortar_tangent2[p * 3];
        double delta_dot_n = 0.0;
        double delta_t[3];
        double local_rel[2] = {0.0, 0.0};
        double local_trac[2] = {0.0, 0.0};
        double out_t_vec[3];
        double d = cache->mortar_d[p];
        int c;

        *trial_state = *committed;
        trial_state->active = (int)active[p];
        trial_state->stick = (int)stick[p];
        for (c = 0; c < 3; ++c) {
            double gap_component;
            double out_component;

            trial_state->normal[c] = n[c];
            trial_state->tangent1[c] = t1[c];
            trial_state->tangent2[c] = t2[c];
            delta_dot_n += delta_vec[p * 3 + c] * n[c];
            out_component = out_tangent[p * 3 + c];
            out_t_vec[c] = out_component;
            gap_component = d * delta_vec[p * 3 + c];
            trial_state->relative_displacement[c] =
                delta_vec[p * 3 + c] -
                (cache->mortar_normal[p * 3] * delta_vec[p * 3] +
                 cache->mortar_normal[p * 3 + 1] *
                     delta_vec[p * 3 + 1] +
                 cache->mortar_normal[p * 3 + 2] *
                     delta_vec[p * 3 + 2]) *
                    cache->mortar_normal[p * 3 + c];
            trial_state->mortar_traction[c] = lambda_t[p * 3 + c];
            (void)gap_component;
        }
        for (c = 0; c < 3; ++c) {
            delta_t[c] = trial_state->relative_displacement[c];
            local_rel[0] += d * delta_vec[p * 3 + c] * t1[c];
            local_rel[1] += d * delta_vec[p * 3 + c] * t2[c];
            local_trac[0] -= out_t_vec[c] * t1[c];
            local_trac[1] -= out_t_vec[c] * t2[c];
        }
        (void)delta_t;
        trial_state->gap = d * delta_dot_n;
        trial_state->pressure = out_normal[p];
        trial_state->local_relative[0] = local_rel[0];
        trial_state->local_relative[1] = local_rel[1];
        trial_state->local_traction[0] = local_trac[0];
        trial_state->local_traction[1] = local_trac[1];
        for (c = 0; c < 3; ++c) {
            trial_state->traction[c] =
                local_trac[0] * t1[c] + local_trac[1] * t2[c];
        }
        trial_state->slave_area = d;
        trial_state->contact_energy =
            (active[p] && lambda_n[p] > 0.0)
                ? 0.5 * d * lambda_n[p] * (-normal_gap[p])
                : 0.0;
        trial_state->slip = committed->slip;
        if (active[p] && cache->friction_enabled && !stick[p]) {
            trial_state->slip += 0.0;
        }
    }
    /* 组装修正后的残差内力：force_sink 接收 -f_contact。 */
    for (p = 0; p < slave_count; ++p) {
        double d = cache->mortar_d[p];
        double n[3];
        double lambda_vec[3];
        const double *arow;
        const double *brow;
        ccx_int q;
        int c;
        int list_count = 0;
        int master_list = 0;

        if (!(d > 0.0)) {
            continue;
        }
        arow = &cache->mortar_a[(size_t)p * (size_t)slave_count];
        brow = &cache->mortar_b[(size_t)p * (size_t)master_count];
        for (c = 0; c < 3; ++c) {
            n[c] = cache->mortar_normal[p * 3 + (size_t)c];
            lambda_vec[c] = lambda_n[p] * n[c] +
                            lambda_t[p * 3 + (size_t)c];
        }
        for (q = 0; q < slave_count; ++q) {
            double coefficient = arow[q];

            if (coefficient == 0.0) {
                continue;
            }
            if (tangent_needed && fabs(coefficient) > 1.0e-30) {
                if (list_count < 3) {
                    qlists[(size_t)p * 3 + (size_t)list_count] = q;
                }
                ++list_count;
            }
            if (coefficient != 0.0) {
                ccx_int node = cache->slave_nodes[q];

                for (c = 0; c < 3; ++c) {
                    double value = -coefficient * d * lambda_vec[c];

                    if (value != 0.0) {
                        force_sink(sink_context,
                                   node * 6 + (ccx_int)c, value);
                    }
                }
            }
        }
        for (q = 0; q < master_count; ++q) {
            double coefficient = brow[q];

            if (coefficient == 0.0) {
                continue;
            }
            if (tangent_needed && fabs(coefficient) > 1.0e-30) {
                klists[(size_t)p * (size_t)master_count +
                       (size_t)master_list] = q;
                ++master_list;
            }
            if (coefficient != 0.0) {
                ccx_int node = cache->mortar_master_nodes[q];

                for (c = 0; c < 3; ++c) {
                    double value = coefficient * lambda_vec[c];

                    if (value != 0.0) {
                        force_sink(sink_context,
                                   node * 6 + (ccx_int)c, value);
                    }
                }
            }
        }
        qcount[p] = (list_count > 3) ? 3 : list_count;
        kcount[p] = master_list;
    }
    if (tangent_needed && entry_sink != NULL) {
        for (p = 0; p < slave_count; ++p) {
            double d = cache->mortar_d[p];
            double n[3];
            double *cp = &cmat[p * 9];
            const double *arow;
            const double *brow;
            int qn = qcount[p];
            int kn = kcount[p];
            int a;
            int b;
            int c;
            int iq;
            int jq;
            int ik;
            int jk;

            if (!(d > 0.0) || !active[p]) {
                continue;
            }
            for (c = 0; c < 3; ++c) {
                n[c] = cache->mortar_normal[p * 3 + (size_t)c];
            }
            {
                double pressure_scale = cache->normal_stiffness *
                                        (cache->slave_stiffness_scale != NULL
                                             ? cache->slave_stiffness_scale[p]
                                             : 1.0);
                double kt = cache->friction_stiffness;
                double trial_norm = 0.0;
                double uvec[3] = {0.0, 0.0, 0.0};

                for (a = 0; a < 3; ++a) {
                    for (b = 0; b < 3; ++b) {
                        cp[a * 3 + b] +=
                            -pressure_scale * n[a] * n[b];
                    }
                }
                if (cache->friction_enabled) {
                    if (stick[p]) {
                        for (a = 0; a < 3; ++a) {
                            for (b = 0; b < 3; ++b) {
                                double pt = (a == b ? 1.0 : 0.0) -
                                            n[a] * n[b];

                                cp[a * 3 + b] += -kt * pt;
                            }
                        }
                    } else {
                        double factor = slip_factor[p];
                        double norm_t = sqrt(mortar_dot3(
                            lambda_t + p * 3, lambda_t + p * 3));
                        double regular = 1.0e-8 * kt;

                        for (c = 0; c < 3; ++c) {
                            uvec[c] = (norm_t > 1.0e-30)
                                          ? lambda_t[p * 3 + c] / norm_t
                                          : 0.0;
                        }
                        trial_norm = norm_t;
                        for (a = 0; a < 3; ++a) {
                            for (b = 0; b < 3; ++b) {
                                double pt = (a == b ? 1.0 : 0.0) -
                                            n[a] * n[b];

                                cp[a * 3 + b] +=
                                    -kt * factor *
                                    (pt - uvec[a] * uvec[b]);
                                cp[a * 3 + b] +=
                                    -regular * uvec[a] * uvec[b];
                                cp[a * 3 + b] +=
                                    -cache->friction_coefficient *
                                    pressure_scale * uvec[a] * n[b];
                            }
                        }
                        (void)trial_norm;
                    }
                }
            }
            arow = &cache->mortar_a[(size_t)p * (size_t)slave_count];
            brow = &cache->mortar_b[(size_t)p * (size_t)master_count];
            {
                const ccx_int *qlist = &qlists[(size_t)p * 3];
                const ccx_int *klist = &klists[(size_t)p *
                                                (size_t)master_count];

                for (iq = 0; iq < qn; ++iq) {
                    ccx_int q = qlist[iq];
                    ccx_int node_q = cache->slave_nodes[q];
                    double coeff_q = arow[q];

                    for (jq = 0; jq < qn; ++jq) {
                        ccx_int r = qlist[jq];
                        ccx_int node_r = cache->slave_nodes[r];
                        double scale = -coeff_q * arow[r] * d;

                        for (a = 0; a < 3; ++a) {
                            for (b = 0; b < 3; ++b) {
                                double value = scale * cp[a * 3 + b];

                                if (value != 0.0) {
                                    entry_sink(sink_context,
                                               node_q * 6 + (ccx_int)a,
                                               node_r * 6 + (ccx_int)b,
                                               value);
                                }
                            }
                        }
                    }
                    for (ik = 0; ik < kn; ++ik) {
                        ccx_int k = klist[ik];
                        ccx_int node_k = cache->mortar_master_nodes[k];
                        double scale = coeff_q * brow[k];

                        for (a = 0; a < 3; ++a) {
                            for (b = 0; b < 3; ++b) {
                                double value = scale * cp[a * 3 + b];

                                if (value != 0.0) {
                                    entry_sink(sink_context,
                                               node_q * 6 + (ccx_int)a,
                                               node_k * 6 + (ccx_int)b,
                                               value);
                                }
                            }
                        }
                    }
                }
                for (ik = 0; ik < kn; ++ik) {
                    ccx_int k = klist[ik];
                    ccx_int node_k = cache->mortar_master_nodes[k];
                    double coeff_k = brow[k];

                    for (jq = 0; jq < qn; ++jq) {
                        ccx_int r = qlist[jq];
                        ccx_int node_r = cache->slave_nodes[r];
                        double scale = coeff_k * arow[r];

                        for (a = 0; a < 3; ++a) {
                            for (b = 0; b < 3; ++b) {
                                double value = scale * cp[a * 3 + b];

                                if (value != 0.0) {
                                    entry_sink(sink_context,
                                               node_k * 6 + (ccx_int)a,
                                               node_r * 6 + (ccx_int)b,
                                               value);
                                }
                            }
                        }
                    }
                    for (jk = 0; jk < kn; ++jk) {
                        ccx_int l = klist[jk];
                        ccx_int node_l = cache->mortar_master_nodes[l];
                        double scale = -coeff_k * brow[l] / d;

                        for (a = 0; a < 3; ++a) {
                            for (b = 0; b < 3; ++b) {
                                double value = scale * cp[a * 3 + b];

                                if (value != 0.0) {
                                    entry_sink(sink_context,
                                               node_k * 6 + (ccx_int)a,
                                               node_l * 6 + (ccx_int)b,
                                               value);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
cleanup:
    free(tilde);
    free(delta_vec);
    free(lambda_n);
    free(lambda_t);
    free(normal_gap);
    free(out_normal);
    free(out_tangent);
    free(cmat);
    free(slip_factor);
    free(qlists);
    free(klists);
    free(qcount);
    free(kcount);
    free(active);
    free(stick);
    return status;
}
