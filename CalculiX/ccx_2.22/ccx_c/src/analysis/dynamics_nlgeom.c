/*
 * 显式动力学三维实体几何非线性：dynamics_nlgeom 源文件。
 * 按旧程序 *DYNAMIC,EXPLICIT 与 *STEP,NLGEOM 组合语义，采用基于集中质量的
 * HHT-α/Newmark 显式预测校正积分、Courant 波速稳定时间步、可选选择性质量
 * 缩放，以及总拉格朗日三维实体几何非线性内力。
 */

#include "dynamics_internal.h"
#include "nlgeom_internal.h"
#include "../elements/solid_face.h"

#define NL_EXP_SAFETY_FACTOR (0.8 / 1.3)

/*
 * 三维实体单元面节点编号表（0 基），与旧程序三维实体面顺序一致。
 */
static const int nl_exp_hex8_faces[6][4] = {
    {3, 2, 1, 0}, {4, 5, 6, 7}, {0, 1, 5, 4},
    {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}
};
static const int nl_exp_hex20_faces[6][8] = {
    {3, 2, 1, 0, 10, 9, 8, 11},
    {4, 5, 6, 7, 12, 13, 14, 15},
    {0, 1, 5, 4, 8, 17, 12, 16},
    {1, 2, 6, 5, 9, 18, 13, 17},
    {2, 3, 7, 6, 10, 19, 14, 18},
    {3, 0, 4, 7, 11, 16, 15, 19}
};
static const int nl_exp_tet4_faces[4][3] = {
    {0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {0, 3, 2}
};
static const int nl_exp_tet10_faces[4][6] = {
    {0, 2, 1, 6, 5, 4}, {0, 1, 3, 4, 8, 7},
    {1, 2, 3, 5, 9, 8}, {0, 3, 2, 7, 9, 6}
};
static const int nl_exp_wedge6_faces[5][4] = {
    {0, 2, 1, -1}, {3, 4, 5, -1}, {0, 1, 4, 3},
    {1, 2, 5, 4}, {2, 0, 3, 5}
};
static const int nl_exp_wedge15_faces[5][8] = {
    {0, 2, 1, 8, 7, 6, -1, -1}, {3, 4, 5, 9, 10, 11, -1, -1},
    {0, 1, 4, 3, 6, 13, 9, 12}, {1, 2, 5, 4, 7, 14, 10, 13},
    {2, 0, 3, 5, 8, 12, 11, 14}
};

/*
 * 显式几何非线性求解上下文。
 * model、spec、system 为只读/共享输入；caches 为每个单元的几何非线性缓存；
 * mass_diag 为自由方程质量对角；mass_entries 为（选择性缩放后的）自由方程
 * 质量矩阵条目；work 数组为各阶段临时向量。
 */
typedef struct NlExplicitContext {
    const CcxModel *model;
    const CcxAnalysisSpec *spec;
    CcxDynamicSystem *system;
    CcxNlElementCache *caches;
    size_t element_count;
    double *mass_diag;
    CcxSolverEntry *mass_entries;
    size_t mass_count;
    size_t mass_capacity;
    int use_sms;
    double rayleigh_alpha;
    double alpha_hht;
    double beta_newmark;
    double gamma_newmark;
    double *global_u;
    double *global_f;
    double *local_u;
    double *local_f;
    ccx_int *global_dof;
} NlExplicitContext;

/*
 * 判断实体单元类型是否属于三维几何非线性显式支持范围。
 * type：单元类型。返回值：支持返回 1，否则返回 0。
 */
int nl_explicit_solid_type_supported(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8R:
    case CCX_ELEMENT_C3D20:
    case CCX_ELEMENT_C3D20R:
    case CCX_ELEMENT_C3D4:
    case CCX_ELEMENT_C3D6:
    case CCX_ELEMENT_C3D10:
    case CCX_ELEMENT_C3D15:
        return 1;
    default:
        return 0;
    }
}

/*
 * 返回三维实体单元旧程序显式算法使用的 Courant 单元折减因子。
 * type：单元类型。返回值：折减因子，未知类型返回 0。
 */
double nl_explicit_element_factor(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_C3D20:
    case CCX_ELEMENT_C3D20R:
    case CCX_ELEMENT_C3D10:
    case CCX_ELEMENT_C3D15:
        return 0.3;
    case CCX_ELEMENT_C3D8R:
        return 0.625;
    case CCX_ELEMENT_C3D8:
        return 0.9;
    case CCX_ELEMENT_C3D4:
    case CCX_ELEMENT_C3D6:
        return 1.0;
    default:
        return 0.0;
    }
}

/*
 * 计算三维实体单元参考体积与旧程序口径最小特征高度。
 * cache：实体单元缓存；volume：输出体积；hmin：输出最小 V*volfac/面积；
 * error：错误对象。返回值：成功返回 CCX_OK，几何求值失败返回错误码。
 */
int nl_explicit_element_hmin(const CcxNlElementCache *cache,
                                    double *volume, double *hmin,
                                    CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double face_shape[8];
    double dr[8];
    double ds[8];
    double total_volume = 0.0;
    double minimum_height = 1.0e30;
    int face_count;
    int face;
    int i;
    int j;
    int status;

    rule = ccx_solid_quadrature(cache->element->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性显式实体单元缺少积分规则");
        return error->code;
    }
    for (i = 0; i < rule->point_count; ++i) {
        status = ccx_solid_shape_evaluate(&cache->solid,
                                          &rule->points[i], &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        total_volume += rule->points[i].weight * shape.jacobian_det;
    }
    if (!(total_volume > 0.0) || !isfinite(total_volume)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "实体单元参考体积非正：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    switch (cache->element->type) {
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8R:
        face_count = 6;
        break;
    case CCX_ELEMENT_C3D20:
    case CCX_ELEMENT_C3D20R:
        face_count = 6;
        break;
    case CCX_ELEMENT_C3D4:
    case CCX_ELEMENT_C3D10:
        face_count = 4;
        break;
    case CCX_ELEMENT_C3D6:
    case CCX_ELEMENT_C3D15:
        face_count = 5;
        break;
    default:
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性显式不支持实体单元类型：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    for (face = 0; face < face_count; ++face) {
        const int *nodes;
        double nops;
        double scale = 1.0;
        double x[8][3];
        double axis_r[3] = {0.0, 0.0, 0.0};
        double axis_s[3] = {0.0, 0.0, 0.0};
        double cross[3];
        double area;
        double r;
        double s;
        double weight;
        int count;

        if (cache->element->type == CCX_ELEMENT_C3D8 ||
            cache->element->type == CCX_ELEMENT_C3D8R) {
            nodes = nl_exp_hex8_faces[face];
            count = 4;
        } else if (cache->element->type == CCX_ELEMENT_C3D20 ||
                   cache->element->type == CCX_ELEMENT_C3D20R) {
            nodes = nl_exp_hex20_faces[face];
            count = 8;
        } else if (cache->element->type == CCX_ELEMENT_C3D4) {
            nodes = nl_exp_tet4_faces[face];
            count = 3;
        } else if (cache->element->type == CCX_ELEMENT_C3D10) {
            nodes = nl_exp_tet10_faces[face];
            count = 6;
        } else if (cache->element->type == CCX_ELEMENT_C3D6) {
            nodes = nl_exp_wedge6_faces[face];
            count = (face < 2) ? 3 : 4;
        } else {
            nodes = nl_exp_wedge15_faces[face];
            count = (face < 2) ? 6 : 8;
        }
        nops = (double)count;
        if (cache->element->type == CCX_ELEMENT_C3D4 ||
            cache->element->type == CCX_ELEMENT_C3D10) {
            scale = 3.0;
        } else if ((cache->element->type == CCX_ELEMENT_C3D6 ||
                    cache->element->type == CCX_ELEMENT_C3D15) && face >= 2) {
            scale = 2.0;
        }
        if (count == 3 || count == 6) {
            r = 1.0 / 3.0;
            s = 1.0 / 3.0;
            weight = 0.5;
        } else {
            r = 0.0;
            s = 0.0;
            weight = 4.0;
        }
        for (i = 0; i < 8; ++i) {
            face_shape[i] = 0.0;
            dr[i] = 0.0;
            ds[i] = 0.0;
        }
        if (!ccx_solid_face_shape(count, r, s, face_shape, dr, ds)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "实体单元面形函数求值失败：%" PRId64,
                          cache->element->id);
            return error->code;
        }
        for (i = 0; i < count; ++i) {
            for (j = 0; j < 3; ++j) {
                x[i][j] = cache->reference_coordinates[nodes[i]][j];
            }
        }
        for (i = 0; i < count; ++i) {
            for (j = 0; j < 3; ++j) {
                axis_r[j] += x[i][j] * dr[i];
                axis_s[j] += x[i][j] * ds[i];
            }
        }
        cross[0] = axis_r[1] * axis_s[2] - axis_r[2] * axis_s[1];
        cross[1] = axis_r[2] * axis_s[0] - axis_r[0] * axis_s[2];
        cross[2] = axis_r[0] * axis_s[1] - axis_r[1] * axis_s[0];
        area = weight *
               sqrt(cross[0] * cross[0] + cross[1] * cross[1] +
                    cross[2] * cross[2]);
        if (!(area > 0.0) || !isfinite(area)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "实体单元面面积非正：%" PRId64,
                          cache->element->id);
            return error->code;
        }
        {
            double height = total_volume * scale / area;

            if (height < minimum_height) {
                minimum_height = height;
            }
        }
        (void)nops;
    }
    if (!(minimum_height > 0.0) || minimum_height > 1.0e30) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "实体单元特征高度无效：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    *volume = total_volume;
    *hmin = minimum_height;
    return CCX_OK;
}

/*
 * 计算 3x3 对称矩阵的最大特征值。
 * matrix：输入对称矩阵。返回值：最大特征值（非法输入返回非有限值）。
 */
static double nl_explicit_max_eigen_3x3(double matrix[3][3])
{
    double a[3][3];
    int i;
    int j;
    int sweep;
    double scale = 0.0;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            a[i][j] = 0.5 * (matrix[i][j] + matrix[j][i]);
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            if (fabs(a[i][j]) > scale) {
                scale = fabs(a[i][j]);
            }
        }
    }
    if (!(scale > 0.0) || !isfinite(scale)) {
        return a[0][0];
    }
    for (sweep = 0; sweep < 50; ++sweep) {
        int p = 0;
        int q = 1;
        double largest = fabs(a[0][1]);
        double app;
        double aqq;
        double apq;
        double theta;
        double c;
        double s;
        int k;

        if (fabs(a[0][2]) > largest) {
            largest = fabs(a[0][2]);
            p = 0;
            q = 2;
        }
        if (fabs(a[1][2]) > largest) {
            largest = fabs(a[1][2]);
            p = 1;
            q = 2;
        }
        if (largest <= 1.0e-15 * scale) {
            break;
        }
        app = a[p][p];
        aqq = a[q][q];
        apq = a[p][q];
        theta = 0.5 * atan2(2.0 * apq, aqq - app);
        c = cos(theta);
        s = sin(theta);
        a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
        a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        for (k = 0; k < 3; ++k) {
            double akp;
            double akq;

            if (k == p || k == q) {
                continue;
            }
            akp = a[k][p];
            akq = a[k][q];
            a[k][p] = c * akp - s * akq;
            a[p][k] = a[k][p];
            a[k][q] = s * akp + c * akq;
            a[q][k] = a[k][q];
        }
    }
    {
        double maximum = a[0][0];

        if (a[1][1] > maximum) {
            maximum = a[1][1];
        }
        if (a[2][2] > maximum) {
            maximum = a[2][2];
        }
        return maximum;
    }
}

/*
 * 按给定波传播方向计算各向异性弹性材料的最大声学相速度。
 * c4：四阶刚度张量；rho：密度；nx、ny、nz：单位方向。
 * 返回值：最大特征值对应的相速度，非正特征值时返回 0。
 */
static double nl_explicit_direction_speed(double c4[3][3][3][3],
                                          double rho,
                                          double nx, double ny, double nz)
{
    double n[3];
    double gamma[3][3];
    double lambda;
    int i;
    int k;
    int j;
    int l;

    n[0] = nx;
    n[1] = ny;
    n[2] = nz;
    for (i = 0; i < 3; ++i) {
        for (k = 0; k < 3; ++k) {
            double value = 0.0;

            for (j = 0; j < 3; ++j) {
                for (l = 0; l < 3; ++l) {
                    value += c4[i][j][k][l] * n[j] * n[l];
                }
            }
            gamma[i][k] = value;
        }
    }
    lambda = nl_explicit_max_eigen_3x3(gamma);
    if (!(lambda > 0.0) || !isfinite(lambda)) {
        return 0.0;
    }
    return sqrt(lambda / rho);
}

/*
 * 计算正交各向异性/各向异性材料最大声学相速度。
 * matrix：6x6 Voigt 刚度矩阵（工程剪应变约定）；rho：密度。
 * 返回值：采样方向上的最大相速度，非法输入返回 0。
 */
static double nl_explicit_anisotropic_wave_speed(const double matrix[36],
                                                 double rho)
{
    static const int voigt[3][3] = {
        {0, 3, 4}, {3, 1, 5}, {4, 5, 2}
    };
    static const double axes[6][3] = {
        {1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0}, {0.0, -1.0, 0.0},
        {0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}
    };
    double c4[3][3][3][3];
    double best = 0.0;
    double best_theta = 0.0;
    double best_phi = 0.0;
    int i;
    int j;
    int k;
    int l;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            for (k = 0; k < 3; ++k) {
                for (l = 0; l < 3; ++l) {
                    c4[i][j][k][l] =
                        matrix[voigt[i][j] * 6 + voigt[k][l]];
                }
            }
        }
    }
    for (i = 0; i < 6; ++i) {
        double speed = nl_explicit_direction_speed(
            c4, rho, axes[i][0], axes[i][1], axes[i][2]);

        if (speed > best) {
            best = speed;
        }
    }
    for (j = 0; j < 16; ++j) {
        double theta = 2.0 * CCX_NL_PI * (double)j / 16.0;

        for (k = 0; k <= 8; ++k) {
            double phi = CCX_NL_PI * (double)k / 8.0;
            double nx = cos(theta) * sin(phi);
            double ny = sin(theta) * sin(phi);
            double nz = cos(phi);
            double speed = nl_explicit_direction_speed(c4, rho, nx, ny, nz);

            if (speed > best) {
                best = speed;
                best_theta = theta;
                best_phi = phi;
            }
        }
    }
    if (best > 0.0) {
        double step = 0.1;
        int iteration;

        for (iteration = 0; iteration < 30; ++iteration) {
            int improved = 0;
            int dir;

            for (dir = 0; dir < 4; ++dir) {
                double theta = best_theta;
                double phi = best_phi;
                double nx;
                double ny;
                double nz;
                double speed;

                if (dir == 0) {
                    theta += step;
                } else if (dir == 1) {
                    theta -= step;
                } else if (dir == 2) {
                    phi += step;
                } else {
                    phi -= step;
                }
                if (phi < 0.0) {
                    phi = 0.0;
                } else if (phi > CCX_NL_PI) {
                    phi = CCX_NL_PI;
                }
                nx = cos(theta) * sin(phi);
                ny = sin(theta) * sin(phi);
                nz = cos(phi);
                speed = nl_explicit_direction_speed(c4, rho, nx, ny, nz);
                if (speed > best) {
                    best = speed;
                    best_theta = theta;
                    best_phi = phi;
                    improved = 1;
                }
            }
            if (!improved) {
                step *= 0.5;
                if (step < 1.0e-9) {
                    break;
                }
            }
        }
    }
    return best;
}

/*
 * 计算材料参考构型最大弹性波速。
 * material：已解析材料；speed：输出波速；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或弹性/密度无效返回相应错误码。
 */
int nl_explicit_material_wave_speed(const CcxMaterial *material,
                                           double *speed, CcxError *error)
{
    double rho;

    if (material == NULL || speed == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料波速计算输入为空");
        return error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "几何非线性显式需要线弹性材料：%s", material->name);
        return error->code;
    }
    if (!material->density_defined || !(material->density > 0.0) ||
        !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "几何非线性显式需要正的 *DENSITY：%s",
                      material->name);
        return error->code;
    }
    rho = material->density;
    if (!ccx_material_is_anisotropic_elastic(material)) {
        double nu = material->poisson;
        double factor = (1.0 + nu) * (1.0 - 2.0 * nu);
        double value;

        if (!(factor > 0.0) || !(material->young > 0.0) ||
            !isfinite(material->young) || !isfinite(nu)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "各向同性弹性常数无效：%s", material->name);
            return error->code;
        }
        value = material->young * (1.0 - nu) / (factor * rho);
        if (!(value > 0.0) || !isfinite(value)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "各向同性材料波速无效：%s", material->name);
            return error->code;
        }
        *speed = sqrt(value);
        return CCX_OK;
    }
    {
        double value = nl_explicit_anisotropic_wave_speed(
            material->elastic_matrix, rho);

        if (!(value > 0.0) || !isfinite(value)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "各向异性材料波速无效：%s", material->name);
            return error->code;
        }
        *speed = value;
    }
    return CCX_OK;
}

/*
 * 校验三维实体几何非线性显式动力组合的支持范围。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：合法返回 CCX_OK；未支持组合返回相应错误码与明确消息。
 */
int dyn_validate_nlgeom_explicit(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 CcxError *error)
{
    size_t element_index;

    if (!spec->dynamic_explicit) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "隐式动力学暂不支持 NLGEOM（仅 *DYNAMIC,EXPLICIT 支持）");
        return error->code;
    }
    if (spec->rayleigh_beta != 0.0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性显式动力只支持质量比例 Rayleigh 阻尼 "
                      "(*DAMPING,ALPHA)，要求 BETA=0");
        return error->code;
    }
    if (model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性显式动力不支持 *TIE 绑定");
        return error->code;
    }
    if (model->contact_pair_count > 0) {
        ccx_int contact_index;
        int supported = 1;

        for (contact_index = 0; contact_index < model->contact_pair_count;
             ++contact_index) {
            int type = model->contact_pairs[contact_index].type;

            if (type != 1 && type != 2 && type != 3) {
                supported = 0;
                break;
            }
        }
        if (!supported) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "几何非线性显式动力接触类型不受支持");
            return error->code;
        }
    }
    if (model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何非线性显式动力不支持 *RIGID BODY、*COUPLING、"
                      "*DISTRIBUTING 或 *PRE-TENSION SECTION");
        return error->code;
    }
    {
        size_t dload_index;

        for (dload_index = 0; dload_index < (size_t)model->dload_count;
             ++dload_index) {
            const CcxDistributedLoad *dload = &model->dloads[dload_index];

            if (dload->kind != CCX_DLOAD_PRESSURE ||
                dload->pressure_node_index >= 0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "几何非线性显式动力仅支持 *DLOAD 实体面压力"
                              "（不支持重力、离心、NEWTON 或其他分布载荷）");
                return error->code;
            }
        }
    }
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "几何非线性显式单元类型无效：%" PRId64,
                          element->id);
            return error->code;
        }
        if (info->category != CCX_CATEGORY_SOLID ||
            !nl_explicit_solid_type_supported(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "几何非线性显式动力仅支持三维实体单元 "
                          "C3D8/C3D8R/C3D20/C3D20R/C3D4/C3D6/C3D10/C3D15，"
                          "不支持单元：%" PRId64, element->id);
            return error->code;
        }
    }
    if (model->element_count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "几何非线性显式动力模型没有实体单元");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 建立显式几何非线性单元缓存与旧程序口径集中质量矩阵。
 * context：求解上下文；step：输出选定时间步；critical：输出安全稳定步；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 质量矩阵按旧程序显式规则对 20/10/15 节点单元区分角点与中节点缩放；
 * 若第三字段质量缩放目标激活，按旧程序选择性质量缩放公式叠加稠密质量
 * 耦合矩阵并用 SPOOLES 求解质量方程。
 */
static int nl_explicit_prepare(NlExplicitContext *context, double *step,
                               double *critical, CcxError *error)
{
    CcxDynamicSystem *system = context->system;
    const CcxModel *model = context->model;
    const CcxAnalysisSpec *spec = context->spec;
    double *local_mass = NULL;
    double *local_lump = NULL;
    double *local_matrix = NULL;
    double *crit = NULL;
    double *beta = NULL;
    size_t matrix_size = (size_t)CCX_MAX_ELEMENT_DOFS *
                         (size_t)CCX_MAX_ELEMENT_DOFS;
    size_t element_count = context->element_count;
    double alpha = context->alpha_hht;
    double aa;
    double critom;
    double dtvol_raw = 1.0e30;
    double target = 0.0;
    double safefac = NL_EXP_SAFETY_FACTOR;
    double period = spec->dynamic_time_period;
    double tmax_abs = period;
    double dtvol;
    int use_scaling = 0;
    size_t element_index;
    int status = CCX_OK;

    local_mass = (double *)malloc(matrix_size * sizeof(*local_mass));
    local_lump = (double *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                  sizeof(*local_lump));
    local_matrix = (double *)malloc(matrix_size * sizeof(*local_matrix));
    crit = (double *)calloc(element_count > 0 ? element_count : 1,
                            sizeof(*crit));
    beta = (double *)calloc(element_count > 0 ? element_count : 1,
                            sizeof(*beta));
    if (local_mass == NULL || local_lump == NULL || local_matrix == NULL ||
        crit == NULL || beta == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配几何非线性显式质量数组失败");
        status = error->code;
        goto cleanup;
    }
    aa = 1.0 - alpha * (1.0 + alpha * (2.0 + alpha));
    critom = 0.98 * sqrt(-aa * (-4.0)) / aa;
    if (spec->dynamic_direct) {
        target = spec->dynamic_initial_increment;
        if (target > 0.0) {
            tmax_abs = target;
        }
    } else if (spec->dynamic_min_increment > 0.0) {
        target = spec->dynamic_min_increment;
    }
    if (spec->dynamic_max_increment > 0.0 && !spec->dynamic_direct) {
        tmax_abs = spec->dynamic_max_increment;
        if (tmax_abs > period) {
            tmax_abs = period;
        }
    }
    for (element_index = 0; element_index < element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxNlElementCache *cache = &context->caches[element_index];
        double volume = 0.0;
        double hmin = 0.0;
        double wavespeed = 0.0;
        double elemfac;

        if (element->removed) {
            crit[element_index] = 1.0e30;
            continue;
        }
        status = nl_explicit_material_wave_speed(cache->material,
                                                 &wavespeed, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = nl_explicit_element_hmin(cache, &volume, &hmin, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        elemfac = nl_explicit_element_factor(element->type);
        crit[element_index] = critom * hmin * elemfac / (2.0 * wavespeed);
        if (crit[element_index] < dtvol_raw) {
            dtvol_raw = crit[element_index];
        }
        (void)volume;
    }
    if (!(dtvol_raw > 0.0) || !isfinite(dtvol_raw)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "几何非线性显式稳定时间步无效");
        status = error->code;
        goto cleanup;
    }
    if (target > 0.0 && dtvol_raw < target / safefac) {
        double target_raw = target / safefac;

        use_scaling = 1;
        for (element_index = 0; element_index < element_count;
             ++element_index) {
            if (crit[element_index] > 0.0 &&
                crit[element_index] < target_raw) {
                double ratio = target_raw / crit[element_index];

                beta[element_index] = ratio * ratio - 1.0;
            }
        }
    }
    dtvol = dtvol_raw * safefac;
    if (dtvol > tmax_abs) {
        *step = tmax_abs;
    } else if (dtvol < target) {
        *step = target;
    } else {
        *step = dtvol;
    }
    if (!(*step > 0.0) || !isfinite(*step)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "几何非线性显式选定时间步无效");
        status = error->code;
        goto cleanup;
    }
    if (period > 0.0 && *step > period) {
        *step = period;
    }
    *critical = dtvol;
    context->use_sms = use_scaling;
    context->mass_diag = (double *)calloc(
        system->free_count > 0 ? (size_t)system->free_count : 1,
        sizeof(*context->mass_diag));
    if (context->mass_diag == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配几何非线性显式质量对角数组失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxNlElementCache *cache = &context->caches[element_index];
        int node_count = element->node_count;
        int local_count = node_count * 3;
        int nopev;
        double summass = 0.0;
        double sume = 0.0;
        double summ = 0.0;
        double factore = 1.0;
        double factorm = 1.0;
        int i;
        int j;
        int c;

        if (element->removed) {
            continue;
        }
        status = ccx_solid_mass_explicit(&cache->solid, cache->material,
                                         local_mass, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (i = 0; i < local_count; ++i) {
            local_lump[i] = 0.0;
        }
        for (i = 0; i < node_count; ++i) {
            for (j = 0; j < node_count; ++j) {
                summass += local_mass[(size_t)(i * 3) *
                                          (size_t)local_count +
                                      (size_t)(j * 3)];
            }
        }
        switch (element->type) {
        case CCX_ELEMENT_C3D20:
        case CCX_ELEMENT_C3D20R:
            nopev = 8;
            break;
        case CCX_ELEMENT_C3D10:
            nopev = 4;
            break;
        case CCX_ELEMENT_C3D15:
            nopev = 6;
            break;
        case CCX_ELEMENT_C3D6:
            nopev = 6;
            break;
        case CCX_ELEMENT_C3D4:
            nopev = 4;
            break;
        default:
            nopev = node_count;
            break;
        }
        for (i = 0; i < node_count; ++i) {
            double diagonal =
                local_mass[(size_t)(i * 3) * (size_t)local_count +
                           (size_t)(i * 3)];

            if (i < nopev) {
                sume += diagonal;
            } else {
                summ += diagonal;
            }
        }
        if (node_count == 20) {
            double alp = 0.2917;

            factore = summass * alp / (1.0 + alp) / sume;
            factorm = summass / (1.0 + alp) / summ;
        } else if (node_count == 10) {
            double alp = 0.1203;

            factore = summass * alp / (1.0 + alp) / sume;
            factorm = summass / (1.0 + alp) / summ;
        } else if (node_count == 15) {
            double alp = 0.2141;

            factore = summass * alp / (1.0 + alp) / sume;
            factorm = summass / (1.0 + alp) / summ;
        } else {
            factore = summass / sume;
            factorm = factore;
        }
        for (i = 0; i < node_count; ++i) {
            double diagonal =
                local_mass[(size_t)(i * 3) * (size_t)local_count +
                           (size_t)(i * 3)];
            double factor = (i < nopev) ? factore : factorm;
            double mass = diagonal * factor;

            if (!(mass > 0.0) || !isfinite(mass)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "显式集中质量非正：%" PRId64, element->id);
                status = error->code;
                goto cleanup;
            }
            for (c = 0; c < 3; ++c) {
                local_lump[i * 3 + c] = mass;
            }
        }
        memset(local_matrix, 0,
               (size_t)local_count * (size_t)local_count *
                   sizeof(*local_matrix));
        for (i = 0; i < local_count; ++i) {
            local_matrix[(size_t)i * (size_t)local_count + (size_t)i] =
                local_lump[i];
        }
        if (use_scaling && beta[element_index] > 0.0) {
            double smfactor = beta[element_index] * summass /
                              ((double)(node_count - 1) *
                               (double)node_count);

            for (i = 0; i < local_count; ++i) {
                local_matrix[(size_t)i * (size_t)local_count + (size_t)i] +=
                    (double)(node_count - 1) * smfactor;
            }
            for (i = 0; i < node_count; ++i) {
                for (j = i + 1; j < node_count; ++j) {
                    for (c = 0; c < 3; ++c) {
                        size_t row = (size_t)(i * 3 + c);
                        size_t col = (size_t)(j * 3 + c);

                        local_matrix[row * (size_t)local_count + col] -=
                            smfactor;
                        local_matrix[col * (size_t)local_count + row] -=
                            smfactor;
                    }
                }
            }
        }
        dyn_element_global_dofs(element, context->global_dof);
        status = dyn_assemble_element_matrix(
            local_matrix, local_count, context->global_dof, system,
            &context->mass_entries, &context->mass_count,
            &context->mass_capacity, context->mass_diag, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    if (!use_scaling) {
        free(context->mass_entries);
        context->mass_entries = NULL;
        context->mass_count = 0;
        context->mass_capacity = 0;
    }
    for (element_index = 0; element_index < (size_t)system->free_count;
         ++element_index) {
        if (!(context->mass_diag[element_index] > 0.0) ||
            !isfinite(context->mass_diag[element_index])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "显式动力自由度缺少正集中质量");
            status = error->code;
            goto cleanup;
        }
    }
cleanup:
    free(beta);
    free(crit);
    free(local_matrix);
    free(local_lump);
    free(local_mass);
    return status;
}

/*
 * 求解显式质量方程 M*a = rhs。
 * context：求解上下文；rhs：右端向量；acceleration：输出加速度；error：
 * 错误对象。返回值：成功返回 CCX_OK，求解失败返回相应错误码。
 */
static int nl_explicit_solve_mass(const NlExplicitContext *context,
                                  const double *rhs, double *acceleration,
                                  CcxError *error)
{
    if (context->use_sms) {
        CcxSolverInfo info;

        memset(&info, 0, sizeof(info));
        return ccx_solver_spooles_solve(
            context->system->free_count, context->mass_entries,
            context->mass_count, rhs, acceleration, &info, error);
    }
    {
        ccx_int i;
        ccx_int count = context->system->free_count;

        for (i = 0; i < count; ++i) {
            acceleration[i] = rhs[i] / context->mass_diag[i];
        }
    }
    return CCX_OK;
}

/*
 * 计算当前自由方程位移下的三维实体几何非线性内力。
 * context：求解上下文；u_free：自由方程位移；f_free：输出自由方程内力；
 * step_time：当前分析步时间；error：错误对象。
 * 返回值：成功返回 CCX_OK，单元内力或几何求值失败返回相应错误码。
 */
static int nl_explicit_internal_force(NlExplicitContext *context,
                                      const double *u_free, double *f_free,
                                      double step_time, CcxError *error)
{
    CcxDynamicSystem *system = context->system;
    size_t element_index;
    ccx_int g;
    int status;

    dyn_expand_free_vector(system, u_free, context->global_u);
    memset(context->global_f, 0,
           (size_t)system->global_dof_count * sizeof(*context->global_f));
    for (element_index = 0; element_index < context->element_count;
         ++element_index) {
        const CcxElement *element = &context->model->elements[element_index];
        const CcxNlElementCache *cache = &context->caches[element_index];
        int node_count = element->node_count;
        int local_count = node_count * 3;
        int a;
        int c;

        if (element->removed) {
            continue;
        }
        for (a = 0; a < node_count; ++a) {
            ccx_int node = element->node_index[a];

            for (c = 0; c < 3; ++c) {
                context->local_u[a * 3 + c] =
                    context->global_u[node * 6 + (size_t)c];
            }
        }
        status = nl_solid_internal(
            cache, context->local_u, context->local_f, NULL, NULL, NULL,
            NULL, NULL, NULL, NULL, 0.0, step_time, error);
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < node_count; ++a) {
            ccx_int node = element->node_index[a];

            for (c = 0; c < 3; ++c) {
                context->global_f[node * 6 + (size_t)c] +=
                    context->local_f[a * 3 + c];
            }
        }
        (void)local_count;
    }
    memset(f_free, 0,
           (size_t)system->free_count * sizeof(*f_free));
    for (g = 0; g < system->global_dof_count; ++g) {
        double value = context->global_f[g];

        if (value == 0.0) {
            continue;
        }
        if (system->free_index[g] != CCX_INDEX_NONE) {
            f_free[system->free_index[g]] += value;
        } else if (system->expansions[g].count > 0) {
            const CcxDofExpansion *expansion = &system->expansions[g];
            int k;

            for (k = 0; k < expansion->count; ++k) {
                f_free[expansion->terms[k].index] +=
                    expansion->terms[k].coefficient * value;
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算当前位移与时间下的外载荷向量，包含随动面压力修正。
 * context：求解上下文；u_free：当前自由方程位移；time：分析步时间；
 * f_out：输出自由方程外载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，载荷或几何求值失败返回相应错误码。
 * CLOAD 与参考构型载荷由预装配载荷组按振幅缩放；实体面压力在参考载荷
 * 基础上替换为按当前构型计算的随动压力载荷，使几何非线性显式路径与旧
 * 程序在每次增量按当前预测构型计算面压力的语义一致。
 */
static int nl_explicit_external_force(NlExplicitContext *context,
                                      const double *u_free, double time,
                                      double *f_out, CcxError *error)
{
    const CcxModel *model = context->model;
    CcxDynamicSystem *system = context->system;
    double *reference_load = NULL;
    double *follower_load = NULL;
    size_t dload_index;
    int status = CCX_OK;
    ccx_int free_count = system->free_count;

    dyn_evaluate_load_vector(model, &system->loads, time, free_count,
                             system->global_dof_count, f_out, NULL);
    if (model->dload_count <= 0) {
        return CCX_OK;
    }
    reference_load = (double *)calloc((size_t)CCX_MAX_ELEMENT_DOFS,
                                      sizeof(*reference_load));
    follower_load = (double *)calloc((size_t)CCX_MAX_ELEMENT_DOFS,
                                     sizeof(*follower_load));
    if (reference_load == NULL || follower_load == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配随动压力载荷工作数组失败");
        free(reference_load);
        free(follower_load);
        return error->code;
    }
    if (u_free != NULL) {
        dyn_expand_free_vector(system, u_free, context->global_u);
    } else {
        memset(context->global_u, 0,
               (size_t)system->global_dof_count *
                   sizeof(*context->global_u));
    }
    for (dload_index = 0; dload_index < (size_t)model->dload_count;
         ++dload_index) {
        const CcxDistributedLoad *dload = &model->dloads[dload_index];
        const CcxElement *element = &model->elements[dload->element_index];
        const CcxNlElementCache *cache =
            &context->caches[dload->element_index];
        const CcxElementTypeInfo *info = cache->info;
        int local_count = element->node_count * info->dof_per_node;
        double factor;
        int a;
        int c;
        int p;

        if (dload->kind != CCX_DLOAD_PRESSURE) {
            continue;
        }
        factor = 1.0;
        if (dload->amplitude_index >= 0) {
            factor = ccx_model_amplitude_value_time(
                model, dload->amplitude_index, time,
                system->loads.total_time_offset);
        }
        if (factor == 0.0) {
            continue;
        }
        status = ccx_solid_pressure_load(&cache->solid, dload->face,
                                         dload->magnitude, reference_load,
                                         error);
        if (status != CCX_OK) {
            break;
        }
        for (a = 0; a < element->node_count; ++a) {
            ccx_int node = element->node_index[a];

            for (c = 0; c < 3; ++c) {
                context->local_u[a * 3 + c] =
                    context->global_u[node * 6 + (size_t)c];
            }
        }
        status = ccx_solid_pressure_load_follower(
            &cache->solid, context->local_u, dload->face, dload->magnitude,
            follower_load, NULL, 0, error);
        if (status != CCX_OK) {
            break;
        }
        dyn_element_global_dofs(element, context->global_dof);
        for (p = 0; p < local_count; ++p) {
            double delta = factor *
                           (follower_load[p] - reference_load[p]);
            ccx_int g = context->global_dof[p];

            if (delta == 0.0) {
                continue;
            }
            if (system->free_index[g] != CCX_INDEX_NONE) {
                f_out[system->free_index[g]] += delta;
            } else if (system->expansions[g].count > 0) {
                const CcxDofExpansion *expansion = &system->expansions[g];
                int k;

                for (k = 0; k < expansion->count; ++k) {
                    f_out[expansion->terms[k].index] +=
                        expansion->terms[k].coefficient * delta;
                }
            }
        }
    }
    free(follower_load);
    free(reference_load);
    return status;
}

/*
 * 执行显式几何非线性三维实体动力分析步。
 * model：模型；spec：分析请求；system：动力系统；result：结果；u_free、
 * v_free、a_free：初始自由方程位移、速度和加速度；time_period：分析步
 * 总时间；stride：快照间隔；store_energy：是否保存能量；error：错误对象。
 * 返回值：成功返回 CCX_OK，求解或输入失败返回相应错误码。
 */
int dyn_run_explicit_nlgeom(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            CcxDynamicSystem *system,
                            CcxStaticResult *result, double *u_free,
                            double *v_free, double *a_free,
                            double time_period, ccx_int stride,
                            int store_energy, CcxError *error)
{
    NlExplicitContext context;
    double *f_ext_new = NULL;
    double *f_int_new = NULL;
    double *f_int_pred = NULL;
    double *u_pred = NULL;
    double *v_pred = NULL;
    double *a_new = NULL;
    double *rhs = NULL;
    double *cv_old = NULL;
    double *cv_pred = NULL;
    double *f_ext_old = NULL;
    double *f_int_old = NULL;
    double step = 0.0;
    double critical = 0.0;
    double time = 0.0;
    double min_time_step = 0.0;
    double max_time_step = 0.0;
    double alpha_damp = spec->rayleigh_alpha;
    ccx_int increment = 0;
    ccx_int max_increments = spec->step_max_increments > 0
                                 ? spec->step_max_increments
                                 : 1000000;
    ccx_int free_count = system->free_count;
    ccx_int i;
    size_t element_index;
    int status = CCX_OK;

    memset(&context, 0, sizeof(context));
    context.model = model;
    context.spec = spec;
    context.system = system;
    context.element_count = (size_t)model->element_count;
    context.rayleigh_alpha = alpha_damp;
    context.alpha_hht = spec->dynamic_alpha;
    context.beta_newmark =
        0.25 * (1.0 - context.alpha_hht) * (1.0 - context.alpha_hht);
    context.gamma_newmark = 0.5 - context.alpha_hht;
    context.caches = (CcxNlElementCache *)calloc(
        context.element_count > 0 ? context.element_count : 1,
        sizeof(*context.caches));
    context.global_u = (double *)calloc(
        (size_t)(system->global_dof_count > 0 ? system->global_dof_count : 1),
        sizeof(*context.global_u));
    context.global_f = (double *)calloc(
        (size_t)(system->global_dof_count > 0 ? system->global_dof_count : 1),
        sizeof(*context.global_f));
    context.local_u = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context.local_u));
    context.local_f = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context.local_f));
    context.global_dof = (ccx_int *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context.global_dof));
    if (context.caches == NULL || context.global_u == NULL ||
        context.global_f == NULL || context.local_u == NULL ||
        context.local_f == NULL || context.global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配几何非线性显式上下文数组失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < context.element_count;
         ++element_index) {
        if (model->elements[element_index].removed) {
            continue;
        }
        status = nl_build_element_cache(model, (ccx_int)element_index,
                                        &context.caches[element_index],
                                        error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        context.caches[element_index].small_strain = 0;
    }
    status = nl_explicit_prepare(&context, &step, &critical, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    result->dynamic_critical_time_step = critical;
    f_ext_new = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                 sizeof(*f_ext_new));
    f_int_new = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                 sizeof(*f_int_new));
    f_int_pred = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                  sizeof(*f_int_pred));
    u_pred = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                              sizeof(*u_pred));
    v_pred = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                              sizeof(*v_pred));
    a_new = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                             sizeof(*a_new));
    rhs = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                           sizeof(*rhs));
    cv_old = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                              sizeof(*cv_old));
    cv_pred = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                               sizeof(*cv_pred));
    f_ext_old = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                 sizeof(*f_ext_old));
    f_int_old = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                 sizeof(*f_int_old));
    if (f_ext_new == NULL || f_int_new == NULL || f_int_pred == NULL ||
        u_pred == NULL || v_pred == NULL || a_new == NULL || rhs == NULL ||
        cv_old == NULL || cv_pred == NULL || f_ext_old == NULL ||
        f_int_old == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配几何非线性显式时间步数组失败");
        status = error->code;
        goto cleanup;
    }
    /* 初始加速度：旧程序在 t=0 仅由外力减内力求解质量方程，不含阻尼项。 */
    status = nl_explicit_external_force(&context, u_free, 0.0, f_ext_old,
                                        error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = nl_explicit_internal_force(&context, u_free, f_int_old, 0.0,
                                        error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (i = 0; i < free_count; ++i) {
        rhs[i] = f_ext_old[i] - f_int_old[i];
    }
    status = nl_explicit_solve_mass(&context, rhs, a_free, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    while (time < time_period - 1.0e-12 * time_period) {
        double h = step;
        double remaining = time_period - time;
        double time_new;
        double beta = context.beta_newmark;
        double gamma = context.gamma_newmark;
        double alpha = context.alpha_hht;

        if (h > remaining) {
            h = remaining;
        }
        if (!(h > 0.0)) {
            break;
        }
        if (increment >= max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "几何非线性显式动力学达到 *STEP,INC 增量上限");
            status = error->code;
            goto cleanup;
        }
        time_new = time + h;
        if (h < min_time_step || increment == 0) {
            min_time_step = h;
        }
        if (h > max_time_step) {
            max_time_step = h;
        }
        for (i = 0; i < free_count; ++i) {
            u_pred[i] = u_free[i] + h * v_free[i] +
                        0.5 * (1.0 - 2.0 * beta) * h * h * a_free[i];
            v_pred[i] = v_free[i] + (1.0 - gamma) * h * a_free[i];
        }
        status = nl_explicit_external_force(&context, u_pred, time_new,
                                            f_ext_new, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = nl_explicit_internal_force(&context, u_pred, f_int_pred,
                                            time_new, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (alpha_damp != 0.0) {
            for (i = 0; i < free_count; ++i) {
                cv_pred[i] = alpha_damp * context.mass_diag[i] * v_pred[i];
            }
        } else {
            memset(cv_pred, 0,
                   (size_t)free_count * sizeof(*cv_pred));
        }
        for (i = 0; i < free_count; ++i) {
            double value =
                (1.0 + alpha) * (f_ext_new[i] - f_int_pred[i]) -
                alpha * (f_ext_old[i] - f_int_old[i]);

            if (alpha_damp != 0.0) {
                value -= (1.0 + alpha) * cv_pred[i] - alpha * cv_old[i];
            }
            rhs[i] = value;
        }
        status = nl_explicit_solve_mass(&context, rhs, a_new, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (i = 0; i < free_count; ++i) {
            u_free[i] = u_pred[i] + beta * h * h * a_new[i];
            v_free[i] = v_pred[i] + gamma * h * a_new[i];
            a_free[i] = a_new[i];
        }
        memcpy(f_ext_old, f_ext_new,
               (size_t)free_count * sizeof(*f_ext_old));
        memcpy(cv_old, cv_pred, (size_t)free_count * sizeof(*cv_old));
        status = nl_explicit_internal_force(&context, u_free, f_int_new,
                                            time_new, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        memcpy(f_int_old, f_int_new,
               (size_t)free_count * sizeof(*f_int_old));
        time = time_new;
        if (remaining <= h) {
            time = time_period;
        }
        ++increment;
        if ((stride > 0 && (increment % stride) == 0) ||
            time >= time_period - 1.0e-12 * time_period) {
            status = dyn_store_snapshot(model, system, result, u_free,
                                        v_free, a_free, time, increment,
                                        store_energy, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    result->dynamic_increment_count = increment;
    result->dynamic_min_time_step = min_time_step;
    result->dynamic_max_time_step = max_time_step;
    status = CCX_OK;

cleanup:
    if (context.caches != NULL) {
        for (element_index = 0; element_index < context.element_count;
             ++element_index) {
            free(context.caches[element_index].local_stiffness);
        }
        free(context.caches);
    }
    free(context.mass_diag);
    free(context.mass_entries);
    free(context.global_u);
    free(context.global_f);
    free(context.local_u);
    free(context.local_f);
    free(context.global_dof);
    free(f_int_old);
    free(f_ext_old);
    free(cv_pred);
    free(cv_old);
    free(rhs);
    free(a_new);
    free(v_pred);
    free(u_pred);
    free(f_int_pred);
    free(f_int_new);
    free(f_ext_new);
    return status;
}
