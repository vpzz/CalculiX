#include "material.h"

#include <math.h>
#include <string.h>

/*
 * 判断材料是否定义了各向异性、正交各向异性或工程常数线弹性。
 * material：材料对象。
 * 返回值：各向异性、正交各向异性或工程常数线弹性返回 1，否则返回 0。
 */
int ccx_material_is_anisotropic_elastic(const CcxMaterial *material)
{
    return material != NULL &&
           material->elastic_type != CCX_ELASTIC_ISOTROPIC;
}

/*
 * 校验 6x6 线弹性刚度矩阵（行主序）为对称正定矩阵。
 * matrix：36 个 double 的刚度矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，含非有限数、不对称或非正定返回相应错误码。
 * 对称性按相对容差 1e-12 检查；正定性用 Cholesky 分解检查，主元阈值取
 * 矩阵最大对角元的 1e-12 倍，避免舍入误差把奇异边界误判为正定。
 */
int ccx_elastic_matrix_validate(const double matrix[36], CcxError *error)
{
    double lower[6][6];
    double scale = 0.0;
    double tolerance;
    double sum;
    int i;
    int j;
    int k;

    if (matrix == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "线弹性刚度矩阵输入为空");
        return error->code;
    }
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            if (!isfinite(matrix[i * 6 + j])) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "线弹性刚度矩阵包含非有限数");
                return error->code;
            }
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            double a = matrix[i * 6 + j];
            double b = matrix[j * 6 + i];
            double magnitude = fmax(1.0, fmax(fabs(a), fabs(b)));
            if (fabs(a - b) > 1.0e-12 * magnitude) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "线弹性刚度矩阵必须对称：分量 (%d,%d) 与 (%d,%d)",
                              i + 1, j + 1, j + 1, i + 1);
                return error->code;
            }
        }
    }
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(matrix[i * 6 + i]));
    }
    if (!(scale > 0.0) || !isfinite(scale)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "线弹性刚度矩阵对角元必须为正");
        return error->code;
    }
    tolerance = 1.0e-12 * scale;
    memset(lower, 0, sizeof(lower));
    for (i = 0; i < 6; ++i) {
        for (j = 0; j <= i; ++j) {
            sum = matrix[i * 6 + j];
            for (k = 0; k < j; ++k) {
                sum -= lower[i][k] * lower[j][k];
            }
            if (i == j) {
                if (!(sum > tolerance)) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "线弹性刚度矩阵必须正定：第 %d 阶主元非正",
                                  i + 1);
                    return error->code;
                }
                lower[i][i] = sqrt(sum);
            } else {
                lower[i][j] = sum / lower[j][j];
            }
        }
    }
    return CCX_OK;
}

/*
 * 把局部 6x6 刚度矩阵旋转到整体坐标系。
 * local：局部矩阵；axes：行主序 3x3 方向余弦，第 j 列为局部轴 j 在整体
 * 坐标中的单位向量；global：输出整体矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入为空、含非有限数或结果非对称正定返回相应
 * 错误码。变换按四阶张量 C_global(i,j,k,l)=A(i,a)A(j,b)A(k,c)A(l,d)
 * C_local(a,b,c,d) 计算，Voigt 顺序 xx、yy、zz、xy、xz、yz，剪应变采用
 * 工程剪应变，局部矩阵直通到四阶分量不做 1/2 缩放。
 */
int ccx_elastic_matrix_rotate(const double local[36], const double axes[9],
                              double global[36], CcxError *error)
{
    static const int voigt_index[3][3] = {
        {0, 3, 4}, {3, 1, 5}, {4, 5, 2}
    };
    static const int pair_i[6] = {0, 1, 2, 0, 0, 1};
    static const int pair_j[6] = {0, 1, 2, 1, 2, 2};
    double local4[3][3][3][3];
    double global4[3][3][3][3];
    double sum;
    int i;
    int j;
    int k;
    int l;
    int a;
    int b;
    int c;
    int d;
    int status;

    if (local == NULL || axes == NULL || global == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料方向变换输入为空");
        return error->code;
    }
    for (i = 0; i < 36; ++i) {
        if (!isfinite(local[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "材料方向变换的刚度矩阵含非有限数");
            return error->code;
        }
    }
    for (i = 0; i < 9; ++i) {
        if (!isfinite(axes[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "材料方向余弦含非有限数");
            return error->code;
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            for (k = 0; k < 3; ++k) {
                for (l = 0; l < 3; ++l) {
                    local4[i][j][k][l] =
                        local[voigt_index[i][j] * 6 + voigt_index[k][l]];
                }
            }
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            for (k = 0; k < 3; ++k) {
                for (l = 0; l < 3; ++l) {
                    sum = 0.0;
                    for (a = 0; a < 3; ++a) {
                        for (b = 0; b < 3; ++b) {
                            for (c = 0; c < 3; ++c) {
                                for (d = 0; d < 3; ++d) {
                                    sum += axes[i * 3 + a] *
                                           axes[j * 3 + b] *
                                           axes[k * 3 + c] *
                                           axes[l * 3 + d] *
                                           local4[a][b][c][d];
                                }
                            }
                        }
                    }
                    global4[i][j][k][l] = sum;
                }
            }
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            global[i * 6 + j] =
                global4[pair_i[i]][pair_j[i]][pair_i[j]][pair_j[j]];
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            double average = 0.5 * (global[i * 6 + j] +
                                    global[j * 6 + i]);
            global[i * 6 + j] = average;
            global[j * 6 + i] = average;
        }
    }
    status = ccx_elastic_matrix_validate(global, error);
    return status;
}

/*
 * 按温度求各向异性、正交各向异性或工程常数局部 6x6 刚度矩阵。
 * material：材料对象；temperature：查询温度；matrix：输出局部矩阵；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料非各向异性、未定义弹性、温度非有限、
 * 数据点缺失或插值矩阵非对称正定返回相应错误码。无温度数据时复制材料
 * 常值矩阵；有温度数据时按相邻温度点逐分量线性插值并在区间外取端点值。
 */
int ccx_material_elastic_matrix_temperature(const CcxMaterial *material,
                                            double temperature,
                                            double matrix[36],
                                            CcxError *error)
{
    const CcxElasticMatrixPoint *left;
    const CcxElasticMatrixPoint *right;
    ccx_int i;
    int j;
    int status;

    if (material == NULL || matrix == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性材料矩阵查询输入为空");
        return error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少线弹性定义");
        return error->code;
    }
    if (!ccx_material_is_anisotropic_elastic(material)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "材料不是各向异性、正交各向异性或工程常数线弹性：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性弹性矩阵温度无效：%s", material->name);
        return error->code;
    }
    if (!material->elastic_temperature_dependent) {
        memcpy(matrix, material->elastic_matrix, sizeof(material->elastic_matrix));
        return CCX_OK;
    }
    if (material->elastic_matrix_point_count <= 0 ||
        material->elastic_matrix_points == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "温度相关各向异性弹性数据点缺失：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_matrix_point_count == 1 ||
        temperature <=
            material->elastic_matrix_points[0].temperature) {
        memcpy(matrix, material->elastic_matrix_points[0].matrix,
               sizeof(material->elastic_matrix));
    } else if (temperature >=
               material->elastic_matrix_points
                   [material->elastic_matrix_point_count - 1]
                       .temperature) {
        memcpy(matrix,
               material->elastic_matrix_points
                   [material->elastic_matrix_point_count - 1]
                       .matrix,
               sizeof(material->elastic_matrix));
    } else {
        memcpy(matrix, material->elastic_matrix_points[0].matrix,
               sizeof(material->elastic_matrix));
        for (i = 0; i + 1 < material->elastic_matrix_point_count; ++i) {
            left = &material->elastic_matrix_points[i];
            right = &material->elastic_matrix_points[i + 1];
            if (temperature <= right->temperature) {
                double ratio = (temperature - left->temperature) /
                               (right->temperature - left->temperature);
                for (j = 0; j < 36; ++j) {
                    matrix[j] = left->matrix[j] +
                                (right->matrix[j] - left->matrix[j]) * ratio;
                }
                break;
            }
        }
    }
    status = ccx_elastic_matrix_validate(matrix, error);
    return status;
}

/*
 * 按给定温度求材料线弹性模量和泊松比。
 * material：材料对象；temperature：查询温度；young：输出弹性模量；
 * poisson：输出泊松比；error：错误对象。
 * 返回值：成功返回 CCX_OK，未定义 *ELASTIC 或参数无效返回相应错误码。
 * 无温度数据时直接返回常值；有温度数据时按分段线性插值并在区间外取端点值。
 */
int ccx_material_elastic_properties(const CcxMaterial *material,
                                    double temperature, double *young,
                                    double *poisson, CcxError *error)
{
    const CcxElasticPoint *left;
    const CcxElasticPoint *right;
    ccx_int i;

    if (material == NULL || young == NULL || poisson == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "弹性参数查询输入为空");
        return error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少线弹性定义");
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性不能用各向同性参数接口查询：%s",
                      material->name);
        return error->code;
    }
    if (!material->elastic_temperature_dependent) {
        *young = material->young;
        *poisson = material->poisson;
    } else {
        if (material->elastic_point_count <= 0 ||
            material->elastic_points == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度相关弹性数据点缺失");
            return error->code;
        }
        if (!isfinite(temperature)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "弹性参数温度无效");
            return error->code;
        }
        if (material->elastic_point_count == 1 ||
            temperature <= material->elastic_points[0].temperature) {
            *young = material->elastic_points[0].young;
            *poisson = material->elastic_points[0].poisson;
        } else if (temperature >=
                   material->elastic_points[material->elastic_point_count - 1]
                       .temperature) {
            *young =
                material->elastic_points[material->elastic_point_count - 1]
                    .young;
            *poisson =
                material->elastic_points[material->elastic_point_count - 1]
                    .poisson;
        } else {
            *young = material->elastic_points[0].young;
            *poisson = material->elastic_points[0].poisson;
            for (i = 0; i + 1 < material->elastic_point_count; ++i) {
                left = &material->elastic_points[i];
                right = &material->elastic_points[i + 1];
                if (temperature <= right->temperature) {
                    double ratio =
                        (temperature - left->temperature) /
                        (right->temperature - left->temperature);
                    *young = left->young + (right->young - left->young) * ratio;
                    *poisson =
                        left->poisson +
                        (right->poisson - left->poisson) * ratio;
                    break;
                }
            }
        }
    }
    if (!( *young > 0.0) || !isfinite(*young)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "弹性模量无效：%s",
                      material->name);
        return error->code;
    }
    if (!(*poisson > -1.0 && *poisson < 0.5) || !isfinite(*poisson)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "泊松比无效：%s",
                      material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 按给定温度求质量密度。
 * material：材料对象；temperature：查询温度；density：输出密度；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，未定义 *DENSITY、温度无效或密度非正非有限
 * 返回相应错误码。无温度数据时返回常值密度，有温度数据时按分段线性
 * 插值并在区间外取端点值。
 */
int ccx_material_density_temperature(const CcxMaterial *material,
                                     double temperature, double *density,
                                     CcxError *error)
{
    const CcxDensityPoint *left;
    const CcxDensityPoint *right;
    ccx_int i;
    double value;

    if (material == NULL || density == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "密度查询输入为空");
        return error->code;
    }
    if (!material->density_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "材料缺少 *DENSITY 定义：%s", material->name);
        return error->code;
    }
    if (!material->density_temperature_dependent) {
        value = material->density;
    } else {
        if (material->density_point_count <= 0 ||
            material->density_points == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度相关密度数据点缺失：%s", material->name);
            return error->code;
        }
        if (!isfinite(temperature)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "密度查询温度无效：%s", material->name);
            return error->code;
        }
        if (material->density_point_count == 1 ||
            temperature <= material->density_points[0].temperature) {
            value = material->density_points[0].density;
        } else if (temperature >=
                   material->density_points[material->density_point_count - 1]
                       .temperature) {
            value = material->density_points[
                          material->density_point_count - 1]
                        .density;
        } else {
            value = material->density_points[0].density;
            for (i = 0; i + 1 < material->density_point_count; ++i) {
                left = &material->density_points[i];
                right = &material->density_points[i + 1];
                if (temperature <= right->temperature) {
                    double ratio =
                        (temperature - left->temperature) /
                        (right->temperature - left->temperature);
                    value =
                        left->density +
                        (right->density - left->density) * ratio;
                    break;
                }
            }
        }
    }
    if (!(value > 0.0) || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "材料密度无效：%s", material->name);
        return error->code;
    }
    *density = value;
    return CCX_OK;
}

/*
 * 返回材料常值六分量热膨胀系数向量，兼容手工初始化的各向同性材料。
 * material：材料对象；coefficients：输出六个热膨胀系数。
 * 返回值：无。ISO 使用 expansion 字段复制到三个正分量；ORTHO 使用
 * expansion_vector 前三项；ANISO 使用全部六项；高阶未用分量清零。
 */
static void material_expansion_constant_vector(const CcxMaterial *material,
                                               double coefficients[6])
{
    int type = material->expansion_type;

    memset(coefficients, 0, 6 * sizeof(*coefficients));
    if (type == CCX_EXPANSION_ORTHOTROPIC) {
        coefficients[0] = material->expansion_vector[0];
        coefficients[1] = material->expansion_vector[1];
        coefficients[2] = material->expansion_vector[2];
    } else if (type == CCX_EXPANSION_ANISOTROPIC) {
        memcpy(coefficients, material->expansion_vector,
               6 * sizeof(*coefficients));
    } else {
        coefficients[0] = material->expansion;
        coefficients[1] = material->expansion;
        coefficients[2] = material->expansion;
    }
}

/*
 * 返回单个温度相关热膨胀数据点的六分量系数向量。
 * material：材料对象（提供膨胀类型）；point：数据点；coefficients：输出
 * 六个系数。返回值：无。ISO 使用 point->expansion 兼容旧数据结构，
 * ORTHO/ANISO 使用 point->coefficients。
 */
static void material_expansion_point_vector(const CcxMaterial *material,
                                            const CcxExpansionPoint *point,
                                            double coefficients[6])
{
    int type = material->expansion_type;

    memset(coefficients, 0, 6 * sizeof(*coefficients));
    if (type == CCX_EXPANSION_ORTHOTROPIC) {
        coefficients[0] = point->coefficients[0];
        coefficients[1] = point->coefficients[1];
        coefficients[2] = point->coefficients[2];
    } else if (type == CCX_EXPANSION_ANISOTROPIC) {
        memcpy(coefficients, point->coefficients,
               6 * sizeof(*coefficients));
    } else {
        coefficients[0] = point->expansion;
        coefficients[1] = point->expansion;
        coefficients[2] = point->expansion;
    }
}

/*
 * 判断材料热膨胀是否按各向同性处理。
 * material：材料对象。返回值：未定义膨胀或各向同性返回 1，否则返回 0。
 */
int ccx_material_expansion_is_isotropic(const CcxMaterial *material)
{
    if (material == NULL || !material->expansion_defined) {
        return 1;
    }
    return material->expansion_type == CCX_EXPANSION_ISOTROPIC;
}

/*
 * 判断材料热膨胀是否包含非零面外剪应变系数（αxz 或 αyz）。
 * material：材料对象。返回值：ANISO 类型且常值或任一温度点第 5、6 分量
 * 非零返回 1，否则返回 0。
 */
int ccx_material_expansion_has_out_of_plane_shear(
    const CcxMaterial *material)
{
    ccx_int i;

    if (material == NULL || !material->expansion_defined ||
        material->expansion_type != CCX_EXPANSION_ANISOTROPIC) {
        return 0;
    }
    if (!material->expansion_temperature_dependent) {
        return material->expansion_vector[4] != 0.0 ||
               material->expansion_vector[5] != 0.0;
    }
    if (material->expansion_points == NULL) {
        return 0;
    }
    for (i = 0; i < material->expansion_point_count; ++i) {
        if (material->expansion_points[i].coefficients[4] != 0.0 ||
            material->expansion_points[i].coefficients[5] != 0.0) {
            return 1;
        }
    }
    return 0;
}

/*
 * 按给定温度求材料六分量热膨胀系数向量。
 * material：材料对象；temperature：查询温度；coefficients：输出六个系数，
 * 顺序 xx、yy、zz、xy、xz、yz；error：错误对象。
 * 返回值：成功返回 CCX_OK，未定义 *EXPANSION、类型无效、数据缺失、温度
 * 非有限或结果非有限返回相应错误码。温度相关数据按各分量独立分段线性
 * 插值，区间外取端点值。
 */
int ccx_material_expansion_coefficients(const CcxMaterial *material,
                                        double temperature,
                                        double coefficients[6],
                                        CcxError *error)
{
    const CcxExpansionPoint *left;
    const CcxExpansionPoint *right;
    double left_vector[6];
    double right_vector[6];
    double ratio;
    ccx_int i;
    int component;

    if (material == NULL || coefficients == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热膨胀系数查询输入为空");
        return error->code;
    }
    if (!material->expansion_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少 *EXPANSION 定义");
        return error->code;
    }
    if (material->expansion_type != CCX_EXPANSION_ISOTROPIC &&
        material->expansion_type != CCX_EXPANSION_ORTHOTROPIC &&
        material->expansion_type != CCX_EXPANSION_ANISOTROPIC) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料热膨胀类型无效：%s",
                      material->name);
        return error->code;
    }
    if (!material->expansion_temperature_dependent) {
        material_expansion_constant_vector(material, coefficients);
    } else {
        if (material->expansion_point_count <= 0 ||
            material->expansion_points == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度相关热膨胀数据点缺失");
            return error->code;
        }
        if (!isfinite(temperature)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "热膨胀系数温度无效");
            return error->code;
        }
        if (material->expansion_point_count == 1 ||
            temperature <= material->expansion_points[0].temperature) {
            material_expansion_point_vector(
                material, &material->expansion_points[0], coefficients);
        } else if (temperature >=
                   material->expansion_points
                       [material->expansion_point_count - 1]
                           .temperature) {
            material_expansion_point_vector(
                material,
                &material->expansion_points[material->expansion_point_count -
                                            1],
                coefficients);
        } else {
            material_expansion_point_vector(
                material, &material->expansion_points[0], coefficients);
            for (i = 0; i + 1 < material->expansion_point_count; ++i) {
                left = &material->expansion_points[i];
                right = &material->expansion_points[i + 1];
                if (temperature <= right->temperature) {
                    ratio = (temperature - left->temperature) /
                            (right->temperature - left->temperature);
                    material_expansion_point_vector(material, left,
                                                    left_vector);
                    material_expansion_point_vector(material, right,
                                                    right_vector);
                    for (component = 0; component < 6; ++component) {
                        coefficients[component] =
                            left_vector[component] +
                            (right_vector[component] -
                             left_vector[component]) *
                                ratio;
                    }
                    break;
                }
            }
        }
    }
    for (component = 0; component < 6; ++component) {
        if (!isfinite(coefficients[component])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "热膨胀系数无效：%s",
                          material->name);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 按给定温度求材料热膨胀系数第一分量（兼容旧接口）。
 * material：材料对象；temperature：查询温度；expansion：输出热膨胀系数；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，未定义 *EXPANSION 或参数无效返回相应错误码。
 * 各向同性材料返回唯一系数；ORTHO/ANISO 返回六分量向量的第一分量。
 */
int ccx_material_expansion_coefficient(const CcxMaterial *material,
                                       double temperature, double *expansion,
                                       CcxError *error)
{
    double coefficients[6];
    int status;

    if (material == NULL || expansion == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热膨胀系数查询输入为空");
        return error->code;
    }
    status = ccx_material_expansion_coefficients(
        material, temperature, coefficients, error);
    if (status == CCX_OK) {
        *expansion = coefficients[0];
    }
    return status;
}

/*
 * 把局部材料坐标系下的工程剪应变 Voigt 热应变旋转到整体坐标系。
 * local：局部六分量热应变；axes：行主序 3x3 方向余弦，第 j 列为局部轴 j
 * 在整体坐标中的单位向量；global：输出整体热应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入为空、非有限或结果非有限返回错误码。
 */
int ccx_elastic_thermal_strain_rotate(const double local[6],
                                      const double axes[9],
                                      double global[6], CcxError *error)
{
    double tensor[3][3];
    double rotated[3][3];
    double sum;
    int i;
    int j;
    int a;
    int b;

    if (local == NULL || axes == NULL || global == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热应变方向变换输入为空");
        return error->code;
    }
    for (i = 0; i < 6; ++i) {
        if (!isfinite(local[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热应变方向变换含非有限数");
            return error->code;
        }
    }
    for (i = 0; i < 9; ++i) {
        if (!isfinite(axes[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热应变方向余弦含非有限数");
            return error->code;
        }
    }
    tensor[0][0] = local[0];
    tensor[1][1] = local[1];
    tensor[2][2] = local[2];
    tensor[0][1] = 0.5 * local[3];
    tensor[1][0] = tensor[0][1];
    tensor[0][2] = 0.5 * local[4];
    tensor[2][0] = tensor[0][2];
    tensor[1][2] = 0.5 * local[5];
    tensor[2][1] = tensor[1][2];
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            sum = 0.0;
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) {
                    sum += axes[i * 3 + a] * axes[j * 3 + b] *
                           tensor[a][b];
                }
            }
            rotated[i][j] = sum;
        }
    }
    global[0] = rotated[0][0];
    global[1] = rotated[1][1];
    global[2] = rotated[2][2];
    global[3] = 2.0 * rotated[0][1];
    global[4] = 2.0 * rotated[0][2];
    global[5] = 2.0 * rotated[1][2];
    for (i = 0; i < 6; ++i) {
        if (!isfinite(global[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "热应变方向变换结果出现非有限数");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 按给定温度解析材料常值字段，生成只读浅拷贝。
 * material：原始材料；temperature：查询温度；resolved：输出解析后的材料副本；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料缺失或插值失败返回相应错误码。
 * resolved 与原材料共享温度数据点数组指针，调用方不得释放其内部指针；
 * 函数把 young、poisson、expansion 更新为查询温度处的值，并在
 * *CREEP 含温度数据时把 creep_a、creep_n、creep_m 更新为查询温度处的插值，
 * 同时记录查询温度供塑性/循环硬化曲线的温度插值使用。
 */
int ccx_material_resolve_temperature(const CcxMaterial *material,
                                     double temperature,
                                     CcxMaterial *resolved, CcxError *error)
{
    int status;

    if (material == NULL || resolved == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料温度解析输入为空");
        return error->code;
    }
    *resolved = *material;
    if (material->elastic_defined && material->elastic_temperature_dependent) {
        if (ccx_material_is_anisotropic_elastic(material)) {
            status = ccx_material_elastic_matrix_temperature(
                material, temperature, resolved->elastic_matrix, error);
        } else {
            status = ccx_material_elastic_properties(
                material, temperature, &resolved->young, &resolved->poisson,
                error);
        }
        if (status != CCX_OK) {
            return status;
        }
    }
    if (material->expansion_defined &&
        material->expansion_temperature_dependent) {
        double coefficients[6];

        status = ccx_material_expansion_coefficients(
            material, temperature, coefficients, error);
        if (status != CCX_OK) {
            return status;
        }
        memcpy(resolved->expansion_vector, coefficients,
               sizeof(resolved->expansion_vector));
        resolved->expansion = coefficients[0];
    }
    if ((material->plastic_temperature_dependent ||
         material->cyclic_temperature_dependent ||
         material->creep_temperature_dependent) &&
        !isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "温度相关塑性/蠕变数据查询温度无效：%s",
                      material->name);
        return error->code;
    }
    if (material->creep_defined && material->creep_temperature_dependent) {
        status = ccx_material_creep_properties(
            material, temperature, &resolved->creep_a, &resolved->creep_n,
            &resolved->creep_m, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (material->density_defined &&
        material->density_temperature_dependent) {
        status = ccx_material_density_temperature(
            material, temperature, &resolved->density, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    resolved->temperature_resolved = 1;
    resolved->resolved_temperature = temperature;
    return CCX_OK;
}

/*
 * 按给定温度求 Norton 蠕变参数 A、n、m。
 * material：材料对象；temperature：查询温度；a：输出系数 A；
 * n：输出应力指数 n；m：输出时间硬化指数 m；error：错误对象。
 * 返回值：成功返回 CCX_OK，未定义 *CREEP 或数据无效返回相应错误码。
 * 无温度数据时返回常值参数；有温度数据时按温度分段线性插值并在区间外
 * 取端点值，插值后的参数仍须满足 A>0、n>0、m>=0。
 */
int ccx_material_creep_properties(const CcxMaterial *material,
                                  double temperature, double *a, double *n,
                                  double *m, CcxError *error)
{
    const CcxCreepPoint *left;
    const CcxCreepPoint *right;
    ccx_int i;

    if (material == NULL || a == NULL || n == NULL || m == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "蠕变参数查询输入为空");
        return error->code;
    }
    if (!material->creep_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少 *CREEP 定义");
        return error->code;
    }
    if (!material->creep_temperature_dependent) {
        *a = material->creep_a;
        *n = material->creep_n;
        *m = material->creep_m;
    } else {
        if (material->creep_point_count <= 0 ||
            material->creep_points == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度相关蠕变数据点缺失");
            return error->code;
        }
        if (!isfinite(temperature)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "蠕变参数温度无效");
            return error->code;
        }
        if (material->creep_point_count == 1 ||
            temperature <= material->creep_points[0].temperature) {
            *a = material->creep_points[0].a;
            *n = material->creep_points[0].n;
            *m = material->creep_points[0].m;
        } else if (temperature >=
                   material->creep_points[material->creep_point_count - 1]
                       .temperature) {
            *a = material
                     ->creep_points[material->creep_point_count - 1]
                     .a;
            *n = material
                     ->creep_points[material->creep_point_count - 1]
                     .n;
            *m = material
                     ->creep_points[material->creep_point_count - 1]
                     .m;
        } else {
            *a = material->creep_points[0].a;
            *n = material->creep_points[0].n;
            *m = material->creep_points[0].m;
            for (i = 0; i + 1 < material->creep_point_count; ++i) {
                left = &material->creep_points[i];
                right = &material->creep_points[i + 1];
                if (temperature <= right->temperature) {
                    double ratio =
                        (temperature - left->temperature) /
                        (right->temperature - left->temperature);
                    *a = left->a + (right->a - left->a) * ratio;
                    *n = left->n + (right->n - left->n) * ratio;
                    *m = left->m + (right->m - left->m) * ratio;
                    break;
                }
            }
        }
    }
    if (!( *a > 0.0) || !isfinite(*a) || !( *n > 0.0) || !isfinite(*n) ||
        !( *m >= 0.0) || !isfinite(*m)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "蠕变参数无效：%s",
                      material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 形成各向同性线弹性 6x6 材料矩阵的核心实现。
 * young、poisson：弹性模量和泊松比；dimension：2 或 3；
 * plane_strain：二维时 1 表示平面应变，0 表示平面应力；
 * stiffness：输出 36 个 double 的扁平矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效返回相应错误码。
 */
static int material_elastic_matrix(double young, double poisson,
                                   int dimension, int plane_strain,
                                   double stiffness[36], CcxError *error)
{
    double lambda;
    double shear;
    double factor;

    if (dimension != 2 && dimension != 3) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体材料矩阵维数无效");
        return error->code;
    }
    if (!(young > 0.0) || !isfinite(young) ||
        !(poisson > -1.0 && poisson < 0.5) || !isfinite(poisson)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "弹性常数无效");
        return error->code;
    }
    memset(stiffness, 0, 36 * sizeof(*stiffness));
    if (dimension == 2 && !plane_strain) {
        factor = young / (1.0 - poisson * poisson);
        stiffness[0] = factor;
        stiffness[1] = factor * poisson;
        stiffness[6] = factor * poisson;
        stiffness[7] = factor;
        stiffness[21] = factor * (1.0 - poisson) * 0.5;
        return CCX_OK;
    }
    lambda = young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    shear = young / (2.0 * (1.0 + poisson));
    stiffness[0] = lambda + 2.0 * shear;
    stiffness[1] = lambda;
    stiffness[2] = lambda;
    stiffness[6] = lambda;
    stiffness[7] = lambda + 2.0 * shear;
    stiffness[8] = lambda;
    stiffness[12] = lambda;
    stiffness[13] = lambda;
    stiffness[14] = lambda + 2.0 * shear;
    stiffness[21] = shear;
    stiffness[28] = shear;
    stiffness[35] = shear;
    return CCX_OK;
}

/*
 * 计算线弹性材料的一维轴向应力与切线模量。
 * material：材料对象，必须已定义弹性模量；strain：轴向应变；
 * stress：输出轴向应力；tangent：输出轴向切线模量；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_elastic_axial(const CcxMaterial *material, double strain, double *stress,
                      double *tangent, CcxError *error)
{
    if (material == NULL || !material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少线弹性定义");
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性不支持桁架/梁等"
                      "非实体非壳单元：%s",
                      material->name);
        return error->code;
    }
    if (!(material->young > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料弹性模量无效：%s",
                      material->name);
        return error->code;
    }
    *stress = material->young * strain;
    *tangent = material->young;
    return CCX_OK;
}

/*
 * 按给定温度计算线弹性材料的一维轴向应力与切线模量。
 * material：材料对象；temperature：材料温度；strain：轴向应变；
 * stress：输出轴向应力；tangent：输出轴向切线模量；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或参数无效返回相应错误码。
 */
int ccx_elastic_axial_temperature(const CcxMaterial *material,
                                  double temperature, double strain,
                                  double *stress, double *tangent,
                                  CcxError *error)
{
    double young;
    double poisson;
    int status;

    if (material == NULL || stress == NULL || tangent == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "轴向弹性输入为空");
        return error->code;
    }
    status = ccx_material_elastic_properties(
        material, temperature, &young, &poisson, error);
    if (status != CCX_OK) {
        return status;
    }
    (void)poisson;
    *stress = young * strain;
    *tangent = young;
    return CCX_OK;
}

/*
 * 把完整 6x6 各向异性刚度矩阵按平面应力条件 σzz=0 缩聚为面内 3x3 矩阵。
 * full：完整 6x6 刚度矩阵（xx、yy、zz、xy、xz、yz，工程剪应变）；
 * condensed：输出 36 个 double 的矩阵，仅在面内索引 xx、yy、xy 处保存
 * 缩聚刚度 D_ab-D_a2*D_2b/D_22（a,b∈{xx,yy,xy}），其余分量清零；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，D_22 非正或非有限、缩聚矩阵不对称或非正定
 * 返回 CCX_ERR_INPUT/CCX_ERR_MODEL。
 */
int ccx_elastic_matrix_plane_stress_condense(const double full[36],
                                             double condensed[36],
                                             CcxError *error)
{
    static const int in_plane[3] = {0, 1, 3};
    double reduced[3][3];
    double lower[3][3];
    double d22 = full[2 * 6 + 2];
    double scale = 0.0;
    double tolerance;
    double sum;
    int a;
    int b;
    int c;

    if (!(d22 > 0.0) || !isfinite(d22)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力缩聚需要正的有限 D_22 分量");
        return error->code;
    }
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            reduced[a][b] =
                full[in_plane[a] * 6 + in_plane[b]] -
                full[in_plane[a] * 6 + 2] *
                    full[2 * 6 + in_plane[b]] / d22;
        }
    }
    for (a = 0; a < 3; ++a) {
        for (b = a + 1; b < 3; ++b) {
            double magnitude =
                fmax(1.0, fmax(fabs(reduced[a][b]),
                               fabs(reduced[b][a])));
            if (fabs(reduced[a][b] - reduced[b][a]) >
                1.0e-12 * magnitude) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "平面应力缩聚矩阵必须对称");
                return error->code;
            }
        }
    }
    for (a = 0; a < 3; ++a) {
        scale = fmax(scale, fabs(reduced[a][a]));
    }
    if (!(scale > 0.0) || !isfinite(scale)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "平面应力缩聚矩阵对角元必须为正");
        return error->code;
    }
    tolerance = 1.0e-12 * scale;
    memset(lower, 0, sizeof(lower));
    for (a = 0; a < 3; ++a) {
        for (b = 0; b <= a; ++b) {
            sum = reduced[a][b];
            for (c = 0; c < b; ++c) {
                sum -= lower[a][c] * lower[b][c];
            }
            if (a == b) {
                if (!(sum > tolerance)) {
                    ccx_error_set(
                        error, CCX_ERR_INPUT, 0,
                        "平面应力缩聚矩阵必须正定：第 %d 阶主元非正",
                        a + 1);
                    return error->code;
                }
                lower[a][a] = sqrt(sum);
            } else {
                lower[a][b] = sum / lower[b][b];
            }
        }
    }
    memset(condensed, 0, 36 * sizeof(*condensed));
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            condensed[in_plane[a] * 6 + in_plane[b]] = reduced[a][b];
        }
    }
    return CCX_OK;
}

/*
 * 形成线弹性 6x6 材料矩阵，支持各向同性及各向异性/正交各向异性/工程常数。
 * material：材料对象，必须已定义弹性；dimension：2 或 3；
 * plane_strain：二维时 1 表示平面应变/轴对称使用完整矩阵，0 表示平面应力
 * 缩聚；stiffness：输出 36 个 double 的扁平矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效、维数无效或缩聚失败返回相应错误码。
 * 各向异性材料在 dimension=2 且 plane_strain=0 时按 σzz=0 缩聚面内 3x3
 * 刚度并清零其余分量；平面应变和各向同性路径保持既有行为。
 */
int ccx_elastic_solid_matrix(const CcxMaterial *material, int dimension,
                             int plane_strain, double stiffness[36],
                             CcxError *error)
{
    int status;

    if (material == NULL || !material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少线弹性定义");
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material)) {
        if (dimension == 3) {
            memcpy(stiffness, material->elastic_matrix,
                   sizeof(material->elastic_matrix));
            return CCX_OK;
        }
        if (dimension != 2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "各向异性材料矩阵维数无效：%s",
                          material->name);
            return error->code;
        }
        if (plane_strain) {
            memcpy(stiffness, material->elastic_matrix,
                   sizeof(material->elastic_matrix));
            return CCX_OK;
        }
        status = ccx_elastic_matrix_plane_stress_condense(
            material->elastic_matrix, stiffness, error);
        return status;
    }
    return material_elastic_matrix(material->young, material->poisson,
                                   dimension, plane_strain, stiffness, error);
}

/*
 * 按给定温度形成线弹性 6x6 材料矩阵，支持各向同性及温度相关各向异性。
 * material：材料对象；temperature：材料温度；dimension：2 或 3；
 * plane_strain：二维时 1 表示平面应变/轴对称使用完整矩阵，0 表示平面应力
 * 缩聚；stiffness：输出 36 个 double 的扁平矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或参数无效返回相应错误码。
 * 各向异性材料先按温度求完整 6x6 矩阵，再按 dimension/plane_strain
 * 选择完整矩阵或 σzz=0 缩聚矩阵，温度数据点数/端点规则不变。
 */
int ccx_elastic_solid_matrix_temperature(const CcxMaterial *material,
                                         double temperature, int dimension,
                                         int plane_strain,
                                         double stiffness[36],
                                         CcxError *error)
{
    double full_matrix[36];
    double young;
    double poisson;
    int status;

    if (material == NULL || !material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少线弹性定义");
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material)) {
        status = ccx_material_elastic_matrix_temperature(
            material, temperature, full_matrix, error);
        if (status != CCX_OK) {
            return status;
        }
        if (dimension == 3 || (dimension == 2 && plane_strain)) {
            memcpy(stiffness, full_matrix, sizeof(full_matrix));
            return CCX_OK;
        }
        if (dimension != 2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "各向异性材料矩阵维数无效：%s",
                          material->name);
            return error->code;
        }
        return ccx_elastic_matrix_plane_stress_condense(full_matrix,
                                                        stiffness, error);
    }
    status = ccx_material_elastic_properties(
        material, temperature, &young, &poisson, error);
    if (status != CCX_OK) {
        return status;
    }
    return material_elastic_matrix(young, poisson, dimension, plane_strain,
                                   stiffness, error);
}

/*
 * 由完整 6x6 刚度矩阵和面内机械应变求平面应力面外正应变 εzz。
 * full：完整 6x6 刚度矩阵（xx、yy、zz、xy、xz、yz，工程剪应变），可已
 * 旋转到整体坐标；in_plane_strain：面内工程应变 [εxx,εyy,γxy]；
 * ezz：输出面外正应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入为空、D_22 非正或结果非有限返回错误码。
 * 按 σzz=0 条件 εzz=-(D_20*εxx+D_21*εyy+D_23*γxy)/D_22 计算。
 */
int ccx_elastic_matrix_plane_stress_ezz(const double full[36],
                                        const double in_plane_strain[3],
                                        double *ezz, CcxError *error)
{
    double d22;

    if (full == NULL || in_plane_strain == NULL || ezz == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力面外应变输入为空");
        return error->code;
    }
    d22 = full[2 * 6 + 2];
    if (!(d22 > 0.0) || !isfinite(d22)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力面外应变需要正的有限 D_22 分量");
        return error->code;
    }
    *ezz = -(full[2 * 6 + 0] * in_plane_strain[0] +
             full[2 * 6 + 1] * in_plane_strain[1] +
             full[2 * 6 + 3] * in_plane_strain[2]) /
           d22;
    if (!isfinite(*ezz)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力面外应变计算出现非有限数");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算各向异性平面应力条件下由面内应变确定的面外正应变 εzz。
 * material：各向异性/正交各向异性/工程常数材料；temperature：查询温度；
 * in_plane_strain：面内工程应变 [εxx,εyy,γxy]；ezz：输出面外正应变；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料非各向异性、温度无效、D_22 非正或结果
 * 非有限返回相应错误码。按完整 6x6 矩阵的 σzz=0 条件
 * εzz=-(D_20*εxx+D_21*εyy+D_23*γxy)/D_22 计算，与面内缩聚一致。
 */
int ccx_material_plane_stress_ezz(const CcxMaterial *material,
                                  double temperature,
                                  const double in_plane_strain[3],
                                  double *ezz, CcxError *error)
{
    double full[36];
    int status;

    if (material == NULL || in_plane_strain == NULL || ezz == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性平面应力面外应变输入为空");
        return error->code;
    }
    if (!ccx_material_is_anisotropic_elastic(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "平面应力面外应变接口只支持各向异性弹性材料：%s",
                      material->name);
        return error->code;
    }
    status = ccx_material_elastic_matrix_temperature(
        material, temperature, full, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_elastic_matrix_plane_stress_ezz(full, in_plane_strain, ezz,
                                               error);
}

/*
 * 计算各向同性常热膨胀系数下的六个热应变分量。
 * material：材料对象；temperature_change：当前温度减初始温度；
 * strain：输出 xx、yy、zz、xy、xz、yz 热应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，缺少膨胀系数且温差非零时返回 CCX_ERR_MODEL。
 */
int ccx_elastic_thermal_strain(const CcxMaterial *material,
                               double temperature_change, double strain[6],
                               CcxError *error)
{
    double coefficients[6];
    int i;

    if (material == NULL || strain == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热应变输入为空");
        return error->code;
    }
    memset(strain, 0, 6 * sizeof(*strain));
    if (!material->expansion_defined) {
        if (temperature_change != 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度载荷需要材料定义 *EXPANSION：%s",
                          material->name);
            return error->code;
        }
        return CCX_OK;
    }
    material_expansion_constant_vector(material, coefficients);
    for (i = 0; i < 6; ++i) {
        strain[i] = coefficients[i] * temperature_change;
        if (!isfinite(strain[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "热应变计算出现非有限数");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 按当前温度和初始温度计算温度相关热膨胀产生的热应变。
 * material：含 *EXPANSION 的材料；current_temperature：当前总温度；
 * initial_temperature：初始总温度；strain：输出六个热应变分量；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，缺少膨胀系数且温度变化非零或参数无效时返回
 * 相应错误码。热应变按 secant 形式
 * eps = alpha(T_cur)*(T_cur-ZERO) - alpha(T_init)*(T_init-ZERO) 计算，
 * 常膨胀系数时退化为 alpha*(T_cur-T_init)。
 */
int ccx_elastic_thermal_strain_temperature(const CcxMaterial *material,
                                           double current_temperature,
                                           double initial_temperature,
                                           double strain[6], CcxError *error)
{
    double alpha_current[6];
    double alpha_initial[6];
    double thermal;
    int i;
    int status;

    if (material == NULL || strain == NULL ||
        !isfinite(current_temperature) || !isfinite(initial_temperature)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热应变温度输入无效");
        return error->code;
    }
    memset(strain, 0, 6 * sizeof(*strain));
    if (!material->expansion_defined) {
        if (current_temperature != initial_temperature) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度载荷需要材料定义 *EXPANSION：%s",
                          material->name);
            return error->code;
        }
        return CCX_OK;
    }
    status = ccx_material_expansion_coefficients(
        material, current_temperature, alpha_current, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_material_expansion_coefficients(
        material, initial_temperature, alpha_initial, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 6; ++i) {
        thermal = alpha_current[i] *
                      (current_temperature - material->expansion_zero) -
                  alpha_initial[i] *
                      (initial_temperature - material->expansion_zero);
        if (!isfinite(thermal)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "热应变计算出现非有限数");
            return error->code;
        }
        strain[i] = thermal;
    }
    return CCX_OK;
}
