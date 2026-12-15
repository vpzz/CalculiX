/*
 * 模型数据：model_elastic 源文件。
 * 保存各向异性/正交各向异性/工程常数线弹性常数矩阵及温度点、执行矩阵校验。
 */

#include "model_internal.h"
#include "material.h"

/*
 * 为材料保存已组装的各向异性、正交各向异性或工程常数 6x6 弹性矩阵。
 * model：模型；material_index：材料索引；type：弹性类型；matrix：36 个常数
 * 的行主序矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，重复定义、材料组合冲突或矩阵非对称正定时返回
 * 相应错误码。成功时同时把弹性常数字段 young、poisson 清零，各向异性路径
 * 不再使用各向同性参数。
 */
static int model_set_elastic_matrix(CcxModel *model, ccx_int material_index,
                                    CcxElasticType type,
                                    const double matrix[36],
                                    CcxError *error)
{
    CcxMaterial *material;
    int status;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性弹性常数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料弹性常数重复定义：%s", material->name);
        return error->code;
    }
    if (material->elastic_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能混用常值各向异性和温度相关弹性数据：%s",
                      material->name);
        return error->code;
    }
    if (material->hyperelastic_defined || material->hyperfoam_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *ELASTIC 和 *HYPERELASTIC/*HYPERFOAM：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*ELASTIC 必须定义在 *PLASTIC 之前：%s",
                      material->name);
        return error->code;
    }
    if (material->creep_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性不支持与 *CREEP 组合：%s",
                      material->name);
        return error->code;
    }
    if (material->expansion_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性不支持与 *EXPANSION 组合：%s",
                      material->name);
        return error->code;
    }
    status = ccx_elastic_matrix_validate(matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    memcpy(material->elastic_matrix, matrix,
           sizeof(material->elastic_matrix));
    material->elastic_type = type;
    material->young = 0.0;
    material->poisson = 0.0;
    material->elastic_defined = 1;
    return CCX_OK;
}

/*
 * 按旧程序顺序把 21 个各向异性常数展开为 6x6 矩阵。
 * constants：21 个各向异性常数；matrix：输出 36 个 double 的矩阵。
 */
static void model_anisotropic_matrix(const double constants[21],
                                     double matrix[36])
{
    static const int map[6][6] = {
        {0, 1, 3, 6, 10, 15},
        {1, 2, 4, 7, 11, 16},
        {3, 4, 5, 8, 12, 17},
        {6, 7, 8, 9, 13, 18},
        {10, 11, 12, 13, 14, 19},
        {15, 16, 17, 18, 19, 20}
    };
    int i;
    int j;

    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            matrix[i * 6 + j] = constants[map[i][j]];
        }
    }
}

/*
 * 把 9 个正交各向异性常数展开为 6x6 矩阵。
 * constants：9 个正交各向异性常数；matrix：输出 36 个 double 的矩阵。
 */
static void model_orthotropic_matrix(const double constants[9],
                                     double matrix[36])
{
    memset(matrix, 0, 36 * sizeof(*matrix));
    matrix[0] = constants[0];
    matrix[1] = constants[1];
    matrix[2] = constants[3];
    matrix[6] = constants[1];
    matrix[7] = constants[2];
    matrix[8] = constants[4];
    matrix[12] = constants[3];
    matrix[13] = constants[4];
    matrix[14] = constants[5];
    matrix[21] = constants[6];
    matrix[28] = constants[7];
    matrix[35] = constants[8];
}

/*
 * 把 9 个工程常数转换为正交各向异性 6x6 刚度矩阵。
 * constants：工程常数，顺序为 E1,E2,E3,nu12,nu13,nu23,G12,G13,G23，
 * 其中 nuij 表示 i 方向正应力在 j 方向产生的横向应变；matrix：输出 36 个
 * double 的刚度矩阵（Voigt 顺序 xx、yy、zz、xy、xz、yz，剪应变按工程剪
 * 应变存储）；error：错误对象。
 * 返回值：成功返回 CCX_OK；常数非有限、E 或 G 非正、泊松比不满足柔度矩阵
 * 正定条件或转换后的刚度矩阵非对称正定时返回相应错误码。转换公式与旧程序
 * *ELASTIC,TYPE=ENGINEERING CONSTANTS 路径一致：由 nu21=nu12*E2/E1、
 * nu31=nu13*E3/E1、nu32=nu23*E3/E2 和
 * delta=1-nu12*nu21-nu23*nu32-nu31*nu13-2*nu21*nu32*nu13 计算刚度项，
 * 剪切项直接取 G12、G13、G23。
 */
static int model_engineering_matrix(const double constants[9],
                                    double matrix[36], CcxError *error)
{
    double e1;
    double e2;
    double e3;
    double nu12;
    double nu13;
    double nu23;
    double g12;
    double g13;
    double g23;
    double nu21;
    double nu31;
    double nu32;
    double delta;
    double gamma;
    int i;
    int status;

    if (constants == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "工程常数数组为空");
        return error->code;
    }
    for (i = 0; i < 9; ++i) {
        if (!isfinite(constants[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "工程常数必须为有限数");
            return error->code;
        }
    }
    e1 = constants[0];
    e2 = constants[1];
    e3 = constants[2];
    nu12 = constants[3];
    nu13 = constants[4];
    nu23 = constants[5];
    g12 = constants[6];
    g13 = constants[7];
    g23 = constants[8];
    if (!(e1 > 0.0) || !(e2 > 0.0) || !(e3 > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "工程常数 E1、E2、E3 必须大于 0");
        return error->code;
    }
    if (!(g12 > 0.0) || !(g13 > 0.0) || !(g23 > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "工程常数 G12、G13、G23 必须大于 0");
        return error->code;
    }
    nu21 = nu12 * e2 / e1;
    nu31 = nu13 * e3 / e1;
    nu32 = nu23 * e3 / e2;
    delta = 1.0 - nu12 * nu21 - nu23 * nu32 - nu31 * nu13 -
            2.0 * nu21 * nu32 * nu13;
    if (!isfinite(nu21) || !isfinite(nu31) || !isfinite(nu32) ||
        !isfinite(delta) || !(delta > 0.0) ||
        !(1.0 - nu12 * nu21 > 0.0) ||
        !(1.0 - nu13 * nu31 > 0.0) ||
        !(1.0 - nu23 * nu32 > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "工程常数泊松比不满足柔度矩阵正定条件");
        return error->code;
    }
    gamma = 1.0 / delta;
    memset(matrix, 0, 36 * sizeof(*matrix));
    matrix[0] = e1 * (1.0 - nu23 * nu32) * gamma;
    matrix[1] = e1 * (nu21 + nu31 * nu23) * gamma;
    matrix[2] = e1 * (nu31 + nu21 * nu32) * gamma;
    matrix[6] = matrix[1];
    matrix[7] = e2 * (1.0 - nu13 * nu31) * gamma;
    matrix[8] = e2 * (nu32 + nu12 * nu31) * gamma;
    matrix[12] = matrix[2];
    matrix[13] = matrix[8];
    matrix[14] = e3 * (1.0 - nu12 * nu21) * gamma;
    matrix[21] = g12;
    matrix[28] = g13;
    matrix[35] = g23;
    for (i = 0; i < 36; ++i) {
        if (!isfinite(matrix[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "工程常数转换得到的刚度矩阵含非有限数");
            return error->code;
        }
    }
    status = ccx_elastic_matrix_validate(matrix, error);
    return status;
}

/*
 * 按旧程序顺序把 21 个各向异性弹性常数展开为 6x6 Voigt 刚度矩阵并保存。
 * model：模型；material_index：材料索引；constants：21 个常数，顺序为
 * D1111,D1122,D2222,D1133,D2233,D3333,D1112,D2212,D3312,D1212,D1113,
 * D2213,D3313,D1213,D1313,D1123,D2223,D3323,D1223,D1323,D2323；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。Voigt 分量顺序为
 * xx、yy、zz、xy、xz、yz，剪应变按工程剪应变存储，故 21 个常数直接填入
 * 6x6 矩阵的对应元素，不再乘 2。
 */
int ccx_model_set_elastic_anisotropic(CcxModel *model, ccx_int material_index,
                                      const double constants[21],
                                      CcxError *error)
{
    double matrix[36];

    if (constants == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "各向异性弹性常数数组为空");
        return error->code;
    }
    model_anisotropic_matrix(constants, matrix);
    return model_set_elastic_matrix(model, material_index,
                                    CCX_ELASTIC_ANISOTROPIC, matrix, error);
}

/*
 * 把 9 个正交各向异性弹性常数展开为 6x6 Voigt 刚度矩阵并保存。
 * model：模型；material_index：材料索引；constants：9 个常数，顺序为
 * D1111,D1122,D2222,D1133,D2233,D3333,D1212,D1313,D2323；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。正应力与剪应力之间没有
 * 耦合项，D1212、D1313、D2323 直接位于 xy、xz、yz 剪切对角元。
 */
int ccx_model_set_elastic_orthotropic(CcxModel *model, ccx_int material_index,
                                      const double constants[9],
                                      CcxError *error)
{
    double matrix[36];

    if (constants == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "正交各向异性弹性常数数组为空");
        return error->code;
    }
    model_orthotropic_matrix(constants, matrix);
    return model_set_elastic_matrix(model, material_index,
                                    CCX_ELASTIC_ORTHOTROPIC, matrix, error);
}

/*
 * 按旧程序顺序把 9 个工程常数转换为 6x6 刚度矩阵并保存。
 * model：模型；material_index：材料索引；constants：工程常数，顺序为
 * E1,E2,E3,nu12,nu13,nu23,G12,G13,G23；error：错误对象。
 * 返回值：成功返回 CCX_OK；材料无效、重复定义、组合冲突、E 或 G 非正、
 * 泊松比不满足正定条件或刚度矩阵非对称正定时返回相应错误码。
 */
int ccx_model_set_elastic_engineering(CcxModel *model,
                                      ccx_int material_index,
                                      const double constants[9],
                                      CcxError *error)
{
    double matrix[36];
    int status;

    if (constants == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "工程常数数组为空");
        return error->code;
    }
    status = model_engineering_matrix(constants, matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    return model_set_elastic_matrix(model, material_index,
                                    CCX_ELASTIC_ENGINEERING, matrix, error);
}

/*
 * 向材料追加一个温度相关各向异性、正交各向异性或工程常数线弹性数据点。
 * model：模型；material_index：材料索引；type：弹性类型；matrix：该温度下
 * 的 6x6 局部刚度矩阵；temperature：数据点温度；error：错误对象。
 * 返回值：成功返回 CCX_OK；材料无效、组合冲突、与常值或其它类型混用、
 * 温度非严格递增或矩阵非对称正定返回相应错误码。
 * 首个数据点同时写入材料常值矩阵作为无温度接口的回退值。
 */
static int model_add_elastic_matrix_point(CcxModel *model,
                                          ccx_int material_index,
                                          CcxElasticType type,
                                          const double matrix[36],
                                          double temperature,
                                          CcxError *error)
{
    CcxMaterial *material;
    int status;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "温度相关各向异性弹性数据引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined || material->hyperfoam_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *ELASTIC 和 *HYPERELASTIC/*HYPERFOAM：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*ELASTIC 必须定义在 *PLASTIC 之前：%s",
                      material->name);
        return error->code;
    }
    if (material->creep_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性不支持与 *CREEP 组合：%s",
                      material->name);
        return error->code;
    }
    if (material->expansion_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性不支持与 *EXPANSION 组合：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined && !material->elastic_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能混合常值和温度相关弹性数据：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_temperature_dependent &&
        material->elastic_type != type) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能混用不同类型的温度相关弹性数据：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "弹性数据温度必须为有限数：%s", material->name);
        return error->code;
    }
    if (material->elastic_matrix_point_count > 0 &&
        !(temperature >
          material->elastic_matrix_points
              [material->elastic_matrix_point_count - 1]
                  .temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "弹性数据温度必须严格递增：%s", material->name);
        return error->code;
    }
    status = ccx_elastic_matrix_validate(matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    status = reserve_array(
        (void **)&material->elastic_matrix_points,
        &material->elastic_matrix_point_capacity,
        (size_t)material->elastic_matrix_point_count + 1,
        sizeof(*material->elastic_matrix_points),
        "温度相关各向异性弹性数据", error);
    if (status != CCX_OK) {
        return status;
    }
    material->elastic_matrix_points[material->elastic_matrix_point_count]
        .temperature = temperature;
    memcpy(material->elastic_matrix_points
               [material->elastic_matrix_point_count]
                   .matrix,
           matrix, sizeof(material->elastic_matrix));
    ++material->elastic_matrix_point_count;
    material->elastic_temperature_dependent = 1;
    material->elastic_type = type;
    if (!material->elastic_defined) {
        memcpy(material->elastic_matrix, matrix,
               sizeof(material->elastic_matrix));
        material->young = 0.0;
        material->poisson = 0.0;
    }
    material->elastic_defined = 1;
    return CCX_OK;
}

/*
 * 追加一个温度相关各向异性弹性数据点（21 个常数）。
 * model：模型；material_index：材料索引；constants：21 个常数；
 * temperature：数据点温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_elastic_anisotropic_point(CcxModel *model,
                                            ccx_int material_index,
                                            const double constants[21],
                                            double temperature,
                                            CcxError *error)
{
    double matrix[36];

    if (constants == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "各向异性弹性常数数组为空");
        return error->code;
    }
    model_anisotropic_matrix(constants, matrix);
    return model_add_elastic_matrix_point(model, material_index,
                                          CCX_ELASTIC_ANISOTROPIC, matrix,
                                          temperature, error);
}

/*
 * 追加一个温度相关正交各向异性弹性数据点（9 个常数）。
 * model：模型；material_index：材料索引；constants：9 个常数；
 * temperature：数据点温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_elastic_orthotropic_point(CcxModel *model,
                                            ccx_int material_index,
                                            const double constants[9],
                                            double temperature,
                                            CcxError *error)
{
    double matrix[36];

    if (constants == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "正交各向异性弹性常数数组为空");
        return error->code;
    }
    model_orthotropic_matrix(constants, matrix);
    return model_add_elastic_matrix_point(model, material_index,
                                          CCX_ELASTIC_ORTHOTROPIC, matrix,
                                          temperature, error);
}

/*
 * 追加一个温度相关工程常数各向异性弹性数据点（9 个工程常数）。
 * model：模型；material_index：材料索引；constants：工程常数，顺序为
 * E1,E2,E3,nu12,nu13,nu23,G12,G13,G23；temperature：数据点温度；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；工程常数无效、材料组合冲突、与常值或其它类型
 * 混用、温度非严格递增或转换矩阵非对称正定返回相应错误码。
 */
int ccx_model_add_elastic_engineering_point(CcxModel *model,
                                            ccx_int material_index,
                                            const double constants[9],
                                            double temperature,
                                            CcxError *error)
{
    double matrix[36];
    int status;

    if (constants == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "工程常数数组为空");
        return error->code;
    }
    status = model_engineering_matrix(constants, matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    return model_add_elastic_matrix_point(model, material_index,
                                          CCX_ELASTIC_ENGINEERING, matrix,
                                          temperature, error);
}
