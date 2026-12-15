/*
 * 模型数据：model_material 源文件。
 */

#include "model_internal.h"
#include "material.h"

/*
 * 为材料设置线弹性常数，校验弹性模量、泊松比及重复定义。
 * model：模型；material_index：材料的 0 基索引；young：弹性模量；
 * poisson：泊松比；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_elastic(CcxModel *model, ccx_int material_index, double young,
                          double poisson, CcxError *error)
{
    CcxMaterial *material;

    if (material_index < 0 || material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "弹性常数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料弹性常数重复定义：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时使用常值和温度相关弹性数据：%s",
                      material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *ELASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*ELASTIC 必须定义在 *PLASTIC 之前：%s",
                      material->name);
        return error->code;
    }
    if (!(young > 0.0) || !isfinite(young)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "弹性模量必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    if (!(poisson > -1.0 && poisson < 0.5) || !isfinite(poisson)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "泊松比必须在 (-1, 0.5) 内：%s",
                      material->name);
        return error->code;
    }
    material->young = young;
    material->poisson = poisson;
    material->elastic_defined = 1;
    return CCX_OK;
}

/*
 * 为材料保存已组装的各向异性或正交各向异性 6x6 弹性矩阵。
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
                      "各向异性/正交各向异性线弹性不支持与 *CREEP 组合：%s",
                      material->name);
        return error->code;
    }
    if (material->expansion_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性线弹性不支持与 *EXPANSION 组合：%s",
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
    static const int map[6][6] = {
        {0, 1, 3, 6, 10, 15},
        {1, 2, 4, 7, 11, 16},
        {3, 4, 5, 8, 12, 17},
        {6, 7, 8, 9, 13, 18},
        {10, 11, 12, 13, 14, 19},
        {15, 16, 17, 18, 19, 20}
    };
    double matrix[36];
    int i;
    int j;

    if (constants == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "各向异性弹性常数数组为空");
        return error->code;
    }
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            matrix[i * 6 + j] = constants[map[i][j]];
        }
    }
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
    memset(matrix, 0, sizeof(matrix));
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
    return model_set_elastic_matrix(model, material_index,
                                    CCX_ELASTIC_ORTHOTROPIC, matrix, error);
}

/*
 * 向材料追加一个温度相关线弹性数据点。
 * model：模型；material_index：材料的 0 基索引；young：该温度下的弹性模量；
 * poisson：泊松比；temperature：数据点温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效、混用常值数据、温度非递增或数值无效
 * 返回相应错误码。数据点按温度严格递增保存，首个数据点同时写入材料常值
 * 字段作为旧接口和接触罚刚度的回退值；弹性点数组由模型拥有。
 */
int ccx_model_add_elastic_point(CcxModel *model, ccx_int material_index,
                                double young, double poisson,
                                double temperature, CcxError *error)
{
    CcxMaterial *material;
    int status;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "弹性数据点引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *ELASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*ELASTIC 必须定义在 *PLASTIC 之前：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined &&
        !material->elastic_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能混合常值和温度相关弹性数据：%s",
                      material->name);
        return error->code;
    }
    if (!(young > 0.0) || !isfinite(young)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "弹性模量必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    if (!(poisson > -1.0 && poisson < 0.5) || !isfinite(poisson)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "泊松比必须在 (-1, 0.5) 内：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "弹性数据温度必须为有限数：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_point_count > 0 &&
        !(temperature >
          material->elastic_points[material->elastic_point_count - 1]
              .temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "弹性数据温度必须严格递增：%s", material->name);
        return error->code;
    }
    status = reserve_array((void **)&material->elastic_points,
                           &material->elastic_point_capacity,
                           (size_t)material->elastic_point_count + 1,
                           sizeof(*material->elastic_points),
                           "温度相关弹性数据", error);
    if (status != CCX_OK) {
        return status;
    }
    material->elastic_points[material->elastic_point_count].temperature =
        temperature;
    material->elastic_points[material->elastic_point_count].young = young;
    material->elastic_points[material->elastic_point_count].poisson = poisson;
    ++material->elastic_point_count;
    material->elastic_temperature_dependent = 1;
    if (!material->elastic_defined) {
        material->young = young;
        material->poisson = poisson;
    }
    material->elastic_defined = 1;
    return CCX_OK;
}

/*
 * 为材料设置 Norton 蠕变参数并校验适用范围。
 * model：模型；material_index：材料的 0 基索引；a：蠕变系数 A；
 * n：应力指数 n；m：时间硬化指数 m；error：错误对象。
 * 返回值：成功返回 CCX_OK，位置、重复定义、材料组合或数值无效返回相应错误码。
 * 只接受各向同性线弹性材料，不支持与 *PLASTIC 或 *HYPERELASTIC 组合；
 * A 和 n 必须为正，m 必须为非负有限数。
 */
int ccx_model_set_creep(CcxModel *model, ccx_int material_index,
                        double a, double n, double m, CcxError *error)
{
    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "蠕变参数引用了不存在的材料");
        return error->code;
    }
    if (model->materials[material_index].creep_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料蠕变定义重复：%s",
                      model->materials[material_index].name);
        return error->code;
    }
    return ccx_model_add_creep_point(model, material_index, a, n, m, 0.0, 0,
                                     error);
}

/*
 * 向材料的 Norton 蠕变数据表追加一个温度点。
 * model：模型；material_index：材料索引；a：Norton 系数 A；
 * n：应力指数 n；m：时间硬化指数 m；temperature：数据点温度；
 * has_temperature：非零表示该数据行给出了温度列；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，位置、材料组合、温度顺序或数值无效返回相应错误码。
 * 同一材料不能混用带温度列和无温度列的数据行；无温度列时只允许一行数据；
 * 带温度列时各数据点温度必须严格递增，a、n 必须为正，m 必须非负。
 */
int ccx_model_add_creep_point(CcxModel *model, ccx_int material_index,
                              double a, double n, double m,
                              double temperature, int has_temperature,
                              CcxError *error)
{
    CcxMaterial *material;
    CcxCreepPoint *points;
    size_t new_capacity;
    int temperature_mode = has_temperature ? 1 : 0;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "蠕变参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (ccx_material_is_anisotropic_elastic(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性线弹性不支持 *CREEP：%s",
                      material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *CREEP 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前实现不支持 *CREEP 与 *PLASTIC 同时定义：%s",
                      material->name);
        return error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CREEP 前必须定义 *ELASTIC：%s", material->name);
        return error->code;
    }
    if (!(a > 0.0) || !isfinite(a)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Norton 蠕变系数 A 必须为正的有限数：%s", material->name);
        return error->code;
    }
    if (!(n > 0.0) || !isfinite(n)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Norton 应力指数 n 必须为正的有限数：%s", material->name);
        return error->code;
    }
    if (!(m >= 0.0) || !isfinite(m)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Norton 时间硬化指数 m 必须为非负有限数：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CREEP 温度必须为有限数：%s", material->name);
        return error->code;
    }
    if (material->creep_point_count == 0) {
        material->creep_temperature_dependent = temperature_mode;
    } else {
        const CcxCreepPoint *last;

        if (temperature_mode != material->creep_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CREEP 不能混用常值和温度相关数据行：%s",
                          material->name);
            return error->code;
        }
        last = &material->creep_points[material->creep_point_count - 1];
        if (!material->creep_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CREEP 多个数据行必须给出严格递增的温度：%s",
                          material->name);
            return error->code;
        }
        if (!(temperature > last->temperature)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CREEP 数据温度必须严格递增：%s", material->name);
            return error->code;
        }
    }
    if ((size_t)material->creep_point_count ==
        material->creep_point_capacity) {
        new_capacity = (material->creep_point_capacity == 0)
                           ? 4
                           : material->creep_point_capacity * 2;
        if (new_capacity < material->creep_point_capacity ||
            new_capacity > SIZE_MAX / sizeof(*points)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "*CREEP 数据点过多");
            return error->code;
        }
        points = (CcxCreepPoint *)realloc(
            material->creep_points, new_capacity * sizeof(*points));
        if (points == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配 *CREEP 数据失败");
            return error->code;
        }
        material->creep_points = points;
        material->creep_point_capacity = new_capacity;
    }
    points = &material->creep_points[material->creep_point_count++];
    points->a = a;
    points->n = n;
    points->m = m;
    points->temperature = temperature;
    if (material->creep_point_count == 1) {
        material->creep_a = a;
        material->creep_n = n;
        material->creep_m = m;
    }
    material->creep_defined = 1;
    return CCX_OK;
}

/*
 * 为材料设置质量密度，校验正值和重复定义。
 * model：模型；material_index：材料索引；density：质量密度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_density(CcxModel *model, ccx_int material_index, double density,
                          CcxError *error)
{
    CcxMaterial *material;

    if (material_index < 0 || material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "密度引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->density_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料密度重复定义：%s",
                      material->name);
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料密度必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    material->density = density;
    material->density_defined = 1;
    return CCX_OK;
}

/*
 * 为材料设置常热膨胀系数和参考温度，校验重复定义和数值有限性。
 * model：模型；material_index：材料索引；expansion：热膨胀系数；
 * zero_temperature：*EXPANSION 的 ZERO 参考温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_expansion(CcxModel *model, ccx_int material_index,
                            double expansion, double zero_temperature,
                            CcxError *error)
{
    CcxMaterial *material;

    if (material_index < 0 || material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热膨胀引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->expansion_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料热膨胀重复定义：%s",
                      material->name);
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性线弹性不支持 *EXPANSION：%s",
                      material->name);
        return error->code;
    }
    if (material->expansion_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时使用常值和温度相关热膨胀数据：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(expansion) || !isfinite(zero_temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "热膨胀参数必须为有限数：%s",
                      material->name);
        return error->code;
    }
    material->expansion = expansion;
    material->expansion_zero = zero_temperature;
    material->expansion_defined = 1;
    return CCX_OK;
}

/*
 * 向材料追加一个温度相关热膨胀系数数据点。
 * model：模型；material_index：材料的 0 基索引；expansion：该温度下的热膨胀
 * 系数；temperature：数据点温度；zero_temperature：*EXPANSION 的 ZERO 参考
 * 温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效、混用常值数据、温度非递增或数值无效
 * 返回相应错误码。数据点按温度严格递增保存，ZERO 参考温度在数据点间必须
 * 一致；膨胀点数组由模型拥有。
 */
int ccx_model_add_expansion_point(CcxModel *model, ccx_int material_index,
                                  double expansion, double temperature,
                                  double zero_temperature, CcxError *error)
{
    CcxMaterial *material;
    int status;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热膨胀数据点引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->expansion_defined &&
        !material->expansion_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能混合常值和温度相关热膨胀数据：%s",
                      material->name);
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性线弹性不支持 *EXPANSION：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(expansion) || !isfinite(temperature) ||
        !isfinite(zero_temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "热膨胀参数必须为有限数：%s", material->name);
        return error->code;
    }
    if (material->expansion_point_count > 0) {
        if (zero_temperature != material->expansion_zero) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热膨胀数据点的 ZERO 参考温度必须一致：%s",
                          material->name);
            return error->code;
        }
        if (!(temperature >
              material->expansion_points[material->expansion_point_count - 1]
                  .temperature)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热膨胀数据温度必须严格递增：%s", material->name);
            return error->code;
        }
    }
    status = reserve_array((void **)&material->expansion_points,
                           &material->expansion_point_capacity,
                           (size_t)material->expansion_point_count + 1,
                           sizeof(*material->expansion_points),
                           "温度相关热膨胀数据", error);
    if (status != CCX_OK) {
        return status;
    }
    material->expansion_points[material->expansion_point_count].temperature =
        temperature;
    material->expansion_points[material->expansion_point_count].expansion =
        expansion;
    ++material->expansion_point_count;
    material->expansion_temperature_dependent = 1;
    if (!material->expansion_defined) {
        material->expansion = expansion;
        material->expansion_zero = zero_temperature;
    }
    material->expansion_defined = 1;
    return CCX_OK;
}

/*
 * 向材料硬化曲线追加一个屈服应力-等效塑性应变数据点。
 * model：模型；material_index：材料索引；yield_stress：屈服应力；
 * plastic_strain：等效塑性应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料、曲线顺序或数值无效返回相应错误码。
 * 第一个数据点的等效塑性应变必须为 0，后续数据点应变必须严格递增，
 * 屈服应力不得下降。
 */
int ccx_model_add_plastic_point(CcxModel *model, ccx_int material_index,
                                double yield_stress, double plastic_strain,
                                CcxError *error)
{
    return ccx_model_add_plastic_point_temperature(
        model, material_index, yield_stress, plastic_strain, 0.0, 0, error);
}

/*
 * 向材料 *PLASTIC 硬化曲线追加一个数据点，支持温度分段数据表。
 * model：模型；material_index：材料索引；yield_stress：屈服应力；
 * plastic_strain：等效塑性应变；temperature：数据点温度；
 * has_temperature：非零表示该数据行给出了温度列；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料、曲线顺序或数值无效返回相应错误码。
 * 同一材料不能混用常值行和温度相关行；每个温度段的第一个数据点应变必须为 0，
 * 段内应变严格递增且屈服应力不下降，各温度段的温度必须严格递增。
 */
int ccx_model_add_plastic_point_temperature(CcxModel *model,
                                            ccx_int material_index,
                                            double yield_stress,
                                            double plastic_strain,
                                            double temperature,
                                            int has_temperature,
                                            CcxError *error)
{
    CcxMaterial *material;
    CcxPlasticPoint *points;
    size_t new_capacity;
    CcxPlasticPoint *last;
    int temperature_mode = has_temperature ? 1 : 0;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "塑性参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (ccx_material_is_anisotropic_elastic(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性线弹性不支持 *PLASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *PLASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PLASTIC 前必须定义 *ELASTIC：%s", material->name);
        return error->code;
    }
    if (!isfinite(yield_stress) || !(yield_stress > 0.0) ||
        !isfinite(plastic_strain) || plastic_strain < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "塑性数据必须为有限正值：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PLASTIC 温度必须为有限数：%s", material->name);
        return error->code;
    }
    if (material->plastic_point_count == 0) {
        material->plastic_temperature_dependent = temperature_mode;
        if (fabs(plastic_strain) > 1.0e-14) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*PLASTIC 第一个数据点的等效塑性应变必须为 0：%s",
                          material->name);
            return error->code;
        }
    } else {
        if (temperature_mode != material->plastic_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*PLASTIC 不能混用常值和温度相关数据行：%s",
                          material->name);
            return error->code;
        }
        last = &material->plastic_points[material->plastic_point_count - 1];
        if (material->plastic_temperature_dependent &&
            temperature < last->temperature) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*PLASTIC 数据温度必须严格递增：%s",
                          material->name);
            return error->code;
        }
        if (material->plastic_temperature_dependent &&
            temperature > last->temperature) {
            if (fabs(plastic_strain) > 1.0e-14) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*PLASTIC 每个温度段的第一个数据点等效塑性应变必须为 0：%s",
                              material->name);
                return error->code;
            }
        } else {
            if (!(plastic_strain > last->plastic_strain)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*PLASTIC 等效塑性应变必须严格递增：%s",
                              material->name);
                return error->code;
            }
            if (yield_stress < last->yield_stress) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "当前实现只支持非软化塑性硬化曲线：%s",
                              material->name);
                return error->code;
            }
        }
    }
    if ((size_t)material->plastic_point_count == material->plastic_point_capacity) {
        new_capacity = (material->plastic_point_capacity == 0)
                           ? 8
                           : material->plastic_point_capacity * 2;
        if (new_capacity < material->plastic_point_capacity ||
            new_capacity > SIZE_MAX / sizeof(*points)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "塑性硬化曲线数据过多");
            return error->code;
        }
        points = (CcxPlasticPoint *)realloc(
            material->plastic_points, new_capacity * sizeof(*points));
        if (points == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配塑性硬化曲线失败");
            return error->code;
        }
        material->plastic_points = points;
        material->plastic_point_capacity = new_capacity;
    }
    points = &material->plastic_points[material->plastic_point_count++];
    points->yield_stress = yield_stress;
    points->plastic_strain = plastic_strain;
    points->temperature = temperature;
    material->plastic_defined = 1;
    return CCX_OK;
}

/*
 * 设置材料的 J2 塑性硬化类型。
 * model：模型；material_index：材料数组索引；hardening：硬化类型编号，
 * 0 为各向同性、1 为随动、2 为混合；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或硬化类型无效返回相应错误码。
 * 若已定义 *CYCLIC HARDENING 曲线，则只允许把类型设为混合硬化。
 */
int ccx_model_set_plastic_hardening(CcxModel *model, ccx_int material_index,
                                    int hardening, CcxError *error)
{
    CcxMaterial *material;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "塑性硬化类型引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (ccx_material_is_anisotropic_elastic(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性线弹性不支持 *PLASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *PLASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (hardening != CCX_PLASTIC_HARDENING_ISOTROPIC &&
        hardening != CCX_PLASTIC_HARDENING_KINEMATIC &&
        hardening != CCX_PLASTIC_HARDENING_COMBINED) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "不支持的塑性硬化类型：%d", hardening);
        return error->code;
    }
    if (material->cyclic_point_count > 0 &&
        hardening != CCX_PLASTIC_HARDENING_COMBINED) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CYCLIC HARDENING 只能用于 HARDENING=COMBINED：%s",
                      material->name);
        return error->code;
    }
    material->plastic_hardening = hardening;
    return CCX_OK;
}

/*
 * 向材料的 *CYCLIC HARDENING 各向同性硬化曲线追加数据点。
 * model：模型；material_index：材料数组索引；yield_stress：von Mises 屈服应力；
 * plastic_strain：对应等效塑性应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料类型、曲线顺序或数值无效返回相应错误码。
 * 要求材料已定义 *PLASTIC 且硬化类型为 COMBINED；首点等效塑性应变为 0，
 * 后续应变严格递增且屈服应力不下降。
 */
int ccx_model_add_cyclic_point(CcxModel *model, ccx_int material_index,
                               double yield_stress, double plastic_strain,
                               CcxError *error)
{
    return ccx_model_add_cyclic_point_temperature(
        model, material_index, yield_stress, plastic_strain, 0.0, 0, error);
}

/*
 * 向材料 *CYCLIC HARDENING 曲线追加一个数据点，支持温度分段数据表。
 * model：模型；material_index：材料索引；yield_stress：屈服应力；
 * plastic_strain：等效塑性应变；temperature：数据点温度；
 * has_temperature：非零表示该数据行给出了温度列；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料、硬化类型、曲线顺序或数值无效返回相应错误码。
 * 要求材料已定义 *PLASTIC 且硬化类型为 COMBINED；不能混用常值行和温度相关行；
 * 每个温度段首点应变为 0、段内应变严格递增且屈服应力不下降，
 * 各温度段的温度必须严格递增。
 */
int ccx_model_add_cyclic_point_temperature(CcxModel *model,
                                           ccx_int material_index,
                                           double yield_stress,
                                           double plastic_strain,
                                           double temperature,
                                           int has_temperature,
                                           CcxError *error)
{
    CcxMaterial *material;
    CcxPlasticPoint *points;
    size_t new_capacity;
    CcxPlasticPoint *last;
    int temperature_mode = has_temperature ? 1 : 0;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "*CYCLIC HARDENING 引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *PLASTIC 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (!material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CYCLIC HARDENING 前必须定义 *PLASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_hardening != CCX_PLASTIC_HARDENING_COMBINED) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CYCLIC HARDENING 只能用于 HARDENING=COMBINED：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(yield_stress) || !(yield_stress > 0.0) ||
        !isfinite(plastic_strain) || plastic_strain < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CYCLIC HARDENING 数据必须为有限正值：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CYCLIC HARDENING 温度必须为有限数：%s",
                      material->name);
        return error->code;
    }
    if (material->cyclic_point_count == 0) {
        material->cyclic_temperature_dependent = temperature_mode;
        if (fabs(plastic_strain) > 1.0e-14) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CYCLIC HARDENING 第一个数据点的等效塑性应变必须为 0：%s",
                          material->name);
            return error->code;
        }
    } else {
        if (temperature_mode != material->cyclic_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CYCLIC HARDENING 不能混用常值和温度相关数据行：%s",
                          material->name);
            return error->code;
        }
        last = &material->cyclic_points[material->cyclic_point_count - 1];
        if (material->cyclic_temperature_dependent &&
            temperature < last->temperature) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CYCLIC HARDENING 数据温度必须严格递增：%s",
                          material->name);
            return error->code;
        }
        if (material->cyclic_temperature_dependent &&
            temperature > last->temperature) {
            if (fabs(plastic_strain) > 1.0e-14) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*CYCLIC HARDENING 每个温度段的第一个数据点等效塑性应变必须为 0：%s",
                              material->name);
                return error->code;
            }
        } else {
            if (!(plastic_strain > last->plastic_strain)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*CYCLIC HARDENING 等效塑性应变必须严格递增：%s",
                              material->name);
                return error->code;
            }
            if (yield_stress < last->yield_stress) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "当前实现只支持非软化 *CYCLIC HARDENING 曲线：%s",
                              material->name);
                return error->code;
            }
        }
    }
    if ((size_t)material->cyclic_point_count == material->cyclic_point_capacity) {
        new_capacity = (material->cyclic_point_capacity == 0)
                           ? 8
                           : material->cyclic_point_capacity * 2;
        if (new_capacity < material->cyclic_point_capacity ||
            new_capacity > SIZE_MAX / sizeof(*points)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "*CYCLIC HARDENING 曲线数据过多");
            return error->code;
        }
        points = (CcxPlasticPoint *)realloc(
            material->cyclic_points, new_capacity * sizeof(*points));
        if (points == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 *CYCLIC HARDENING 曲线失败");
            return error->code;
        }
        material->cyclic_points = points;
        material->cyclic_point_capacity = new_capacity;
    }
    points = &material->cyclic_points[material->cyclic_point_count++];
    points->yield_stress = yield_stress;
    points->plastic_strain = plastic_strain;
    points->temperature = temperature;
    return CCX_OK;
}

/*
 * 为材料设置可压缩 Neo-Hooke 超弹性参数。
 * model：模型；material_index：材料索引；c10：Neo-Hooke 参数 C10；
 * d1：可压缩性参数 D1；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或参数无效返回相应错误码。
 */
int ccx_model_set_hyperelastic_neo_hooke(CcxModel *model,
                                         ccx_int material_index, double c10,
                                         double d1, CcxError *error)
{
    CcxMaterial *material;

    if (material_index < 0 || material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "超弹性参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料超弹性定义重复：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined || material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *HYPERELASTIC 与 *ELASTIC/*PLASTIC：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(c10) || !(c10 > 0.0) || !isfinite(d1) || !(d1 > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Neo-Hooke 参数 C10 和 D1 必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    material->hyperelastic_defined = 1;
    material->hyperelastic_model = 1;
    material->hyperelastic_c10 = c10;
    material->hyperelastic_d1 = d1;
    return CCX_OK;
}

/*
 * 为材料设置可压缩 Ogden 超弹性参数。
 * model：模型；material_index：材料数组索引；order：Ogden 阶数，范围 1 到 3；
 * mu：长度 3 的 μ_i 数组，i=0..order-1 有效；alpha：长度 3 的 α_i 数组；
 * d：长度 3 的体积参数 D_i 数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或参数无效返回相应错误码。
 * 要求各 α_i 非零、初始剪切模量 sum(0.5*μ_i*α_i) 为正、各 D_i 为正；
 * 未使用的高阶数组项被清零。
 */
int ccx_model_set_hyperelastic_ogden(CcxModel *model, ccx_int material_index,
                                     int order, const double mu[3],
                                     const double alpha[3],
                                     const double d[3], CcxError *error)
{
    CcxMaterial *material;
    double shear_modulus = 0.0;
    int i;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "Ogden 参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (order < 1 || order > 3) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Ogden 阶数必须为 1 到 3：%s", material->name);
        return error->code;
    }
    if (mu == NULL || alpha == NULL || d == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "Ogden 参数数组为空");
        return error->code;
    }
    for (i = 0; i < order; ++i) {
        if (!isfinite(mu[i]) || !isfinite(alpha[i]) ||
            !isfinite(d[i]) || !(d[i] > 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "Ogden 参数必须为有限数且 D_i 为正：%s",
                          material->name);
            return error->code;
        }
        if (alpha[i] == 0.0) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "Ogden 指数 α_i 不能为 0：%s", material->name);
            return error->code;
        }
        shear_modulus += mu[i];
    }
    if (!isfinite(shear_modulus) || !(shear_modulus > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Ogden 初始剪切模量必须为正：%s", material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料超弹性定义重复：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined || material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *HYPERELASTIC 与 *ELASTIC/*PLASTIC：%s",
                      material->name);
        return error->code;
    }
    material->hyperelastic_defined = 1;
    material->hyperelastic_model = 5;
    material->hyperelastic_order = order;
    for (i = 0; i < 3; ++i) {
        material->hyperelastic_ogden_mu[i] = (i < order) ? mu[i] : 0.0;
        material->hyperelastic_ogden_alpha[i] = (i < order) ? alpha[i] : 0.0;
        material->hyperelastic_d[i] = (i < order) ? d[i] : 0.0;
    }
    return CCX_OK;
}

/*
 * 为材料设置高阶多项式或减缩多项式超弹性参数。
 * model：模型；material_index：材料数组索引；order：阶数，范围 1 到 3；
 * reduced：非零表示减缩多项式，零表示完整多项式；
 * c：长度 9 的多项式系数数组，按 C10,C01,C20,C11,C02,C30,C21,C12,C03
 * 排列；减缩多项式只使用 C10、C20、C30 对应的 c[0]、c[2]、c[5]；
 * d：长度 3 的体积参数 D_i 数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或参数无效返回相应错误码。
 * 要求完整多项式 C10+C01 为正、减缩多项式 C10 为正且各 D_i 为正；
 * 未使用的系数和体积参数被清零。
 */
int ccx_model_set_hyperelastic_polynomial(CcxModel *model,
                                          ccx_int material_index, int order,
                                          int reduced, const double c[9],
                                          const double d[3], CcxError *error)
{
    CcxMaterial *material;
    int i;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "多项式超弹性参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (order < 1 || order > 3) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "多项式超弹性阶数必须为 1 到 3：%s", material->name);
        return error->code;
    }
    if (c == NULL || d == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "多项式超弹性参数数组为空");
        return error->code;
    }
    for (i = 0; i < 9; ++i) {
        if (!isfinite(c[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "多项式超弹性系数必须为有限数：%s", material->name);
            return error->code;
        }
    }
    for (i = 0; i < order; ++i) {
        if (!isfinite(d[i]) || !(d[i] > 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "多项式超弹性 D_%d 必须为正：%s", i + 1,
                          material->name);
            return error->code;
        }
    }
    if (reduced) {
        if (!(c[0] > 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "减缩多项式超弹性需要 C10>0：%s", material->name);
            return error->code;
        }
    } else if (!(c[0] + c[1] > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "多项式超弹性需要 C10+C01>0：%s", material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料超弹性定义重复：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined || material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *HYPERELASTIC 与 *ELASTIC/*PLASTIC：%s",
                      material->name);
        return error->code;
    }
    material->hyperelastic_defined = 1;
    material->hyperelastic_model = reduced ? 7 : 6;
    material->hyperelastic_order = order;
    for (i = 0; i < 9; ++i) {
        material->hyperelastic_poly_c[i] = c[i];
    }
    if (reduced) {
        for (i = 0; i < 9; ++i) {
            if (i != 0 && i != 2 && i != 5) {
                material->hyperelastic_poly_c[i] = 0.0;
            }
        }
        if (order < 2) {
            material->hyperelastic_poly_c[2] = 0.0;
        }
        if (order < 3) {
            material->hyperelastic_poly_c[5] = 0.0;
        }
    } else {
        if (order < 2) {
            for (i = 2; i < 5; ++i) {
                material->hyperelastic_poly_c[i] = 0.0;
            }
        }
        if (order < 3) {
            for (i = 5; i < 9; ++i) {
                material->hyperelastic_poly_c[i] = 0.0;
            }
        }
    }
    for (i = 0; i < 3; ++i) {
        material->hyperelastic_d[i] = (i < order) ? d[i] : 0.0;
    }
    return CCX_OK;
}

/*
 * 为材料设置超弹性模型参数。
 * model：模型；material_index：材料索引；model_kind：1 Neo-Hooke，
 * 2 Mooney-Rivlin，3 Yeoh，4 Arruda-Boyce；parameters：模型参数数组，
 * 按模型依次为：
 *   1：C10、D1；
 *   2：C10、C01、D1；
 *   3：C10、C20、C30、D1、D2、D3；
 *   4：μ、λm、D；
 * parameter_count：parameters 中有效参数个数；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或参数无效返回相应错误码。
 */
int ccx_model_set_hyperelastic(CcxModel *model, ccx_int material_index,
                               int model_kind, const double parameters[6],
                               int parameter_count, CcxError *error)
{
    CcxMaterial *material;
    int expected;
    int i;

    if (material_index < 0 || material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "超弹性参数引用了不存在的材料");
        return error->code;
    }
    if (parameters == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "超弹性参数数组为空");
        return error->code;
    }
    if (model_kind == 1) {
        expected = 2;
    } else if (model_kind == 2 || model_kind == 4) {
        expected = 3;
    } else if (model_kind == 3) {
        expected = 6;
    } else {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "超弹性模型不支持：%d",
                      model_kind);
        return error->code;
    }
    if (parameter_count != expected) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "超弹性模型 %d 需要 %d 个参数", model_kind, expected);
        return error->code;
    }
    for (i = 0; i < parameter_count; ++i) {
        if (!isfinite(parameters[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "超弹性参数必须为有限数：%s",
                          model->materials[material_index].name);
            return error->code;
        }
    }
    if (model_kind == 1 &&
        (!(parameters[0] > 0.0) || !(parameters[1] > 0.0))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Neo-Hooke 参数 C10 和 D1 必须为正：%s",
                      model->materials[material_index].name);
        return error->code;
    }
    if (model_kind == 2 &&
        (!(parameters[0] + parameters[1] > 0.0) ||
         !(parameters[2] > 0.0))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Mooney-Rivlin 需要 C10+C01>0 且 D1>0：%s",
                      model->materials[material_index].name);
        return error->code;
    }
    if (model_kind == 3 &&
        (!(parameters[0] > 0.0) || !(parameters[3] > 0.0) ||
         !(parameters[4] > 0.0) || !(parameters[5] > 0.0))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Yeoh 需要 C10>0 且 D1、D2、D3>0：%s",
                      model->materials[material_index].name);
        return error->code;
    }
    if (model_kind == 4 &&
        (!(parameters[0] > 0.0) || !(parameters[1] > 0.0) ||
         !(parameters[2] > 0.0))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Arruda-Boyce 需要 μ>0、λm>0、D>0：%s",
                      model->materials[material_index].name);
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料超弹性定义重复：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined || material->plastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *HYPERELASTIC 与 *ELASTIC/*PLASTIC：%s",
                      material->name);
        return error->code;
    }
    material->hyperelastic_defined = 1;
    material->hyperelastic_model = model_kind;
    if (model_kind == 1) {
        material->hyperelastic_c10 = parameters[0];
        material->hyperelastic_d1 = parameters[1];
    } else if (model_kind == 2) {
        material->hyperelastic_c10 = parameters[0];
        material->hyperelastic_c01 = parameters[1];
        material->hyperelastic_d1 = parameters[2];
    } else if (model_kind == 3) {
        material->hyperelastic_c10 = parameters[0];
        material->hyperelastic_c20 = parameters[1];
        material->hyperelastic_c30 = parameters[2];
        material->hyperelastic_d1 = parameters[3];
        material->hyperelastic_d2 = parameters[4];
        material->hyperelastic_d3 = parameters[5];
    } else {
        material->hyperelastic_mu = parameters[0];
        material->hyperelastic_lambda_m = parameters[1];
        material->hyperelastic_d1 = parameters[2];
    }
    return CCX_OK;
}

/*
 * 为材料设置泡沫超弹性 *HYPERFOAM 参数。
 * model：模型；material_index：材料数组索引；order：阶数 N，范围 1 到 3；
 * mu、alpha、nu：长度 3 的 μ_i、α_i、ν_i 数组，i=0..order-1 有效；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料、参数、重复定义或材料组合无效返回错误码。
 * 要求各参数有限、α_i 非零、ν_i 在 (-1, 0.5) 内、初始剪切模量 Σμ_i 与
 * 初始体积模量 Σ 2μ_i(1/3+β_i) 均为正；未使用的高阶项被清零。
 */
int ccx_model_set_hyperfoam(CcxModel *model, ccx_int material_index,
                            int order, const double mu[3],
                            const double alpha[3], const double nu[3],
                            CcxError *error)
{
    CcxMaterial *material;
    double shear_modulus = 0.0;
    double bulk_modulus = 0.0;
    double beta;
    int i;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "泡沫超弹性参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (order < 1 || order > 3) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*HYPERFOAM 阶数 N 必须为 1 到 3：%s", material->name);
        return error->code;
    }
    if (mu == NULL || alpha == NULL || nu == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "泡沫超弹性参数数组为空");
        return error->code;
    }
    for (i = 0; i < order; ++i) {
        if (!isfinite(mu[i]) || !isfinite(alpha[i]) ||
            !isfinite(nu[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "泡沫超弹性 μ、α、ν 必须为有限数：%s",
                          material->name);
            return error->code;
        }
        if (alpha[i] == 0.0) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "泡沫超弹性指数 α_%d 不能为 0：%s", i + 1,
                          material->name);
            return error->code;
        }
        if (!(nu[i] > -1.0) || !(nu[i] < 0.5)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "泡沫超弹性 ν_%d 必须在 (-1, 0.5) 内：%s", i + 1,
                          material->name);
            return error->code;
        }
        beta = nu[i] / (1.0 - 2.0 * nu[i]);
        if (!isfinite(beta)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "泡沫超弹性 β_%d 必须为有限数：%s", i + 1,
                          material->name);
            return error->code;
        }
        shear_modulus += mu[i];
        bulk_modulus += 2.0 * mu[i] * (1.0 / 3.0 + beta);
    }
    if (!isfinite(shear_modulus) || !(shear_modulus > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "泡沫超弹性初始剪切模量 Σμ_i 必须为正：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(bulk_modulus) || !(bulk_modulus > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "泡沫超弹性初始体积模量必须为正：%s", material->name);
        return error->code;
    }
    if (material->hyperfoam_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料泡沫超弹性定义重复：%s", material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *HYPERFOAM 与 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_defined || material->plastic_defined ||
        material->creep_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 *HYPERFOAM 与 "
                      "*ELASTIC/*PLASTIC/*CREEP：%s",
                      material->name);
        return error->code;
    }
    material->hyperelastic_defined = 1;
    material->hyperelastic_model = 8;
    material->hyperfoam_defined = 1;
    material->hyperfoam_order = order;
    for (i = 0; i < 3; ++i) {
        material->hyperfoam_mu[i] = (i < order) ? mu[i] : 0.0;
        material->hyperfoam_alpha[i] = (i < order) ? alpha[i] : 0.0;
        material->hyperfoam_nu[i] = (i < order) ? nu[i] : 0.0;
        material->hyperfoam_beta[i] =
            (i < order) ? nu[i] / (1.0 - 2.0 * nu[i]) : 0.0;
    }
    return CCX_OK;
}
