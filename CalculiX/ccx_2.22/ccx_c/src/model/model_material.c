/*
 * 模型数据：model_material 源文件。
 */

#include "model_internal.h"
#include "material.h"

/*
 * 判断材料是否已定义各向异性热膨胀（ORTHO 或 ANISO）。
 * material：材料对象。返回值：已定义且类型非各向同性返回 1，否则返回 0。
 */
static int material_has_anisotropic_expansion(const CcxMaterial *material)
{
    return material->expansion_defined &&
           material->expansion_type != CCX_EXPANSION_ISOTROPIC;
}

/*
 * 校验热膨胀类型与六分量系数，并规范化为类型对应的六分量形式。
 * expansion_type：热膨胀类型编号 0/1/2；coefficients：输入六个系数；
 * canonical：输出规范化后的六个系数（ISO 三正分量相同、ORTHO 后三为零）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，类型无效或系数非有限返回相应错误码。
 */
static int model_expansion_validate(int expansion_type,
                                    const double coefficients[6],
                                    double canonical[6], CcxError *error)
{
    int i;

    if (expansion_type != CCX_EXPANSION_ISOTROPIC &&
        expansion_type != CCX_EXPANSION_ORTHOTROPIC &&
        expansion_type != CCX_EXPANSION_ANISOTROPIC) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "热膨胀类型无效");
        return error->code;
    }
    if (coefficients == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "热膨胀系数数组为空");
        return error->code;
    }
    for (i = 0; i < 6; ++i) {
        if (!isfinite(coefficients[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "热膨胀系数必须为有限数");
            return error->code;
        }
    }
    memset(canonical, 0, 6 * sizeof(*canonical));
    if (expansion_type == CCX_EXPANSION_ISOTROPIC) {
        canonical[0] = coefficients[0];
        canonical[1] = coefficients[0];
        canonical[2] = coefficients[0];
    } else if (expansion_type == CCX_EXPANSION_ORTHOTROPIC) {
        canonical[0] = coefficients[0];
        canonical[1] = coefficients[1];
        canonical[2] = coefficients[2];
    } else {
        memcpy(canonical, coefficients, 6 * sizeof(*canonical));
    }
    return CCX_OK;
}

/*
 * 检查各向异性热膨胀与材料非线性定义的组合冲突。
 * material：材料对象；expansion_type：待保存的膨胀类型；error：错误对象。
 * 返回值：组合允许返回 CCX_OK，ORTHO/ANISO 与 *PLASTIC、*CYCLIC HARDENING、
 * *CREEP、*HYPERELASTIC 或 *HYPERFOAM 组合返回 CCX_ERR_UNSUPPORTED。
 */
static int model_expansion_check_combinations(const CcxMaterial *material,
                                              int expansion_type,
                                              CcxError *error)
{
    if (expansion_type == CCX_EXPANSION_ISOTROPIC) {
        return CCX_OK;
    }
    if (material->plastic_defined || material->creep_defined ||
        material->hyperelastic_defined || material->hyperfoam_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性热膨胀不支持与塑性、循环硬化、蠕变或"
                      "超弹性组合：%s",
                      material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 检查材料非线性定义与已有各向异性热膨胀的组合冲突。
 * material：材料对象；feature：当前定义的功能名称；error：错误对象。
 * 返回值：允许返回 CCX_OK，材料已有 ORTHO/ANISO 热膨胀时返回
 * CCX_ERR_UNSUPPORTED。
 */
static int model_material_check_anisotropic_expansion(
    const CcxMaterial *material, const char *feature, CcxError *error)
{
    if (material_has_anisotropic_expansion(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性热膨胀不支持与 %s 组合：%s", feature,
                      material->name);
        return error->code;
    }
    return CCX_OK;
}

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
 * 支持各向同性及各向异性线弹性材料，后者与 *PLASTIC 仅允许各向同性硬化
 * 或纯蠕变组合，不支持与 *HYPERELASTIC 组合；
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
    if (material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *CREEP 和 *MOHR COULOMB：%s",
                      material->name);
        return error->code;
    }
    if (model_material_check_anisotropic_expansion(
            material, "*CREEP", error) != CCX_OK) {
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material) &&
        material->plastic_defined &&
        material->plastic_hardening != CCX_PLASTIC_HARDENING_ISOTROPIC) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性与 *PLASTIC "
                      "非各向同性硬化和 *CREEP 组合不支持：%s",
                      material->name);
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *CREEP 和 *HYPERELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined &&
        material->plastic_hardening == CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 Johnson-Cook *PLASTIC 和 *CREEP：%s",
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
    if (material->density_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能混合常值和温度相关密度数据：%s",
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
 * 向材料追加一个温度相关质量密度数据点。
 * model：模型；material_index：材料索引；density：该温度下的正密度；
 * temperature：数据点温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效、常值与温度数据混用、密度非正、
 * 温度非有限或非严格递增返回相应错误码。首个数据点同时写入材料常量
 * 密度字段以兼容仅读取常值密度的既有路径。
 */
int ccx_model_add_density_point(CcxModel *model, ccx_int material_index,
                                double density, double temperature,
                                CcxError *error)
{
    CcxMaterial *material;
    int status;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "密度数据点引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->density_defined &&
        !material->density_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能混合常值和温度相关密度数据：%s",
                      material->name);
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料密度必须为正的有限数：%s", material->name);
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "密度数据温度必须为有限数：%s", material->name);
        return error->code;
    }
    if (material->density_point_count > 0 &&
        !(temperature >
          material->density_points[material->density_point_count - 1]
              .temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "密度数据温度必须严格递增：%s", material->name);
        return error->code;
    }
    status = reserve_array((void **)&material->density_points,
                           &material->density_point_capacity,
                           (size_t)material->density_point_count + 1,
                           sizeof(*material->density_points),
                           "温度相关密度数据", error);
    if (status != CCX_OK) {
        return status;
    }
    material->density_points[material->density_point_count].temperature =
        temperature;
    material->density_points[material->density_point_count].density = density;
    ++material->density_point_count;
    if (!material->density_defined) {
        material->density = density;
    }
    material->density_defined = 1;
    material->density_temperature_dependent = 1;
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
    double coefficients[6];

    coefficients[0] = expansion;
    coefficients[1] = expansion;
    coefficients[2] = expansion;
    coefficients[3] = 0.0;
    coefficients[4] = 0.0;
    coefficients[5] = 0.0;
    return ccx_model_set_expansion_vector(
        model, material_index, CCX_EXPANSION_ISOTROPIC, coefficients,
        zero_temperature, error);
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
    double coefficients[6];

    coefficients[0] = expansion;
    coefficients[1] = expansion;
    coefficients[2] = expansion;
    coefficients[3] = 0.0;
    coefficients[4] = 0.0;
    coefficients[5] = 0.0;
    return ccx_model_add_expansion_point_vector(
        model, material_index, CCX_EXPANSION_ISOTROPIC, coefficients,
        temperature, zero_temperature, error);
}

/*
 * 为材料设置常值六分量热膨胀系数向量和参考温度。
 * model：模型；material_index：材料索引；expansion_type：热膨胀类型
 * （ISO/ORTHO/ANISO）；coefficients：输入六分量系数，顺序 xx、yy、zz、xy、
 * xz、yz，后三个为工程剪应变热膨胀系数；zero_temperature：*EXPANSION 的
 * ZERO 参考温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，重复定义、常值与温度数据混用、类型无效、数值
 * 非有限或与材料非线性组合冲突返回相应错误码。校验全部通过后才写入材料
 * 的 expansion_type、expansion_vector、expansion 与 expansion_zero 字段。
 */
int ccx_model_set_expansion_vector(CcxModel *model, ccx_int material_index,
                                   int expansion_type,
                                   const double coefficients[6],
                                   double zero_temperature, CcxError *error)
{
    CcxMaterial *material;
    double canonical[6];
    int status;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热膨胀引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->expansion_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料热膨胀重复定义：%s",
                      material->name);
        return error->code;
    }
    if (material->expansion_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时使用常值和温度相关热膨胀数据：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(zero_temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "热膨胀参数必须为有限数：%s",
                      material->name);
        return error->code;
    }
    status = model_expansion_validate(expansion_type, coefficients,
                                      canonical, error);
    if (status != CCX_OK) {
        return status;
    }
    status = model_expansion_check_combinations(material, expansion_type,
                                                error);
    if (status != CCX_OK) {
        return status;
    }
    material->expansion_type = expansion_type;
    memcpy(material->expansion_vector, canonical,
           sizeof(material->expansion_vector));
    material->expansion = canonical[0];
    material->expansion_zero = zero_temperature;
    material->expansion_defined = 1;
    return CCX_OK;
}

/*
 * 向材料追加一个温度相关六分量热膨胀系数数据点。
 * model：模型；material_index：材料索引；expansion_type：热膨胀类型；
 * coefficients：该温度下的六分量系数；temperature：数据点温度；
 * zero_temperature：*EXPANSION 的 ZERO 参考温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效、混用常值数据、类型混用、温度非递增、
 * ZERO 不一致、数值无效或与材料非线性组合冲突返回相应错误码。数据点按
 * 温度严格递增保存，ZERO 参考温度在数据点间必须一致。
 */
int ccx_model_add_expansion_point_vector(CcxModel *model,
                                         ccx_int material_index,
                                         int expansion_type,
                                         const double coefficients[6],
                                         double temperature,
                                         double zero_temperature,
                                         CcxError *error)
{
    CcxMaterial *material;
    double canonical[6];
    CcxExpansionPoint *point;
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
    if (material->expansion_defined &&
        material->expansion_type != expansion_type) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能混用不同类型的热膨胀系数：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(temperature) || !isfinite(zero_temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "热膨胀参数必须为有限数：%s", material->name);
        return error->code;
    }
    status = model_expansion_validate(expansion_type, coefficients,
                                      canonical, error);
    if (status != CCX_OK) {
        return status;
    }
    status = model_expansion_check_combinations(material, expansion_type,
                                                error);
    if (status != CCX_OK) {
        return status;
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
    point = &material->expansion_points[material->expansion_point_count];
    memset(point, 0, sizeof(*point));
    point->temperature = temperature;
    point->expansion = canonical[0];
    memcpy(point->coefficients, canonical, sizeof(point->coefficients));
    ++material->expansion_point_count;
    material->expansion_temperature_dependent = 1;
    if (!material->expansion_defined) {
        material->expansion_type = expansion_type;
        memcpy(material->expansion_vector, canonical,
               sizeof(material->expansion_vector));
        material->expansion = canonical[0];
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
 * 屈服应力必须为正有限数，允许非单调（含负斜率软化）曲线。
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
 * 段内应变严格递增，屈服应力必须为正有限数并允许非单调（含负斜率软化）变化，
 * 各温度段的温度必须严格递增。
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
    if (material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *PLASTIC 和 *MOHR COULOMB：%s",
                      material->name);
        return error->code;
    }
    if (model_material_check_anisotropic_expansion(
            material, "*PLASTIC", error) != CCX_OK) {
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
    if (!isfinite(yield_stress) || yield_stress < 0.0 ||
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
    if (material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *PLASTIC 和 *MOHR COULOMB：%s",
                      material->name);
        return error->code;
    }
    if (model_material_check_anisotropic_expansion(
            material, "*PLASTIC", error) != CCX_OK) {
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
        hardening != CCX_PLASTIC_HARDENING_COMBINED &&
        hardening != CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "不支持的塑性硬化类型：%d", hardening);
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material) &&
        material->creep_defined &&
        hardening != CCX_PLASTIC_HARDENING_ISOTROPIC) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性与 *PLASTIC "
                      "非各向同性硬化和 *CREEP 组合不支持：%s",
                      material->name);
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
 * 保存 Mohr-Coulomb 材料的内摩擦角与剪胀角并换算参数 k、m。
 * model：模型；material_index：材料索引；phi：内摩擦角（度）；
 * psi：剪胀角（度）；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料状态、组合、角度范围或换算参数无效返回
 * 相应错误码。要求材料已定义各向同性常值 *ELASTIC，未与其他非线性材料
 * 或温度相关弹性/膨胀组合，phi 在 (0,90) 度内、psi 在 [0,90) 度内，
 * 换算参数 k=(1+sinφ)/(1-sinφ)、m=(1+sinψ)/(1-sinψ) 为有限正数。
 */
int ccx_model_set_mohr_coulomb(CcxModel *model, ccx_int material_index,
                               double phi, double psi, CcxError *error)
{
    CcxMaterial *material;
    const double pi = 4.0 * atan(1.0);
    double sin_phi;
    double sin_psi;
    double denominator;
    double k;
    double m;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料 *MOHR COULOMB 定义重复：%s", material->name);
        return error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MOHR COULOMB 前必须定义 *ELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_type != CCX_ELASTIC_ISOTROPIC) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*MOHR COULOMB 仅支持各向同性线弹性：%s",
                      material->name);
        return error->code;
    }
    if (material->elastic_temperature_dependent ||
        material->expansion_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*MOHR COULOMB 不支持温度相关弹性或膨胀数据：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined || material->creep_defined ||
        material->hyperelastic_defined || material->hyperfoam_defined ||
        material->johnson_cook_defined ||
        material->johnson_cook_rate_defined ||
        material->cyclic_point_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *MOHR COULOMB 与 其他材料非线性：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(phi) || !(phi > 0.0 && phi < 90.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Mohr-Coulomb 内摩擦角 phi 必须在 (0,90) 度内：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(psi) || !(psi >= 0.0 && psi < 90.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Mohr-Coulomb 剪胀角 psi 必须在 [0,90) 度内：%s",
                      material->name);
        return error->code;
    }
    sin_phi = sin(phi * pi / 180.0);
    sin_psi = sin(psi * pi / 180.0);
    denominator = 1.0 - sin_phi;
    if (!(denominator > 0.0) || !isfinite(denominator)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Mohr-Coulomb 内摩擦角换算分母非正：%s",
                      material->name);
        return error->code;
    }
    k = (1.0 + sin_phi) / denominator;
    denominator = 1.0 - sin_psi;
    if (!(denominator > 0.0) || !isfinite(denominator)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Mohr-Coulomb 剪胀角换算分母非正：%s",
                      material->name);
        return error->code;
    }
    m = (1.0 + sin_psi) / denominator;
    if (!isfinite(k) || !(k > 1.0) || !isfinite(m) || !(m > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Mohr-Coulomb 换算参数 k、m 无效：%s",
                      material->name);
        return error->code;
    }
    material->mohr_coulomb_k = k;
    material->mohr_coulomb_m = m;
    material->mohr_coulomb_defined = 1;
    return CCX_OK;
}

/*
 * 向 Mohr-Coulomb 粘聚力-等效塑性应变曲线追加一个数据点。
 * model：模型；material_index：材料索引；cohesion：粘聚力；
 * equivalent_plastic_strain：等效塑性应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，缺少 *MOHR COULOMB、重复/非法数值或曲线顺序
 * 无效返回相应错误码。首点等效塑性应变必须为 0，后续严格递增；
 * 粘聚力与应变均为有限非负数。
 */
int ccx_model_add_mohr_hardening_point(CcxModel *model,
                                       ccx_int material_index,
                                       double cohesion,
                                       double equivalent_plastic_strain,
                                       CcxError *error)
{
    CcxMaterial *material;
    CcxPlasticPoint *point;
    int status;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 硬化数据引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (!material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MOHR COULOMB HARDENING 前必须定义 *MOHR COULOMB：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(cohesion) || cohesion < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Mohr-Coulomb 粘聚力必须为非负有限数：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(equivalent_plastic_strain) ||
        equivalent_plastic_strain < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Mohr-Coulomb 等效塑性应变必须为非负有限数：%s",
                      material->name);
        return error->code;
    }
    if (material->mohr_point_count == 0) {
        if (fabs(equivalent_plastic_strain) > 1.0e-14) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*MOHR COULOMB HARDENING 第一个数据点的"
                          "等效塑性应变必须为 0：%s", material->name);
            return error->code;
        }
    } else if (!(equivalent_plastic_strain >
                 material->mohr_points[material->mohr_point_count - 1]
                     .plastic_strain)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MOHR COULOMB HARDENING 等效塑性应变必须严格递增：%s",
                      material->name);
        return error->code;
    }
    status = reserve_array((void **)&material->mohr_points,
                           &material->mohr_point_capacity,
                           (size_t)material->mohr_point_count + 1,
                           sizeof(*material->mohr_points),
                           "*MOHR COULOMB HARDENING 曲线", error);
    if (status != CCX_OK) {
        return status;
    }
    point = &material->mohr_points[material->mohr_point_count++];
    point->yield_stress = cohesion;
    point->plastic_strain = equivalent_plastic_strain;
    point->temperature = 0.0;
    material->mohr_hardening_defined = 1;
    return CCX_OK;
}

/*
 * 保存 Johnson-Cook 塑性参数并校验数据行。
 * model：模型；material_index：材料的 0 基索引；a、b、n、m：Johnson-Cook
 * 参数 A、B、硬化指数 n 和温度软化指数 m；thermal_defined：非零表示数据行
 * 给出了 Tmelt（5 或 6 字段）；tmelt、ttransition：熔化温度和转变温度。
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料状态、组合或参数无效返回相应错误码。
 * 要求材料已处于 HARDENING=JOHNSON COOK 的 *PLASTIC 定义序列、具有各向同性
 * *ELASTIC，且不与蠕变、超弹性、循环硬化或各向异性热膨胀组合；A>0、B>=0、
 * n>0、m>0，热参数必须为有限数。
 */
int ccx_model_set_johnson_cook(CcxModel *model, ccx_int material_index,
                               double a, double b, double n, double m,
                               int thermal_defined, double tmelt,
                               double ttransition, CcxError *error)
{
    CcxMaterial *material;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 参数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (material->plastic_hardening != CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "材料未设置为 Johnson-Cook 硬化类型：%s",
                      material->name);
        return error->code;
    }
    if (material->plastic_defined || material->johnson_cook_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料 Johnson-Cook 塑性定义重复：%s", material->name);
        return error->code;
    }
    if (model_material_check_anisotropic_expansion(
            material, "*PLASTIC", error) != CCX_OK) {
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性不支持 "
                      "Johnson-Cook *PLASTIC：%s", material->name);
        return error->code;
    }
    if (material->hyperelastic_defined || material->hyperfoam_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料不能同时定义 Johnson-Cook *PLASTIC 和"
                      "*HYPERELASTIC/*HYPERFOAM：%s", material->name);
        return error->code;
    }
    if (material->creep_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 Johnson-Cook *PLASTIC 和 *CREEP：%s",
                      material->name);
        return error->code;
    }
    if (material->cyclic_point_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Johnson-Cook *PLASTIC 不支持 *CYCLIC HARDENING：%s",
                      material->name);
        return error->code;
    }
    if (!material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Johnson-Cook *PLASTIC 前必须定义 *ELASTIC：%s",
                      material->name);
        return error->code;
    }
    if (!isfinite(a) || !(a > 0.0) || !isfinite(b) || b < 0.0 ||
        !isfinite(n) || !(n > 0.0) || !isfinite(m) || !(m > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "Johnson-Cook 参数要求 A>0、B>=0、n>0、m>0 且为有限数：%s",
                      material->name);
        return error->code;
    }
    if (thermal_defined) {
        if (!isfinite(tmelt) || !isfinite(ttransition)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "Johnson-Cook 温度参数必须为有限数：%s",
                          material->name);
            return error->code;
        }
    } else {
        tmelt = 0.0;
        ttransition = 0.0;
    }
    material->johnson_cook_a = a;
    material->johnson_cook_b = b;
    material->johnson_cook_n = n;
    material->johnson_cook_m = m;
    material->johnson_cook_thermal_defined = thermal_defined ? 1 : 0;
    material->johnson_cook_tmelt = tmelt;
    material->johnson_cook_ttransition = ttransition;
    material->johnson_cook_defined = 1;
    material->plastic_defined = 1;
    return CCX_OK;
}

/*
 * 保存 Johnson-Cook 率相关参数 *RATE DEPENDENT。
 * model：模型；material_index：材料的 0 基索引；c：应变率系数 C；
 * epsdot0：参考应变率。error：错误对象。
 * 返回值：成功返回 CCX_OK，顺序、重复、组合或数值无效返回相应错误码。
 * 要求材料已定义 HARDENING=JOHNSON COOK 的 *PLASTIC，C>=0 且 epsdot0>0，
 * 均为有限数；重复定义或作用于其他硬化/无塑性材料明确报错。
 */
int ccx_model_set_rate_dependent(CcxModel *model, ccx_int material_index,
                                 double c, double epsdot0, CcxError *error)
{
    CcxMaterial *material;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "*RATE DEPENDENT 引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (!material->plastic_defined ||
        material->plastic_hardening != CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
        if (material->plastic_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*RATE DEPENDENT 仅支持 HARDENING=JOHNSON COOK 的 "
                          "*PLASTIC：%s", material->name);
        } else {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*RATE DEPENDENT 前必须定义 HARDENING=JOHNSON COOK "
                          "的 *PLASTIC：%s", material->name);
        }
        return error->code;
    }
    if (material->johnson_cook_rate_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料 *RATE DEPENDENT 定义重复：%s", material->name);
        return error->code;
    }
    if (!isfinite(c) || c < 0.0 || !isfinite(epsdot0) || !(epsdot0 > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*RATE DEPENDENT 要求 C>=0、epsdot0>0 且为有限数：%s",
                      material->name);
        return error->code;
    }
    material->johnson_cook_c = c;
    material->johnson_cook_epsdot0 = epsdot0;
    material->johnson_cook_rate_defined = 1;
    return CCX_OK;
}

/*
 * 向材料的 *CYCLIC HARDENING 各向同性硬化曲线追加数据点。
 * model：模型；material_index：材料数组索引；yield_stress：von Mises 屈服应力；
 * plastic_strain：对应等效塑性应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料类型、曲线顺序或数值无效返回相应错误码。
 * 要求材料已定义 *PLASTIC 且硬化类型为 COMBINED；首点等效塑性应变为 0，
 * 后续应变严格递增，屈服应力必须为正有限数并允许非单调（含负斜率软化）曲线。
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
 * 每个温度段首点应变为 0、段内应变严格递增，屈服应力必须为正有限数并允许
 * 非单调（含负斜率软化）变化，各温度段的温度必须严格递增。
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
    if (material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *CYCLIC HARDENING 和 *MOHR COULOMB：%s",
                      material->name);
        return error->code;
    }
    if (model_material_check_anisotropic_expansion(
            material, "*CYCLIC HARDENING", error) != CCX_OK) {
        return error->code;
    }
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
    if (material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *HYPERELASTIC 和 *MOHR COULOMB：%s",
                      material->name);
        return error->code;
    }
    if (model_material_check_anisotropic_expansion(
            material, "*HYPERELASTIC", error) != CCX_OK) {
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
    if (material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *HYPERELASTIC 和 *MOHR COULOMB：%s",
                      material->name);
        return error->code;
    }
    if (model_material_check_anisotropic_expansion(
            material, "*HYPERELASTIC", error) != CCX_OK) {
        return error->code;
    }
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
    if (material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *HYPERELASTIC 和 *MOHR COULOMB：%s",
                      material->name);
        return error->code;
    }
    if (model_material_check_anisotropic_expansion(
            material, "*HYPERELASTIC", error) != CCX_OK) {
        return error->code;
    }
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
    if (model_material_check_anisotropic_expansion(
            &model->materials[material_index], "*HYPERELASTIC",
            error) != CCX_OK) {
        return error->code;
    }
    if (parameters == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "超弹性参数数组为空");
        return error->code;
    }
    if (model->materials[material_index].mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *HYPERELASTIC 和 *MOHR COULOMB：%s",
                      model->materials[material_index].name);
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
    if (material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料不能同时定义 *HYPERFOAM 和 *MOHR COULOMB：%s",
                      material->name);
        return error->code;
    }
    if (model_material_check_anisotropic_expansion(
            material, "*HYPERFOAM", error) != CCX_OK) {
        return error->code;
    }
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
