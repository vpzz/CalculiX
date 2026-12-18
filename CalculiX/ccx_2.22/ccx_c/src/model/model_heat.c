/*
 * 模型数据：model_heat 源文件。
 * 处理稳态热传导材料导热系数与物理常数的保存。
 */

#include "model_internal.h"

/*
 * 为材料保存各向同性常值导热系数。
 * model：模型；material_index：材料的 0 基索引；value：导热系数；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料索引无效、重复定义或数值非正非有限返回
 * 相应错误码。
 */
int ccx_model_set_conductivity(CcxModel *model, ccx_int material_index,
                               double value, CcxError *error)
{
    CcxMaterial *material;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "导热系数引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (!isfinite(value) || !(value > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料 *CONDUCTIVITY 导热系数必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    if (material->conductivity_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料 *CONDUCTIVITY 重复定义：%s", material->name);
        return error->code;
    }
    material->conductivity = value;
    material->conductivity_defined = 1;
    return CCX_OK;
}

/*
 * 为材料保存常值比热容。
 * model：模型；material_index：材料的 0 基索引；value：比热容；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料索引无效、重复定义或数值非正非有限返回
 * 相应错误码。
 */
int ccx_model_set_specific_heat(CcxModel *model, ccx_int material_index,
                                double value, CcxError *error)
{
    CcxMaterial *material;

    if (model == NULL || material_index < 0 ||
        material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "比热容引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[material_index];
    if (!isfinite(value) || !(value > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料 *SPECIFIC HEAT 比热容必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    if (material->specific_heat_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料 *SPECIFIC HEAT 重复定义：%s", material->name);
        return error->code;
    }
    material->specific_heat = value;
    material->specific_heat_defined = 1;
    return CCX_OK;
}

/*
 * 保存 *PHYSICAL CONSTANTS 的 ABSOLUTE ZERO 常数。
 * model：模型；value：绝对零度偏移量，允许为负有限数；error：错误对象。
 * 返回值：成功返回 CCX_OK，非有限、重复定义或模型为空返回相应错误码。
 */
int ccx_model_set_absolute_zero(CcxModel *model, double value,
                                CcxError *error)
{
    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "设置 ABSOLUTE ZERO 时模型为空");
        return error->code;
    }
    if (!isfinite(value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PHYSICAL CONSTANTS 的 ABSOLUTE ZERO 必须为有限数");
        return error->code;
    }
    if (model->absolute_zero_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PHYSICAL CONSTANTS 的 ABSOLUTE ZERO 重复定义");
        return error->code;
    }
    model->absolute_zero = value;
    model->absolute_zero_defined = 1;
    return CCX_OK;
}

/*
 * 保存 *PHYSICAL CONSTANTS 的 STEFAN BOLTZMANN 常数。
 * model：模型；value：斯特藩-玻尔兹曼常数；error：错误对象。
 * 返回值：成功返回 CCX_OK，非正非有限、重复定义或模型为空返回相应错误码。
 */
int ccx_model_set_stefan_boltzmann(CcxModel *model, double value,
                                   CcxError *error)
{
    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "设置 STEFAN BOLTZMANN 时模型为空");
        return error->code;
    }
    if (!isfinite(value) || !(value > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PHYSICAL CONSTANTS 的 STEFAN BOLTZMANN 必须为正的"
                      "有限数");
        return error->code;
    }
    if (model->stefan_boltzmann_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*PHYSICAL CONSTANTS 的 STEFAN BOLTZMANN 重复定义");
        return error->code;
    }
    model->stefan_boltzmann = value;
    model->stefan_boltzmann_defined = 1;
    return CCX_OK;
}
