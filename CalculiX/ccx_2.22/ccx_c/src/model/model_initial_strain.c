/*
 * 模型数据：初始塑性应变存储与校验。
 */

#include "model_internal.h"

/*
 * 判断单元类型是否支持三维实体初始塑性应变定义。
 * type：单元类型。
 * 返回值：属于 C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R 返回 1，
 * 其他类型（含 C3D8I、二维实体和非实体单元）返回 0。
 */
int ccx_model_solid_supports_initial_plastic_strain(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_C3D4:
    case CCX_ELEMENT_C3D6:
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8R:
    case CCX_ELEMENT_C3D10:
    case CCX_ELEMENT_C3D15:
    case CCX_ELEMENT_C3D20:
    case CCX_ELEMENT_C3D20R:
        return 1;
    default:
        return 0;
    }
}

/*
 * 校验初始塑性应变目标单元和积分点位置是否有效。
 * model：模型；element_index：从 0 开始的单元数组索引；point_index：从 0
 * 开始的积分点序号；error：错误对象。
 * 返回值：有效返回 CCX_OK；单元索引越界、已移除、非支持的三维实体或积分点
 * 越界返回相应错误码。
 */
int ccx_model_initial_plastic_strain_location(const CcxModel *model,
                                              ccx_int element_index,
                                              int point_index,
                                              CcxError *error)
{
    const CcxElement *element;
    const CcxElementTypeInfo *info;

    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "初始塑性应变模型为空");
        return error->code;
    }
    if (element_index < 0 || element_index >= model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "初始塑性应变引用了不存在的单元索引");
        return error->code;
    }
    element = &model->elements[element_index];
    if (element->removed) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始塑性应变不支持已移除单元：%" PRId64,
                      element->id);
        return error->code;
    }
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 3 ||
        !ccx_model_solid_supports_initial_plastic_strain(element->type)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始塑性应变只支持三维实体单元 "
                      "C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R：%" PRId64
                      "（%s）",
                      element->id,
                      info != NULL ? info->name : "未知");
        return error->code;
    }
    if (point_index < 0 ||
        point_index >= info->integration_point_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "初始塑性应变积分点号超出单元积分点范围：单元 %" PRId64
                      " 的积分点号应在 1 到 %d",
                      element->id, info->integration_point_count);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 设置某单元某积分点的初始塑性应变；同一位置重复定义时后写覆盖。
 * model：模型；element_index：单元数组索引；point_index：从 0 开始的积分点
 * 序号；values：六个应变分量；error：错误对象。
 * 返回值：成功返回 CCX_OK；位置无效、数值非有限或内存不足返回相应错误码。
 */
int ccx_model_set_initial_plastic_strain(CcxModel *model,
                                         ccx_int element_index,
                                         int point_index,
                                         const double values[6],
                                         CcxError *error)
{
    ccx_int i;
    CcxInitialPlasticStrain *new_entries;
    size_t new_capacity;
    size_t index;
    int status;

    if (values == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "初始塑性应变数值为空");
        return error->code;
    }
    status = ccx_model_initial_plastic_strain_location(
        model, element_index, point_index, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 6; ++i) {
        if (!isfinite(values[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "初始塑性应变分量必须为有限数：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    for (i = 0; i < model->initial_plastic_strain_count; ++i) {
        CcxInitialPlasticStrain *entry =
            &model->initial_plastic_strains[i];

        if (entry->element_index == element_index &&
            entry->integration_point == point_index) {
            memcpy(entry->values, values, 6 * sizeof(double));
            model->initial_plastic_strain_defined = 1;
            return CCX_OK;
        }
    }
    if ((size_t)model->initial_plastic_strain_count ==
        model->initial_plastic_strain_capacity) {
        new_capacity = (model->initial_plastic_strain_capacity == 0)
                           ? 8
                           : model->initial_plastic_strain_capacity * 2;
        if (new_capacity <
                model->initial_plastic_strain_capacity ||
            new_capacity > SIZE_MAX / sizeof(*model->initial_plastic_strains)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "初始塑性应变记录数量过多");
            return error->code;
        }
        new_entries = (CcxInitialPlasticStrain *)realloc(
            model->initial_plastic_strains,
            new_capacity * sizeof(*model->initial_plastic_strains));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配初始塑性应变记录失败");
            return error->code;
        }
        model->initial_plastic_strains = new_entries;
        model->initial_plastic_strain_capacity = new_capacity;
    }
    index = (size_t)model->initial_plastic_strain_count;
    model->initial_plastic_strains[index].element_index = element_index;
    model->initial_plastic_strains[index].integration_point = point_index;
    memcpy(model->initial_plastic_strains[index].values, values,
           6 * sizeof(double));
    ++model->initial_plastic_strain_count;
    model->initial_plastic_strain_defined = 1;
    return CCX_OK;
}

/*
 * 查询某单元某积分点的已定义初始塑性应变。
 * model：模型；element_index：单元数组索引；point_index：从 0 开始的积分点
 * 序号；values：输出六分量数组，允许为 NULL。
 * 返回值：找到记录返回 1，否则返回 0。
 */
int ccx_model_get_initial_plastic_strain(const CcxModel *model,
                                         ccx_int element_index,
                                         int point_index, double values[6])
{
    ccx_int i;

    if (model == NULL) {
        return 0;
    }
    if (values != NULL) {
        memset(values, 0, 6 * sizeof(*values));
    }
    for (i = 0; i < model->initial_plastic_strain_count; ++i) {
        const CcxInitialPlasticStrain *entry =
            &model->initial_plastic_strains[i];

        if (entry->element_index == element_index &&
            entry->integration_point == point_index) {
            if (values != NULL) {
                memcpy(values, entry->values, 6 * sizeof(*values));
            }
            return 1;
        }
    }
    return 0;
}

/*
 * 提取某单元全部积分点的初始塑性应变稠密数组，未定义积分点填零；
 * 剪应变分量由输入张量约定乘 2 转为项目内部工程剪应变约定。
 * model：模型；element_index：单元数组索引；point_count：积分点数量；
 * values：输出长度 6*point_count 的数组；nonzero：输出是否存在非零分量，
 * 允许为 NULL。
 * 返回值：成功返回 CCX_OK；参数无效或记录积分点越界返回相应错误码。
 */
int ccx_model_element_initial_plastic_strain(const CcxModel *model,
                                             ccx_int element_index,
                                             int point_count,
                                             double *values, int *nonzero)
{
    ccx_int i;
    int point;
    int has_nonzero = 0;

    if (model == NULL || point_count < 0 ||
        (point_count > 0 && values == NULL)) {
        if (nonzero != NULL) {
            *nonzero = 0;
        }
        return CCX_ERR_MODEL;
    }
    if (point_count > 0) {
        memset(values, 0, (size_t)point_count * 6 * sizeof(*values));
    }
    for (i = 0; i < model->initial_plastic_strain_count; ++i) {
        const CcxInitialPlasticStrain *entry =
            &model->initial_plastic_strains[i];

        if (entry->element_index != element_index) {
            continue;
        }
        if (entry->integration_point < 0 ||
            entry->integration_point >= point_count) {
            return CCX_ERR_MODEL;
        }
        for (point = 0; point < 6; ++point) {
            double value = entry->values[point];

            if (point >= 3) {
                value *= 2.0;
            }
            values[entry->integration_point * 6 + point] = value;
            if (value != 0.0) {
                has_nonzero = 1;
            }
        }
    }
    if (nonzero != NULL) {
        *nonzero = has_nonzero;
    }
    return CCX_OK;
}
