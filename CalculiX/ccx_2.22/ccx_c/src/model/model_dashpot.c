/*
 * 模型数据：阻尼器常值与频率相关阻尼器表源文件。
 */

#include "model_internal.h"

/*
 * 校验频率相关阻尼器表数据点。
 * points：系数与频率数据点数组；point_count：数据点数量；error：错误对象。
 * 要求至少两个点、全部数值有限、频率非负且严格递增、系数非负。
 * 返回值：有效返回 CCX_OK，否则返回 CCX_ERR_INPUT 或 CCX_ERR_MODEL。
 */
static int dashpot_table_points_validate(const CcxDashpotPoint *points,
                                         size_t point_count,
                                         CcxError *error)
{
    size_t i;

    if (points == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "频率相关阻尼器表数据为空");
        return error->code;
    }
    if (point_count < 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "频率相关阻尼器表至少需要 2 个数据点");
        return error->code;
    }
    for (i = 0; i < point_count; ++i) {
        if (!isfinite(points[i].coefficient) ||
            points[i].coefficient < 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "阻尼器表阻尼系数必须为非负有限数");
            return error->code;
        }
        if (!isfinite(points[i].frequency) || points[i].frequency < 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "阻尼器表频率必须为非负有限数");
            return error->code;
        }
        if (i > 0 &&
            !(points[i].frequency > points[i - 1].frequency)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "阻尼器表频率必须严格递增（不允许重复或递减）");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 校验并收集阻尼器定义引用的单元集合与自由度。
 * model：模型；elset_name：单元集合名称；dof1、dof2：DASHPOT1/2 方向自由度，
 * DASHPOTA 为 0；set_index_out：输出单元集合索引；error：错误对象。
 * 要求集合存在且非空、成员均为阻尼器单元、自由度合法且尚未定义。
 * 返回值：有效返回 CCX_OK，否则返回相应错误码。
 */
static int dashpot_target_validate(const CcxModel *model,
                                   const char *elset_name, int dof1, int dof2,
                                   ccx_int *set_index_out, CcxError *error)
{
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    size_t i;

    if (model == NULL || elset_name == NULL || set_index_out == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "阻尼器定义参数无效");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "阻尼器定义引用了不存在或为空的单元集合：%s",
                      elset_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "阻尼器单元集合引用了不存在的单元：%" PRId64,
                          model->element_sets[set_index].ids[i]);
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_DASHPOT) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "阻尼器定义只能赋予阻尼器单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (info->type == CCX_ELEMENT_DASHPOTA) {
            if (dof1 != 0 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "DASHPOTA 不接受方向自由度行");
                return error->code;
            }
        } else if (info->type == CCX_ELEMENT_DASHPOT1) {
            if (dof1 < 1 || dof1 > 6 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "DASHPOT1 需要一个 1 到 6 的方向自由度");
                return error->code;
            }
        } else if (dof1 < 1 || dof1 > 6 || dof2 < 1 || dof2 > 6) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "DASHPOT2 需要两个 1 到 6 的方向自由度");
            return error->code;
        }
        if (model->elements[element_index].dashpot_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "阻尼器定义重复：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    *set_index_out = set_index;
    return CCX_OK;
}

/*
 * 把阻尼器定义写入单元集合内全部阻尼器单元。
 * model：模型；set_index：单元集合索引；dof1、dof2：方向自由度；
 * coefficient：常值阻尼系数，频率表约定为 0；table_index：频率表索引，
 * 常值定义为 -1。调用前已完成全部校验，本函数只更新单元字段。
 */
static void dashpot_target_assign(CcxModel *model, ccx_int set_index,
                                  int dof1, int dof2, double coefficient,
                                  ccx_int table_index)
{
    size_t i;
    ccx_int element_index;

    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        model->elements[element_index].dashpot_defined = 1;
        model->elements[element_index].dashpot_coefficient = coefficient;
        model->elements[element_index].dashpot_table_index = table_index;
        model->elements[element_index].dashpot_dof1 = dof1;
        model->elements[element_index].dashpot_dof2 = dof2;
    }
}

/*
 * 为单元集合中的阻尼器单元设置常值线性阻尼系数。
 * model：模型；elset_name：阻尼器单元集合；dof1、dof2：方向自由度；
 * coefficient：阻尼系数；error：错误对象。静态分析中阻尼器不产生刚度。
 * 所有单元先完整校验后写入，失败时不修改任何阻尼器单元。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_dashpot(CcxModel *model, const char *elset_name,
                          int dof1, int dof2, double coefficient,
                          CcxError *error)
{
    ccx_int set_index;
    int status;

    if (!(coefficient > 0.0) || !isfinite(coefficient)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "阻尼系数必须为正的有限数");
        return error->code;
    }
    status = dashpot_target_validate(model, elset_name, dof1, dof2,
                                     &set_index, error);
    if (status != CCX_OK) {
        return status;
    }
    dashpot_target_assign(model, set_index, dof1, dof2, coefficient,
                          CCX_INDEX_NONE);
    return CCX_OK;
}

/*
 * 为单元集合中的阻尼器单元设置频率相关阻尼表。
 * model：模型；elset_name：阻尼器单元集合；dof1、dof2：方向自由度；
 * points：系数与频率数据点数组；point_count：数据点数量；error：错误对象。
 * 表和单元先完整校验再深拷贝写入，任一步失败不修改模型表数组或单元字段。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_dashpot_table(CcxModel *model, const char *elset_name,
                                int dof1, int dof2,
                                const CcxDashpotPoint *points,
                                size_t point_count, CcxError *error)
{
    ccx_int set_index;
    ccx_int table_index;
    CcxDashpotTable *table;
    CcxDashpotPoint *stored_points;
    size_t i;
    int status;

    status = dashpot_table_points_validate(points, point_count, error);
    if (status != CCX_OK) {
        return status;
    }
    if (point_count > SIZE_MAX / sizeof(*stored_points)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "频率相关阻尼器表点数过大");
        return error->code;
    }
    status = dashpot_target_validate(model, elset_name, dof1, dof2,
                                     &set_index, error);
    if (status != CCX_OK) {
        return status;
    }
    stored_points = (CcxDashpotPoint *)malloc(
        point_count * sizeof(*stored_points));
    if (stored_points == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配频率相关阻尼器表数据失败");
        return error->code;
    }
    for (i = 0; i < point_count; ++i) {
        stored_points[i] = points[i];
    }
    status = reserve_array((void **)&model->dashpot_tables,
                           &model->dashpot_table_capacity,
                           (size_t)model->dashpot_table_count + 1,
                           sizeof(*model->dashpot_tables),
                           "频率相关阻尼器表数组", error);
    if (status != CCX_OK) {
        free(stored_points);
        return status;
    }
    table_index = model->dashpot_table_count;
    table = &model->dashpot_tables[table_index];
    table->points = stored_points;
    table->count = point_count;
    table->capacity = point_count;
    ++model->dashpot_table_count;
    dashpot_target_assign(model, set_index, dof1, dof2, 0.0, table_index);
    return CCX_OK;
}

/*
 * 校验模型中全部频率相关阻尼器表及其与阻尼器单元的关联。
 * model：模型；error：错误对象。
 * 返回值：全部有效返回 CCX_OK，否则返回相应错误码。
 */
int ccx_model_validate_dashpot_tables(const CcxModel *model, CcxError *error)
{
    ccx_int i;
    size_t element_index;
    int status;

    if (model == NULL) {
        return CCX_OK;
    }
    for (i = 0; i < model->dashpot_table_count; ++i) {
        const CcxDashpotTable *table = &model->dashpot_tables[i];

        if (table->points == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "频率相关阻尼器表数据为空：%" PRId64, i);
            return error->code;
        }
        if (table->count > table->capacity) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "频率相关阻尼器表容量无效：%" PRId64, i);
            return error->code;
        }
        status = dashpot_table_points_validate(table->points, table->count,
                                               error);
        if (status != CCX_OK) {
            return status;
        }
    }
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);

        if (info == NULL || info->category != CCX_CATEGORY_DASHPOT) {
            continue;
        }
        if (element->dashpot_table_index != CCX_INDEX_NONE &&
            (element->dashpot_table_index < 0 ||
             element->dashpot_table_index >= model->dashpot_table_count)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "阻尼器单元引用了不存在的频率表：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 判断模型中是否包含频率相关阻尼器表。
 * model：模型。
 * 返回值：存在频率相关阻尼器表或单元引用时返回 1，否则返回 0。
 */
int ccx_model_has_frequency_dependent_dashpot(const CcxModel *model)
{
    size_t i;

    if (model == NULL) {
        return 0;
    }
    if (model->dashpot_table_count > 0) {
        return 1;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(model->elements[i].type);

        if (info != NULL && info->category == CCX_CATEGORY_DASHPOT &&
            model->elements[i].dashpot_table_index != CCX_INDEX_NONE) {
            return 1;
        }
    }
    return 0;
}

/*
 * 按频率查询频率相关阻尼器表中的阻尼系数。
 * model：模型；table_index：表索引；frequency：查询频率（cycles/time）；
 * coefficient：输出阻尼系数；error：错误对象。
 * 表内按频率分段线性插值，低于首点取首系数、高于末点取末系数。
 * 返回值：成功返回 CCX_OK，索引、频率或表数据无效返回相应错误码。
 */
int ccx_model_dashpot_coefficient_at(const CcxModel *model,
                                     ccx_int table_index, double frequency,
                                     double *coefficient, CcxError *error)
{
    const CcxDashpotTable *table;
    const CcxDashpotPoint *points;
    size_t count;
    size_t hi;
    double value;
    int status;

    if (model == NULL || coefficient == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "频率相关阻尼器表查询参数为空");
        return error->code;
    }
    if (!isfinite(frequency) || frequency < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "阻尼器表查询频率必须为非负有限数");
        return error->code;
    }
    if (table_index < 0 || table_index >= model->dashpot_table_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "频率相关阻尼器表索引无效：%" PRId64, table_index);
        return error->code;
    }
    table = &model->dashpot_tables[table_index];
    status = dashpot_table_points_validate(table->points, table->count,
                                           error);
    if (status != CCX_OK) {
        return status;
    }
    points = table->points;
    count = table->count;
    if (frequency <= points[0].frequency) {
        value = points[0].coefficient;
    } else if (frequency >= points[count - 1].frequency) {
        value = points[count - 1].coefficient;
    } else {
        hi = 1;
        while (hi < count && points[hi].frequency < frequency) {
            ++hi;
        }
        if (points[hi].frequency == frequency) {
            value = points[hi].coefficient;
        } else {
            double span = points[hi].frequency - points[hi - 1].frequency;
            double ratio = (frequency - points[hi - 1].frequency) / span;

            value = points[hi - 1].coefficient +
                    ratio * (points[hi].coefficient -
                             points[hi - 1].coefficient);
        }
    }
    if (!isfinite(value) || value < 0.0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "频率相关阻尼器表插值系数无效");
        return error->code;
    }
    *coefficient = value;
    return CCX_OK;
}

/*
 * 查询单个阻尼器单元在给定频率下的阻尼系数。
 * model：模型；element：阻尼器单元；frequency：查询频率（cycles/time）；
 * coefficient：输出阻尼系数；error：错误对象。常值阻尼器直接返回保存系数，
 * 频率相关阻尼器按表插值。
 * 返回值：成功返回 CCX_OK，单元、频率或表无效返回相应错误码。
 */
int ccx_model_element_dashpot_coefficient(const CcxModel *model,
                                          const CcxElement *element,
                                          double frequency,
                                          double *coefficient,
                                          CcxError *error)
{
    const CcxElementTypeInfo *info;

    if (model == NULL || element == NULL || coefficient == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "阻尼器系数查询参数为空");
        return error->code;
    }
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_DASHPOT) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是阻尼器单元");
        return error->code;
    }
    if (!element->dashpot_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "阻尼器单元缺少 *DASHPOT 定义：%" PRId64, element->id);
        return error->code;
    }
    if (element->dashpot_table_index != CCX_INDEX_NONE) {
        return ccx_model_dashpot_coefficient_at(
            model, element->dashpot_table_index, frequency, coefficient,
            error);
    }
    if (!isfinite(element->dashpot_coefficient) ||
        element->dashpot_coefficient < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "阻尼器系数必须为非负有限数：%" PRId64, element->id);
        return error->code;
    }
    *coefficient = element->dashpot_coefficient;
    return CCX_OK;
}
