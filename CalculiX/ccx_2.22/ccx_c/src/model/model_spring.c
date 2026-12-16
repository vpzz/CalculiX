/*
 * 模型数据：非线性弹簧曲线源文件。
 */

#include "model_internal.h"

/*
 * 校验一组非线性弹簧曲线数据点。
 * points：数据点数组；point_count：数据点数量；error：错误对象。
 * 要求至少两个点、全部数值有限且位移严格递增。
 * 返回值：有效返回 CCX_OK，否则返回 CCX_ERR_INPUT 或 CCX_ERR_MODEL。
 */
static int spring_points_validate(const CcxSpringCurvePoint *points,
                                  size_t point_count, CcxError *error)
{
    size_t i;

    if (points == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性弹簧曲线数据为空");
        return error->code;
    }
    if (point_count < 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "非线性弹簧曲线至少需要 2 个数据点");
        return error->code;
    }
    for (i = 0; i < point_count; ++i) {
        if (!isfinite(points[i].force) ||
            !isfinite(points[i].displacement)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧曲线数据必须为有限数");
            return error->code;
        }
        if (i > 0 &&
            !(points[i].displacement > points[i - 1].displacement)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧曲线位移必须严格递增");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 校验一组温度相关非线性弹簧曲线温度组。
 * groups：温度组数组；group_count：温度组数量；error：错误对象。
 * 要求至少两个温度组、温度有限且组间严格递增，每个温度组包含至少两个点、
 * 点数据有限且组内位移严格递增。
 * 返回值：有效返回 CCX_OK，否则返回相应错误码。
 */
static int spring_groups_validate(const CcxSpringCurveGroup *groups,
                                  size_t group_count, CcxError *error)
{
    size_t g;
    int status;

    if (groups == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性弹簧温度曲线数据为空");
        return error->code;
    }
    if (group_count < 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "非线性弹簧温度相关曲线至少需要 2 个温度组");
        return error->code;
    }
    for (g = 0; g < group_count; ++g) {
        if (!isfinite(groups[g].temperature)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧曲线温度必须为有限数");
            return error->code;
        }
        if (g > 0 &&
            !(groups[g].temperature > groups[g - 1].temperature)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧温度组温度必须严格递增");
            return error->code;
        }
        if (groups[g].count > groups[g].capacity) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧温度组点数容量无效：%zu", g);
            return error->code;
        }
        status = spring_points_validate(groups[g].points, groups[g].count,
                                        error);
        if (status != CCX_OK) {
            if (groups[g].count < 2) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "非线性弹簧每个温度组至少需要 2 个数据点");
            }
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 校验并收集非线性弹簧定义引用的单元集合与自由度。
 * model：模型；elset_name：单元集合名称；dof1、dof2：SPRING1/2 方向自由度，
 * SPRINGA 为 0；set_index_out：输出单元集合索引；error：错误对象。
 * 要求集合存在且非空、成员均为同一种弹簧类型、自由度合法且弹簧尚未定义。
 * 返回值：有效返回 CCX_OK，否则返回相应错误码。
 */
static int spring_target_validate(const CcxModel *model,
                                  const char *elset_name, int dof1, int dof2,
                                  ccx_int *set_index_out, CcxError *error)
{
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    size_t i;
    int first_type = -1;

    if (model == NULL || elset_name == NULL || set_index_out == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性弹簧定义参数无效");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "非线性弹簧定义引用了不存在或为空的单元集合：%s",
                      elset_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "非线性弹簧单元集合引用了不存在的单元：%" PRId64,
                          model->element_sets[set_index].ids[i]);
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_SPRING) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "非线性弹簧定义只能赋予弹簧单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (first_type < 0) {
            first_type = (int)info->type;
        } else if ((int)info->type != first_type) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "非线性弹簧 ELSET 不能混合不同弹簧类型：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (info->type == CCX_ELEMENT_SPRINGA) {
            if (dof1 != 0 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "SPRINGA 不接受方向自由度行");
                return error->code;
            }
        } else if (info->type == CCX_ELEMENT_SPRING1) {
            if (dof1 < 1 || dof1 > 6 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "SPRING1 需要一个 1 到 6 的方向自由度");
                return error->code;
            }
        } else if (dof1 < 1 || dof1 > 6 || dof2 < 1 || dof2 > 6) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "SPRING2 需要两个 1 到 6 的方向自由度");
            return error->code;
        }
        if (model->elements[element_index].spring_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "弹簧定义重复：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    *set_index_out = set_index;
    return CCX_OK;
}

/*
 * 把已保存曲线索引和方向自由度写入单元集合中的弹簧单元。
 * model：模型；set_index：单元集合索引；dof1、dof2：方向自由度；
 * curve_index：模型曲线数组索引。
 * 无返回值；调用前已完成全部校验，本函数只更新单元字段。
 */
static void spring_target_assign(CcxModel *model, ccx_int set_index,
                                 int dof1, int dof2, ccx_int curve_index)
{
    size_t i;
    ccx_int element_index;

    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        model->elements[element_index].spring_defined = 1;
        model->elements[element_index].spring_stiffness = 0.0;
        model->elements[element_index].spring_dof1 = dof1;
        model->elements[element_index].spring_dof2 = dof2;
        model->elements[element_index].spring_nonlinear = 1;
        model->elements[element_index].spring_curve_index = curve_index;
    }
}

/*
 * 为单元集合中的弹簧单元设置非线性力-位移曲线和方向自由度。
 * model：模型；elset_name：弹簧单元集合；dof1、dof2：SPRING1/2 的自由度编号，
 * SPRINGA 传 0；points：曲线数据点（力,位移）；point_count：点数；error：错误对象。
 * 曲线保存到模型弹簧曲线数组，每个单元记录同一曲线索引；所有单元先校验后写入，
 * 失败时不修改任何弹簧单元或曲线数组。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_spring_nonlinear(CcxModel *model, const char *elset_name,
                                   int dof1, int dof2,
                                   const CcxSpringCurvePoint *points,
                                   size_t point_count, CcxError *error)
{
    ccx_int set_index;
    ccx_int curve_index;
    CcxSpringCurve *curve;
    CcxSpringCurvePoint *stored_points;
    size_t i;
    int status;

    status = spring_points_validate(points, point_count, error);
    if (status != CCX_OK) {
        return status;
    }
    if (point_count > SIZE_MAX / sizeof(*stored_points)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "非线性弹簧曲线点数过大");
        return error->code;
    }
    status = spring_target_validate(model, elset_name, dof1, dof2,
                                    &set_index, error);
    if (status != CCX_OK) {
        return status;
    }
    stored_points = (CcxSpringCurvePoint *)malloc(
        point_count * sizeof(*stored_points));
    if (stored_points == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配非线性弹簧曲线数据失败");
        return error->code;
    }
    for (i = 0; i < point_count; ++i) {
        stored_points[i] = points[i];
    }
    status = reserve_array((void **)&model->spring_curves,
                           &model->spring_curve_capacity,
                           (size_t)model->spring_curve_count + 1,
                           sizeof(*model->spring_curves),
                           "非线性弹簧曲线数组", error);
    if (status != CCX_OK) {
        free(stored_points);
        return status;
    }
    curve_index = model->spring_curve_count;
    curve = &model->spring_curves[curve_index];
    curve->points = stored_points;
    curve->count = point_count;
    curve->capacity = point_count;
    curve->temperature_dependent = 0;
    curve->groups = NULL;
    curve->group_count = 0;
    curve->group_capacity = 0;
    ++model->spring_curve_count;
    spring_target_assign(model, set_index, dof1, dof2, curve_index);
    return CCX_OK;
}

/*
 * 为单元集合中的弹簧单元设置温度相关非线性曲线和方向自由度。
 * model：模型；elset_name：弹簧单元集合；dof1、dof2：SPRING1/2 的方向自由度，
 * SPRINGA 传 0；groups：温度组数组（每组含温度与力-位移点）；group_count：
 * 温度组数量；error：错误对象。
 * 函数先完整校验温度组、点数据和目标弹簧单元，再深拷贝温度组和每个点数组；
 * 任一步失败不修改模型曲线数组或单元字段。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_spring_nonlinear_temperature(
    CcxModel *model, const char *elset_name, int dof1, int dof2,
    const CcxSpringCurveGroup *groups, size_t group_count, CcxError *error)
{
    ccx_int set_index;
    ccx_int curve_index;
    CcxSpringCurve *curve;
    CcxSpringCurveGroup *stored_groups;
    size_t g;
    size_t i;
    int status;

    status = spring_groups_validate(groups, group_count, error);
    if (status != CCX_OK) {
        return status;
    }
    if (group_count > SIZE_MAX / sizeof(*stored_groups)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "非线性弹簧温度组数量过大");
        return error->code;
    }
    status = spring_target_validate(model, elset_name, dof1, dof2,
                                    &set_index, error);
    if (status != CCX_OK) {
        return status;
    }
    stored_groups = (CcxSpringCurveGroup *)calloc(
        group_count, sizeof(*stored_groups));
    if (stored_groups == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配非线性弹簧温度组数组失败");
        return error->code;
    }
    for (g = 0; g < group_count; ++g) {
        stored_groups[g].temperature = groups[g].temperature;
        stored_groups[g].count = groups[g].count;
        stored_groups[g].capacity = groups[g].count;
        stored_groups[g].points = (CcxSpringCurvePoint *)malloc(
            groups[g].count * sizeof(*stored_groups[g].points));
        if (stored_groups[g].points == NULL) {
            for (i = 0; i < g; ++i) {
                free(stored_groups[i].points);
            }
            free(stored_groups);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配非线性弹簧温度组数据点失败");
            return error->code;
        }
        for (i = 0; i < groups[g].count; ++i) {
            stored_groups[g].points[i] = groups[g].points[i];
        }
    }
    status = reserve_array((void **)&model->spring_curves,
                           &model->spring_curve_capacity,
                           (size_t)model->spring_curve_count + 1,
                           sizeof(*model->spring_curves),
                           "非线性弹簧曲线数组", error);
    if (status != CCX_OK) {
        for (g = 0; g < group_count; ++g) {
            free(stored_groups[g].points);
        }
        free(stored_groups);
        return status;
    }
    curve_index = model->spring_curve_count;
    curve = &model->spring_curves[curve_index];
    curve->points = NULL;
    curve->count = 0;
    curve->capacity = 0;
    curve->temperature_dependent = 1;
    curve->groups = stored_groups;
    curve->group_count = group_count;
    curve->group_capacity = group_count;
    ++model->spring_curve_count;
    spring_target_assign(model, set_index, dof1, dof2, curve_index);
    return CCX_OK;
}

/*
 * 校验模型中全部非线性弹簧曲线及其与弹簧单元的关联。
 * model：模型；error：错误对象。
 * 常值曲线校验常值点数组，温度相关曲线校验温度组数与每组点数组。
 * 返回值：全部有效返回 CCX_OK，否则返回相应错误码。
 */
int ccx_model_validate_spring_curves(const CcxModel *model, CcxError *error)
{
    ccx_int i;

    if (model == NULL) {
        return CCX_OK;
    }
    for (i = 0; i < model->spring_curve_count; ++i) {
        const CcxSpringCurve *curve = &model->spring_curves[i];
        int status;

        if (curve->temperature_dependent) {
            if (curve->groups == NULL ||
                curve->group_count > curve->group_capacity) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "非线性弹簧温度曲线温度组容量无效：%" PRId64,
                              i);
                return error->code;
            }
            if (curve->points != NULL || curve->count != 0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "非线性弹簧温度相关曲线不能同时保存常值点：%"
                              PRId64,
                              i);
                return error->code;
            }
            status = spring_groups_validate(curve->groups,
                                            curve->group_count, error);
            if (status != CCX_OK) {
                return status;
            }
            continue;
        }
        if (curve->groups != NULL || curve->group_count != 0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧常值曲线不能同时保存温度组：%" PRId64,
                          i);
            return error->code;
        }
        if (curve->count > curve->capacity) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧曲线容量无效：%" PRId64, i);
            return error->code;
        }
        status = spring_points_validate(curve->points, curve->count, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    for (i = 0; i < model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);

        if (info == NULL) {
            continue;
        }
        if (info->category != CCX_CATEGORY_SPRING) {
            if (element->spring_nonlinear) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "非弹簧单元不能使用非线性弹簧标志：%" PRId64,
                              element->id);
                return error->code;
            }
            continue;
        }
        if (!element->spring_nonlinear) {
            if (element->spring_curve_index != CCX_INDEX_NONE) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "线性弹簧单元不能引用非线性曲线：%" PRId64,
                              element->id);
                return error->code;
            }
            continue;
        }
        if (!element->spring_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "非线性弹簧单元缺少 *SPRING 定义：%" PRId64,
                          element->id);
            return error->code;
        }
        if (element->spring_curve_index < 0 ||
            element->spring_curve_index >= model->spring_curve_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧曲线索引无效：%" PRId64, element->id);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 判断模型中是否存在非线性弹簧单元。
 * model：模型。
 * 返回值：存在 *SPRING,NONLINEAR 弹簧返回 1，否则返回 0。
 */
int ccx_model_has_nonlinear_spring(const CcxModel *model)
{
    ccx_int i;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);

        if (info != NULL && info->category == CCX_CATEGORY_SPRING &&
            element->spring_nonlinear) {
            return 1;
        }
    }
    return 0;
}

/*
 * 判断模型中是否存在使用温度相关曲线的非线性弹簧单元。
 * model：模型。
 * 返回值：存在关联温度相关曲线的非线性弹簧返回 1，否则返回 0。
 */
int ccx_model_has_temperature_dependent_spring(const CcxModel *model)
{
    ccx_int i;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);

        if (info == NULL || info->category != CCX_CATEGORY_SPRING ||
            !element->spring_nonlinear) {
            continue;
        }
        if (element->spring_curve_index >= 0 &&
            element->spring_curve_index < model->spring_curve_count &&
            model->spring_curves[element->spring_curve_index]
                .temperature_dependent) {
            return 1;
        }
    }
    return 0;
}

/*
 * 查询一条非线性弹簧曲线是否为温度相关曲线。
 * model：模型；curve_index：曲线索引。
 * 返回值：有效且为温度相关曲线返回 1，否则返回 0。
 */
int ccx_model_spring_curve_is_temperature_dependent(const CcxModel *model,
                                                    ccx_int curve_index)
{
    if (model == NULL || curve_index < 0 ||
        curve_index >= model->spring_curve_count) {
        return 0;
    }
    return model->spring_curves[curve_index].temperature_dependent ? 1 : 0;
}

/*
 * 在给定力-位移点数组上按旧程序规则计算力和切线。
 * points：数据点数组；count：点数；displacement：相对位移；force：输出力；
 * tangent：输出切线；error：错误对象。
 * 区间内分段线性插值，内部断点取右侧斜率；低于首点或大于等于末点取端点
 * 常值力且切线为零。返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int spring_points_eval(const CcxSpringCurvePoint *points,
                              size_t count, double displacement,
                              double *force, double *tangent,
                              CcxError *error)
{
    size_t i;
    size_t lo;
    size_t hi;
    size_t mid;
    double slope;
    double value;

    if (points == NULL || count < 2) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "非线性弹簧曲线缺少至少两个数据点");
        return error->code;
    }
    for (i = 0; i < count; ++i) {
        if (!isfinite(points[i].force) ||
            !isfinite(points[i].displacement)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧曲线数据必须为有限数");
            return error->code;
        }
        if (i > 0 &&
            !(points[i].displacement > points[i - 1].displacement)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧曲线位移必须严格递增");
            return error->code;
        }
    }
    if (displacement < points[0].displacement) {
        value = points[0].force;
        slope = 0.0;
    } else if (displacement >= points[count - 1].displacement) {
        value = points[count - 1].force;
        slope = 0.0;
    } else {
        lo = 0;
        hi = count - 1;
        while (lo + 1 < hi) {
            mid = lo + (hi - lo) / 2;
            if (points[mid].displacement <= displacement) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        slope = (points[hi].force - points[lo].force) /
                (points[hi].displacement - points[lo].displacement);
        value = points[lo].force +
                slope * (displacement - points[lo].displacement);
    }
    if (!isfinite(value) || !isfinite(slope)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "非线性弹簧曲线插值结果非有限");
        return error->code;
    }
    *force = value;
    *tangent = slope;
    return CCX_OK;
}

/*
 * 按旧程序规则计算非线性弹簧曲线在给定位移处的力和切线（常值温度包装）。
 * model：模型；curve_index：曲线索引；displacement：相对位移或伸长；
 * force：输出弹簧力；tangent：输出力对位移的切线；error：错误对象。
 * 常值曲线按位移分段线性插值；温度相关曲线按查询温度 0 调用温度求值接口。
 * 返回值：成功返回 CCX_OK，否则返回错误码。
 */
int ccx_model_spring_curve_eval(const CcxModel *model, ccx_int curve_index,
                                double displacement, double *force,
                                double *tangent, CcxError *error)
{
    return ccx_model_spring_curve_eval_temperature(
        model, curve_index, displacement, 0.0, force, tangent, error);
}

/*
 * 在给定位移和温度处计算非线性弹簧曲线的力和切线。
 * model：模型；curve_index：曲线索引；displacement：相对位移或伸长；
 * temperature：查询温度；force：输出弹簧力；tangent：输出切线；error：错误对象。
 * 常值曲线忽略温度按位移分段线性插值；温度相关曲线先在每个温度组内按位移
 * 求力和切线（同一插值与端点规则），再按查询温度在相邻温度组间线性插值力和
 * 切线；温度低于首组取首组结果，高于末组取末组结果。结果必须有限。
 * 返回值：成功返回 CCX_OK，参数、曲线或插值无效返回相应错误码。
 */
int ccx_model_spring_curve_eval_temperature(
    const CcxModel *model, ccx_int curve_index, double displacement,
    double temperature, double *force, double *tangent, CcxError *error)
{
    const CcxSpringCurve *curve;
    double value;
    double slope;
    double low_force;
    double low_tangent;
    double high_force;
    double high_tangent;
    double ratio;
    size_t lo;
    size_t hi;
    size_t mid;
    int status;

    if (model == NULL || force == NULL || tangent == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性弹簧曲线求值参数无效");
        return error->code;
    }
    if (!isfinite(displacement)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性弹簧位移必须为有限数");
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性弹簧温度必须为有限数");
        return error->code;
    }
    if (curve_index < 0 || curve_index >= model->spring_curve_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "非线性弹簧曲线索引无效：%" PRId64, curve_index);
        return error->code;
    }
    curve = &model->spring_curves[curve_index];
    if (!curve->temperature_dependent) {
        if (curve->count > curve->capacity) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧曲线容量无效：%" PRId64, curve_index);
            return error->code;
        }
        status = spring_points_eval(curve->points, curve->count,
                                    displacement, &value, &slope, error);
        if (status != CCX_OK) {
            return status;
        }
        *force = value;
        *tangent = slope;
        return CCX_OK;
    }
    if (curve->group_count > curve->group_capacity) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "非线性弹簧温度组容量无效：%" PRId64, curve_index);
        return error->code;
    }
    status = spring_groups_validate(curve->groups, curve->group_count, error);
    if (status != CCX_OK) {
        return status;
    }
    if (temperature <= curve->groups[0].temperature) {
        status = spring_points_eval(
            curve->groups[0].points, curve->groups[0].count, displacement,
            &value, &slope, error);
        if (status != CCX_OK) {
            return status;
        }
    } else if (temperature >=
               curve->groups[curve->group_count - 1].temperature) {
        const CcxSpringCurveGroup *last =
            &curve->groups[curve->group_count - 1];
        status = spring_points_eval(last->points, last->count, displacement,
                                    &value, &slope, error);
        if (status != CCX_OK) {
            return status;
        }
    } else {
        lo = 0;
        hi = curve->group_count - 1;
        while (lo + 1 < hi) {
            mid = lo + (hi - lo) / 2;
            if (curve->groups[mid].temperature <= temperature) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        status = spring_points_eval(
            curve->groups[lo].points, curve->groups[lo].count, displacement,
            &low_force, &low_tangent, error);
        if (status != CCX_OK) {
            return status;
        }
        status = spring_points_eval(
            curve->groups[hi].points, curve->groups[hi].count, displacement,
            &high_force, &high_tangent, error);
        if (status != CCX_OK) {
            return status;
        }
        ratio = (temperature - curve->groups[lo].temperature) /
                (curve->groups[hi].temperature -
                 curve->groups[lo].temperature);
        value = low_force + ratio * (high_force - low_force);
        slope = low_tangent + ratio * (high_tangent - low_tangent);
    }
    if (!isfinite(value) || !isfinite(slope)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "非线性弹簧曲线插值结果非有限");
        return error->code;
    }
    *force = value;
    *tangent = slope;
    return CCX_OK;
}
