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
    ccx_int element_index;
    ccx_int curve_index;
    const CcxElementTypeInfo *info;
    CcxSpringCurve *curve;
    CcxSpringCurvePoint *stored_points;
    size_t i;
    int first_type = -1;
    int status;

    status = spring_points_validate(points, point_count, error);
    if (status != CCX_OK) {
        return status;
    }
    if (point_count > SIZE_MAX / sizeof(*stored_points)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "非线性弹簧曲线点数过大");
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
    status = reserve_array((void **)&model->spring_curves,
                           &model->spring_curve_capacity,
                           (size_t)model->spring_curve_count + 1,
                           sizeof(*model->spring_curves),
                           "非线性弹簧曲线数组", error);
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
    curve_index = model->spring_curve_count;
    curve = &model->spring_curves[curve_index];
    curve->points = stored_points;
    curve->count = point_count;
    curve->capacity = point_count;
    ++model->spring_curve_count;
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
    return CCX_OK;
}

/*
 * 校验模型中全部非线性弹簧曲线及其与弹簧单元的关联。
 * model：模型；error：错误对象。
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
 * 按旧程序规则计算非线性弹簧曲线在给定位移处的力和切线。
 * model：模型；curve_index：曲线索引；displacement：相对位移或伸长；
 * force：输出弹簧力；tangent：输出力对位移的切线；error：错误对象。
 * 区间 [首点位移,末点位移) 内按位移分段线性插值，内部断点取右侧斜率；
 * 位移小于首点时保持首点力且切线为零，位移大于等于末点时保持末点力且
 * 切线为零（端点常值外推）。返回值：成功返回 CCX_OK，否则返回错误码。
 */
int ccx_model_spring_curve_eval(const CcxModel *model, ccx_int curve_index,
                                double displacement, double *force,
                                double *tangent, CcxError *error)
{
    const CcxSpringCurve *curve;
    const CcxSpringCurvePoint *points;
    size_t lo;
    size_t hi;
    size_t mid;
    double slope;
    double value;

    if (model == NULL || force == NULL || tangent == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性弹簧曲线求值参数无效");
        return error->code;
    }
    if (!isfinite(displacement)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性弹簧位移必须为有限数");
        return error->code;
    }
    if (curve_index < 0 || curve_index >= model->spring_curve_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "非线性弹簧曲线索引无效：%" PRId64, curve_index);
        return error->code;
    }
    curve = &model->spring_curves[curve_index];
    if (curve->points == NULL || curve->count < 2) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "非线性弹簧曲线缺少至少两个数据点");
        return error->code;
    }
    points = curve->points;
    if (!(points[curve->count - 1].displacement >
          points[0].displacement)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "非线性弹簧曲线位移必须严格递增");
        return error->code;
    }
    if (displacement < points[0].displacement) {
        value = points[0].force;
        slope = 0.0;
    } else if (displacement >= points[curve->count - 1].displacement) {
        value = points[curve->count - 1].force;
        slope = 0.0;
    } else {
        lo = 0;
        hi = curve->count - 1;
        while (lo + 1 < hi) {
            mid = lo + (hi - lo) / 2;
            if (points[mid].displacement <= displacement) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        if (!(points[lo + 1].displacement > points[lo].displacement)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧曲线位移必须严格递增");
            return error->code;
        }
        slope = (points[lo + 1].force - points[lo].force) /
                (points[lo + 1].displacement - points[lo].displacement);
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
