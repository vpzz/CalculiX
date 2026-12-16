/*
 * *TIME POINTS 命名时间点集管理：analysis_timepoints 源文件。
 * 负责分析请求中时间点集的查找、追加与释放前的基础校验。
 */

#include "analysis.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/*
 * 在分析请求中按名称查找时间点集（大小写不敏感）。
 * spec：分析请求；name：时间点集名称。
 * 返回值：找到时返回集合索引，否则返回 CCX_INDEX_NONE。
 */
ccx_int ccx_analysis_spec_find_time_point_set(const CcxAnalysisSpec *spec,
                                              const char *name)
{
    ccx_int i;

    if (spec == NULL || name == NULL || *name == '\0') {
        return CCX_INDEX_NONE;
    }
    for (i = 0; i < spec->time_point_set_count; ++i) {
        if (ccx_names_equal(spec->time_point_sets[i].name, name)) {
            return i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 向分析请求追加一个空的命名时间点集。
 * spec：分析请求；name：集合名称（非空且不重复）；index：输出集合索引；
 * error：错误对象。名称非法、重复、数组扩容失败时返回相应错误码。
 * 返回值：成功返回 CCX_OK。
 */
int ccx_analysis_spec_add_time_point_set(CcxAnalysisSpec *spec,
                                         const char *name, ccx_int *index,
                                         CcxError *error)
{
    CcxTimePointSet *new_sets;
    size_t new_capacity;
    size_t length;

    if (spec == NULL || name == NULL || index == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "时间点集参数为空");
        return error->code;
    }
    length = strlen(name);
    if (length == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "*TIME POINTS 的 NAME 不能为空");
        return error->code;
    }
    if (length >= sizeof(spec->time_point_sets[0].name)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "*TIME POINTS 名称过长");
        return error->code;
    }
    if (ccx_analysis_spec_find_time_point_set(spec, name) != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*TIME POINTS 名称重复：%s", name);
        return error->code;
    }
    if ((size_t)spec->time_point_set_count ==
        spec->time_point_set_capacity) {
        new_capacity = (spec->time_point_set_capacity == 0)
                           ? 4
                           : spec->time_point_set_capacity * 2;
        if (new_capacity < spec->time_point_set_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_sets)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "时间点集数量过多");
            return error->code;
        }
        new_sets = (CcxTimePointSet *)realloc(
            spec->time_point_sets, new_capacity * sizeof(*new_sets));
        if (new_sets == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配时间点集数组失败");
            return error->code;
        }
        spec->time_point_sets = new_sets;
        spec->time_point_set_capacity = new_capacity;
    }
    *index = spec->time_point_set_count;
    memset(&spec->time_point_sets[*index], 0,
           sizeof(spec->time_point_sets[*index]));
    memcpy(spec->time_point_sets[*index].name, name, length + 1);
    ++spec->time_point_set_count;
    return CCX_OK;
}

/*
 * 向指定时间点集追加一个时间值，要求有限、非负且严格大于最后一个值。
 * spec：分析请求；set_index：时间点集索引；value：时间值；
 * error：错误对象。值非法、顺序错误或扩容失败时返回相应错误码。
 * 返回值：成功返回 CCX_OK。
 */
int ccx_analysis_spec_add_time_point(CcxAnalysisSpec *spec, ccx_int set_index,
                                     double value, CcxError *error)
{
    CcxTimePointSet *set;
    double *new_values;
    size_t new_capacity;

    if (spec == NULL || set_index < 0 ||
        set_index >= spec->time_point_set_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "时间点集索引无效");
        return error->code;
    }
    set = &spec->time_point_sets[set_index];
    if (!isfinite(value) || value < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*TIME POINTS 时间值必须为非负有限数");
        return error->code;
    }
    if (set->count > 0 && !(value > set->values[set->count - 1])) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*TIME POINTS 时间值必须在集合内严格递增");
        return error->code;
    }
    if ((size_t)set->count == set->capacity) {
        new_capacity = (set->capacity == 0) ? 8 : set->capacity * 2;
        if (new_capacity < set->capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_values)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "时间点数量过多");
            return error->code;
        }
        new_values = (double *)realloc(set->values,
                                       new_capacity * sizeof(*new_values));
        if (new_values == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配时间点数组失败");
            return error->code;
        }
        set->values = new_values;
        set->capacity = new_capacity;
    }
    set->values[set->count] = value;
    ++set->count;
    return CCX_OK;
}
