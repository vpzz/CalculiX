/*
 * 稳态热传导数据管理：heat_data 源文件。
 * 实现热结果结构初始化/释放、热边界与面载荷记录追加、记录数组增长以及
 * 热分析请求记录数组释放。
 */

#include "analysis_internal.h"

/*
 * 初始化稳态热传导结果结构并清零。
 * result：待初始化的结果结构。
 */
void ccx_heat_result_init(CcxHeatResult *result)
{
    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
}

/*
 * 释放稳态热传导结果拥有的动态数组并清零。
 * result：待释放的结果结构，允许为 NULL。
 */
void ccx_heat_result_free(CcxHeatResult *result)
{
    if (result == NULL) {
        return;
    }
    free(result->temperatures);
    free(result->heat_generation);
    free(result->element_fluxes);
    free(result->element_ip_offset);
    free(result->element_ip_count);
    free(result->increment_times);
    free(result->increment_temperatures);
    free(result->increment_heat_generation);
    free(result->increment_element_fluxes);
    ccx_heat_result_init(result);
}

/*
 * 向动态记录数组追加一条记录，必要时扩展容量。
 * data：数组地址；capacity：容量地址；count：记录数量地址；element_size：
 * 单条记录字节数；what：错误说明类别；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int heat_reserve_records(void **data, size_t *capacity, size_t needed,
                                size_t element_size, const char *what,
                                CcxError *error)
{
    size_t new_capacity;
    void *new_data;

    if (needed <= *capacity) {
        return CCX_OK;
    }
    new_capacity = (*capacity == 0) ? 8 : *capacity * 2;
    while (new_capacity < needed) {
        if (new_capacity > SIZE_MAX / 2) {
            new_capacity = needed;
            break;
        }
        new_capacity *= 2;
    }
    if (new_capacity > SIZE_MAX / element_size) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "%s数量过多", what);
        return error->code;
    }
    new_data = realloc(*data, new_capacity * element_size);
    if (new_data == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配%s失败", what);
        return error->code;
    }
    *data = new_data;
    *capacity = new_capacity;
    return CCX_OK;
}

/*
 * 设置热分析步内节点温度边界；同一节点重复定义时覆盖先前值。
 * spec：分析请求；node_index：节点数组索引；value：指定温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_set_thermal_boundary(CcxAnalysisSpec *spec,
                                           ccx_int node_index, double value,
                                           CcxError *error)
{
    ccx_int i;
    int status;

    if (spec == NULL || node_index < 0 || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热温度边界记录无效");
        return error->code;
    }
    for (i = 0; i < spec->thermal_boundary_count; ++i) {
        if (spec->thermal_boundaries[i].node_index == node_index) {
            spec->thermal_boundaries[i].value = value;
            return CCX_OK;
        }
    }
    status = heat_reserve_records(
        (void **)&spec->thermal_boundaries, &spec->thermal_boundary_capacity,
        (size_t)spec->thermal_boundary_count + 1,
        sizeof(*spec->thermal_boundaries), "热温度边界记录", error);
    if (status != CCX_OK) {
        return status;
    }
    spec->thermal_boundaries[spec->thermal_boundary_count].node_index =
        node_index;
    spec->thermal_boundaries[spec->thermal_boundary_count].value = value;
    ++spec->thermal_boundary_count;
    return CCX_OK;
}

/*
 * 清空热温度边界记录并保留已分配容量。
 * spec：分析请求，允许为 NULL。
 */
void ccx_analysis_spec_clear_thermal_boundaries(CcxAnalysisSpec *spec)
{
    if (spec != NULL) {
        spec->thermal_boundary_count = 0;
    }
}

/*
 * 判断节点是否在热分析步内具有 *BOUNDARY 自由度 11 固定温度边界。
 * spec：分析请求；node_index：节点数组索引。
 * 返回值：存在该节点温度边界返回 1，否则返回 0。
 */
int ccx_heat_node_has_temperature_boundary(const CcxAnalysisSpec *spec,
                                           ccx_int node_index)
{
    ccx_int i;

    if (spec == NULL || node_index < 0) {
        return 0;
    }
    for (i = 0; i < spec->thermal_boundary_count; ++i) {
        if (spec->thermal_boundaries[i].node_index == node_index) {
            return 1;
        }
    }
    return 0;
}

/*
 * 向热分析请求追加一个单元面分布热流记录。
 * spec：分析请求；element_index：单元数组索引；face：面编号；value：热流值；
 * error：错误对象。返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
int ccx_analysis_spec_add_thermal_dflux(CcxAnalysisSpec *spec,
                                        ccx_int element_index, int face,
                                        double value, CcxError *error)
{
    int status;

    if (spec == NULL || element_index < 0 || face < 1 || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热分布热流记录无效");
        return error->code;
    }
    status = heat_reserve_records(
        (void **)&spec->thermal_dfluxes, &spec->thermal_dflux_capacity,
        (size_t)spec->thermal_dflux_count + 1, sizeof(*spec->thermal_dfluxes),
        "热分布热流记录", error);
    if (status != CCX_OK) {
        return status;
    }
    spec->thermal_dfluxes[spec->thermal_dflux_count].element_index =
        element_index;
    spec->thermal_dfluxes[spec->thermal_dflux_count].face = face;
    spec->thermal_dfluxes[spec->thermal_dflux_count].value = value;
    ++spec->thermal_dflux_count;
    return CCX_OK;
}

/*
 * 向热分析请求累加一个节点的集中热流；多行相同节点叠加数值。
 * spec：分析请求；node_index：节点数组索引；value：热流值；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_add_thermal_cflux(CcxAnalysisSpec *spec,
                                        ccx_int node_index, double value,
                                        CcxError *error)
{
    ccx_int i;
    int status;

    if (spec == NULL || node_index < 0 || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热集中热流记录无效");
        return error->code;
    }
    for (i = 0; i < spec->thermal_cflux_count; ++i) {
        if (spec->thermal_cfluxes[i].node_index == node_index) {
            spec->thermal_cfluxes[i].value += value;
            if (!isfinite(spec->thermal_cfluxes[i].value)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "热集中热流累加结果不是有限数");
                return error->code;
            }
            return CCX_OK;
        }
    }
    status = heat_reserve_records(
        (void **)&spec->thermal_cfluxes, &spec->thermal_cflux_capacity,
        (size_t)spec->thermal_cflux_count + 1, sizeof(*spec->thermal_cfluxes),
        "热集中热流记录", error);
    if (status != CCX_OK) {
        return status;
    }
    spec->thermal_cfluxes[spec->thermal_cflux_count].node_index = node_index;
    spec->thermal_cfluxes[spec->thermal_cflux_count].value = value;
    ++spec->thermal_cflux_count;
    return CCX_OK;
}

/*
 * 向热分析请求追加一个单元面 *FILM 对流边界记录。
 * spec：分析请求；element_index：单元数组索引；face：面编号；
 * sink_temperature：环境温度；coefficient：膜系数；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_add_thermal_film(CcxAnalysisSpec *spec,
                                       ccx_int element_index, int face,
                                       double sink_temperature,
                                       double coefficient, CcxError *error)
{
    int status;

    if (spec == NULL || element_index < 0 || face < 1 ||
        !isfinite(sink_temperature) || !isfinite(coefficient) ||
        coefficient < 0.0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热对流边界记录无效");
        return error->code;
    }
    status = heat_reserve_records(
        (void **)&spec->thermal_films, &spec->thermal_film_capacity,
        (size_t)spec->thermal_film_count + 1, sizeof(*spec->thermal_films),
        "热对流边界记录", error);
    if (status != CCX_OK) {
        return status;
    }
    spec->thermal_films[spec->thermal_film_count].element_index =
        element_index;
    spec->thermal_films[spec->thermal_film_count].face = face;
    spec->thermal_films[spec->thermal_film_count].sink_temperature =
        sink_temperature;
    spec->thermal_films[spec->thermal_film_count].coefficient = coefficient;
    spec->thermal_films[spec->thermal_film_count].forced = 0;
    spec->thermal_films[spec->thermal_film_count].ambient_node_index =
        CCX_INDEX_NONE;
    ++spec->thermal_film_count;
    return CCX_OK;
}

/*
 * 向热分析请求追加一个单元面强制对流 *FILM,F#FC 记录。
 * spec：分析请求；element_index：单元数组索引；face：面编号；
 * ambient_node_index：环境节点数组索引；coefficient：膜系数；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_add_thermal_film_forced(CcxAnalysisSpec *spec,
                                              ccx_int element_index, int face,
                                              ccx_int ambient_node_index,
                                              double coefficient,
                                              CcxError *error)
{
    int status;

    if (spec == NULL || element_index < 0 || face < 1 ||
        ambient_node_index < 0 || !isfinite(coefficient) ||
        coefficient < 0.0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "强制对流边界记录无效");
        return error->code;
    }
    status = heat_reserve_records(
        (void **)&spec->thermal_films, &spec->thermal_film_capacity,
        (size_t)spec->thermal_film_count + 1, sizeof(*spec->thermal_films),
        "热对流边界记录", error);
    if (status != CCX_OK) {
        return status;
    }
    spec->thermal_films[spec->thermal_film_count].element_index =
        element_index;
    spec->thermal_films[spec->thermal_film_count].face = face;
    spec->thermal_films[spec->thermal_film_count].sink_temperature = 0.0;
    spec->thermal_films[spec->thermal_film_count].coefficient = coefficient;
    spec->thermal_films[spec->thermal_film_count].forced = 1;
    spec->thermal_films[spec->thermal_film_count].ambient_node_index =
        ambient_node_index;
    ++spec->thermal_film_count;
    return CCX_OK;
}

/*
 * 向热分析请求追加一个单元面 *RADIATE 非线性辐射边界记录。
 * spec：分析请求；element_index：单元数组索引；face：面编号；
 * sink_temperature：环境温度；emissivity：发射率；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_add_thermal_radiate(CcxAnalysisSpec *spec,
                                          ccx_int element_index, int face,
                                          double sink_temperature,
                                          double emissivity, CcxError *error)
{
    int status;

    if (spec == NULL || element_index < 0 || face < 1 ||
        !isfinite(sink_temperature) || !isfinite(emissivity) ||
        emissivity < 0.0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "热辐射边界记录无效");
        return error->code;
    }
    status = heat_reserve_records(
        (void **)&spec->thermal_radiates, &spec->thermal_radiate_capacity,
        (size_t)spec->thermal_radiate_count + 1,
        sizeof(*spec->thermal_radiates), "热辐射边界记录", error);
    if (status != CCX_OK) {
        return status;
    }
    spec->thermal_radiates[spec->thermal_radiate_count].element_index =
        element_index;
    spec->thermal_radiates[spec->thermal_radiate_count].face = face;
    spec->thermal_radiates[spec->thermal_radiate_count].sink_temperature =
        sink_temperature;
    spec->thermal_radiates[spec->thermal_radiate_count].emissivity =
        emissivity;
    ++spec->thermal_radiate_count;
    return CCX_OK;
}

/*
 * 释放热分析请求的动态记录数组并清零热输出标志。
 * spec：分析请求，允许为 NULL。
 */
void ccx_analysis_spec_clear_thermal(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    free(spec->thermal_boundaries);
    free(spec->thermal_dfluxes);
    free(spec->thermal_cfluxes);
    free(spec->thermal_films);
    free(spec->thermal_radiates);
    spec->thermal_boundaries = NULL;
    spec->thermal_boundary_count = 0;
    spec->thermal_boundary_capacity = 0;
    spec->thermal_dfluxes = NULL;
    spec->thermal_dflux_count = 0;
    spec->thermal_dflux_capacity = 0;
    spec->thermal_cfluxes = NULL;
    spec->thermal_cflux_count = 0;
    spec->thermal_cflux_capacity = 0;
    spec->thermal_films = NULL;
    spec->thermal_film_count = 0;
    spec->thermal_film_capacity = 0;
    spec->thermal_radiates = NULL;
    spec->thermal_radiate_count = 0;
    spec->thermal_radiate_capacity = 0;
    spec->node_print_rfl = 0;
    spec->el_print_hfl = 0;
}
