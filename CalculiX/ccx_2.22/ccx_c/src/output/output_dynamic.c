/*
 * 结果输出：output_dynamic 源文件。
 */

#include "output_internal.h"
#include <math.h>

/*
 * 判断某增量是否达到指定输出频率；频率为 0 时只在最终增量输出。
 * increment：当前增量；final_increment：最终增量；frequency：输出频率。
 * 返回值：需要输出返回 1，否则返回 0。
 */
int dynamic_output_due(ccx_int increment, ccx_int final_increment,
                              int frequency)
{
    if (frequency <= 0) {
        return increment == final_increment;
    }
    return increment == final_increment || (increment % frequency) == 0;
}

/*
 * 写出动态结果中某个时间快照的节点位移、速度或反力 DAT 块。
 * model：模型；spec：分析请求；values：6 自由度连续存放的快照值；
 * time：分析步时间；title：块标题；columns：列标题；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_dynamic_nodal_block(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         const double *values, double time,
                                         const char *title,
                                         const char *columns, FILE *file,
                                         CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset
                                                  : "ALL";
    if (write_text(file, "\n %s for set %s and time"
                         " %14.7E\n\n%s\n",
                   title, set_name, time, columns) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E\n",
                       model->nodes[node_index].id,
                       values[(size_t)node_index * 6],
                       values[(size_t)node_index * 6 + 1],
                       values[(size_t)node_index * 6 + 2]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入动态 .dat 节点结果块失败");
    return error->code;
}

/*
 * 解析 *EL PRINT 能量输出使用的 ELSET 名称。
 * model：模型；spec：分析请求；set_name：输出集合名（未指定时为 ALL）；
 * error：错误对象。返回值：成功返回 CCX_OK，集合不存在返回模型错误。
 */
static int dynamic_energy_set_name(const CcxModel *model,
                                   const CcxAnalysisSpec *spec,
                                   const char **set_name, CcxError *error)
{
    *set_name = "ALL";
    if (spec->el_print_elset[0] != '\0') {
        ccx_int set_index =
            ccx_model_find_element_set(model, spec->el_print_elset);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元打印集合不存在");
            return error->code;
        }
        *set_name = model->element_sets[set_index].name;
    }
    return CCX_OK;
}

/*
 * 判断指定单元是否属于 *EL PRINT 能量输出的 ELSET 选择集合。
 * model：模型；spec：分析请求；element_index：单元数组索引；
 * selected：输出是否选中；error：错误对象。空集合名选择全部单元。
 * 返回值：成功返回 CCX_OK，集合不存在返回模型错误。
 */
static int dynamic_energy_element_selected(const CcxModel *model,
                                           const CcxAnalysisSpec *spec,
                                           size_t element_index,
                                           int *selected, CcxError *error)
{
    ccx_int set_index;
    size_t i;

    if (spec->el_print_elset[0] == '\0') {
        *selected = 1;
        return CCX_OK;
    }
    set_index = ccx_model_find_element_set(model, spec->el_print_elset);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元打印集合不存在");
        return error->code;
    }
    *selected = 0;
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        if (model->elements[element_index].id ==
            model->element_sets[set_index].ids[i]) {
            *selected = 1;
            break;
        }
    }
    return CCX_OK;
}

/*
 * 写出模态动力某个快照的单个逐单元能量/体积 DAT 块。
 * model：模型；spec：分析请求；values：逐单元数值数组，长度
 * element_count*dynamic_output_count，按快照连续；snapshot：快照索引；
 * time：分析步时间；title：块标题前缀；file：输出文件；error：错误对象。
 * 仅按模型单元顺序写选中 ELSET 单元，行格式为 "%10单元号 %13.6E"。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_energy_element_block(const CcxModel *model,
                                          const CcxAnalysisSpec *spec,
                                          const double *values,
                                          ccx_int snapshot, double time,
                                          const char *title, FILE *file,
                                          CcxError *error)
{
    const char *set_name;
    size_t element_count = (size_t)model->element_count;
    size_t offset = (size_t)snapshot * element_count;
    size_t i;
    int status;

    status = dynamic_energy_set_name(model, spec, &set_name, error);
    if (status != CCX_OK) {
        return status;
    }
    if (write_text(file, "\n %s for set %s and time %14.7E\n\n",
                   title, set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < element_count; ++i) {
        int selected = 0;

        status = dynamic_energy_element_selected(model, spec, i, &selected,
                                                 error);
        if (status != CCX_OK) {
            return status;
        }
        if (!selected) {
            continue;
        }
        if (write_text(file, "%10" PRId64 " %13.6E\n",
                       model->elements[i].id, values[offset + i]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入模态动力逐单元能量块失败");
    return error->code;
}

/*
 * 写出模态动力某个快照的逐单元内能、动能和体积 DAT 块。
 * model：模型；spec：分析请求；result：模态动力结果；snapshot：快照索引；
 * time：分析步时间；file：输出文件；error：错误对象。仅在 TOTALS=YES 时
 * 按 ELSE、ELKE、EVOL 固定顺序写所请求的分量；TOTALS=ONLY 不写逐单元块。
 * 返回值：成功返回 CCX_OK，数组缺失或写入失败返回相应错误码。
 */
static int write_dat_energy_elements(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     const CcxStaticResult *result,
                                     ccx_int snapshot, double time, FILE *file,
                                     CcxError *error)
{
    int status;

    if (spec->el_print_totals != 1) {
        return CCX_OK;
    }
    if (spec->el_print_else) {
        if (result->dynamic_element_internal_energy == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "模态动力逐单元内能数组缺失");
            return error->code;
        }
        status = write_dat_energy_element_block(
            model, spec, result->dynamic_element_internal_energy, snapshot,
            time, "internal energy (element, energy)", file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_elke) {
        if (result->dynamic_element_kinetic_energy == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "模态动力逐单元动能数组缺失");
            return error->code;
        }
        status = write_dat_energy_element_block(
            model, spec, result->dynamic_element_kinetic_energy, snapshot,
            time, "kinetic energy (elem, energy)", file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_evol) {
        if (result->dynamic_element_volume == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "模态动力逐单元体积数组缺失");
            return error->code;
        }
        status = write_dat_energy_element_block(
            model, spec, result->dynamic_element_volume, snapshot, time,
            "volume (element, volume)", file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 写出模态动力某个时间快照的总内能、总动能和总体积 DAT 块。
 * model：模型；spec：分析请求；result：模态动力结果；snapshot：快照索引；
 * time：分析步时间；file：输出文件；error：错误对象。
 * 块标题使用 ELSET 在模型中保存的原始大小写名称，未指定集合时为 ALL；
 * 数值按参考格式写为 20 字符宽科学计数。返回值：成功返回 CCX_OK，
 * 总量数组缺失或写入失败返回相应错误码。
 */
static int write_dat_energy_totals(const CcxModel *model,
                                   const CcxAnalysisSpec *spec,
                                   const CcxStaticResult *result,
                                   ccx_int snapshot, double time, FILE *file,
                                   CcxError *error)
{
    const char *set_name;
    int status;

    status = dynamic_energy_set_name(model, spec, &set_name, error);
    if (status != CCX_OK) {
        return status;
    }
    if (spec->el_print_else) {
        if (result->dynamic_total_internal_energy == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "模态动力总内能数组缺失");
            return error->code;
        }
        if (write_text(file,
                       "\n total internal energy for set %s and time"
                       " %14.7E\n\n%20.6E\n",
                       set_name, time,
                       result->dynamic_total_internal_energy[snapshot]) ==
            EOF) {
            goto failure;
        }
    }
    if (spec->el_print_elke) {
        if (result->dynamic_total_kinetic_energy == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "模态动力总动能数组缺失");
            return error->code;
        }
        if (write_text(file,
                       "\n total kinetic energy for set %s and time"
                       " %14.7E\n\n%20.6E\n",
                       set_name, time,
                       result->dynamic_total_kinetic_energy[snapshot]) ==
            EOF) {
            goto failure;
        }
    }
    if (spec->el_print_evol) {
        if (result->dynamic_total_volume == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "模态动力总体积数组缺失");
            return error->code;
        }
        if (write_text(file,
                       "\n total volume for set %s and time %14.7E\n\n"
                       "%20.6E\n",
                       set_name, time,
                       result->dynamic_total_volume[snapshot]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入模态动力总能量块失败");
    return error->code;
}

/*
 * 返回动态快照所属分析步号；无逐快照步号数组时退回结果步号。
 * result：动态结果；snapshot：快照索引。
 * 返回值：分析步号，结果步号为 0 时按 1 处理。
 */
static int dynamic_snapshot_step_number(const CcxStaticResult *result,
                                        ccx_int snapshot)
{
    if (result->dynamic_step_numbers != NULL) {
        return result->dynamic_step_numbers[snapshot];
    }
    return (result->dynamic_step_number > 0)
               ? result->dynamic_step_number
               : 1;
}

/*
 * 求指定分析步最后一个快照的增量编号，用作输出频率判定的最终增量。
 * result：动态结果；step_number：分析步号。
 * 返回值：该步快照中的最大增量编号；未找到时退回结果总增量数。
 */
static ccx_int dynamic_step_final_increment(const CcxStaticResult *result,
                                            int step_number)
{
    ccx_int snapshot;
    ccx_int maximum = 0;

    for (snapshot = 0; snapshot < result->dynamic_output_count; ++snapshot) {
        if (dynamic_snapshot_step_number(result, snapshot) == step_number &&
            result->dynamic_increments[snapshot] > maximum) {
            maximum = result->dynamic_increments[snapshot];
        }
    }
    return (maximum > 0) ? maximum : result->dynamic_increment_count;
}

/*
 * 按快照所属分析步号选择该步有效的输出请求配置。
 * spec：完整分析请求；step_number：分析步号；effective：输出副本。
 * 存在前一模态动力步且步号为 2 时应用其输出请求，否则复制当前请求。
 */
static void dynamic_snapshot_spec(const CcxAnalysisSpec *spec,
                                  int step_number,
                                  CcxAnalysisSpec *effective)
{
    *effective = *spec;
    if (spec->has_previous_modal_dynamic && step_number == 2) {
        ccx_analysis_modal_step_apply(effective,
                                      &spec->previous_modal_dynamic);
    }
}

/*
 * 判断节点打印请求是否至少包含一个输出分量。
 * request：节点打印请求。返回值：包含返回 1，否则返回 0。
 */
static int dynamic_request_has_component(const CcxNodePrintRequest *request)
{
    return (request->u || request->rot || request->nt || request->v ||
            request->rf) ? 1 : 0;
}

/*
 * 计算模态动力快照的局部分析步时间，扣除预载或多步累计时间偏移。
 * spec：分析请求；step_number：快照分析步号；time：累计时间。
 * 返回值：局部分析步时间。
 */
static double dynamic_snapshot_local_time(const CcxAnalysisSpec *spec,
                                          int step_number, double time)
{
    double offset = 0.0;

    if (spec->has_previous_modal_dynamic && step_number == 3) {
        offset = spec->previous_modal_dynamic.modal_dynamic_time_period;
    } else if (spec->has_preload && step_number == 3) {
        offset = spec->preload_print.step_time;
    }
    return time - offset;
}

/*
 * 判断节点打印请求在给定快照是否应输出。含 TIMEPOINTS 的块在时间点匹配
 * 或最终步时输出；无 TIMEPOINTS 的块在存在时间点网格时随该网格输出，
 * 否则按各自 FREQUENCY 与动态输出规则判定。
 * spec：分析请求；request：节点打印请求；increment、final_increment：
 * 当前与最终增量；local_time：局部分析步时间；period：分析步总时间；
 * step_has_timepoints：本步是否存在时间点块；due：输出是否选中；
 * error：错误对象。返回值：成功 CCX_OK，时间点集缺失返回错误码。
 */
static int dynamic_node_request_due(const CcxAnalysisSpec *spec,
                                    const CcxNodePrintRequest *request,
                                    ccx_int increment,
                                    ccx_int final_increment,
                                    double local_time, double period,
                                    int step_has_timepoints, int *due,
                                    CcxError *error)
{
    *due = 0;
    if (!dynamic_request_has_component(request)) {
        return CCX_OK;
    }
    if (request->timepoints[0] != '\0') {
        ccx_int index = ccx_analysis_spec_find_time_point_set(
            spec, request->timepoints);
        const CcxTimePointSet *set;
        ccx_int i;

        if (index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "节点打印引用了未知的时间点集：%s",
                          request->timepoints);
            return error->code;
        }
        set = &spec->time_point_sets[index];
        if (increment == final_increment) {
            *due = 1;
            return CCX_OK;
        }
        for (i = 0; i < set->count; ++i) {
            double value = set->values[i];
            double tolerance = 1.0e-10 * (fabs(value) + fabs(period)) +
                               1.0e-18;

            if (fabs(local_time - value) <= tolerance) {
                *due = 1;
                break;
            }
        }
        return CCX_OK;
    }
    if (step_has_timepoints) {
        *due = (increment == final_increment ||
                request->frequency > 0.5)
                   ? 1
                   : 0;
        return CCX_OK;
    }
    *due = dynamic_output_due(increment, final_increment,
                              (int)request->frequency);
    return CCX_OK;
}

/*
 * 判断动态/模态动力步是否存在任何使用 TIMEPOINTS 的节点打印块。
 * spec：分析请求；requests：节点打印请求数组；count：请求数量。
 * 返回值：存在返回 1，否则返回 0。
 */
static int dynamic_step_has_timepoints(const CcxAnalysisSpec *spec,
                                       const CcxNodePrintRequest *requests,
                                       ccx_int count)
{
    ccx_int i;

    for (i = 0; i < count; ++i) {
        if (requests[i].timepoints[0] != '\0') {
            return 1;
        }
    }
    if (count == 0 && spec->node_print_timepoints[0] != '\0') {
        return 1;
    }
    return 0;
}

/*
 * 获取当前有效输出配置的节点打印请求列表；解析得到的多块请求优先，
 * 无请求数组时把单块字段包装为一条临时请求以保持手工构造 spec 的兼容。
 * spec：分析请求；single：单块回退存储；requests：输出请求指针；
 * count：输出请求数量。
 */
static void dynamic_node_print_list(const CcxAnalysisSpec *spec,
                                    CcxNodePrintRequest *single,
                                    const CcxNodePrintRequest **requests,
                                    ccx_int *count)
{
    if (spec->node_print_request_count > 0 &&
        spec->node_print_requests != NULL) {
        *requests = spec->node_print_requests;
        *count = spec->node_print_request_count;
        return;
    }
    memset(single, 0, sizeof(*single));
    single->u = spec->node_print_u;
    single->rot = spec->node_print_rot;
    single->nt = spec->node_print_nt;
    single->v = spec->node_print_v;
    single->rf = spec->node_print_rf;
    single->totals = spec->node_print_totals;
    single->global = spec->node_print_global;
    single->frequency = spec->node_print_frequency;
    memcpy(single->nset, spec->node_print_nset, sizeof(single->nset));
    memcpy(single->timepoints, spec->node_print_timepoints,
           sizeof(single->timepoints));
    *requests = single;
    *count = 1;
}

/*
 * 判断指定单元是否属于 *EL PRINT 的 ELSET 过滤集合。
 * model：模型；spec：分析请求；element_index：单元数组索引；selected：
 * 输出是否选中；error：错误对象。返回值：成功返回 CCX_OK，集合缺失返回
 * 模型错误。
 */
static int explicit_element_selected(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     size_t element_index, int *selected,
                                     CcxError *error)
{
    ccx_int set_index;
    size_t i;

    if (spec->el_print_elset[0] == '\0') {
        *selected = 1;
        return CCX_OK;
    }
    set_index = ccx_model_find_element_set(model, spec->el_print_elset);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元打印集合不存在");
        return error->code;
    }
    *selected = 0;
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        if (model->elements[element_index].id ==
            model->element_sets[set_index].ids[i]) {
            *selected = 1;
            break;
        }
    }
    return CCX_OK;
}

/*
 * 写出显式动力 *EL PRINT 的逐单元内能或动能 DAT 块。
 * model：模型；spec：分析请求；values：长度 element_count 的逐单元数组；
 * time：输出时间；title：块标题前缀；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，集合/写入失败返回相应错误码。
 */
static int write_dat_explicit_element_values(const CcxModel *model,
                                             const CcxAnalysisSpec *spec,
                                             const double *values,
                                             double time,
                                             const char *title, FILE *file,
                                             CcxError *error)
{
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";
    size_t i;

    if (write_text(file, "\n %s for set %s and time %14.7E\n\n",
                   title, set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        int selected = 0;
        int status;

        if (model->elements[i].removed) {
            continue;
        }
        status = explicit_element_selected(model, spec, i, &selected, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!selected) {
            continue;
        }
        if (write_text(file, "%10" PRId64 " %13.6E\n",
                       model->elements[i].id, values[i]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入显式动力逐单元能量块失败");
    return error->code;
}

/*
 * 写出显式动力混合序列的积分点内部能量密度块：叠加第一静力预载步的
 * 积分点能量密度，并按旧程序 C3D8 高斯点顺序重排；其他单元保持当前顺序。
 * model：模型；spec：分析请求；result：当前快照线性结果（已含叠加预载能量）；
 * time：输出时间；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int write_dat_hybrid_energy_density(const CcxModel *model,
                                           const CcxAnalysisSpec *spec,
                                           const CcxStaticResult *result,
                                           double time, FILE *file,
                                           CcxError *error)
{
    static const int c3d8_old_order[8] = {0, 1, 3, 2, 4, 5, 7, 6};
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";
    size_t i;

    if (result == NULL || result->element_energy_density == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "缺少单元积分点能量密度结果，无法写出 ENER 块");
        return error->code;
    }
    if (write_text(file,
                   "\n internal energy density (elem, integ.pnt.,energy) "
                   "for set %s and time %14.7E\n\n",
                   set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        int selected = 0;
        int status;
        int point;
        int count;
        ccx_int offset;

        if (model->elements[i].removed) {
            continue;
        }
        status = explicit_element_selected(model, spec, i, &selected, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!selected) {
            continue;
        }
        if (result->element_ip_count == NULL ||
            result->element_ip_offset == NULL ||
            result->element_ip_count[i] <= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "混合能量输出无法获得积分点结果：%" PRId64,
                          model->elements[i].id);
            return error->code;
        }
        count = result->element_ip_count[i];
        offset = result->element_ip_offset[i];
        for (point = 0; point < count; ++point) {
            int source = point;

            if (model->elements[i].type == CCX_ELEMENT_C3D8 &&
                count == 8) {
                source = c3d8_old_order[point];
            }
            if (write_text(file, "%10" PRId64 " %3d%14.6E\n",
                           model->elements[i].id, point + 1,
                           result->element_energy_density[
                               (size_t)offset + (size_t)source]) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入混合序列能量密度块失败");
    return error->code;
}

/*
 * 写出动态分析的 DAT 文件，按节点打印频率输出位移、转角、速度、反力和节点
 * 温度块，按单元打印频率输出各时刻由快照位移计算的积分点应变、应力、离心力
 * 和零等效塑性应变块。多步模态动力按快照所属分析步选择输出请求与频率。
 * model：模型；spec：分析请求；result：动态结果；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_dynamic_file_impl(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result,
                                  const CcxStaticResult *preload,
                                  FILE *file,
                                  CcxError *error)
{
    ccx_int snapshot;

    for (snapshot = 0; snapshot < result->dynamic_output_count; ++snapshot) {
        ccx_int increment = result->dynamic_increments[snapshot];
        double time = result->dynamic_times[snapshot];
        size_t base = (size_t)snapshot * (size_t)model->node_count * 6;
        const double *u = &result->dynamic_displacements[base];
        const double *v = &result->dynamic_velocities[base];
        const double *r = &result->dynamic_reactions[base];
        int step_number = dynamic_snapshot_step_number(result, snapshot);
        ccx_int final_increment =
            dynamic_step_final_increment(result, step_number);
        CcxAnalysisSpec effective;
        int el_frequency;
        int el_print;
        int node_any_due = 0;
        int el_due;
        int contact_due;
        int step_has_tps;
        int status;
        CcxNodePrintRequest single_request;
        const CcxNodePrintRequest *requests = NULL;
        ccx_int request_count = 0;
        ccx_int request_index;
        double local_time;
        double period;

        dynamic_snapshot_spec(spec, step_number, &effective);
        dynamic_node_print_list(&effective, &single_request, &requests,
                                &request_count);
        el_frequency = (int)effective.el_print_frequency;
        el_print = effective.el_print_e || effective.el_print_s ||
                   effective.el_print_me ||
                   effective.el_print_cent || effective.el_print_peeq ||
                   effective.el_print_else || effective.el_print_elke ||
                   effective.el_print_evol;
        el_due = el_print &&
                 dynamic_output_due(increment, final_increment,
                                    el_frequency);
        contact_due = (effective.contact_print_frequency != 0.0 &&
                       (effective.contact_print_cdis ||
                        effective.contact_print_cstr ||
                        effective.contact_print_cels ||
                        effective.contact_print_cnum ||
                        effective.contact_print_cf ||
                        effective.contact_print_cfn ||
                        effective.contact_print_cfs) &&
                       dynamic_output_due(
                           increment, final_increment,
                           (int)effective.contact_print_frequency)) ? 1 : 0;
        step_has_tps = dynamic_step_has_timepoints(
            &effective, requests, request_count);
        local_time = dynamic_snapshot_local_time(&effective, step_number,
                                                 time);
        period = (effective.modal_dynamic_time_period > 0.0)
                     ? effective.modal_dynamic_time_period
                     : 1.0;
        for (request_index = 0; request_index < request_count;
             ++request_index) {
            int due = 0;

            status = dynamic_node_request_due(
                &effective, &requests[request_index], increment,
                final_increment, local_time, period, step_has_tps, &due,
                error);
            if (status != CCX_OK) {
                return status;
            }
            if (due) {
                node_any_due = 1;
            }
        }
        if (!node_any_due && !el_due && !contact_due) {
            continue;
        }
        if (write_text(file,
                       "\n                        S T E P%8d\n\n\n"
                       "                                INCREMENT %" PRId64 "\n",
                       step_number, increment) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入动态 .dat 步长头失败");
            return error->code;
        }
        for (request_index = 0; request_index < request_count;
             ++request_index) {
            const CcxNodePrintRequest *request = &requests[request_index];
            CcxAnalysisSpec local = effective;
            int due = 0;

            status = dynamic_node_request_due(
                &effective, request, increment, final_increment, local_time,
                period, step_has_tps, &due, error);
            if (status != CCX_OK) {
                return status;
            }
            if (!due) {
                continue;
            }
            local.node_print_u = request->u;
            local.node_print_rot = request->rot;
            local.node_print_nt = request->nt;
            local.node_print_v = request->v;
            local.node_print_rf = request->rf;
            local.node_print_totals = request->totals;
            local.node_print_global = request->global;
            local.node_print_frequency = request->frequency;
            memcpy(local.node_print_nset, request->nset,
                   sizeof(local.node_print_nset));
            memcpy(local.node_print_timepoints, request->timepoints,
                   sizeof(local.node_print_timepoints));
            if (local.node_print_u) {
                status = write_dat_dynamic_nodal_block(
                    model, &local, u, time,
                    "displacements (vx,vy,vz)",
                    "        node            vx            vy            vz",
                    file, error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (local.node_print_rot) {
                status = write_dat_rotation_values(model, &local, u, 6, 3,
                                                   time, file, error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (local.node_print_v) {
                status = write_dat_dynamic_nodal_block(
                    model, &local, v, time,
                    "velocities (vx,vy,vz)",
                    "        node            vx            vy            vz",
                    file, error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (local.node_print_rf) {
                status = write_dat_dynamic_nodal_block(
                    model, &local, r, time,
                    "forces (fx,fy,fz)",
                    "        node            fx            fy            fz",
                    file, error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (local.node_print_nt) {
                status = write_dat_temperature(model, &local, time, 1, file,
                                               error);
                if (status != CCX_OK) {
                    return status;
                }
            }
        }
        if (el_due) {
            CcxStaticResult snapshot_result;
            int has_result = 0;
            int need_result = effective.el_print_e || effective.el_print_s ||
                              effective.el_print_me ||
                              effective.el_print_peeq ||
                              effective.el_print_ener;

            status = CCX_OK;
            ccx_static_result_init(&snapshot_result);
            if (need_result) {
                status = ccx_analysis_evaluate_linear_results(
                    model, &effective, u, &snapshot_result, error);
                if (status != CCX_OK) {
                    ccx_static_result_free(&snapshot_result);
                    return status;
                }
                has_result = 1;
            }
            if (effective.el_print_e) {
                status = write_dat_strain(model, &effective, &snapshot_result,
                                          time, file, error);
            }
            if (status == CCX_OK && effective.el_print_me) {
                status = write_dat_mechanical_strain(
                    model, &effective, &snapshot_result, time, file, error);
            }
            if (status == CCX_OK && effective.el_print_s) {
                status = write_dat_stress(model, &effective, &snapshot_result,
                                          time, file, error);
            }
            if (status == CCX_OK && effective.el_print_cent) {
                status = write_dat_centrifugal(model, &effective, time, file,
                                               error);
            }
            if (status == CCX_OK && effective.el_print_coord) {
                status = write_dat_coordinates(model, &effective, time, file,
                                               error);
            }
            if (status == CCX_OK && effective.el_print_peeq) {
                status = write_dat_peeq(model, &effective, &snapshot_result,
                                        time, file, error);
            }
            if (status == CCX_OK && !effective.has_modal_dynamic &&
                (result->dynamic_element_internal_energy != NULL ||
                 result->dynamic_element_kinetic_energy != NULL)) {
                size_t element_count = (size_t)model->element_count;

                if (effective.el_print_else &&
                    result->dynamic_element_internal_energy != NULL) {
                    status = write_dat_explicit_element_values(
                        model, &effective,
                        &result->dynamic_element_internal_energy[
                            (size_t)snapshot * element_count],
                        time, "internal energy (element, energy)", file,
                        error);
                }
                if (status == CCX_OK && effective.el_print_elke &&
                    result->dynamic_element_kinetic_energy != NULL) {
                    status = write_dat_explicit_element_values(
                        model, &effective,
                        &result->dynamic_element_kinetic_energy[
                            (size_t)snapshot * element_count],
                        time, "kinetic energy (elem, energy)", file, error);
                }
            }
            if (status == CCX_OK && effective.el_print_ener) {
                if (preload != NULL &&
                    preload->element_energy_density != NULL &&
                    snapshot_result.element_energy_density != NULL) {
                    size_t ip;
                    size_t total_ip = 0;
                    size_t ei;
                    for (ei = 0; ei < (size_t)model->element_count; ++ei) {
                        if (snapshot_result.element_ip_count != NULL) {
                            total_ip += (size_t)snapshot_result.element_ip_count[ei];
                        }
                    }
                    for (ip = 0; ip < total_ip; ++ip) {
                        snapshot_result.element_energy_density[ip] +=
                            preload->element_energy_density[ip];
                    }
                }
                status = write_dat_hybrid_energy_density(
                    model, &effective, &snapshot_result, time, file, error);
            }
            if (status == CCX_OK && effective.el_print_totals == 1 &&
                (effective.el_print_else || effective.el_print_elke ||
                 effective.el_print_evol)) {
                status = write_dat_energy_elements(model, &effective, result,
                                                   snapshot, time, file,
                                                   error);
            }
            if (status == CCX_OK &&
                (effective.el_print_totals != 0 ||
                 effective.has_modal_dynamic) &&
                (effective.el_print_else || effective.el_print_elke ||
                 effective.el_print_evol)) {
                status = write_dat_energy_totals(model, &effective, result,
                                                 snapshot, time, file, error);
            }
            if (has_result) {
                ccx_static_result_free(&snapshot_result);
            }
            if (status != CCX_OK) {
                return status;
            }
        }
        if (contact_due) {
            CcxAnalysisSpec contact_spec = effective;

            contact_spec.step_time = time;
            status = write_dat_contact_extended(
                model, &contact_spec, result, file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    return CCX_OK;
}

/*
 * 写出动态分析 DAT 文件（无预载能量叠加）。
 * model：模型；spec：分析请求；result：动态结果；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
int write_dat_dynamic_file(const CcxModel *model,
                           const CcxAnalysisSpec *spec,
                           const CcxStaticResult *result, FILE *file,
                           CcxError *error)
{
    return write_dat_dynamic_file_impl(model, spec, result, NULL, file,
                                       error);
}

/*
 * 写出静力预载+显式动力两步混合分析的 DAT 文件：先写第一静力步打印块，
 * 再写第二显式步打印块，并叠加预载能量密度。
 * model：模型；spec：两步分析请求；first_spec、second_spec：两步输出
 * 请求副本；first、second：两步结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
int write_dat_static_explicit_file(const CcxModel *model,
                                   const CcxAnalysisSpec *first_spec,
                                   const CcxStaticResult *first,
                                   const CcxAnalysisSpec *second_spec,
                                   const CcxStaticResult *second, FILE *file,
                                   CcxError *error)
{
    int has_print = (first_spec->node_print_u || first_spec->node_print_rot ||
                     first_spec->node_print_nt ||
                     first_spec->node_print_rf ||
                     first_spec->node_print_v ||
                     first_spec->node_print_request_count > 0 ||
                     first_spec->el_print_s || first_spec->el_print_e ||
                     first_spec->el_print_me ||
                     first_spec->el_print_peeq ||
                     first_spec->el_print_cent ||
                     first_spec->el_print_coord ||
                     first_spec->el_print_ener ||
                     first_spec->el_print_else ||
                     first_spec->el_print_elke ||
                     first_spec->el_print_evol ||
                     first_spec->contact_print_cdis ||
                     first_spec->contact_print_cstr ||
                     first_spec->contact_print_cels ||
                     first_spec->contact_print_cnum ||
                     first_spec->contact_print_cf ||
                     first_spec->contact_print_cfn ||
                     first_spec->contact_print_cfs) ? 1 : 0;

    if (has_print) {
        int status = write_dat_file(model, first_spec, first, file, error);

        if (status != CCX_OK) {
            return status;
        }
    }
    return write_dat_dynamic_file_impl(model, second_spec, second, first,
                                       file, error);
}
