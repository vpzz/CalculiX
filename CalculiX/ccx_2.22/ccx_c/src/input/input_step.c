/*
 * 输入解析：input_step 源文件。
 */

#include "input_internal.h"

/*
 * 解析 *FREQUENCY 的数据行：特征值数量、可选频率下界和上界。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 */
int parse_frequency_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int eigen_count;
    double lower = 0.0;
    double upper = 0.0;

    if (count < 1 || count > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FREQUENCY 数据行需要 1 到 3 个字段");
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[0], &eigen_count) || eigen_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FREQUENCY 特征值数量必须为正整数");
        return state->error->code;
    }
    if (count >= 2) {
        if (!ccx_parse_double(fields[1], &lower) || !isfinite(lower) ||
            lower < 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*FREQUENCY 频率下界必须为非负有限数");
            return state->error->code;
        }
    }
    if (count >= 3) {
        if (!ccx_parse_double(fields[2], &upper) || !isfinite(upper) ||
            upper < 0.0 || (upper > 0.0 && upper < lower)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*FREQUENCY 频率上界必须为非负且不小于下界");
            return state->error->code;
        }
    }
    state->spec->eigen_count = eigen_count;
    state->spec->frequency_lower = lower;
    state->spec->frequency_upper = upper;
    return CCX_OK;
}

/*
 * 解析 *BUCKLE 的数据行：屈曲因子数量和可选求解容差。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 */
int parse_buckle_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int eigen_count;
    double tolerance = 1.0e-8;

    if (count < 1 || count > 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BUCKLE 数据行需要 1 到 2 个字段");
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[0], &eigen_count) || eigen_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BUCKLE 屈曲因子数量必须为正整数");
        return state->error->code;
    }
    if (count >= 2) {
        if (!ccx_parse_double(fields[1], &tolerance) ||
            !(tolerance > 0.0) || !(tolerance < 1.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BUCKLE 容差必须位于 0 和 1 之间");
            return state->error->code;
        }
    }
    state->spec->eigen_count = eigen_count;
    state->spec->buckle_tolerance = tolerance;
    return CCX_OK;
}

/*
 * 解析 *STATIC 数据行：初始增量、总时间、最小增量和最大增量。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 */
int parse_static_data(CcxParserState *state, char *fields[], int count)
{
    double initial = 1.0;
    double period = 1.0;
    double minimum = 0.0;
    double maximum = 0.0;
    int minimum_given = 0;
    int maximum_given = 0;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 最多允许一行数据");
        return state->error->code;
    }
    if (count < 1 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 数据行需要 1 到 4 个字段");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &initial) || !(initial > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 初始增量必须为正数");
        return state->error->code;
    }
    if (count >= 2 &&
        (!ccx_parse_double(fields[1], &period) || !(period > 0.0))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 分析步总时间必须为正数");
        return state->error->code;
    }
    if (count >= 3 && fields[2][0] != '\0') {
        if (!ccx_parse_double(fields[2], &minimum) || !(minimum > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STATIC 最小增量必须为正数");
            return state->error->code;
        }
        minimum_given = 1;
    }
    if (count >= 4 && fields[3][0] != '\0') {
        if (!ccx_parse_double(fields[3], &maximum) || !(maximum > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STATIC 最大增量必须为正数");
            return state->error->code;
        }
        maximum_given = 1;
    }
    if (!minimum_given) {
        minimum = fmin(initial, 1.0e-6 * period);
        if (!(minimum > 0.0)) {
            minimum = initial;
        }
    }
    if (!maximum_given) {
        maximum = 1.0;
    }
    if (maximum < minimum ||
        (minimum_given && initial < minimum) ||
        initial > maximum) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 初始增量必须位于最小和最大增量之间");
        return state->error->code;
    }
    state->spec->static_initial_increment = initial;
    state->spec->static_time_period = period;
    state->spec->static_min_increment = minimum;
    state->spec->static_max_increment = maximum;
    state->spec->step_time = period;
    return CCX_OK;
}

/*
 * 解析 *VISCO 数据行：初始增量、总时间、最小增量和最大增量。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 * 省略最小增量时按旧程序取 min(初始增量, 1e-6*总时间)，省略最大增量时
 * 取 1e30（由求解步长逻辑截断到总时间）；初始增量不得超过总时间。
 */
int parse_visco_data(CcxParserState *state, char *fields[], int count)
{
    double initial;
    double period = 1.0;
    double minimum;
    double maximum = 1.0e30;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*VISCO 最多允许一行数据");
        return state->error->code;
    }
    if (count < 1 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*VISCO 数据行需要 1 到 4 个字段");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &initial) || !(initial > 0.0) ||
        !isfinite(initial)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*VISCO 初始增量必须为正的有限数");
        return state->error->code;
    }
    if (count >= 2 &&
        (!ccx_parse_double(fields[1], &period) || !(period > 0.0) ||
         !isfinite(period))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*VISCO 分析步总时间必须为正的有限数");
        return state->error->code;
    }
    if (initial > period) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*VISCO 初始增量不能大于分析步总时间");
        return state->error->code;
    }
    if (count >= 3) {
        if (!ccx_parse_double(fields[2], &minimum) || !(minimum > 0.0) ||
            !isfinite(minimum)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*VISCO 最小增量必须为正的有限数");
            return state->error->code;
        }
    } else {
        minimum = fmin(initial, 1.0e-6 * period);
        if (!(minimum > 0.0)) {
            minimum = initial;
        }
    }
    if (count >= 4 &&
        (!ccx_parse_double(fields[3], &maximum) || !(maximum > 0.0) ||
         !isfinite(maximum))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*VISCO 最大增量必须为正的有限数");
        return state->error->code;
    }
    if (maximum < minimum || initial < minimum || initial > maximum) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*VISCO 初始增量必须位于最小和最大增量之间");
        return state->error->code;
    }
    state->spec->static_initial_increment = initial;
    state->spec->static_time_period = period;
    state->spec->static_min_increment = minimum;
    state->spec->static_max_increment = maximum;
    state->spec->step_time = period;
    return CCX_OK;
}

/*
 * 解析 *DYNAMIC 数据行：初始增量、总时间、最小增量和最大增量。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 */
int parse_dynamic_data(CcxParserState *state, char *fields[], int count)
{
    double initial;
    double period;
    double minimum = 0.0;
    double maximum = 0.0;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 最多允许一行数据");
        return state->error->code;
    }
    if (count < 2 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 数据行需要 2 到 4 个字段");
        return state->error->code;
    }
    if (fields[0][0] == '\0' && state->spec->dynamic_explicit &&
        !state->spec->dynamic_direct) {
        initial = 0.0;
    } else if (!ccx_parse_double(fields[0], &initial) ||
               !(initial > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 初始增量必须为正数");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[1], &period) || !(period > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 分析步总时间必须为正数");
        return state->error->code;
    }
    if (count >= 3 && fields[2][0] != '\0' &&
        (!ccx_parse_double(fields[2], &minimum) || minimum < 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 最小增量必须为非负数（0 表示使用默认值）");
        return state->error->code;
    }
    if (count >= 4 && fields[3][0] != '\0' &&
        (!ccx_parse_double(fields[3], &maximum) || maximum < 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 最大增量必须为非负数（0 表示使用默认值）");
        return state->error->code;
    }
    if (minimum > 0.0 && maximum > 0.0 && minimum > maximum) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 最小增量不能大于最大增量");
        return state->error->code;
    }
    if (state->spec->dynamic_explicit) {
        /*
         * 显式动力第三字段按旧程序语义为质量缩放目标时间步；
         * 未给出或为 0 时保持 0 表示不启用选择性质量缩放。
         * 初始增量在非 DIRECT 显式步中不约束该目标值。
         */
    } else if (state->spec->dynamic_direct) {
        minimum = initial;
        maximum = initial;
    } else {
        if (minimum == 0.0) {
            double default_minimum = 1.0e-10 * period;

            minimum = (initial < default_minimum) ? initial : default_minimum;
        }
        if (maximum == 0.0) {
            maximum = period;
        }
        if (initial > maximum) {
            initial = maximum;
        }
        if (initial < minimum) {
            initial = minimum;
        }
    }
    if (!state->spec->dynamic_explicit) {
        if (minimum > 0.0 && initial < minimum) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DYNAMIC 初始增量小于最小增量");
            return state->error->code;
        }
        if (maximum > 0.0 && initial > maximum) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DYNAMIC 初始增量大于最大增量");
            return state->error->code;
        }
    } else if (state->spec->dynamic_direct && initial > period) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 初始增量不能超过分析步总时间");
        return state->error->code;
    } else if (state->spec->dynamic_direct && !(initial > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC,DIRECT 初始增量必须为正数");
        return state->error->code;
    }
    state->spec->dynamic_initial_increment = initial;
    state->spec->dynamic_time_period = period;
    state->spec->dynamic_min_increment = minimum;
    state->spec->dynamic_max_increment = maximum;
    state->spec->step_time = period;
    return CCX_OK;
}

/*
 * 解析 *MODAL DYNAMIC 数据行：普通模态动力读取初始时间增量、总时间及
 * 可选最小/最大增量；STEADY STATE 模式第二字段为相对位移精度，总时间
 * 固定为 1e10，第一字段仍为初始时间增量。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式、范围或字段数量错误返回相应错误码。
 */
int parse_modal_dynamic_data(CcxParserState *state, char *fields[], int count)
{
    double initial;
    double second;
    double minimum = 0.0;
    double maximum = 0.0;
    int steady = state->spec->modal_dynamic_steady;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DYNAMIC 最多允许一行数据");
        return state->error->code;
    }
    if (count < 2 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DYNAMIC 数据行需要 2 到 4 个字段");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &initial) || !(initial > 0.0) ||
        !isfinite(initial)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DYNAMIC 初始增量必须为正的有限数");
        return state->error->code;
    }
    if (steady) {
        if (!ccx_parse_double(fields[1], &second) || !(second > 0.0) ||
            !isfinite(second)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODAL DYNAMIC,STEADY STATE 的相对位移精度必须"
                          "为正的有限数");
            return state->error->code;
        }
    } else {
        if (!ccx_parse_double(fields[1], &second) || !(second > 0.0) ||
            !isfinite(second)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODAL DYNAMIC 分析步总时间必须为正的有限数");
            return state->error->code;
        }
        if (initial > second) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODAL DYNAMIC 初始增量不能大于分析步总时间");
            return state->error->code;
        }
    }
    if (count >= 3 &&
        (!ccx_parse_double(fields[2], &minimum) || !(minimum > 0.0) ||
         !isfinite(minimum))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DYNAMIC 最小增量必须为正的有限数");
        return state->error->code;
    }
    if (count >= 4 &&
        (!ccx_parse_double(fields[3], &maximum) || !(maximum > 0.0) ||
         !isfinite(maximum))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DYNAMIC 最大增量必须为正的有限数");
        return state->error->code;
    }
    if (minimum > 0.0 && maximum > 0.0 && minimum > maximum) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DYNAMIC 最小增量不能大于最大增量");
        return state->error->code;
    }
    state->spec->modal_dynamic_initial_increment = initial;
    if (steady) {
        state->spec->modal_dynamic_precision = second;
        state->spec->modal_dynamic_time_period = 1.0e10;
        state->spec->step_time = 1.0e10;
    } else {
        state->spec->modal_dynamic_time_period = second;
        state->spec->step_time = second;
    }
    state->spec->modal_dynamic_min_increment = minimum;
    state->spec->modal_dynamic_max_increment = maximum;
    return CCX_OK;
}

/*
 * 把第一静力步的载荷和温度复制为预载快照，并清空当前步容器。
 * state：解析器状态。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
/*
 * 深拷贝当前分析步的多个 *NODE PRINT 请求到目标数组，供预载或前一模态
 * 动力步快照独立保存。error：错误对象；返回值：成功 CCX_OK，否则内存不足。
 */
static int copy_node_print_requests(CcxNodePrintRequest **dest,
                                    ccx_int *dest_count,
                                    size_t *dest_capacity,
                                    const CcxAnalysisSpec *spec,
                                    CcxError *error)
{
    ccx_int count = spec->node_print_request_count;

    free(*dest);
    *dest = NULL;
    *dest_count = 0;
    *dest_capacity = 0;
    if (count <= 0) {
        return CCX_OK;
    }
    *dest = (CcxNodePrintRequest *)malloc(
        (size_t)count * sizeof(**dest));
    if (*dest == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配节点打印请求快照失败");
        return error->code;
    }
    memcpy(*dest, spec->node_print_requests,
           (size_t)count * sizeof(**dest));
    *dest_count = count;
    *dest_capacity = (size_t)count;
    return CCX_OK;
}

/*
 * 判断分析请求的节点打印块中是否任一块引用 TIME POINTS 集合。
 * spec：分析请求。返回值：存在引用返回 1，否则返回 0。
 */
static int node_print_requests_have_timepoints(const CcxAnalysisSpec *spec)
{
    ccx_int i;

    if (spec->node_print_request_count > 0) {
        for (i = 0; i < spec->node_print_request_count; ++i) {
            if (spec->node_print_requests[i].timepoints[0] != '\0') {
                return 1;
            }
        }
        return 0;
    }
    return spec->node_print_timepoints[0] != '\0' ? 1 : 0;
}

/*
 * 把当前分析步的全部 DAT/FRD 打印与文件输出请求复制到预载/第二分析步
 * 打印快照结构。
 * spec：当前分析请求；target：目标打印快照；error：错误对象。
 * 返回值：成功返回 CCX_OK，分配节点打印请求快照失败返回相应错误码。
 */
static int copy_print_snapshot(CcxAnalysisSpec *spec,
                               CcxPreloadPrintSpec *target,
                               CcxError *error)
{
    target->node_print_u = spec->node_print_u;
    target->node_print_rot = spec->node_print_rot;
    target->node_print_nt = spec->node_print_nt;
    target->node_print_rf = spec->node_print_rf;
    target->node_print_totals = spec->node_print_totals;
    target->node_print_global = spec->node_print_global;
    target->node_print_v = spec->node_print_v;
    target->el_print_s = spec->el_print_s;
    target->el_print_e = spec->el_print_e;
    target->el_print_me = spec->el_print_me;
    target->el_print_peeq = spec->el_print_peeq;
    target->el_print_cent = spec->el_print_cent;
    target->el_print_coord = spec->el_print_coord;
    target->el_print_ener = spec->el_print_ener;
    target->el_print_else = spec->el_print_else;
    target->el_print_evol = spec->el_print_evol;
    target->el_print_elke = spec->el_print_elke;
    target->el_print_global = spec->el_print_global;
    target->node_file_u = spec->node_file_u;
    target->node_file_rot = spec->node_file_rot;
    target->node_file_nt = spec->node_file_nt;
    target->node_file_rf = spec->node_file_rf;
    target->node_file_pu = spec->node_file_pu;
    target->node_file_v = spec->node_file_v;
    target->node_file_frequency = spec->node_file_frequency;
    target->node_file_explicit = spec->node_file_explicit;
    memcpy(target->node_file_nset, spec->node_file_nset,
           sizeof(target->node_file_nset));
    target->el_file_s = spec->el_file_s;
    target->el_file_section_forces = spec->el_file_section_forces;
    target->el_file_e = spec->el_file_e;
    target->el_file_the = spec->el_file_the;
    target->el_file_me = spec->el_file_me;
    target->el_file_phs = spec->el_file_phs;
    target->el_file_peeq = spec->el_file_peeq;
    target->el_file_sdv = spec->el_file_sdv;
    target->el_file_noe = spec->el_file_noe;
    target->el_file_ener = spec->el_file_ener;
    target->el_file_frequency = spec->el_file_frequency;
    memcpy(target->el_file_elset, spec->el_file_elset,
           sizeof(target->el_file_elset));
    memcpy(target->el_file_nset, spec->el_file_nset,
           sizeof(target->el_file_nset));
    target->contact_file_cdisp = spec->contact_file_cdisp;
    target->contact_file_cstress = spec->contact_file_cstress;
    target->contact_file_cels = spec->contact_file_cels;
    target->contact_file_frequency = spec->contact_file_frequency;
    memcpy(target->contact_file_nset, spec->contact_file_nset,
           sizeof(target->contact_file_nset));
    target->node_print_frequency = spec->node_print_frequency;
    target->el_print_frequency = spec->el_print_frequency;
    memcpy(target->node_print_nset, spec->node_print_nset,
           sizeof(target->node_print_nset));
    memcpy(target->el_print_elset, spec->el_print_elset,
           sizeof(target->el_print_elset));
    target->contact_print_cdis = spec->contact_print_cdis;
    target->contact_print_cstr = spec->contact_print_cstr;
    target->contact_print_cels = spec->contact_print_cels;
    target->contact_print_cnum = spec->contact_print_cnum;
    target->contact_print_cf = spec->contact_print_cf;
    target->contact_print_cfn = spec->contact_print_cfn;
    target->contact_print_cfs = spec->contact_print_cfs;
    target->contact_print_totals = spec->contact_print_totals;
    target->contact_print_frequency = spec->contact_print_frequency;
    memcpy(target->contact_print_slave, spec->contact_print_slave,
           sizeof(target->contact_print_slave));
    memcpy(target->contact_print_master, spec->contact_print_master,
           sizeof(target->contact_print_master));
    memcpy(target->contact_print_nset, spec->contact_print_nset,
           sizeof(target->contact_print_nset));
    return copy_node_print_requests(
        &target->node_print_requests, &target->node_print_request_count,
        &target->node_print_request_capacity, spec, error);
}

/*
 * 深拷贝当前分析步的接触对模型变更记录到指定快照数组。
 * spec：分析请求；changes：输出快照数组地址；count：输出快照数量；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int copy_contact_pair_changes(const CcxAnalysisSpec *spec,
                                     CcxContactPairChange **changes,
                                     ccx_int *count, CcxError *error)
{
    free(*changes);
    *changes = NULL;
    *count = 0;
    if (spec->contact_pair_change_count <= 0) {
        return CCX_OK;
    }
    *changes = (CcxContactPairChange *)malloc(
        (size_t)spec->contact_pair_change_count * sizeof(**changes));
    if (*changes == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配接触对模型变更快照失败");
        return error->code;
    }
    memcpy(*changes, spec->contact_pair_changes,
           (size_t)spec->contact_pair_change_count * sizeof(**changes));
    *count = spec->contact_pair_change_count;
    return CCX_OK;
}

/*
 * 在第三几何非线性静力分析步开始前深拷贝第二分析步的载荷、边界约束、
 * 方程、温度、输出请求、步控制参数与元素模型变更记录到第二分析步快照，
 * 并清空当前模型载荷与温度容器供第三分析步重新读取。
 * state：解析器状态。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int snapshot_second_nlgeom_step(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;
    int status;

    spec->second_static_initial_increment = spec->static_initial_increment;
    spec->second_static_time_period = spec->static_time_period;
    spec->second_static_min_increment = spec->static_min_increment;
    spec->second_static_max_increment = spec->static_max_increment;
    spec->second_static_direct = spec->static_direct;
    spec->second_step_max_increments = spec->step_max_increments;
    free(spec->second_loads);
    spec->second_loads = NULL;
    spec->second_load_count = 0;
    spec->second_load_capacity = 0;
    if (model->load_count > 0) {
        spec->second_loads = (CcxLoad *)malloc(
            (size_t)model->load_count * sizeof(*spec->second_loads));
        if (spec->second_loads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配第二分析步集中力快照失败");
            return state->error->code;
        }
        memcpy(spec->second_loads, model->loads,
               (size_t)model->load_count * sizeof(*spec->second_loads));
        spec->second_load_count = model->load_count;
        spec->second_load_capacity = (size_t)model->load_count;
        model->load_count = 0;
    }
    free(spec->second_dloads);
    spec->second_dloads = NULL;
    spec->second_dload_count = 0;
    spec->second_dload_capacity = 0;
    if (model->dload_count > 0) {
        spec->second_dloads = (CcxDistributedLoad *)malloc(
            (size_t)model->dload_count * sizeof(*spec->second_dloads));
        if (spec->second_dloads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配第二分析步分布载荷快照失败");
            return state->error->code;
        }
        memcpy(spec->second_dloads, model->dloads,
               (size_t)model->dload_count * sizeof(*spec->second_dloads));
        spec->second_dload_count = model->dload_count;
        spec->second_dload_capacity = (size_t)model->dload_count;
        model->dload_count = 0;
    }
    free(spec->second_temperatures);
    spec->second_temperatures = NULL;
    spec->second_temperature_count = 0;
    spec->second_temperature_capacity = 0;
    if (spec->temperature_count > 0) {
        spec->second_temperatures = (CcxTemperatureEntry *)malloc(
            (size_t)spec->temperature_count *
            sizeof(*spec->second_temperatures));
        if (spec->second_temperatures == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配第二分析步温度快照失败");
            return state->error->code;
        }
        memcpy(spec->second_temperatures, spec->temperatures,
               (size_t)spec->temperature_count *
                   sizeof(*spec->second_temperatures));
        spec->second_temperature_count = spec->temperature_count;
        spec->second_temperature_capacity =
            (size_t)spec->temperature_count;
        spec->temperature_count = 0;
    }
    ccx_model_free_equation_snapshot(spec->second_equations,
                                     spec->second_equation_count);
    spec->second_equations = NULL;
    spec->second_equation_count = 0;
    status = ccx_model_copy_equations(model, &spec->second_equations,
                                      &spec->second_equation_count,
                                      state->error);
    if (status != CCX_OK) {
        return status;
    }
    ccx_model_free_constraint_snapshot(spec->second_constraints);
    spec->second_constraints = NULL;
    spec->second_constraint_count = 0;
    spec->second_constraint_capacity = 0;
    status = ccx_model_copy_constraints(model, &spec->second_constraints,
                                        &spec->second_constraint_count,
                                        state->error);
    if (status != CCX_OK) {
        return status;
    }
    spec->second_constraint_capacity =
        (spec->second_constraint_count > 0)
            ? (size_t)spec->second_constraint_count
            : 0;
    status = copy_print_snapshot(spec, &spec->second_print, state->error);
    if (status != CCX_OK) {
        return status;
    }
    spec->second_print.step_time = spec->step_time;
    free(spec->second_element_changes);
    spec->second_element_changes = NULL;
    spec->second_element_change_count = 0;
    if (spec->element_change_count > 0) {
        spec->second_element_changes = (CcxElementChange *)malloc(
            (size_t)spec->element_change_count *
            sizeof(*spec->second_element_changes));
        if (spec->second_element_changes == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配第二分析步元素模型变更快照失败");
            return state->error->code;
        }
        memcpy(spec->second_element_changes, spec->element_changes,
               (size_t)spec->element_change_count *
                   sizeof(*spec->second_element_changes));
        spec->second_element_change_count = spec->element_change_count;
    }
    status = copy_contact_pair_changes(
        spec, &spec->second_contact_pair_changes,
        &spec->second_contact_pair_change_count, state->error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;
}

/*
 * 在第四或第五几何非线性静力分析步开始前深拷贝当前（第三或第四）
 * 分析步的增量参数、载荷、分布载荷、温度、方程、约束、打印请求与
 * 元素模型变更到对应额外步快照，并清空当前模型集中力/分布载荷与温度
 * 计数供新分析步重新读取。
 * state：解析器状态；slot：快照槽位（0 对应第 3 步，1 对应第 4 步）。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int snapshot_nlgeom_extra_step(CcxParserState *state, int slot)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;
    CcxNlgeomStepSnapshot *snapshot = &spec->nlgeom_extra_steps[slot];
    int status;

    snapshot->static_initial_increment = spec->static_initial_increment;
    snapshot->static_time_period = spec->static_time_period;
    snapshot->static_min_increment = spec->static_min_increment;
    snapshot->static_max_increment = spec->static_max_increment;
    snapshot->static_direct = spec->static_direct;
    snapshot->step_max_increments = spec->step_max_increments;
    free(snapshot->loads);
    snapshot->loads = NULL;
    snapshot->load_count = 0;
    snapshot->load_capacity = 0;
    if (model->load_count > 0) {
        snapshot->loads = (CcxLoad *)malloc(
            (size_t)model->load_count * sizeof(*snapshot->loads));
        if (snapshot->loads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配多步分析步集中力快照失败");
            return state->error->code;
        }
        memcpy(snapshot->loads, model->loads,
               (size_t)model->load_count * sizeof(*snapshot->loads));
        snapshot->load_count = model->load_count;
        snapshot->load_capacity = (size_t)model->load_count;
        model->load_count = 0;
    }
    free(snapshot->dloads);
    snapshot->dloads = NULL;
    snapshot->dload_count = 0;
    snapshot->dload_capacity = 0;
    if (model->dload_count > 0) {
        snapshot->dloads = (CcxDistributedLoad *)malloc(
            (size_t)model->dload_count * sizeof(*snapshot->dloads));
        if (snapshot->dloads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配多步分析步分布载荷快照失败");
            return state->error->code;
        }
        memcpy(snapshot->dloads, model->dloads,
               (size_t)model->dload_count * sizeof(*snapshot->dloads));
        snapshot->dload_count = model->dload_count;
        snapshot->dload_capacity = (size_t)model->dload_count;
        model->dload_count = 0;
    }
    free(snapshot->temperatures);
    snapshot->temperatures = NULL;
    snapshot->temperature_count = 0;
    snapshot->temperature_capacity = 0;
    if (spec->temperature_count > 0) {
        snapshot->temperatures = (CcxTemperatureEntry *)malloc(
            (size_t)spec->temperature_count *
            sizeof(*snapshot->temperatures));
        if (snapshot->temperatures == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配多步分析步温度快照失败");
            return state->error->code;
        }
        memcpy(snapshot->temperatures, spec->temperatures,
               (size_t)spec->temperature_count *
                   sizeof(*snapshot->temperatures));
        snapshot->temperature_count = spec->temperature_count;
        snapshot->temperature_capacity =
            (size_t)spec->temperature_count;
        spec->temperature_count = 0;
    }
    ccx_model_free_equation_snapshot(snapshot->equations,
                                     snapshot->equation_count);
    snapshot->equations = NULL;
    snapshot->equation_count = 0;
    status = ccx_model_copy_equations(model, &snapshot->equations,
                                      &snapshot->equation_count,
                                      state->error);
    if (status != CCX_OK) {
        return status;
    }
    ccx_model_free_constraint_snapshot(snapshot->constraints);
    snapshot->constraints = NULL;
    snapshot->constraint_count = 0;
    snapshot->constraint_capacity = 0;
    status = ccx_model_copy_constraints(model, &snapshot->constraints,
                                        &snapshot->constraint_count,
                                        state->error);
    if (status != CCX_OK) {
        return status;
    }
    snapshot->constraint_capacity =
        (snapshot->constraint_count > 0)
            ? (size_t)snapshot->constraint_count
            : 0;
    status = copy_print_snapshot(spec, &snapshot->print, state->error);
    if (status != CCX_OK) {
        return status;
    }
    snapshot->print.step_time = spec->step_time;
    free(snapshot->element_changes);
    snapshot->element_changes = NULL;
    snapshot->element_change_count = 0;
    if (spec->element_change_count > 0) {
        snapshot->element_changes = (CcxElementChange *)malloc(
            (size_t)spec->element_change_count *
            sizeof(*snapshot->element_changes));
        if (snapshot->element_changes == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配多步分析步元素模型变更快照失败");
            return state->error->code;
        }
        memcpy(snapshot->element_changes, spec->element_changes,
               (size_t)spec->element_change_count *
                   sizeof(*snapshot->element_changes));
        snapshot->element_change_count = spec->element_change_count;
    }
    status = copy_contact_pair_changes(
        spec, &snapshot->contact_pair_changes,
        &snapshot->contact_pair_change_count, state->error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;
}

/*
 * 把额外步快照（第 3 或第 4 步）的集中力与分布载荷恢复到模型载荷数组，
 * 供随后分析步在其上追加或覆盖新载荷；快照本身保持不变。
 * state：解析器状态；slot：快照槽位。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int restore_nlgeom_extra_loads(CcxParserState *state, int slot)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;
    const CcxNlgeomStepSnapshot *snapshot =
        &spec->nlgeom_extra_steps[slot];

    if (snapshot->load_count > 0) {
        CcxLoad *loads = (CcxLoad *)realloc(
            model->loads,
            (size_t)snapshot->load_count * sizeof(*loads));
        if (loads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "恢复多步分析步集中力快照失败");
            return state->error->code;
        }
        model->loads = loads;
        memcpy(model->loads, snapshot->loads,
               (size_t)snapshot->load_count * sizeof(*loads));
        model->load_count = snapshot->load_count;
        model->load_capacity = (size_t)snapshot->load_count;
    } else {
        model->load_count = 0;
    }
    if (snapshot->dload_count > 0) {
        CcxDistributedLoad *dloads = (CcxDistributedLoad *)realloc(
            model->dloads,
            (size_t)snapshot->dload_count * sizeof(*dloads));
        if (dloads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "恢复多步分析步分布载荷快照失败");
            return state->error->code;
        }
        model->dloads = dloads;
        memcpy(model->dloads, snapshot->dloads,
               (size_t)snapshot->dload_count * sizeof(*dloads));
        model->dload_count = snapshot->dload_count;
        model->dload_capacity = (size_t)snapshot->dload_count;
    } else {
        model->dload_count = 0;
    }
    return CCX_OK;
}

static int snapshot_preload(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;
    int status;

    spec->preload_nlgeom = spec->nlgeom;
    spec->preload_static_initial_increment = spec->static_initial_increment;
    spec->preload_static_time_period = spec->static_time_period;
    spec->preload_static_min_increment = spec->static_min_increment;
    spec->preload_static_max_increment = spec->static_max_increment;
    spec->preload_static_direct = spec->static_direct;
    spec->preload_step_max_increments = spec->step_max_increments;
    if (model->load_count > 0) {
        spec->preload_loads = (CcxLoad *)malloc(
            (size_t)model->load_count * sizeof(*spec->preload_loads));
        if (spec->preload_loads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配预载集中力快照失败");
            return state->error->code;
        }
        memcpy(spec->preload_loads, model->loads,
               (size_t)model->load_count * sizeof(*spec->preload_loads));
        spec->preload_load_count = model->load_count;
        spec->preload_load_capacity = (size_t)model->load_count;
        model->load_count = 0;
    }
    if (model->dload_count > 0) {
        spec->preload_dloads = (CcxDistributedLoad *)malloc(
            (size_t)model->dload_count * sizeof(*spec->preload_dloads));
        if (spec->preload_dloads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配预载分布载荷快照失败");
            return state->error->code;
        }
        memcpy(spec->preload_dloads, model->dloads,
               (size_t)model->dload_count * sizeof(*spec->preload_dloads));
        spec->preload_dload_count = model->dload_count;
        spec->preload_dload_capacity = (size_t)model->dload_count;
        model->dload_count = 0;
    }
    if (spec->temperature_count > 0) {
        spec->preload_temperatures = (CcxTemperatureEntry *)malloc(
            (size_t)spec->temperature_count *
            sizeof(*spec->preload_temperatures));
        if (spec->preload_temperatures == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配预载温度快照失败");
            return state->error->code;
        }
        memcpy(spec->preload_temperatures, spec->temperatures,
               (size_t)spec->temperature_count *
                   sizeof(*spec->preload_temperatures));
        spec->preload_temperature_count = spec->temperature_count;
        spec->preload_temperature_capacity = (size_t)spec->temperature_count;
        spec->temperature_count = 0;
    }
    status = ccx_model_copy_equations(state->model,
                                      &spec->preload_equations,
                                      &spec->preload_equation_count,
                                      state->error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_model_copy_constraints(state->model,
                                        &spec->preload_constraints,
                                        &spec->preload_constraint_count,
                                        state->error);
    if (status != CCX_OK) {
        return status;
    }
    spec->preload_constraint_capacity =
        (spec->preload_constraint_count > 0)
            ? (size_t)spec->preload_constraint_count
            : 0;
    spec->preload_print.node_print_u = spec->node_print_u;
    spec->preload_print.node_print_rot = spec->node_print_rot;
    spec->preload_print.node_print_nt = spec->node_print_nt;
    spec->preload_print.node_print_rf = spec->node_print_rf;
    spec->preload_print.node_print_totals = spec->node_print_totals;
    spec->preload_print.node_print_global = spec->node_print_global;
    spec->preload_print.node_print_v = spec->node_print_v;
    spec->preload_print.el_print_s = spec->el_print_s;
    spec->preload_print.el_print_e = spec->el_print_e;
    spec->preload_print.el_print_me = spec->el_print_me;
    spec->preload_print.el_print_peeq = spec->el_print_peeq;
    spec->preload_print.el_print_cent = spec->el_print_cent;
    spec->preload_print.el_print_coord = spec->el_print_coord;
    spec->preload_print.el_print_ener = spec->el_print_ener;
    spec->preload_print.el_print_else = spec->el_print_else;
    spec->preload_print.el_print_evol = spec->el_print_evol;
    spec->preload_print.el_print_elke = spec->el_print_elke;
    spec->preload_print.el_print_global = spec->el_print_global;
    spec->preload_print.node_file_u = spec->node_file_u;
    spec->preload_print.node_file_rot = spec->node_file_rot;
    spec->preload_print.node_file_nt = spec->node_file_nt;
    spec->preload_print.node_file_rf = spec->node_file_rf;
    spec->preload_print.node_file_pu = spec->node_file_pu;
    spec->preload_print.node_file_v = spec->node_file_v;
    spec->preload_print.node_file_frequency = spec->node_file_frequency;
    spec->preload_print.node_file_explicit = spec->node_file_explicit;
    memcpy(spec->preload_print.node_file_nset, spec->node_file_nset,
           sizeof(spec->preload_print.node_file_nset));
    spec->preload_print.el_file_s = spec->el_file_s;
    spec->preload_print.el_file_section_forces =
        spec->el_file_section_forces;
    spec->preload_print.el_file_e = spec->el_file_e;
    spec->preload_print.el_file_the = spec->el_file_the;
    spec->preload_print.el_file_me = spec->el_file_me;
    spec->preload_print.el_file_phs = spec->el_file_phs;
    spec->preload_print.el_file_peeq = spec->el_file_peeq;
    spec->preload_print.el_file_sdv = spec->el_file_sdv;
    spec->preload_print.el_file_noe = spec->el_file_noe;
    spec->preload_print.el_file_ener = spec->el_file_ener;
    spec->preload_print.el_file_frequency = spec->el_file_frequency;
    memcpy(spec->preload_print.el_file_elset, spec->el_file_elset,
           sizeof(spec->preload_print.el_file_elset));
    memcpy(spec->preload_print.el_file_nset, spec->el_file_nset,
           sizeof(spec->preload_print.el_file_nset));
    spec->preload_print.contact_file_cdisp = spec->contact_file_cdisp;
    spec->preload_print.contact_file_cstress = spec->contact_file_cstress;
    spec->preload_print.contact_file_cels = spec->contact_file_cels;
    spec->preload_print.contact_file_frequency =
        spec->contact_file_frequency;
    memcpy(spec->preload_print.contact_file_nset,
           spec->contact_file_nset,
           sizeof(spec->preload_print.contact_file_nset));
    spec->preload_print.node_print_frequency = spec->node_print_frequency;
    spec->preload_print.el_print_frequency = spec->el_print_frequency;
    memcpy(spec->preload_print.node_print_nset, spec->node_print_nset,
           sizeof(spec->preload_print.node_print_nset));
    memcpy(spec->preload_print.el_print_elset, spec->el_print_elset,
           sizeof(spec->preload_print.el_print_elset));
    spec->preload_print.contact_print_cdis = spec->contact_print_cdis;
    spec->preload_print.contact_print_cstr = spec->contact_print_cstr;
    spec->preload_print.contact_print_cels = spec->contact_print_cels;
    spec->preload_print.contact_print_cnum = spec->contact_print_cnum;
    spec->preload_print.contact_print_cf = spec->contact_print_cf;
    spec->preload_print.contact_print_cfn = spec->contact_print_cfn;
    spec->preload_print.contact_print_cfs = spec->contact_print_cfs;
    spec->preload_print.contact_print_totals = spec->contact_print_totals;
    spec->preload_print.contact_print_frequency =
        spec->contact_print_frequency;
    memcpy(spec->preload_print.contact_print_slave,
           spec->contact_print_slave,
           sizeof(spec->preload_print.contact_print_slave));
    memcpy(spec->preload_print.contact_print_master,
           spec->contact_print_master,
           sizeof(spec->preload_print.contact_print_master));
    memcpy(spec->preload_print.contact_print_nset,
           spec->contact_print_nset,
           sizeof(spec->preload_print.contact_print_nset));
    status = copy_node_print_requests(
        &spec->preload_print.node_print_requests,
        &spec->preload_print.node_print_request_count,
        &spec->preload_print.node_print_request_capacity, spec,
        state->error);
    if (status != CCX_OK) {
        return status;
    }
    free(spec->preload_element_changes);
    spec->preload_element_changes = NULL;
    spec->preload_element_change_count = 0;
    if (spec->element_change_count > 0) {
        spec->preload_element_changes = (CcxElementChange *)malloc(
            (size_t)spec->element_change_count *
            sizeof(*spec->preload_element_changes));
        if (spec->preload_element_changes == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配第一分析步元素模型变更快照失败");
            return state->error->code;
        }
        memcpy(spec->preload_element_changes, spec->element_changes,
               (size_t)spec->element_change_count *
                   sizeof(*spec->preload_element_changes));
        spec->preload_element_change_count = spec->element_change_count;
    }
    status = copy_contact_pair_changes(
        spec, &spec->preload_contact_pair_changes,
        &spec->preload_contact_pair_change_count, state->error);
    if (status != CCX_OK) {
        return status;
    }
    spec->preload_print.step_time = spec->step_time;
    spec->has_preload = 1;
    return CCX_OK;
}

/*
 * 保存前一模态动力步的配置、阻尼区间和载荷到分析请求快照。
 * 多步模态动力只支持固定步长且不带基础运动、边界覆盖或时间点输出；
 * 不支持的组合在这里明确报错。成功后清空当前模型载荷，供下一模态动力步
 * 独立解析。state：解析器状态。
 * 返回值：成功返回 CCX_OK，不支持的组合或内存不足返回相应错误码。
 */
static int snapshot_modal_dynamic(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;
    CcxModalDynamicStep *step = &spec->previous_modal_dynamic;
    CcxModalDampingRange *ranges = NULL;
    CcxLoad *loads = NULL;
    CcxDistributedLoad *dloads = NULL;

    if (spec->modal_dynamic_direct == 0 || spec->modal_dynamic_steady) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "多步模态动力暂不支持 *MODAL DYNAMIC,DIRECT=NO 或 "
                      "STEADY STATE");
        return state->error->code;
    }
    if (spec->steady_base_motion_count > 0 ||
        spec->steady_boundary_override_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "多步模态动力暂不支持 *BASE MOTION 或步内 "
                      "*BOUNDARY,AMPLITUDE");
        return state->error->code;
    }
    if (node_print_requests_have_timepoints(spec)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "多步模态动力暂不支持 *NODE PRINT,TIMEPOINTS");
        return state->error->code;
    }
    ccx_analysis_modal_step_snapshot(step, spec);
    {
        int copy_status = copy_node_print_requests(
            &step->node_print_requests, &step->node_print_request_count,
            &step->node_print_request_capacity, spec, state->error);
        if (copy_status != CCX_OK) {
            memset(step, 0, sizeof(*step));
            return copy_status;
        }
    }
    if (spec->modal_damping_range_count > 0) {
        ranges = (CcxModalDampingRange *)malloc(
            (size_t)spec->modal_damping_range_count * sizeof(*ranges));
        if (ranges == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配模态动力阻尼快照失败");
            return state->error->code;
        }
        memcpy(ranges, spec->modal_damping_ranges,
               (size_t)spec->modal_damping_range_count * sizeof(*ranges));
        step->modal_damping_ranges = ranges;
        step->modal_damping_range_count = spec->modal_damping_range_count;
        step->modal_damping_range_capacity =
            (size_t)spec->modal_damping_range_count;
    }
    if (model->load_count > 0) {
        loads = (CcxLoad *)malloc((size_t)model->load_count *
                                  sizeof(*loads));
        if (loads == NULL) {
            free(step->modal_damping_ranges);
            free(step->node_print_requests);
            memset(step, 0, sizeof(*step));
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配模态动力载荷快照失败");
            return state->error->code;
        }
        memcpy(loads, model->loads,
               (size_t)model->load_count * sizeof(*loads));
        step->loads = loads;
        step->load_count = model->load_count;
    }
    if (model->dload_count > 0) {
        dloads = (CcxDistributedLoad *)malloc(
            (size_t)model->dload_count * sizeof(*dloads));
        if (dloads == NULL) {
            free(step->loads);
            free(step->modal_damping_ranges);
            free(step->node_print_requests);
            memset(step, 0, sizeof(*step));
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配模态动力分布载荷快照失败");
            return state->error->code;
        }
        memcpy(dloads, model->dloads,
               (size_t)model->dload_count * sizeof(*dloads));
        step->dloads = dloads;
        step->dload_count = model->dload_count;
    }
    spec->has_previous_modal_dynamic = 1;
    model->load_count = 0;
    model->dload_count = 0;
    return CCX_OK;
}

/*
 * 复位第二分析步的输出请求和输出频率，保留步前模型与预载快照。
 * state：解析器状态。
 */
static void reset_second_step_requests(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;

    spec->node_file_u = 0;
    spec->node_file_rot = 0;
    spec->node_file_nt = 0;
    spec->node_file_rf = 0;
    spec->node_file_pu = 0;
    spec->node_file_v = 0;
    spec->node_file_frequency = 1;
    spec->node_file_explicit = 0;
    spec->node_file_nset[0] = '\0';
    spec->el_file_s = 0;
    spec->el_file_section_forces = 0;
    spec->el_file_e = 0;
    spec->el_file_the = 0;
    spec->el_file_me = 0;
    spec->el_file_phs = 0;
    spec->el_file_peeq = 0;
    spec->el_file_sdv = 0;
    spec->el_file_noe = 0;
    spec->el_file_ener = 0;
    spec->el_file_frequency = 1;
    spec->el_file_elset[0] = '\0';
    spec->el_file_nset[0] = '\0';
    spec->node_print_u = 0;
    spec->node_print_rot = 0;
    spec->node_print_nt = 0;
    spec->node_print_rf = 0;
    spec->node_print_totals = 0;
    spec->node_print_global = 0;
    spec->node_print_v = 0;
    spec->el_print_s = 0;
    spec->el_print_e = 0;
    spec->el_print_me = 0;
    spec->el_print_peeq = 0;
    spec->el_print_cent = 0;
    spec->el_print_coord = 0;
    spec->el_print_ener = 0;
    spec->el_print_else = 0;
    spec->el_print_elke = 0;
    spec->el_print_evol = 0;
    spec->el_print_totals = 0;
    spec->el_print_global = 0;
    spec->el_print_frequency = 1.0;
    spec->node_print_frequency = 1.0;
    spec->el_print_elset[0] = '\0';
    spec->node_print_nset[0] = '\0';
    spec->node_print_timepoints[0] = '\0';
    spec->node_print_request_count = 0;
    spec->steady_node_print_count = 0;
    spec->contact_file_cdisp = 0;
    spec->contact_file_cstress = 0;
    spec->contact_file_cels = 0;
    spec->contact_file_frequency = 1.0;
    spec->contact_file_nset[0] = '\0';
    spec->contact_print_cdis = 0;
    spec->contact_print_cstr = 0;
    spec->contact_print_cels = 0;
    spec->contact_print_cnum = 0;
    spec->contact_print_cf = 0;
    spec->contact_print_cfn = 0;
    spec->contact_print_cfs = 0;
    spec->contact_print_totals = 0;
    spec->contact_print_frequency = 1.0;
    spec->contact_print_slave[0] = '\0';
    spec->contact_print_master[0] = '\0';
    spec->contact_print_nset[0] = '\0';
    ccx_analysis_spec_clear_section_prints(spec);
    state->node_print_seen = 0;
    state->el_print_seen = 0;
    state->node_file_seen = 0;
    state->el_file_seen = 0;
    state->contact_print_seen = 0;
    state->contact_file_seen = 0;
}

/*
 * 校验第二分析步的 *STATIC 是否满足两步线性静力限制：必须接在已保存
 * 快照的线性静力第一步之后，且模型不含材料非线性、非线性弹簧、振幅、
 * 接触/绑定、截面统计输出、变换、刚性体、耦合、预紧、间隙、温度载荷或
 * 特殊输出请求。
 * state：解析器状态。
 * 返回值：支持返回 CCX_OK，否则返回明确错误码。
 */
static int validate_second_static_sequence(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;
    size_t i;

    if (spec->step_count != 2 || !spec->preload_from_static) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第二分析步不支持再次定义 *STATIC");
        return state->error->code;
    }
    if (spec->preload_nlgeom || spec->nlgeom) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第二分析步暂不支持几何非线性");
        return state->error->code;
    }
    if (spec->perturbation || spec->has_visco || spec->has_dynamic ||
        spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第二分析步不支持扰动、黏塑性、动力、模态或屈曲分析");
        return state->error->code;
    }
    if (ccx_model_has_material_nonlinearity(model) ||
        ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "两步线性静力不支持材料非线性或非线性弹簧");
        return state->error->code;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (!material->elastic_defined ||
            material->elastic_temperature_dependent ||
            material->plastic_temperature_dependent ||
            material->creep_temperature_dependent ||
            material->expansion_temperature_dependent ||
            material->density_temperature_dependent ||
            material->plastic_defined || material->creep_defined ||
            material->hyperelastic_defined || material->hyperfoam_defined ||
            material->mohr_coulomb_defined ||
            material->mohr_hardening_defined ||
            material->johnson_cook_defined ||
            material->johnson_cook_rate_defined ||
            material->cyclic_point_count > 0 ||
            material->plastic_point_count > 0 ||
            material->creep_point_count > 0 ||
            material->mohr_point_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "两步线性静力只支持常值线弹性材料：%s",
                          material->name);
            return state->error->code;
        }
    }
    if (model->amplitude_count > 0 || model->contact_pair_count > 0 ||
        model->tie_count > 0 || spec->section_print_count > 0 ||
        ccx_model_has_transforms(model) || model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->pretension.defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "两步线性静力不支持振幅、接触/绑定、*SECTION PRINT、"
                      "*TRANSFORM、*RIGID BODY、*COUPLING、分布耦合或预紧");
        return state->error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);

        if (element->removed) {
            continue;
        }
        if ((info != NULL && info->category == CCX_CATEGORY_GAP) ||
            element->gap_defined) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "两步线性静力不支持 GAPUNI 间隙单元");
            return state->error->code;
        }
    }
    if (spec->preload_temperature_count > 0 || spec->temperature_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "两步线性静力不支持温度载荷");
        return state->error->code;
    }
    if (spec->el_file_section_forces || spec->el_file_sdv) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "两步线性静力不支持 SECTION FORCES 或 SDV 输出");
        return state->error->code;
    }
    return CCX_OK;
}

/*
 * 校验随后几何非线性静力分析步（第二或第三）共同支持的模型范围：
 * 线性弹性三维实体模型（可有单一定义 *MPC,DIST），不支持绑定、预紧、
 * 变换、刚性体、耦合、材料非线性、温度或其他几何 MPC；*AMPLITUDE
 * 仅在多步 NLGEOM 接触静力（接触对存在且无绑定）中允许。
 * state：解析器状态。
 * 返回值：支持返回 CCX_OK，否则返回明确错误码。
 */
static int validate_nlgeom_static_common(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;
    size_t i;
    int dist_count = 0;
    int contact_amplitude_allowed =
        (model->contact_pair_count > 0 && model->tie_count == 0) ? 1 : 0;

    if (spec->perturbation || spec->has_visco || spec->has_dynamic ||
        spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state || spec->has_heat) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "几何非线性静力不支持扰动、黏塑性、动力、模态、"
                      "屈曲、稳态或热分析");
        return state->error->code;
    }
    if (ccx_model_has_material_nonlinearity(model) ||
        ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "几何非线性静力不支持材料非线性或非线性弹簧");
        return state->error->code;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (!material->elastic_defined ||
            material->elastic_type != CCX_ELASTIC_ISOTROPIC ||
            material->elastic_temperature_dependent ||
            material->plastic_temperature_dependent ||
            material->creep_temperature_dependent ||
            material->expansion_temperature_dependent ||
            material->density_temperature_dependent ||
            material->plastic_defined || material->creep_defined ||
            material->hyperelastic_defined || material->hyperfoam_defined ||
            material->mohr_coulomb_defined ||
            material->mohr_hardening_defined ||
            material->johnson_cook_defined ||
            material->johnson_cook_rate_defined ||
            material->cyclic_point_count > 0 ||
            material->plastic_point_count > 0 ||
            material->creep_point_count > 0 ||
            material->mohr_point_count > 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "几何非线性静力只支持常值各向同性线弹性"
                          "材料：%s", material->name);
            return state->error->code;
        }
    }
    if ((model->amplitude_count > 0 && !contact_amplitude_allowed) ||
        model->tie_count > 0 ||
        spec->section_print_count > 0 || ccx_model_has_transforms(model) ||
        model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->pretension.defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "几何非线性静力不支持振幅、绑定、"
                      "*SECTION PRINT、*TRANSFORM、*RIGID BODY、*COUPLING、"
                      "分布耦合或预紧");
        return state->error->code;
    }
    if (spec->solid_section_change_count > 0 ||
        spec->initial_strain_increase_count > 0 ||
        model->initial_plastic_strain_defined ||
        model->initial_plastic_strain_count > 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "几何非线性静力不支持模型变更或初始塑性应变");
        return state->error->code;
    }
    if ((spec->preload_temperature_count > 0 ||
         spec->second_temperature_count > 0 ||
         spec->temperature_count > 0) &&
        model->contact_pair_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "几何非线性静力不支持温度载荷");
        return state->error->code;
    }
    if (spec->el_file_section_forces || spec->el_file_sdv ||
        spec->el_file_the || spec->el_file_me) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "几何非线性静力不支持 SECTION FORCES、SDV、"
                      "ME 或 THE 文件输出");
        return state->error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 ||
            info->type == CCX_ELEMENT_C3D8I) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "分析步不支持几何非线性：几何非线性静力"
                          "只支持三维线弹性实体单元：单元 %" PRId64,
                          element->id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)model->mpc_definition_count; ++i) {
        if (model->mpc_definitions[i].kind == CCX_MPC_CONSTRAINT_DIST) {
            ++dist_count;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "分析步不支持几何非线性：几何非线性静力"
                          "不支持 BEAM/STRAIGHT/PLANE/MEANROT 等其他 *MPC");
            return state->error->code;
        }
    }
    if (dist_count > 1) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "几何非线性静力仅支持单一定义 DIST *MPC");
        return state->error->code;
    }
    if (dist_count > 0 &&
        ((ccx_int)dist_count != model->equation_count ||
         model->mpc_definition_count != 1)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "几何非线性静力不支持用户 *EQUATION 或其他耦合"
                      "方程与 *MPC,DIST 混合");
        return state->error->code;
    }
    return CCX_OK;
}

/*
 * 校验第二分析步的 *STATIC 是否满足两步几何非线性静力限制。
 * state：解析器状态。
 * 返回值：支持返回 CCX_OK，否则返回明确错误码。
 */
static int validate_second_nlgeom_static_sequence(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;

    if (spec->step_count != 2 || !spec->preload_from_static ||
        !spec->has_preload || !spec->preload_nlgeom) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第二几何非线性静力分析步状态无效");
        return state->error->code;
    }
    if (!spec->nlgeom) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第二分析步应沿用第一步的几何非线性状态");
        return state->error->code;
    }
    return validate_nlgeom_static_common(state);
}

/*
 * 校验第三分析步的 *STATIC 是否满足三步几何非线性静力限制：前两步须为
 * 同一 NLGEOM 静力序列，第三分析步沿用几何非线性状态。
 * state：解析器状态。
 * 返回值：支持返回 CCX_OK，否则返回明确错误码。
 */
static int validate_third_nlgeom_static_sequence(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;

    if (spec->step_count != 3 || !spec->has_preload ||
        !spec->preload_nlgeom || !spec->static_two_step_nlgeom) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第三几何非线性静力分析步状态无效");
        return state->error->code;
    }
    if (!spec->nlgeom) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第三分析步应沿用前两步的几何非线性状态");
        return state->error->code;
    }
    return validate_nlgeom_static_common(state);
}

/*
 * 把第一静力步快照中的集中力和分布载荷恢复到模型载荷数组，供第二静力步
 * 在其上追加新载荷；快照本身保持不变。
 * state：解析器状态。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int restore_preload_loads(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;

    if (spec->preload_load_count > 0) {
        CcxLoad *loads = (CcxLoad *)realloc(
            model->loads,
            (size_t)spec->preload_load_count * sizeof(*loads));
        if (loads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "恢复第一静力步集中力快照失败");
            return state->error->code;
        }
        model->loads = loads;
        memcpy(model->loads, spec->preload_loads,
               (size_t)spec->preload_load_count * sizeof(*loads));
        model->load_count = spec->preload_load_count;
        model->load_capacity = (size_t)spec->preload_load_count;
    } else {
        model->load_count = 0;
    }
    if (spec->preload_dload_count > 0) {
        CcxDistributedLoad *dloads = (CcxDistributedLoad *)realloc(
            model->dloads,
            (size_t)spec->preload_dload_count * sizeof(*dloads));
        if (dloads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "恢复第一静力步分布载荷快照失败");
            return state->error->code;
        }
        model->dloads = dloads;
        memcpy(model->dloads, spec->preload_dloads,
               (size_t)spec->preload_dload_count * sizeof(*dloads));
        model->dload_count = spec->preload_dload_count;
        model->dload_capacity = (size_t)spec->preload_dload_count;
    } else {
        model->dload_count = 0;
    }
    return CCX_OK;
}

/*
 * 把第二分析步快照中的集中力和分布载荷恢复到模型载荷数组，供第三
 * 分析步在其上追加新载荷；快照本身保持不变。
 * state：解析器状态。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int restore_second_loads(CcxParserState *state)
{
    CcxAnalysisSpec *spec = state->spec;
    CcxModel *model = state->model;

    if (spec->second_load_count > 0) {
        CcxLoad *loads = (CcxLoad *)realloc(
            model->loads,
            (size_t)spec->second_load_count * sizeof(*loads));
        if (loads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "恢复第二分析步集中力快照失败");
            return state->error->code;
        }
        model->loads = loads;
        memcpy(model->loads, spec->second_loads,
               (size_t)spec->second_load_count * sizeof(*loads));
        model->load_count = spec->second_load_count;
        model->load_capacity = (size_t)spec->second_load_count;
    } else {
        model->load_count = 0;
    }
    if (spec->second_dload_count > 0) {
        CcxDistributedLoad *dloads = (CcxDistributedLoad *)realloc(
            model->dloads,
            (size_t)spec->second_dload_count * sizeof(*dloads));
        if (dloads == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "恢复第二分析步分布载荷快照失败");
            return state->error->code;
        }
        model->dloads = dloads;
        memcpy(model->dloads, spec->second_dloads,
               (size_t)spec->second_dload_count * sizeof(*dloads));
        model->dload_count = spec->second_dload_count;
        model->dload_capacity = (size_t)spec->second_dload_count;
    } else {
        model->dload_count = 0;
    }
    return CCX_OK;
}

/*
 * 处理 *STEP 关键字：允许一个静力预载步后接模态、屈曲或动力步。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_step(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NLGEOM", "INC", "PERTURBATION",
                                          "AMPLITUDE", "THERMAL NETWORK",
                                          "THERMALNETWORK"};
    const char *increment_limit;
    const char *perturbation_text;
    const char *amplitude_text;
    const char *thermal_network_text;
    const char *thermal_network_alt;
    int perturbation_requested;
    int thermal_network_requested;
    int amplitude_mode = 0;
    ccx_int max_increments = 0;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    amplitude_text = find_option(keyword, "AMPLITUDE");
    if (amplitude_text != NULL) {
        if (ccx_names_equal(amplitude_text, "RAMP")) {
            amplitude_mode = 1;
        } else if (ccx_names_equal(amplitude_text, "STEP")) {
            amplitude_mode = 2;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*STEP 的 AMPLITUDE 仅支持 RAMP 或 STEP：%s",
                          amplitude_text);
            return state->error->code;
        }
    }
    thermal_network_text = find_option(keyword, "THERMAL NETWORK");
    thermal_network_alt = find_option(keyword, "THERMALNETWORK");
    if (thermal_network_text != NULL && thermal_network_alt != NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEP 的 THERMAL NETWORK 选项重复给出");
        return state->error->code;
    }
    if ((thermal_network_text != NULL && *thermal_network_text != '\0') ||
        (thermal_network_alt != NULL && *thermal_network_alt != '\0')) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEP 的 THERMAL NETWORK 选项不接受取值");
        return state->error->code;
    }
    thermal_network_requested =
        (thermal_network_text != NULL || thermal_network_alt != NULL) ? 1 : 0;
    perturbation_text = find_option(keyword, "PERTURBATION");
    if (perturbation_text != NULL && *perturbation_text != '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEP 的 PERTURBATION 选项不接受取值");
        return state->error->code;
    }
    perturbation_requested = (perturbation_text != NULL) ? 1 : 0;
    increment_limit = find_option(keyword, "INC");
    if (increment_limit != NULL &&
        (*increment_limit == '\0' ||
         !ccx_parse_int64(increment_limit, &max_increments) ||
         max_increments <= 0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEP,INC 必须为正整数");
        return state->error->code;
    }
    if (state->spec->has_step && !state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "嵌套的 *STEP 无效");
        return state->error->code;
    }
    if (state->spec->contact_pair_change_count > 0 &&
        !(state->spec->has_static && state->spec->nlgeom &&
          state->spec->step_count < 5 &&
          state->model->contact_pair_count > 0)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "含 *MODEL CHANGE 的分析步后暂不支持继续下一个分析步");
        return state->error->code;
    }
    if (state->spec->step_count >= 5) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "最多支持五个分析步（*FREQUENCY,STORAGE=YES 后"
                      "最多两个 *MODAL DYNAMIC 步）");
        return state->error->code;
    }
    if (perturbation_requested) {
        if (!state->spec->has_static &&
            !(state->spec->step_count == 2 &&
              state->spec->has_frequency && state->spec->frequency_storage &&
              state->spec->has_preload) &&
            state->spec->step_count != 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*STEP,PERTURBATION 的前一分析步必须是线性静力"
                          "预载步");
            return state->error->code;
        }
    }
    if (state->spec->step_count == 4) {
        if (!state->spec->step_closed) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "第五个分析步的前一分析步必须已结束");
            return state->error->code;
        }
        if (!(state->spec->static_four_step_nlgeom &&
              state->spec->has_static &&
              state->spec->preload_nlgeom &&
              state->spec->preload_from_static)) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "只有四步几何非线性静力序列允许继续第五个分析步");
            return state->error->code;
        }
        status = snapshot_nlgeom_extra_step(state, 1);
        if (status != CCX_OK) {
            return status;
        }
        reset_second_step_requests(state);
    } else if (state->spec->step_count == 3) {
        if (!state->spec->step_closed) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "第四个分析步的前一分析步必须已结束");
            return state->error->code;
        }
        if (state->spec->static_three_step_nlgeom &&
            state->spec->has_static &&
            state->spec->preload_nlgeom &&
            state->spec->preload_from_static) {
            status = snapshot_nlgeom_extra_step(state, 0);
            if (status != CCX_OK) {
                return status;
            }
            reset_second_step_requests(state);
        } else if (state->spec->has_modal_dynamic ||
                   state->spec->has_previous_modal_dynamic) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "多步模态动力最多支持三个分析步");
            return state->error->code;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "最多支持三个分析步（只有几何非线性静力序列可"
                          "继续四步/五步）");
            return state->error->code;
        }
    } else if (state->spec->step_count == 2) {
        if (!state->spec->step_closed) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "第三个分析步的前一分析步必须已结束");
            return state->error->code;
        }
        if (state->spec->static_coupled_steady_two_step) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "静态+耦合稳态两步混合分析后不支持第三个分析步");
            return state->error->code;
        }
        if (state->spec->static_two_step) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "两步线性静力分析后不支持第三个分析步");
            return state->error->code;
        }
        if (state->spec->static_two_step_nlgeom) {
            if (!state->spec->has_static || !state->spec->step_closed) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "第三几何非线性静力分析步状态无效");
                return state->error->code;
            }
            status = snapshot_second_nlgeom_step(state);
            if (status != CCX_OK) {
                return status;
            }
            reset_second_step_requests(state);
        } else if (state->spec->has_modal_dynamic) {
            if (!state->spec->previous_frequency_storage) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "第三个分析步只能接在频率存储步后的已结束 "
                              "*MODAL DYNAMIC 分析步之后");
                return state->error->code;
            }
            status = snapshot_modal_dynamic(state);
            if (status != CCX_OK) {
                return status;
            }
        } else if (state->spec->has_frequency &&
                   state->spec->frequency_storage) {
            state->spec->previous_frequency_storage = 1;
            state->spec->previous_frequency_perturbation =
                state->spec->frequency_perturbation;
        } else if (state->spec->has_static) {
            if (!state->spec->has_initial_frequency) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "第三个分析步只能接在已结束的 "
                              "*FREQUENCY,STORAGE=YES 或 *MODAL DYNAMIC 分析步"
                              "之后");
                return state->error->code;
            }
            if (!state->spec->nlgeom) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "频率步后的静力预载步必须启用 NLGEOM");
                return state->error->code;
            }
            status = snapshot_preload(state);
            if (status != CCX_OK) {
                return status;
            }
        } else {
            if (state->spec->has_initial_frequency) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "频率-静力预载-频率三步序列的第三分析步必须"
                              "为 *FREQUENCY");
                return state->error->code;
            }
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "第三个分析步只能接在已结束的 "
                          "*FREQUENCY,STORAGE=YES 或 *MODAL DYNAMIC 分析步"
                          "之后");
            return state->error->code;
        }
        reset_second_step_requests(state);
    } else if (state->spec->step_count == 1) {
        if (state->spec->has_static) {
            if (state->spec->nlgeom) {
                size_t mpc_index;

                for (mpc_index = 0;
                     mpc_index < (size_t)state->model->mpc_definition_count;
                     ++mpc_index) {
                    if (state->model->mpc_definitions[mpc_index].kind !=
                        CCX_MPC_CONSTRAINT_DIST) {
                        ccx_error_set(
                            state->error, CCX_ERR_UNSUPPORTED, state->line,
                            "第二分析步不支持几何非线性：不支持 "
                            "BEAM/STRAIGHT/PLANE/MEANROT 等其他 *MPC");
                        return state->error->code;
                    }
                }
            }
            if (ccx_model_has_material_nonlinearity(state->model)) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "材料非线性静力步后暂不支持继续第二个分析步");
                return state->error->code;
            }
            if (ccx_model_has_nonlinear_spring(state->model)) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "非线性弹簧静力步后暂不支持继续第二个分析步");
                return state->error->code;
            }
            if (state->model->amplitude_count > 0 &&
                !(state->spec->nlgeom &&
                  state->model->contact_pair_count > 0 &&
                  state->model->tie_count == 0)) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "使用 *AMPLITUDE 的静力步后暂不支持继续第二个分析步");
                return state->error->code;
            }
            if (state->model->contact_pair_count > 0 ||
                state->model->tie_count > 0) {
                if (!perturbation_requested &&
                    !(state->spec->nlgeom &&
                      state->model->contact_pair_count > 0 &&
                      state->model->tie_count == 0)) {
                    ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                                  state->line,
                                  "接触或绑定静力步后暂不支持继续第二个"
                                  "分析步（仅多步 NLGEOM 接触延续支持）");
                    return state->error->code;
                }
            }
            if (state->spec->section_print_count > 0) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "含 *SECTION PRINT 的静力步暂不支持作为预载步"
                              "接续第二分析步");
                return state->error->code;
            }
            status = snapshot_preload(state);
            if (status != CCX_OK) {
                return status;
            }
            reset_second_step_requests(state);
            state->spec->preload_from_static = 1;
            state->spec->static_two_step = 0;
            state->spec->static_two_step_nlgeom = 0;
        } else if (state->spec->has_frequency &&
                   state->spec->frequency_storage) {
            {
                ccx_int load_index;
                int nonzero_load = 0;

                for (load_index = 0;
                     load_index < state->model->load_count; ++load_index) {
                    if (state->model->loads[load_index].value != 0.0) {
                        nonzero_load = 1;
                    }
                }
                if (nonzero_load || state->model->dload_count > 0) {
                    ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                                  state->line,
                                  "*FREQUENCY,STORAGE=YES 分析步不接受非零 "
                                  "*CLOAD 或 *DLOAD");
                    return state->error->code;
                }
                state->model->load_count = 0;
                state->model->dload_count = 0;
            }
            if (find_option(keyword, "NLGEOM") != NULL) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "第二分析步暂不支持几何非线性");
                return state->error->code;
            }
            if (state->spec->nlgeom) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "几何非线性模型后暂不支持 *MODAL DYNAMIC");
                return state->error->code;
            }
            if (ccx_model_has_material_nonlinearity(state->model)) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "材料非线性模型后暂不支持 *MODAL DYNAMIC");
                return state->error->code;
            }
            if (ccx_model_has_nonlinear_spring(state->model)) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "非线性弹簧模型后暂不支持 *MODAL DYNAMIC");
                return state->error->code;
            }
            if (state->model->contact_pair_count > 0 ||
                state->model->tie_count > 0) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "接触或绑定模型后暂不支持 *MODAL DYNAMIC");
                return state->error->code;
            }
            state->spec->previous_frequency_storage = 1;
            state->spec->previous_frequency_perturbation =
                state->spec->frequency_perturbation;
            reset_second_step_requests(state);
        } else if (state->spec->has_frequency) {
            if (!(state->model->contact_pair_count > 0 ||
                  state->model->tie_count > 0)) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "只有静力分析步或 "
                              "*FREQUENCY,STORAGE=YES 分析步后可以继续"
                              "第二个分析步");
                return state->error->code;
            }
            if (find_option(keyword, "NLGEOM") == NULL) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "频率步后的静力预载步必须启用 NLGEOM");
                return state->error->code;
            }
            if (state->spec->node_file_u || state->spec->node_file_rot ||
                state->spec->node_file_nt || state->spec->node_file_rf ||
                state->spec->node_file_pu || state->spec->node_file_v ||
                state->spec->el_file_s || state->spec->el_file_e ||
                state->spec->el_file_the || state->spec->el_file_me ||
                state->spec->el_file_phs || state->spec->el_file_peeq ||
                state->spec->el_file_sdv || state->spec->el_file_noe ||
                state->spec->el_file_ener ||
                state->spec->node_print_u || state->spec->node_print_rot ||
                state->spec->node_print_nt || state->spec->node_print_rf ||
                state->spec->node_print_totals || state->spec->node_print_v ||
                state->spec->el_print_s || state->spec->el_print_e ||
                state->spec->el_print_me || state->spec->el_print_peeq ||
                state->spec->el_print_cent || state->spec->el_print_coord ||
                state->spec->el_print_ener || state->spec->el_print_else ||
                state->spec->el_print_elke || state->spec->el_print_evol ||
                state->spec->el_print_totals ||
                state->spec->contact_file_cdisp ||
                state->spec->contact_file_cstress ||
                state->spec->contact_file_cels ||
                state->spec->contact_print_cdis ||
                state->spec->contact_print_cstr ||
                state->spec->contact_print_cels ||
                state->spec->contact_print_cnum ||
                state->spec->contact_print_cf ||
                state->spec->contact_print_cfn ||
                state->spec->contact_print_cfs ||
                state->spec->section_print_count > 0 ||
                state->spec->node_print_request_count > 0) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                              state->line,
                              "频率-静力预载-频率三步序列暂不支持第一步输出"
                              "请求");
                return state->error->code;
            }
            state->spec->initial_frequency_perturbation =
                state->spec->frequency_perturbation;
            state->spec->initial_frequency_eigen_count =
                state->spec->eigen_count;
            state->spec->initial_frequency_lower =
                state->spec->frequency_lower;
            state->spec->initial_frequency_upper =
                state->spec->frequency_upper;
            if (state->spec->initial_frequency_constraints != NULL) {
                ccx_model_free_constraint_snapshot(
                    state->spec->initial_frequency_constraints);
                state->spec->initial_frequency_constraints = NULL;
                state->spec->initial_frequency_constraint_count = 0;
                state->spec->initial_frequency_constraint_capacity = 0;
            }
            status = ccx_model_copy_constraints(
                state->model,
                &state->spec->initial_frequency_constraints,
                &state->spec->initial_frequency_constraint_count,
                state->error);
            if (status != CCX_OK) {
                return status;
            }
            state->spec->initial_frequency_constraint_capacity =
                (state->spec->initial_frequency_constraint_count > 0)
                    ? (size_t)state->spec->initial_frequency_constraint_count
                    : 0;
            state->spec->has_initial_frequency = 1;
            reset_second_step_requests(state);
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "只有静力分析步或 *FREQUENCY,STORAGE=YES 分析步后"
                          "可以继续第二个分析步");
            return state->error->code;
        }
    }
    ccx_analysis_spec_clear_contact_changes(state->spec);
    ccx_analysis_spec_clear_contact_type_changes(state->spec);
    ccx_analysis_spec_clear_element_changes(state->spec);
    state->spec->solid_section_change_count = 0;
    state->spec->initial_strain_increase_count = 0;
    ++state->spec->step_count;
    state->spec->has_step = 1;
    state->spec->step_closed = 0;
    state->spec->has_static = 0;
    state->spec->has_visco = 0;
    state->spec->visco_cetol = 0.0;
    state->spec->visco_solver[0] = '\0';
    state->spec->static_solver[0] = '\0';
    state->spec->has_dynamic = 0;
    state->spec->has_frequency = 0;
    state->spec->has_buckle = 0;
    state->spec->has_modal_dynamic = 0;
    state->spec->has_steady_state = 0;
    state->spec->has_heat = 0;
    state->spec->heat_steady_state = 0;
    state->spec->has_coupled = 0;
    state->spec->coupled_steady_state = 0;
    state->spec->coupled_direct = 0;
    state->spec->coupled_initial_increment = 1.0;
    state->spec->coupled_time_period = 1.0;
    state->spec->coupled_min_increment = 1.0e-6;
    state->spec->coupled_max_increment = 1.0e30;
    state->spec->coupled_deltmx = 1.0e30;
    state->spec->coupled_alpha = -0.05;
    state->spec->coupled_solver[0] = '\0';
    state->spec->step_amplitude = amplitude_mode;
    state->spec->thermal_network = thermal_network_requested;
    ccx_analysis_spec_clear_thermal(state->spec);
    state->spec->steady_state_harmonic = 1;
    state->spec->steady_state_time_points = 20;
    state->spec->steady_state_tmin = 0.0;
    state->spec->steady_state_tmax = 1.0;
    ccx_analysis_spec_clear_steady_boundaries(state->spec);
    ccx_analysis_spec_clear_steady_base_motions(state->spec);
    if (state->spec->step_count == 1) {
        state->spec->previous_frequency_storage = 0;
        state->spec->frequency_storage = 0;
        state->spec->frequency_perturbation = 0;
        state->spec->previous_frequency_perturbation = 0;
        state->spec->preload_nlgeom = 0;
        state->spec->preload_from_static = 0;
        state->spec->static_two_step = 0;
        state->spec->static_two_step_nlgeom = 0;
        state->spec->static_explicit_two_step = 0;
        state->spec->static_three_step_nlgeom = 0;
        state->spec->static_four_step_nlgeom = 0;
        state->spec->static_five_step_nlgeom = 0;
        state->spec->static_coupled_steady_two_step = 0;
    }
    state->spec->perturbation = perturbation_requested;
    state->spec->step_nlgeom_requested =
        (find_option(keyword, "NLGEOM") != NULL ||
         ccx_model_mpc_requires_nlgeom(state->model))
            ? 1
            : 0;
    state->spec->nlgeom = state->spec->step_nlgeom_requested;
    if (state->spec->step_count == 2 && state->spec->preload_nlgeom) {
        state->spec->nlgeom = 1;
    }
    if (state->spec->step_count == 3 &&
        state->spec->static_two_step_nlgeom) {
        state->spec->nlgeom = 1;
    }
    if (state->spec->step_count == 4 &&
        state->spec->static_three_step_nlgeom) {
        state->spec->nlgeom = 1;
    }
    if (state->spec->step_count == 5 &&
        state->spec->static_four_step_nlgeom) {
        state->spec->nlgeom = 1;
    }
    state->spec->modal_dynamic_direct = 0;
    state->spec->modal_dynamic_initial_increment = 1.0;
    state->spec->modal_dynamic_time_period = 1.0;
    state->spec->modal_dynamic_min_increment = 0.0;
    state->spec->modal_dynamic_max_increment = 0.0;
    state->spec->modal_dynamic_deltmx = 1.0e30;
    state->spec->modal_dynamic_steady = 0;
    state->spec->modal_dynamic_precision = 0.0;
    state->spec->modal_damping_defined = 0;
    state->spec->modal_damping_rayleigh = 0;
    state->spec->modal_damping_alpha = 0.0;
    state->spec->modal_damping_beta = 0.0;
    state->spec->modal_damping_range_count = 0;
    state->spec->node_print_timepoints[0] = '\0';
    state->spec->dynamic_explicit = 0;
    state->spec->dynamic_direct = 0;
    state->spec->dynamic_alpha = -0.05;
    state->spec->dynamic_initial_increment = 1.0;
    state->spec->dynamic_time_period = 1.0;
    state->spec->dynamic_min_increment = 1.0e-10;
    state->spec->dynamic_max_increment = 1.0;
    state->spec->step_max_increments = max_increments;
    state->spec->static_initial_increment = 1.0;
    state->spec->static_time_period = 1.0;
    state->spec->static_min_increment = 1.0e-6;
    state->spec->static_max_increment = 1.0;
    state->spec->static_direct = 0;
    state->spec->step_time = 1.0;
    state->output_frequency_last = 1.0;
    begin_block(state, BLOCK_STEP);
    return CCX_OK;
}

/*
 * 处理 *STATIC 关键字：标记当前分析步为静力，并初始化增量控制默认值；
 * 支持 DIRECT 与 SOLVER 选项，SOLVER 仅接受 SPOOLES、ITERATIVE SCALING
 * 和 ITERATIVE CHOLESKY（忽略空白与大小写），保存规范化名称；其他求解器
 * 名称、空值或重复选项明确报错。求解统一使用当前直接 SPOOLES 路径，
 * 迭代缩放求解器只是线性方程求解算法选择，收敛后方程解一致。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_static(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"DIRECT", "SOLVER"};
    const char *direct_text;
    const char *solver_text;
    char compact[64];
    size_t compact_length = 0;
    const char *solver_cursor;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->perturbation) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,PERTURBATION 分析步只支持 *FREQUENCY");
        return state->error->code;
    }
    if (state->spec->has_visco) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STATIC 与 *VISCO 不能在同一分析步同时使用");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_modal_dynamic || state->spec->has_steady_state ||
        state->spec->has_heat || state->spec->has_coupled) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中 *STATIC 重复定义");
        return state->error->code;
    }
    if (state->spec->previous_frequency_storage) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*FREQUENCY,STORAGE=YES 分析步后只允许 *MODAL DYNAMIC");
        return state->error->code;
    }
    if (state->spec->has_preload) {
        if (!state->spec->preload_from_static) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "第二分析步不支持再次定义 *STATIC");
            return state->error->code;
        }
        if (state->spec->preload_nlgeom) {
            if (state->spec->step_count == 5) {
                if (!state->spec->static_four_step_nlgeom ||
                    !state->spec->nlgeom) {
                    ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                                  state->line,
                                  "第五几何非线性静力分析步状态无效");
                    return state->error->code;
                }
                status = validate_nlgeom_static_common(state);
                if (status != CCX_OK) {
                    return status;
                }
                status = restore_nlgeom_extra_loads(state, 1);
                if (status != CCX_OK) {
                    return status;
                }
                state->spec->static_two_step = 0;
                state->spec->static_two_step_nlgeom = 0;
                state->spec->static_three_step_nlgeom = 0;
                state->spec->static_four_step_nlgeom = 0;
                state->spec->static_five_step_nlgeom = 1;
            } else if (state->spec->step_count == 4) {
                if (!state->spec->static_three_step_nlgeom ||
                    !state->spec->nlgeom) {
                    ccx_error_set(state->error, CCX_ERR_UNSUPPORTED,
                                  state->line,
                                  "第四几何非线性静力分析步状态无效");
                    return state->error->code;
                }
                status = validate_nlgeom_static_common(state);
                if (status != CCX_OK) {
                    return status;
                }
                status = restore_nlgeom_extra_loads(state, 0);
                if (status != CCX_OK) {
                    return status;
                }
                state->spec->static_two_step = 0;
                state->spec->static_two_step_nlgeom = 0;
                state->spec->static_three_step_nlgeom = 0;
                state->spec->static_four_step_nlgeom = 1;
                state->spec->static_five_step_nlgeom = 0;
            } else if (state->spec->step_count == 3) {
                status = validate_third_nlgeom_static_sequence(state);
                if (status != CCX_OK) {
                    return status;
                }
                status = restore_second_loads(state);
                if (status != CCX_OK) {
                    return status;
                }
                state->spec->static_two_step = 0;
                state->spec->static_two_step_nlgeom = 0;
                state->spec->static_three_step_nlgeom = 1;
            } else {
                status = validate_second_nlgeom_static_sequence(state);
                if (status != CCX_OK) {
                    return status;
                }
                status = restore_preload_loads(state);
                if (status != CCX_OK) {
                    return status;
                }
                state->spec->static_two_step = 0;
                state->spec->static_two_step_nlgeom = 1;
                state->spec->static_three_step_nlgeom = 0;
            }
        } else {
            status = validate_second_static_sequence(state);
            if (status != CCX_OK) {
                return status;
            }
            status = restore_preload_loads(state);
            if (status != CCX_OK) {
                return status;
            }
            state->spec->static_two_step = 1;
            state->spec->static_two_step_nlgeom = 0;
        }
    }
    if (state->spec->has_initial_frequency && !state->spec->nlgeom) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "频率步后的静力预载步必须启用 NLGEOM");
        return state->error->code;
    }
    state->spec->has_static = 1;
    direct_text = find_option(keyword, "DIRECT");
    if (direct_text != NULL && *direct_text != '\0') {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STATIC 的 DIRECT 选项不接受取值");
        return state->error->code;
    }
    state->spec->static_direct = (direct_text != NULL) ? 1 : 0;
    state->spec->static_solver[0] = '\0';
    solver_text = find_option(keyword, "SOLVER");
    if (solver_text != NULL) {
        if (*solver_text == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STATIC 的 SOLVER 不能为空");
            return state->error->code;
        }
        for (solver_cursor = solver_text; *solver_cursor != '\0';
             ++solver_cursor) {
            unsigned char ch = (unsigned char)*solver_cursor;

            if (isspace(ch)) {
                continue;
            }
            if (compact_length + 1 >= sizeof(compact)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*STATIC 的 SOLVER 名称过长");
                return state->error->code;
            }
            compact[compact_length++] =
                (char)toupper((unsigned char)ch);
        }
        compact[compact_length] = '\0';
        if (ccx_names_equal(compact, "SPOOLES")) {
            snprintf(state->spec->static_solver,
                     sizeof(state->spec->static_solver), "%s", "SPOOLES");
        } else if (ccx_names_equal(compact, "ITERATIVESCALING")) {
            snprintf(state->spec->static_solver,
                     sizeof(state->spec->static_solver), "%s",
                     "ITERATIVE SCALING");
        } else if (ccx_names_equal(compact, "ITERATIVECHOLESKY")) {
            snprintf(state->spec->static_solver,
                     sizeof(state->spec->static_solver), "%s",
                     "ITERATIVE CHOLESKY");
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*STATIC 的 SOLVER 选项不支持：%s", solver_text);
            return state->error->code;
        }
    }
    state->spec->static_initial_increment = 1.0;
    state->spec->static_time_period = 1.0;
    state->spec->static_min_increment = 1.0e-6;
    state->spec->static_max_increment = 1.0;
    begin_block(state, BLOCK_STATIC);
    return CCX_OK;
}

/*
 * 处理 *VISCO 关键字：黏塑性（蠕变）分析步，接受 CETOL、DIRECT 和 SOLVER。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、重复定义或取值无效返回相应错误码。
 * CETOL 为必填正有限数；DIRECT 无值或 =YES 为固定增量，=NO 为自适应；
 * SOLVER 仅接受本实现支持的 SPOOLES 或迭代求解器名称。*VISCO 作为静力类
 * 分析步记录 has_visco 与 has_static 标记并开始数据块。
 */
int handle_visco(CcxParserState *state, const CcxKeyword *keyword)
{
    const char *cetol_text = NULL;
    const char *direct_text = NULL;
    const char *solver_text = NULL;
    int cetol_seen = 0;
    int direct_seen = 0;
    int solver_seen = 0;
    int direct_fixed = 0;
    double cetol = 0.0;
    int option_index;

    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*VISCO 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->perturbation) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,PERTURBATION 分析步只支持 *FREQUENCY");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency || state->spec->has_buckle ||
        state->spec->has_modal_dynamic || state->spec->has_steady_state ||
        state->spec->has_heat || state->spec->has_coupled) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中分析类型重复定义");
        return state->error->code;
    }
    if (state->spec->previous_frequency_storage) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*FREQUENCY,STORAGE=YES 分析步后只允许 *MODAL DYNAMIC "
                      "或 *STEADY STATE DYNAMICS");
        return state->error->code;
    }
    if (state->spec->has_preload) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第二分析步不支持定义 *VISCO");
        return state->error->code;
    }
    for (option_index = 0; option_index < keyword->option_count;
         ++option_index) {
        const char *name = keyword->option_name[option_index];
        const char *value = keyword->option_value[option_index];

        if (ccx_names_equal(name, "CETOL")) {
            if (cetol_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*VISCO 的 CETOL 选项重复");
                return state->error->code;
            }
            cetol_seen = 1;
            cetol_text = value;
        } else if (ccx_names_equal(name, "DIRECT")) {
            if (direct_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*VISCO 的 DIRECT 选项重复");
                return state->error->code;
            }
            direct_seen = 1;
            direct_text = value;
        } else if (ccx_names_equal(name, "SOLVER")) {
            if (solver_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*VISCO 的 SOLVER 选项重复");
                return state->error->code;
            }
            solver_seen = 1;
            solver_text = value;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*VISCO 不支持选项 %s", name);
            return state->error->code;
        }
    }
    if (!cetol_seen || cetol_text == NULL || *cetol_text == '\0' ||
        !ccx_parse_double(cetol_text, &cetol) || !isfinite(cetol) ||
        !(cetol > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*VISCO 需要严格正的有限 CETOL 参数");
        return state->error->code;
    }
    if (direct_seen && direct_text != NULL && *direct_text != '\0') {
        if (ccx_names_equal(direct_text, "NO")) {
            direct_fixed = 0;
        } else if (ccx_names_equal(direct_text, "YES")) {
            direct_fixed = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*VISCO 的 DIRECT 选项只支持无值、YES 或 NO");
            return state->error->code;
        }
    } else if (direct_seen) {
        direct_fixed = 1;
    }
    if (solver_seen) {
        if (solver_text == NULL || *solver_text == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*VISCO 的 SOLVER 不能为空");
            return state->error->code;
        }
        if (!ccx_names_equal(solver_text, "SPOOLES") &&
            !ccx_names_equal(solver_text, "ITERATIVE SCALING") &&
            !ccx_names_equal(solver_text, "ITERATIVESCALING") &&
            !ccx_names_equal(solver_text, "ITERATIVE CHOLESKY") &&
            !ccx_names_equal(solver_text, "ITERATIVECHOLESKY")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*VISCO 的 SOLVER 选项不支持：%s", solver_text);
            return state->error->code;
        }
        snprintf(state->spec->visco_solver,
                 sizeof(state->spec->visco_solver), "%s", solver_text);
    }
    state->spec->has_visco = 1;
    state->spec->has_static = 1;
    state->spec->visco_cetol = cetol;
    state->spec->static_direct = direct_fixed;
    state->spec->static_initial_increment = 1.0;
    state->spec->static_time_period = 1.0;
    state->spec->static_min_increment = 1.0e-5;
    state->spec->static_max_increment = 1.0e30;
    state->spec->step_time = 1.0;
    begin_block(state, BLOCK_VISCO);
    return CCX_OK;
}

/*
 * 处理 *DYNAMIC 关键字：解析隐式 HHT 或显式中心差分动力步选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_dynamic(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ALPHA", "EXPLICIT", "DIRECT"};
    const char *alpha_text;
    const char *explicit_text;
    const char *direct_text;
    double alpha = -0.05;
    int direct_fixed = 0;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DYNAMIC 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->perturbation) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,PERTURBATION 分析步只支持 *FREQUENCY");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency || state->spec->has_buckle ||
        state->spec->has_modal_dynamic || state->spec->has_steady_state ||
        state->spec->has_heat || state->spec->has_coupled) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中分析类型重复定义");
        return state->error->code;
    }
    if (state->spec->previous_frequency_storage) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*FREQUENCY,STORAGE=YES 分析步后只允许 *MODAL DYNAMIC "
                      "或 *STEADY STATE DYNAMICS");
        return state->error->code;
    }
    explicit_text = find_option(keyword, "EXPLICIT");
    direct_text = find_option(keyword, "DIRECT");
    if (explicit_text != NULL && *explicit_text != '\0') {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DYNAMIC 的 EXPLICIT 选项不接受取值");
        return state->error->code;
    }
    if (direct_text != NULL) {
        if (*direct_text == '\0' || ccx_names_equal(direct_text, "YES")) {
            direct_fixed = 1;
        } else if (ccx_names_equal(direct_text, "NO")) {
            direct_fixed = 0;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*DYNAMIC 的 DIRECT 选项只支持无值、YES 或 NO");
            return state->error->code;
        }
    }
    alpha_text = find_option(keyword, "ALPHA");
    if (alpha_text != NULL) {
        if (explicit_text != NULL) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*DYNAMIC,EXPLICIT 不接受 ALPHA 选项");
            return state->error->code;
        }
        if (*alpha_text == '\0' ||
            !ccx_parse_double(alpha_text, &alpha) ||
            alpha < -1.0 / 3.0 - 1.0e-12 || alpha > 1.0e-12) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DYNAMIC ALPHA 必须位于 [-1/3,0]");
            return state->error->code;
        }
        if (alpha < -1.0 / 3.0) {
            alpha = -1.0 / 3.0;
        } else if (alpha > 0.0) {
            alpha = 0.0;
        }
    }
    state->spec->has_dynamic = 1;
    state->spec->dynamic_explicit = (explicit_text != NULL) ? 1 : 0;
    state->spec->dynamic_direct = direct_fixed;
    state->spec->dynamic_alpha = alpha;
    state->spec->dynamic_initial_increment = 1.0;
    state->spec->dynamic_time_period = 1.0;
    state->spec->dynamic_min_increment = 1.0e-10;
    state->spec->dynamic_max_increment = 1.0;
    begin_block(state, BLOCK_DYNAMIC);
    return CCX_OK;
}

/*
 * 处理 *DAMPING 关键字：解析全局 Rayleigh 阻尼系数与结构阻尼损耗因子。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_damping(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ALPHA", "BETA", "STRUCTURAL"};
    const char *alpha_text;
    const char *beta_text;
    const char *structural_text;
    double alpha = state->spec->rayleigh_alpha;
    double beta = state->spec->rayleigh_beta;
    double structural = state->spec->structural_damping;
    int status;
    int has_rayleigh = 0;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DAMPING 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    structural_text = find_option(keyword, "STRUCTURAL");
    alpha_text = find_option(keyword, "ALPHA");
    beta_text = find_option(keyword, "BETA");
    if (alpha_text == NULL && beta_text == NULL &&
        structural_text == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DAMPING 需要 ALPHA、BETA 或 STRUCTURAL 选项");
        return state->error->code;
    }
    if (alpha_text != NULL) {
        if (*alpha_text == '\0' || !ccx_parse_double(alpha_text, &alpha) ||
            alpha < 0.0 || !isfinite(alpha)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DAMPING ALPHA 必须为非负有限数");
            return state->error->code;
        }
        has_rayleigh = 1;
    }
    if (beta_text != NULL) {
        if (*beta_text == '\0' || !ccx_parse_double(beta_text, &beta) ||
            beta < 0.0 || !isfinite(beta)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DAMPING BETA 必须为非负有限数");
            return state->error->code;
        }
        has_rayleigh = 1;
    }
    if (structural_text != NULL) {
        if (*structural_text == '\0' ||
            !ccx_parse_double(structural_text, &structural) ||
            structural < 0.0 || !isfinite(structural)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DAMPING STRUCTURAL 必须为非负有限数");
            return state->error->code;
        }
        state->spec->structural_damping = structural;
        state->spec->structural_damping_defined = 1;
    }
    if (has_rayleigh) {
        state->spec->rayleigh_alpha = alpha;
        state->spec->rayleigh_beta = beta;
        state->spec->rayleigh_damping_defined = 1;
    }
    return CCX_OK;
}

/*
 * 处理 *FREQUENCY 关键字：标记当前分析步为模态分析。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_frequency(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"STORAGE"};
    const char *storage_text;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*FREQUENCY 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency ||
        state->spec->has_buckle || state->spec->has_modal_dynamic ||
        state->spec->has_steady_state || state->spec->has_heat) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中分析类型重复定义");
        return state->error->code;
    }
    if (state->spec->previous_frequency_storage) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*FREQUENCY,STORAGE=YES 分析步后只允许 *MODAL DYNAMIC "
                      "或 *STEADY STATE DYNAMICS");
        return state->error->code;
    }
    /*
     * 旧程序允许在 *FREQUENCY 分析步的 *STEP 上给出 INC；模态特征值求解
     * 不使用增量上限，这里保留解析值但忽略。
     */
    storage_text = find_option(keyword, "STORAGE");
    state->spec->frequency_storage = 0;
    if (storage_text != NULL) {
        if (ccx_names_equal(storage_text, "YES")) {
            state->spec->frequency_storage = 1;
        } else if (!ccx_names_equal(storage_text, "NO")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*FREQUENCY 的 STORAGE 选项只支持 YES 或 NO");
            return state->error->code;
        }
    }
    state->spec->has_frequency = 1;
    state->spec->frequency_perturbation = state->spec->perturbation;
    state->spec->eigen_count = 1;
    state->spec->frequency_lower = 0.0;
    state->spec->frequency_upper = 0.0;
    begin_block(state, BLOCK_FREQUENCY);
    return CCX_OK;
}

/*
 * 处理 *BUCKLE 关键字：标记当前分析步为线性屈曲分析。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_buckle(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BUCKLE 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->perturbation) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,PERTURBATION 分析步只支持 *FREQUENCY");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency ||
        state->spec->has_buckle || state->spec->has_modal_dynamic ||
        state->spec->has_steady_state || state->spec->has_heat) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中分析类型重复定义");
        return state->error->code;
    }
    if (state->spec->previous_frequency_storage) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*FREQUENCY,STORAGE=YES 分析步后只允许 *MODAL DYNAMIC "
                      "或 *STEADY STATE DYNAMICS");
        return state->error->code;
    }
    if (state->spec->step_max_increments != 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,INC 仅支持 *DYNAMIC 分析步");
        return state->error->code;
    }
    state->spec->has_buckle = 1;
    state->spec->eigen_count = 1;
    state->spec->buckle_tolerance = 1.0e-8;
    begin_block(state, BLOCK_BUCKLE);
    return CCX_OK;
}

/*
 * 比较选项名称与目标文本是否忽略空白和大小写相等。
 * name：选项名称；target：大写目标文本。
 * 返回值：忽略空白与大小写相等返回 1，否则返回 0。
 */
static int modal_option_name_equal(const char *name, const char *target)
{
    while (*name != '\0' || *target != '\0') {
        while (*name != '\0' && isspace((unsigned char)*name)) {
            ++name;
        }
        while (*target != '\0' && isspace((unsigned char)*target)) {
            ++target;
        }
        if (*name == '\0' || *target == '\0') {
            return *name == '\0' && *target == '\0';
        }
        if (toupper((unsigned char)*name) !=
            toupper((unsigned char)*target)) {
            return 0;
        }
        ++name;
        ++target;
    }
    return 1;
}

/*
 * 处理 *MODAL DYNAMIC 关键字：要求前一个分析步为 *FREQUENCY,STORAGE=YES，
 * 解析 DIRECT、DELTMX、STEADY STATE 与 SOLVER 选项，初始化模态动力时间
 * 积分默认值并开始数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、步结构或选项错误返回相应错误码。
 */
int handle_modal_dynamic(CcxParserState *state, const CcxKeyword *keyword)
{
    const char *direct_text = NULL;
    const char *solver_text = NULL;
    int direct_seen = 0;
    int solver_seen = 0;
    int deltmx_seen = 0;
    int steady_seen = 0;
    int direct_no = 0;
    double deltmx = 1.0e30;
    int option_index;

    for (option_index = 0; option_index < keyword->option_count;
         ++option_index) {
        const char *name = keyword->option_name[option_index];
        const char *value = keyword->option_value[option_index];

        if (ccx_names_equal(name, "SOLVER")) {
            if (solver_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*MODAL DYNAMIC 的 SOLVER 选项重复");
                return state->error->code;
            }
            solver_seen = 1;
            solver_text = value;
        } else if (ccx_names_equal(name, "DIRECT")) {
            if (direct_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*MODAL DYNAMIC 的 DIRECT 选项重复");
                return state->error->code;
            }
            direct_seen = 1;
            direct_text = value;
        } else if (ccx_names_equal(name, "DELTMX")) {
            if (deltmx_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*MODAL DYNAMIC 的 DELTMX 选项重复");
                return state->error->code;
            }
            deltmx_seen = 1;
            if (!ccx_parse_double(value, &deltmx) || !(deltmx > 0.0) ||
                !isfinite(deltmx)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*MODAL DYNAMIC 的 DELTMX 必须为正的有限数");
                return state->error->code;
            }
        } else if (modal_option_name_equal(name, "STEADY STATE") ||
                   modal_option_name_equal(name, "STEADYSTATE")) {
            if (steady_seen) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*MODAL DYNAMIC 的 STEADY STATE 选项重复");
                return state->error->code;
            }
            steady_seen = 1;
            if (*value != '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*MODAL DYNAMIC 的 STEADY STATE 选项不接受取值");
                return state->error->code;
            }
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*MODAL DYNAMIC 不支持选项 %s", name);
            return state->error->code;
        }
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DYNAMIC 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->perturbation !=
        state->spec->previous_frequency_perturbation) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*MODAL DYNAMIC 的 PERTURBATION 标记必须与前一 "
                      "*FREQUENCY,STORAGE=YES 分析步一致");
        return state->error->code;
    }
    if (!state->spec->previous_frequency_storage) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*MODAL DYNAMIC 需要前一个 *FREQUENCY,STORAGE=YES "
                      "分析步");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency || state->spec->has_buckle ||
        state->spec->has_modal_dynamic || state->spec->has_steady_state ||
        state->spec->has_heat || state->spec->has_coupled) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中分析类型重复定义");
        return state->error->code;
    }
    if (direct_text != NULL && *direct_text != '\0') {
        if (ccx_names_equal(direct_text, "NO")) {
            direct_no = 1;
        } else if (!ccx_names_equal(direct_text, "YES")) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODAL DYNAMIC 的 DIRECT 选项只支持 NO、无值或 "
                          "YES");
            return state->error->code;
        }
    }
    if (deltmx_seen && !direct_no) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DYNAMIC 的 DELTMX 仅允许与 DIRECT=NO 同时使用");
        return state->error->code;
    }
    if (solver_text != NULL) {
        if (*solver_text == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODAL DYNAMIC 的 SOLVER 不能为空");
            return state->error->code;
        }
        if (!ccx_names_equal(solver_text, "ITERATIVE SCALING") &&
            !ccx_names_equal(solver_text, "ITERATIVE CHOLESKY")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*MODAL DYNAMIC 的 SOLVER 选项不支持：%s"
                          "（仅支持 ITERATIVE SCALING 或 ITERATIVE CHOLESKY）",
                          solver_text);
            return state->error->code;
        }
    }
    if (state->spec->step_count >= 3 &&
        (direct_no || steady_seen)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "多步模态动力的第二个模态动力步仅支持固定步长");
        return state->error->code;
    }
    state->spec->has_modal_dynamic = 1;
    state->spec->modal_dynamic_direct = direct_no ? 0 : 1;
    state->spec->modal_dynamic_initial_increment = 1.0;
    state->spec->modal_dynamic_time_period = 1.0;
    state->spec->modal_dynamic_min_increment = 0.0;
    state->spec->modal_dynamic_max_increment = 0.0;
    state->spec->modal_dynamic_deltmx = deltmx_seen ? deltmx : 1.0e30;
    state->spec->modal_dynamic_steady = steady_seen ? 1 : 0;
    state->spec->modal_dynamic_precision = 0.0;
    begin_block(state, BLOCK_MODAL_DYNAMIC);
    return CCX_OK;
}

/*
 * 解析频率选项文本为非负整数；缺省时保留默认值 1，0 表示关闭该打印。
 * text：选项文本；value：输出频率；state：解析器状态。
 * 返回值：成功返回 CCX_OK，否则返回 CCX_ERR_INPUT。
 */
int parse_frequency_option(const char *text, double *value,
                                  CcxParserState *state)
{
    ccx_int frequency;

    if (!ccx_parse_int64(text, &frequency) || frequency < 0 ||
        frequency > INT_MAX) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "FREQUENCY 必须为非负整数且不超过 INT_MAX");
        return state->error->code;
    }
    *value = (double)frequency;
    return CCX_OK;
}

/*
 * 处理 *END STEP 关键字：检查先前块完整性并结束当前分析步。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_end_step(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_frequency ||
          state->spec->has_buckle || state->spec->has_dynamic ||
          state->spec->has_modal_dynamic || state->spec->has_steady_state ||
          state->spec->has_heat || state->spec->has_coupled)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*END STEP 前缺少 *STEP 或分析类型");
        return state->error->code;
    }
    if (state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*END STEP 重复定义");
        return state->error->code;
    }
    {
        ccx_int change_index;

        for (change_index = 0;
             change_index < state->spec->contact_behavior_change_count;
             ++change_index) {
            if (state->spec->contact_behavior_changes[change_index]
                    .step_number == state->spec->step_count) {
                if (!state->spec->has_static || !state->spec->nlgeom) {
                    ccx_error_set(
                        state->error, CCX_ERR_UNSUPPORTED, state->line,
                        "*CHANGE SURFACE BEHAVIOR/*CHANGE FRICTION 仅支持"
                        "几何非线性静力分析步");
                    return state->error->code;
                }
                break;
            }
        }
    }
    status = validate_model_change_step(state);
    if (status != CCX_OK) {
        return status;
    }
    if (state->spec->solid_section_change_count > 0 &&
        !state->spec->static_two_step) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CHANGE SOLID SECTION 仅支持位于第二线性静力分析步");
        return state->error->code;
    }
    if (state->spec->initial_strain_increase_count > 0 &&
        !state->spec->static_two_step) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*INITIAL STRAIN INCREASE 仅支持位于第二线性静力分析步");
        return state->error->code;
    }
    if (state->spec->has_frequency && state->spec->frequency_storage &&
        state->model->dload_count == 0) {
        ccx_int load_index;
        int all_zero = 1;

        for (load_index = 0; load_index < state->model->load_count;
             ++load_index) {
            if (state->model->loads[load_index].value != 0.0) {
                all_zero = 0;
                break;
            }
        }
        if (all_zero) {
            state->model->load_count = 0;
        }
    }
    state->spec->step_closed = 1;
    state->block = BLOCK_NONE;
    state->block_line = 0;
    state->block_data_count = 0;
    return CCX_OK;
}
