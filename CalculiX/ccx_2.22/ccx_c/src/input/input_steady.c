/*
 * 输入解析：稳态谐响应与模态阻尼关键字解析。
 * 实现 *STEADY STATE DYNAMICS、*MODAL DAMPING 及其数据行解析和步控制。
 */

#include "input_internal.h"

/*
 * 解析 *STEADY STATE DYNAMICS 的数据行：
 * 频率下界、频率上界、可选数据点数 n 和可选 bias。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式、范围或字段数量错误返回相应错误码。
 */
int parse_steady_state_data(CcxParserState *state, char *fields[], int count)
{
    double lower;
    double upper;
    ccx_int points = 20;
    double bias = 3.0;
    ccx_int time_points = 20;
    double tmin = 0.0;
    double tmax = 1.0;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEADY STATE DYNAMICS 最多允许一行数据");
        return state->error->code;
    }
    if (state->spec->steady_state_harmonic == 0) {
        if (count != 7) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS,HARMONIC=NO 数据行需要 "
                          "7 个字段：fmin,fmax,ndata,bias,nfour,tmin,tmax");
            return state->error->code;
        }
        if (!ccx_parse_double(fields[0], &lower) || !isfinite(lower) ||
            lower < 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS,HARMONIC=NO 的 fmin 必须为"
                          "非负有限数");
            return state->error->code;
        }
        if (!ccx_parse_double(fields[1], &upper) || !isfinite(upper) ||
            upper < lower) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS,HARMONIC=NO 的 fmax 必须为"
                          "不小于 fmin 的有限数");
            return state->error->code;
        }
        if (!ccx_parse_int64(fields[2], &points) || points < 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS,HARMONIC=NO 的 ndata 必须"
                          "为不小于 1 的整数");
            return state->error->code;
        }
        if (!ccx_parse_double(fields[3], &bias) || !isfinite(bias) ||
            !(bias > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS,HARMONIC=NO 的 bias 必须为"
                          "正有限数");
            return state->error->code;
        }
        if (!ccx_parse_int64(fields[4], &time_points) ||
            time_points < 1 || time_points > 100000) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS,HARMONIC=NO 的 nfour 必须"
                          "为 1 到 100000 的整数");
            return state->error->code;
        }
        if (!ccx_parse_double(fields[5], &tmin) || !isfinite(tmin)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS,HARMONIC=NO 的 tmin 必须为"
                          "有限数");
            return state->error->code;
        }
        if (!ccx_parse_double(fields[6], &tmax) || !isfinite(tmax) ||
            !(tmax > tmin)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS,HARMONIC=NO 的 tmax 必须为"
                          "大于 tmin 的有限数");
            return state->error->code;
        }
        state->spec->steady_state_frequency_lower = lower;
        state->spec->steady_state_frequency_upper = upper;
        state->spec->steady_state_frequency_points = points;
        state->spec->steady_state_bias = bias;
        state->spec->steady_state_time_points = time_points;
        state->spec->steady_state_tmin = tmin;
        state->spec->steady_state_tmax = tmax;
        return CCX_OK;
    }
    if (count < 2 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEADY STATE DYNAMICS 数据行需要 2 到 4 个字段");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &lower) || !isfinite(lower) ||
        !(lower > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEADY STATE DYNAMICS 频率下界必须为正的有限数");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[1], &upper) || !isfinite(upper) ||
        !(upper > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEADY STATE DYNAMICS 频率上界必须为正的有限数");
        return state->error->code;
    }
    if (upper < lower) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEADY STATE DYNAMICS 频率上界不能小于下界");
        return state->error->code;
    }
    if (count >= 3) {
        if (!ccx_parse_int64(fields[2], &points) || points < 2) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS 数据点数必须为不小于 2 "
                          "的整数");
            return state->error->code;
        }
    }
    if (count >= 4) {
        if (!ccx_parse_double(fields[3], &bias) || !isfinite(bias) ||
            bias < 1.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS bias 必须为不小于 1 的有限数");
            return state->error->code;
        }
    }
    state->spec->steady_state_frequency_lower = lower;
    state->spec->steady_state_frequency_upper = upper;
    state->spec->steady_state_frequency_points = points;
    state->spec->steady_state_bias = bias;
    return CCX_OK;
}

/*
 * 解析 *MODAL DAMPING,RAYLEIGH 的数据行：前两个逗号字段保留不用，
 * 第三、第四字段为质量比例系数 α 与刚度比例系数 β。
 * state：解析器状态；line：保留空字段的数据行文本（就地切分）。
 * 返回值：成功返回 CCX_OK，字段数量、数值或选项组合错误返回相应错误码。
 */
int parse_modal_damping_rayleigh_line(CcxParserState *state, char *line)
{
    char *tokens[5];
    char *cursor = line;
    int field_count = 0;
    int i;
    double alpha;
    double beta;

    for (;;) {
        if (field_count >= 5) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODAL DAMPING,RAYLEIGH 数据行字段过多");
            return state->error->code;
        }
        tokens[field_count++] = cursor;
        while (*cursor != '\0' && *cursor != ',') {
            ++cursor;
        }
        if (*cursor == ',') {
            *cursor++ = '\0';
        } else {
            break;
        }
    }
    if (field_count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DAMPING,RAYLEIGH 数据行字段过多");
        return state->error->code;
    }
    if (field_count != 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DAMPING,RAYLEIGH 数据行需要 4 个逗号字段"
                      "（前两个保留，第三、第四为 α、β）");
        return state->error->code;
    }
    for (i = 0; i < 4; ++i) {
        char *start = tokens[i];
        char *end;
        while (*start != '\0' && isspace((unsigned char)*start)) {
            ++start;
        }
        end = start + strlen(start);
        while (end > start && isspace((unsigned char)end[-1])) {
            --end;
        }
        *end = '\0';
        tokens[i] = start;
    }
    if (*tokens[2] == '\0' || *tokens[3] == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DAMPING,RAYLEIGH 缺少 α 或 β");
        return state->error->code;
    }
    if (!ccx_parse_double(tokens[2], &alpha) || !isfinite(alpha) ||
        alpha < 0.0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DAMPING,RAYLEIGH 的 α 必须为非负有限数");
        return state->error->code;
    }
    if (!ccx_parse_double(tokens[3], &beta) || !isfinite(beta) ||
        beta < 0.0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DAMPING,RAYLEIGH 的 β 必须为非负有限数");
        return state->error->code;
    }
    state->spec->modal_damping_alpha = alpha;
    state->spec->modal_damping_beta = beta;
    return CCX_OK;
}

/*
 * 解析 *MODAL DAMPING 直接模态阻尼数据行：起始模态号、可选终止模态号
 * 和粘性阻尼比。两字段形式（模态号,阻尼比）将终止模态号默认为起始模态号。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式、范围、重复或内存错误返回相应错误码。
 */
int parse_modal_damping_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int low_mode;
    ccx_int high_mode;
    double zeta;
    int status;

    if (count < 2 || count > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DAMPING 数据行需要 2 到 3 个字段："
                      "起始模态[,终止模态],阻尼比");
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[0], &low_mode) || low_mode <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DAMPING 起始模态号必须为正整数");
        return state->error->code;
    }
    if (count == 2) {
        high_mode = low_mode;
        if (!ccx_parse_double(fields[1], &zeta)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODAL DAMPING 模态阻尼比必须为有限数");
            return state->error->code;
        }
    } else {
        if (!ccx_parse_int64(fields[1], &high_mode) || high_mode <= 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODAL DAMPING 终止模态号必须为正整数");
            return state->error->code;
        }
        if (!ccx_parse_double(fields[2], &zeta)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*MODAL DAMPING 模态阻尼比必须为有限数");
            return state->error->code;
        }
    }
    status = ccx_analysis_spec_add_modal_damping_range(
        state->spec, low_mode, high_mode, zeta, state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 处理 *STEADY STATE DYNAMICS 关键字：要求第二分析步位于
 * *FREQUENCY,STORAGE=YES 之后，初始化频率范围控制并开始数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、前步、选项或重复定义错误返回相应错误码。
 */
int handle_steady_state(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"HARMONIC"};
    const char *harmonic;
    int harmonic_no = 0;
    int status;

    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*STEADY STATE DYNAMICS 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->perturbation) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,PERTURBATION 分析步只支持 *FREQUENCY");
        return state->error->code;
    }
    if (state->spec->step_count >= 3) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "第三个分析步只支持 *MODAL DYNAMIC");
        return state->error->code;
    }
    if (!state->spec->previous_frequency_storage) {
        if (state->spec->has_preload) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*STEADY STATE DYNAMICS 暂不支持静力预载步后的频响，"
                          "需要前一个 *FREQUENCY,STORAGE=YES 分析步");
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*STEADY STATE DYNAMICS 需要前一个 "
                          "*FREQUENCY,STORAGE=YES 分析步");
        }
        return state->error->code;
    }
    if (state->spec->has_steady_state) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中 *STEADY STATE DYNAMICS 重复定义");
        return state->error->code;
    }
    if (state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency || state->spec->has_buckle ||
        state->spec->has_modal_dynamic || state->spec->has_heat) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "同一分析步中分析类型重复定义");
        return state->error->code;
    }
    if (state->spec->step_max_increments != 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEP,INC 仅支持 *DYNAMIC 或 *MODAL DYNAMIC 分析步");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    harmonic = find_option(keyword, "HARMONIC");
    if (harmonic != NULL) {
        if (*harmonic == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*STEADY STATE DYNAMICS 的 HARMONIC 需要取值 YES");
            return state->error->code;
        }
        if (ccx_names_equal(harmonic, "NO")) {
            harmonic_no = 1;
        }
        if (!harmonic_no && !ccx_names_equal(harmonic, "YES")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*STEADY STATE DYNAMICS 的 HARMONIC 只支持 YES "
                          "或 NO，其他取值未支持");
            return state->error->code;
        }
    }
    state->spec->has_steady_state = 1;
    state->spec->steady_state_frequency_lower = 0.0;
    state->spec->steady_state_frequency_upper = 0.0;
    state->spec->steady_state_frequency_points = 20;
    state->spec->steady_state_bias = 3.0;
    state->spec->steady_state_harmonic = harmonic_no ? 0 : 1;
    state->spec->steady_state_time_points = 20;
    state->spec->steady_state_tmin = 0.0;
    state->spec->steady_state_tmax = 1.0;
    begin_block(state, BLOCK_STEADY_STATE);
    return CCX_OK;
}

/*
 * 处理 *MODAL DAMPING 关键字：只允许位于 *STEADY STATE DYNAMICS 或
 * *MODAL DYNAMIC 分析步内，
 * 支持 RAYLEIGH 与直接模态阻尼（MODAL=DIRECT 或缺省）。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项、重复定义错误返回相应错误码。
 */
int handle_modal_damping(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"RAYLEIGH", "MODAL"};
    const char *rayleigh;
    const char *modal;
    int status;

    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*MODAL DAMPING 必须位于未结束的 *STEADY STATE "
                      "DYNAMICS 或 *MODAL DYNAMIC 分析步内，其他位置未支持");
        return state->error->code;
    }
    if (!(state->spec->has_steady_state ||
          state->spec->has_modal_dynamic) ||
        state->spec->has_static || state->spec->has_dynamic ||
        state->spec->has_frequency || state->spec->has_buckle) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*MODAL DAMPING 仅支持 *STEADY STATE DYNAMICS 或 "
                      "*MODAL DYNAMIC 分析步，其他分析类型未支持");
        return state->error->code;
    }
    if (state->spec->modal_damping_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DAMPING 重复定义");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    rayleigh = find_option(keyword, "RAYLEIGH");
    modal = find_option(keyword, "MODAL");
    if (rayleigh != NULL && modal != NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DAMPING 的 RAYLEIGH 与 MODAL 选项互斥");
        return state->error->code;
    }
    if (rayleigh != NULL && *rayleigh != '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*MODAL DAMPING 的 RAYLEIGH 选项不接受取值");
        return state->error->code;
    }
    if (modal != NULL) {
        if (*modal == '\0' || !ccx_names_equal(modal, "DIRECT")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*MODAL DAMPING 的 MODAL 选项只支持 DIRECT，"
                          "其他取值未支持");
            return state->error->code;
        }
    }
    state->spec->modal_damping_defined = 1;
    state->spec->modal_damping_rayleigh = (rayleigh != NULL) ? 1 : 0;
    state->spec->modal_damping_alpha = 0.0;
    state->spec->modal_damping_beta = 0.0;
    state->spec->modal_damping_range_count = 0;
    begin_block(state, BLOCK_MODAL_DAMPING);
    return CCX_OK;
}

/*
 * 处理 *BASE MOTION 关键字：允许位于未结束的 *STEADY STATE DYNAMICS 或
 * *MODAL DYNAMIC 分析步内（静力、动力、模态、屈曲和其他位置明确报错）。
 * 选项 DOF=1..3 与 AMPLITUDE=步前已定义振幅名必填；稳态步 TYPE 缺省为
 * ACCELERATION，也支持 DISPLACEMENT；模态动力步仅支持显式
 * TYPE=DISPLACEMENT，缺省 ACCELERATION 或显式 ACCELERATION、其他取值均
 * 明确报错。未知选项、选项重复/空值、非法 DOF/TYPE/振幅名均明确报错。
 * 同一 DOF 重复定义时按后定义覆盖前定义保存。关键字本身不接受数据行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_base_motion(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"DOF", "AMPLITUDE", "TYPE"};
    const char *dof_text;
    const char *amplitude_name;
    const char *type_text;
    ccx_int dof;
    ccx_int amplitude_index;
    int acceleration = 1;
    int modal_dynamic_step = 0;
    int status;

    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BASE MOTION 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (state->spec->has_modal_dynamic && !state->spec->has_steady_state &&
        !state->spec->has_static && !state->spec->has_dynamic &&
        !state->spec->has_frequency && !state->spec->has_buckle) {
        if (state->spec->step_count >= 3) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "多步模态动力暂不支持 *BASE MOTION");
            return state->error->code;
        }
        modal_dynamic_step = 1;
    } else if (!(state->spec->has_steady_state &&
                 !state->spec->has_static && !state->spec->has_dynamic &&
                 !state->spec->has_frequency && !state->spec->has_buckle &&
                 !state->spec->has_modal_dynamic)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*BASE MOTION 仅支持 *STEADY STATE DYNAMICS 或 "
                      "*MODAL DYNAMIC 分析步，当前分析步未支持");
        return state->error->code;
    }
    if (state->spec->has_steady_state &&
        state->spec->steady_state_harmonic == 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*STEADY STATE DYNAMICS,HARMONIC=NO 暂不支持 *BASE MOTION");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    dof_text = find_option(keyword, "DOF");
    if (dof_text == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BASE MOTION 缺少 DOF 选项");
        return state->error->code;
    }
    if (!ccx_parse_int64(dof_text, &dof) || dof < 1 || dof > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BASE MOTION 的 DOF 必须为 1 到 3 的整数");
        return state->error->code;
    }
    amplitude_name = find_option(keyword, "AMPLITUDE");
    if (amplitude_name == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BASE MOTION 缺少 AMPLITUDE 选项");
        return state->error->code;
    }
    if (*amplitude_name == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BASE MOTION 的 AMPLITUDE 不能为空");
        return state->error->code;
    }
    amplitude_index = ccx_model_find_amplitude(state->model, amplitude_name);
    if (amplitude_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BASE MOTION 引用了不存在的振幅：%s",
                      amplitude_name);
        return state->error->code;
    }
    type_text = find_option(keyword, "TYPE");
    if (modal_dynamic_step) {
        if (type_text == NULL) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*MODAL DYNAMIC 中的 *BASE MOTION 仅支持显式 "
                          "TYPE=DISPLACEMENT，缺省 ACCELERATION 不支持");
            return state->error->code;
        }
        if (*type_text == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BASE MOTION 的 TYPE 不能为空");
            return state->error->code;
        }
        if (ccx_names_equal(type_text, "DISPLACEMENT")) {
            acceleration = 0;
        } else if (ccx_names_equal(type_text, "ACCELERATION")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*MODAL DYNAMIC 中的 *BASE MOTION 不支持 "
                          "TYPE=ACCELERATION，仅支持 TYPE=DISPLACEMENT");
            return state->error->code;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*BASE MOTION 的 TYPE 只支持 ACCELERATION 或 "
                          "DISPLACEMENT");
            return state->error->code;
        }
    } else if (type_text != NULL) {
        if (*type_text == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BASE MOTION 的 TYPE 不能为空");
            return state->error->code;
        }
        if (ccx_names_equal(type_text, "ACCELERATION")) {
            acceleration = 1;
        } else if (ccx_names_equal(type_text, "DISPLACEMENT")) {
            acceleration = 0;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*BASE MOTION 的 TYPE 只支持 ACCELERATION 或 "
                          "DISPLACEMENT");
            return state->error->code;
        }
    }
    status = ccx_analysis_spec_add_steady_base_motion(
        state->spec, (int)dof, amplitude_index, acceleration, state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_BASE_MOTION);
    return CCX_OK;
}
