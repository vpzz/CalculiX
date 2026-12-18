/*
 * 输入解析：input_physical 源文件。
 * 处理 *PHYSICAL CONSTANTS 的 NEWTON GRAVITY、ABSOLUTE ZERO 与
 * STEFAN BOLTZMANN 常数解析。
 */

#include "input_internal.h"

/*
 * 把选项名称规范为去空白的大写文本。
 * source：输入选项名；destination：输出缓冲区；capacity：缓冲区容量。
 * 返回值：成功返回 1，长度超出缓冲区返回 0。
 */
static int normalize_physical_option(const char *source, char *destination,
                                     size_t capacity)
{
    size_t used = 0;

    while (*source != '\0') {
        unsigned char ch = (unsigned char)*source;

        if (isspace(ch)) {
            ++source;
            continue;
        }
        if (used + 1 >= capacity) {
            return 0;
        }
        destination[used++] = (char)toupper(ch);
        ++source;
    }
    destination[used] = '\0';
    return 1;
}

/*
 * 处理 *PHYSICAL CONSTANTS 关键字：解析 NEWTON GRAVITY、ABSOLUTE ZERO 和
 * STEFAN BOLTZMANN 选项并保存模型常数。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK；位于 *STEP 之后、缺少选项、重复/未知选项、
 * 非数值/非有限/非正数值或重复卡片返回相应错误码。关键字不接受数据行，不
 * 建立数据块，后续数据行由解析器按不接受数据行明确拒绝。
 * 支持大小写不敏感以及选项名中空格省略的写法。
 */
int handle_physical_constants(CcxParserState *state,
                              const CcxKeyword *keyword)
{
    int found = 0;
    int newton_found = 0;
    int absolute_found = 0;
    int stefan_found = 0;
    int i;
    int status;

    if (state->spec->has_step || state->spec->step_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PHYSICAL CONSTANTS 必须位于所有 *STEP 之前");
        return state->error->code;
    }
    if (keyword->option_count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PHYSICAL CONSTANTS 需要 NEWTON GRAVITY、ABSOLUTE ZERO "
                      "或 STEFAN BOLTZMANN 选项");
        return state->error->code;
    }
    for (i = 0; i < keyword->option_count; ++i) {
        char normalized[CCX_OPTION_NAME_MAX * 2];
        const char *name = keyword->option_name[i];
        double value;

        if (!normalize_physical_option(name, normalized,
                                       sizeof(normalized))) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*PHYSICAL CONSTANTS 选项名称过长");
            return state->error->code;
        }
        if (strcmp(normalized, "NEWTONGRAVITY") == 0) {
            if (newton_found) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*PHYSICAL CONSTANTS 的 NEWTON GRAVITY "
                              "选项重复给出");
                return state->error->code;
            }
            if (!ccx_parse_double(keyword->option_value[i], &value) ||
                !isfinite(value) || !(value > 0.0)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*PHYSICAL CONSTANTS 的 NEWTON GRAVITY "
                              "必须为正的有限数");
                return state->error->code;
            }
            status = ccx_model_set_newton_gravity(state->model, value,
                                                  state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
                return status;
            }
            newton_found = 1;
            found = 1;
        } else if (strcmp(normalized, "ABSOLUTEZERO") == 0) {
            if (absolute_found) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*PHYSICAL CONSTANTS 的 ABSOLUTE ZERO "
                              "选项重复给出");
                return state->error->code;
            }
            if (!ccx_parse_double(keyword->option_value[i], &value) ||
                !isfinite(value)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*PHYSICAL CONSTANTS 的 ABSOLUTE ZERO "
                              "必须为有限数");
                return state->error->code;
            }
            status = ccx_model_set_absolute_zero(state->model, value,
                                                 state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
                return status;
            }
            absolute_found = 1;
            found = 1;
        } else if (strcmp(normalized, "STEFANBOLTZMANN") == 0) {
            if (stefan_found) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*PHYSICAL CONSTANTS 的 STEFAN BOLTZMANN "
                              "选项重复给出");
                return state->error->code;
            }
            if (!ccx_parse_double(keyword->option_value[i], &value) ||
                !isfinite(value) || !(value > 0.0)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*PHYSICAL CONSTANTS 的 STEFAN BOLTZMANN "
                              "必须为正的有限数");
                return state->error->code;
            }
            status = ccx_model_set_stefan_boltzmann(state->model, value,
                                                    state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
                return status;
            }
            stefan_found = 1;
            found = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "关键字 *PHYSICAL CONSTANTS 不支持选项 %s", name);
            return state->error->code;
        }
    }
    if (!found) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PHYSICAL CONSTANTS 缺少有效常数选项");
        return state->error->code;
    }
    return CCX_OK;
}
