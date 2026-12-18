/*
 * 输入解析：input_physical 源文件。
 * 处理 *PHYSICAL CONSTANTS,NEWTON GRAVITY 关键字解析。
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
 * 处理 *PHYSICAL CONSTANTS 关键字：解析 NEWTON GRAVITY 选项并保存模型常数。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK；位于 *STEP 之后、缺少/重复/未知/尚不支持选项、
 * 非数值/非正/非有限数值或重复卡片返回相应错误码。关键字不接受数据行，
 * 不建立数据块，后续数据行由解析器按不接受数据行明确拒绝。
 * 支持大小写不敏感以及选项名中空格省略的 NEWTONGRAVITY 写法。
 */
int handle_physical_constants(CcxParserState *state,
                              const CcxKeyword *keyword)
{
    int found = 0;
    int i;
    int status;

    if (state->spec->has_step || state->spec->step_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PHYSICAL CONSTANTS 必须位于所有 *STEP 之前");
        return state->error->code;
    }
    if (keyword->option_count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PHYSICAL CONSTANTS 需要 NEWTON GRAVITY 选项");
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
            if (found) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*PHYSICAL CONSTANTS 的 NEWTON GRAVITY "
                              "选项重复给出");
                return state->error->code;
            }
            if (!ccx_parse_double(keyword->option_value[i], &value) ||
                !(value > 0.0)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*PHYSICAL CONSTANTS 的 NEWTON GRAVITY "
                              "必须为正的有限数");
                return state->error->code;
            }
            if (state->model->newton_gravity_defined) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*PHYSICAL CONSTANTS 的 NEWTON GRAVITY "
                              "重复定义");
                return state->error->code;
            }
            status = ccx_model_set_newton_gravity(state->model, value,
                                                  state->error);
            if (status != CCX_OK) {
                stamp_error_line(state);
                return status;
            }
            found = 1;
        } else if (strcmp(normalized, "ABSOLUTEZERO") == 0 ||
                   strcmp(normalized, "STEFANBOLTZMANN") == 0) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "关键字 *PHYSICAL CONSTANTS 的选项 %s 尚不支持",
                          name);
            return state->error->code;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "关键字 *PHYSICAL CONSTANTS 不支持选项 %s", name);
            return state->error->code;
        }
    }
    if (!found) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*PHYSICAL CONSTANTS 缺少 NEWTON GRAVITY 选项");
        return state->error->code;
    }
    return CCX_OK;
}
