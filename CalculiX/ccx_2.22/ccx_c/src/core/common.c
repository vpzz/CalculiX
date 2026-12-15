#include "ccx_types.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 初始化错误对象。
 * error：待初始化的错误对象，调用方负责提供有效内存。
 */
void ccx_error_init(CcxError *error)
{
    if (error == NULL) {
        return;
    }
    error->code = CCX_OK;
    error->line = 0;
    error->message[0] = '\0';
}

/*
 * 设置错误码、输入行号和错误文本；已有错误不会被覆盖。
 * error：错误对象；code：错误码；line：输入文件行号，0 表示不涉及具体行；
 * format：printf 风格格式串；后续参数：格式串参数。
 */
void ccx_error_set(CcxError *error, int code, size_t line, const char *format, ...)
{
    va_list args;

    if (error == NULL || error->code != CCX_OK) {
        return;
    }
    error->code = code;
    error->line = line;
    va_start(args, format);
    vsnprintf(error->message, sizeof(error->message), format, args);
    va_end(args);
}

/*
 * 以 ASCII 大小写不敏感的方式比较两个名称。
 * left：左名称；right：右名称。
 * 返回值：相等返回 1，不相等返回 0。
 */
int ccx_names_equal(const char *left, const char *right)
{
    unsigned char lch;
    unsigned char rch;

    if (left == NULL || right == NULL) {
        return 0;
    }
    while (*left != '\0' && *right != '\0') {
        lch = (unsigned char)*left;
        rch = (unsigned char)*right;
        if (tolower(lch) != tolower(rch)) {
            return 0;
        }
        ++left;
        ++right;
    }
    return *left == *right;
}

/*
 * 严格解析十进制 64 位整数，拒绝空串、尾随字符和溢出。
 * text：待解析文本；value：解析成功时写入数值。
 * 返回值：成功返回 1，失败返回 0。
 */
int ccx_parse_int64(const char *text, ccx_int *value)
{
    char *end = NULL;
    long long parsed;

    if (text == NULL || value == NULL || *text == '\0') {
        return 0;
    }
    errno = 0;
    parsed = strtoll(text, &end, 10);
    if (errno == ERANGE || end == text || *end != '\0') {
        return 0;
    }
    *value = (ccx_int)parsed;
    return 1;
}

/*
 * 严格解析有限 double，拒绝空串、尾随字符、溢出和非有限值。
 * text：待解析文本；value：解析成功时写入数值。
 * 返回值：成功返回 1，失败返回 0。
 */
int ccx_parse_double(const char *text, double *value)
{
    char buffer[128];
    char *end = NULL;
    double parsed;
    size_t i;
    size_t length;

    if (text == NULL || value == NULL || *text == '\0') {
        return 0;
    }
    length = strlen(text);
    if (length >= sizeof(buffer)) {
        return 0;
    }
    for (i = 0; i <= length; ++i) {
        buffer[i] = text[i];
        if (buffer[i] == 'd' || buffer[i] == 'D') {
            buffer[i] = 'e';
        }
    }
    errno = 0;
    parsed = strtod(buffer, &end);
    if (errno == ERANGE || end == buffer || *end != '\0' || !isfinite(parsed)) {
        return 0;
    }
    *value = parsed;
    return 1;
}
