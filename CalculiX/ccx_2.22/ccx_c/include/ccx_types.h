#ifndef CCX_C_TYPES_H
#define CCX_C_TYPES_H

#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>

/*
 * 公共基础类型与错误约定。
 * 索引、编号和计数统一使用 64 位有符号整数；实数统一使用 double。
 */
typedef int64_t ccx_int;

#define CCX_INDEX_NONE ((ccx_int)-1)
#define CCX_NAME_MAX 128

enum {
    CCX_OK = 0,
    CCX_ERR_INPUT = 1,
    CCX_ERR_MEMORY = 2,
    CCX_ERR_MODEL = 3,
    CCX_ERR_IO = 4,
    CCX_ERR_SOLVER = 5,
    CCX_ERR_UNSUPPORTED = 6
};

typedef struct CcxError {
    int code;                 /* 错误码，CCX_OK 表示没有错误。 */
    size_t line;              /* 出错输入行号，0 表示不涉及具体输入行。 */
    char message[512];        /* 面向用户的中文错误说明。 */
} CcxError;

void ccx_error_init(CcxError *error);
void ccx_error_set(CcxError *error, int code, size_t line, const char *format, ...);
int ccx_names_equal(const char *left, const char *right);
int ccx_parse_int64(const char *text, ccx_int *value);
int ccx_parse_double(const char *text, double *value);

#endif
