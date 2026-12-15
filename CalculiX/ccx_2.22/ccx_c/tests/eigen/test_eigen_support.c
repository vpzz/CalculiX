#include "test_eigen_common.h"

/* 当前阶段4测试累计检查数和失败数。 */
int g_eigen_checks = 0;

int g_eigen_failures = 0;

const char *g_eigen_workdir = ".";

/*
 * 在测试工作目录写入输入文本并解析。
 * name：文件名；text：输入文本；model、spec：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_eigen_case(const char *name, const char *text,
                            CcxModel *model, CcxAnalysisSpec *spec,
                            CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;

    length = snprintf(path, sizeof(path), "%s/%s", g_eigen_workdir, name);
    if (length < 0 || (size_t)length >= sizeof(path)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入路径过长");
        return error->code;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    if (fputs(text, file) == EOF || fclose(file) != 0) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 初始化并运行一个完整模态或屈曲输入文本算例。
 * name：文件名；text：输入文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int run_eigen_case(const char *name, const char *text,
                          CcxModel *model, CcxAnalysisSpec *spec,
                          CcxEigenResult *result, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_eigen_result_init(result);
    status = parse_eigen_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(model, spec, result, error);
    }
    return status;
}

/*
 * 写出 B31 悬臂梁输入文件，包含 8 个等长单元和给定分析步文本。
 * name：文件名；step_block：分析步文本；model、spec：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_beam_case(const char *name, const char *step_block,
                           CcxModel *model, CcxAnalysisSpec *spec,
                           CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;
    int i;

    length = snprintf(path, sizeof(path), "%s/%s", g_eigen_workdir, name);
    if (length < 0 || (size_t)length >= sizeof(path)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁测试输入路径过长");
        return error->code;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁测试输入文件写入失败");
        return error->code;
    }
    fprintf(file, "*NODE\n");
    for (i = 0; i < 9; ++i) {
        fprintf(file, "%d, %.10f, 0.0, 0.0\n", i + 1, i * 0.125);
    }
    fprintf(file, "*ELEMENT, TYPE=B31, ELSET=EALL\n");
    for (i = 0; i < 8; ++i) {
        fprintf(file, "%d, %d, %d\n", i + 1, i + 1, i + 2);
    }
    fprintf(file,
            "*MATERIAL, NAME=MAT\n*ELASTIC\n1000.0, 0.3\n"
            "*DENSITY\n1.0\n"
            "*BEAM SECTION, ELSET=EALL, MATERIAL=MAT, SECTION=RECT\n"
            "0.1, 0.1\n0.0, 1.0, 0.0\n"
            "*BOUNDARY\n1, 1, 6\n%s",
            step_block);
    if (ferror(file) || fclose(file) != 0) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 初始化并运行一个 B31 悬臂梁模态或屈曲算例。
 * name：文件名；step_block：分析步文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int run_beam_case(const char *name, const char *step_block,
                         CcxModel *model, CcxAnalysisSpec *spec,
                         CcxEigenResult *result, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_eigen_result_init(result);
    status = parse_beam_case(name, step_block, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(model, spec, result, error);
    }
    return status;
}

/*
 * 读取整个文本文件到以 0 结尾的缓冲区；失败返回 NULL，调用者释放。
 * path：文件路径。
 * 返回值：成功返回缓冲区指针，打开、定位或读取失败返回 NULL。
 */
char *eigen_read_text(const char *path)
{
    FILE *file;
    long size;
    char *buffer;
    size_t read_count;

    file = fopen(path, "rb");
    if (file == NULL) {
        return NULL;
    }
    if (fseek(file, 0, SEEK_END) != 0) {
        fclose(file);
        return NULL;
    }
    size = ftell(file);
    if (size < 0) {
        fclose(file);
        return NULL;
    }
    rewind(file);
    buffer = (char *)malloc((size_t)size + 1);
    if (buffer == NULL) {
        fclose(file);
        return NULL;
    }
    read_count = fread(buffer, 1, (size_t)size, file);
    fclose(file);
    if (read_count != (size_t)size) {
        free(buffer);
        return NULL;
    }
    buffer[size] = '\0';
    return buffer;
}

/*
 * 统计文本中子串出现次数。
 * text：以 0 结尾的文本；needle：非空子串；needle 为空返回 0。
 */
int eigen_count_text(const char *text, const char *needle)
{
    const char *cursor = text;
    size_t length = strlen(needle);
    int count = 0;

    if (length == 0) {
        return 0;
    }
    while ((cursor = strstr(cursor, needle)) != NULL) {
        ++count;
        cursor += length;
    }
    return count;
}

/*
 * 判断两个实数在给定相对容差（量级小于 1 时用绝对容差）内是否一致。
 */
int eigen_close(double first, double second, double relative_tolerance)
{
    double scale = fmax(fabs(first), fabs(second));

    if (scale < 1.0) {
        scale = 1.0;
    }
    return fabs(first - second) <= relative_tolerance * scale;
}

/*
 * 返回 .dat 文本中标题含 header 的块第一条数据行起点；跳过标题行、空行和
 * 非数字起始的列标题行，无数据返回 NULL。
 */
const char *eigen_dat_rows_start(const char *text,
                                        const char *header)
{
    const char *cursor = strstr(text, header);
    const char *line_end;
    const char *probe;

    if (cursor == NULL) {
        return NULL;
    }
    line_end = strchr(cursor, '\n');
    if (line_end == NULL) {
        return NULL;
    }
    cursor = line_end + 1;
    while (*cursor == '\n') {
        ++cursor;
    }
    probe = cursor;
    while (*probe == ' ') {
        ++probe;
    }
    if (*probe != '\0' && (*probe < '0' || *probe > '9') && *probe != '-') {
        probe = strchr(cursor, '\n');
        if (probe == NULL) {
            return NULL;
        }
        cursor = probe + 1;
    }
    if (*cursor == '\0' || *cursor == '\n') {
        return NULL;
    }
    return cursor;
}

/*
 * 返回 .dat 指定块第 row 条（从 0 开始）数据行的起点，超出返回 NULL。
 */
const char *eigen_dat_row_pointer(const char *text, const char *header,
                                         int row)
{
    const char *cursor = eigen_dat_rows_start(text, header);
    int i;

    if (cursor == NULL || row < 0) {
        return NULL;
    }
    for (i = 0; i < row; ++i) {
        cursor = strchr(cursor, '\n');
        if (cursor == NULL) {
            return NULL;
        }
        ++cursor;
        if (*cursor == '\0' || *cursor == '\n') {
            return NULL;
        }
    }
    return cursor;
}

/*
 * 统计 .dat 指定标题块的数据行数（到空行或文件尾结束）。
 */
int eigen_dat_block_rows(const char *text, const char *header)
{
    const char *cursor = eigen_dat_rows_start(text, header);
    int rows = 0;

    if (cursor == NULL) {
        return 0;
    }
    while (*cursor != '\0' && *cursor != '\n') {
        const char *line_end = strchr(cursor, '\n');

        ++rows;
        if (line_end == NULL) {
            break;
        }
        cursor = line_end + 1;
    }
    return rows;
}

/*
 * 解析 .dat 节点三分量块第 row 行：节点号与三个分量。
 * 返回值：成功解析返回 1，行不存在或格式错误返回 0。
 */
int eigen_dat_node_row(const char *text, const char *header, int row,
                              ccx_int *node_id, double values[3])
{
    const char *cursor = eigen_dat_row_pointer(text, header, row);

    if (cursor == NULL) {
        return 0;
    }
    return sscanf(cursor, "%" SCNd64 " %lf %lf %lf", node_id, &values[0],
                  &values[1], &values[2]) == 4;
}

/*
 * 解析 .dat 单元积分点块第 row 行：单元号、积分点号和六个分量。
 * 返回值：成功解析返回 1，行不存在或格式错误返回 0。
 */
int eigen_dat_element_row(const char *text, const char *header, int row,
                                 ccx_int *element_id, ccx_int *point,
                                 double values[6])
{
    const char *cursor = eigen_dat_row_pointer(text, header, row);

    if (cursor == NULL) {
        return 0;
    }
    return sscanf(cursor, "%" SCNd64 " %" SCNd64 " %lf %lf %lf %lf %lf %lf",
                  element_id, point, &values[0], &values[1], &values[2],
                  &values[3], &values[4], &values[5]) == 8;
}

/*
 * 返回 FRD 指定块标题后第 row 条（从 0 开始）" -1" 数据行的起点；
 * 遇到 " -3" 块结束标记或文件尾返回 NULL。
 */
const char *eigen_frd_row_pointer(const char *text,
                                         const char *header, int row)
{
    const char *cursor = strstr(text, header);
    int seen = 0;

    if (cursor == NULL) {
        return NULL;
    }
    cursor = strchr(cursor, '\n');
    if (cursor == NULL) {
        return NULL;
    }
    ++cursor;
    while (*cursor != '\0') {
        if (cursor[0] == ' ' && cursor[1] == '-' && cursor[2] == '1') {
            if (seen == row) {
                return cursor;
            }
            ++seen;
        } else if (cursor[0] == ' ' && cursor[1] == '-' &&
                   cursor[2] == '3') {
            break;
        }
        cursor = strchr(cursor, '\n');
        if (cursor == NULL) {
            return NULL;
        }
        ++cursor;
    }
    return NULL;
}

/*
 * 解析 FRD 指定块第 row 行的节点号和 nvalues 个分量。
 * 返回值：成功解析返回 1，行不存在或格式错误返回 0。
 */
int eigen_frd_node_row(const char *text, const char *header, int row,
                              ccx_int *node_id, double *values, int nvalues)
{
    const char *cursor = eigen_frd_row_pointer(text, header, row);
    const char *number_start;
    int consumed = 0;
    int i;

    if (cursor == NULL || nvalues < 1) {
        return 0;
    }
    if (sscanf(cursor, " -1%" SCNd64 "%n", node_id, &consumed) != 1) {
        return 0;
    }
    number_start = cursor + consumed;
    for (i = 0; i < nvalues; ++i) {
        char *end = NULL;

        values[i] = strtod(number_start, &end);
        if (end == number_start) {
            return 0;
        }
        number_start = end;
    }
    return 1;
}

/*
 * 读取 FRD 文本中全部 "    1PMODE" 行的模态号，最多 max 个。
 * 返回值：实际读取的模态号数量。
 */
int eigen_frd_mode_numbers(const char *text, ccx_int *modes, int max)
{
    const char *cursor = text;
    int count = 0;

    while (cursor != NULL && *cursor != '\0') {
        if (strncmp(cursor, "    1PMODE", 10) == 0 && count < max) {
            ccx_int value = 0;

            if (sscanf(cursor, "    1PMODE %" SCNd64, &value) == 1) {
                modes[count] = value;
                ++count;
            }
        }
        cursor = strchr(cursor, '\n');
        if (cursor != NULL) {
            ++cursor;
        }
    }
    return count;
}

/*
 * 解析并运行一个应失败的模态或屈曲输入，检查错误消息包含指定子串。
 * name：输入文件名；text：输入文本；needle：期望错误消息子串。
 * 返回值：按预期报错且消息匹配返回 1，否则 0。
 */
int eigen_expect_error(const char *name, const char *text,
                              const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    int matched = 0;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_eigen_case(name, text, &model, &spec, &error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(&model, &spec, &result, &error);
    }
    if (status != CCX_OK && strstr(error.message, needle) != NULL) {
        matched = 1;
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return matched;
}

/*
 * 写出带端部刚性体的 8 单元 B31 悬臂梁输入文件并解析。
 * name：文件名；step_block：分析步文本；ref_x：REF NODE 的 x 坐标；
 * model、spec：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入或解析失败返回相应错误码。
 */
int parse_beam_rigid_case(const char *name, const char *step_block,
                                 double ref_x, CcxModel *model,
                                 CcxAnalysisSpec *spec, CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;
    int i;

    length = snprintf(path, sizeof(path), "%s/%s", g_eigen_workdir, name);
    if (length < 0 || (size_t)length >= sizeof(path)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁刚性体测试输入路径过长");
        return error->code;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁刚性体测试输入文件写入失败");
        return error->code;
    }
    fprintf(file, "*NODE\n");
    for (i = 0; i < 9; ++i) {
        fprintf(file, "%d, %.10f, 0.0, 0.0\n", i + 1, i * 0.125);
    }
    fprintf(file, "10, %.10f, 0.0, 0.0\n11, 10.0, 20.0, 30.0\n", ref_x);
    fprintf(file, "*ELEMENT, TYPE=B31, ELSET=EALL\n");
    for (i = 0; i < 8; ++i) {
        fprintf(file, "%d, %d, %d\n", i + 1, i + 1, i + 2);
    }
    fprintf(file,
            "*NSET,NSET=TIP\n9\n"
            "*MATERIAL, NAME=MAT\n*ELASTIC\n1000.0, 0.3\n"
            "*DENSITY\n1.0\n"
            "*BEAM SECTION, ELSET=EALL, MATERIAL=MAT, SECTION=RECT\n"
            "0.1, 0.1\n0.0, 1.0, 0.0\n"
            "*BOUNDARY\n1, 1, 6\n"
            "*RIGID BODY,NSET=TIP,REF NODE=10,ROT NODE=11\n%s",
            step_block);
    if (ferror(file) || fclose(file) != 0) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁刚性体测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 初始化并运行一个带端部刚性体的 B31 悬臂梁模态或屈曲算例。
 * name：文件名；step_block：分析步文本；ref_x：REF NODE 的 x 坐标；
 * model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int run_beam_rigid_case(const char *name, const char *step_block,
                               double ref_x, CcxModel *model,
                               CcxAnalysisSpec *spec, CcxEigenResult *result,
                               CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_eigen_result_init(result);
    status = parse_beam_rigid_case(name, step_block, ref_x, model, spec,
                                   error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(model, spec, result, error);
    }
    return status;
}
