#include "test_core_common.h"

int g_checks = 0;

int g_failures = 0;

const char *g_workdir = ".";

/*
 * 在测试工作目录中写出一个自建输入文件。
 * name：不含路径的文件名；text：文件内容；path：输出完整路径；path_size：路径缓冲区大小。
 * 返回值：成功返回 1，路径过长或写入失败返回 0。
 */
int write_input_text(const char *name, const char *text, char *path,
                            size_t path_size)
{
    FILE *file;
    int length;

    length = snprintf(path, path_size, "%s/%s", g_workdir, name);
    if (length < 0 || (size_t)length >= path_size) {
        return 0;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        return 0;
    }
    if (fputs(text, file) == EOF) {
        fclose(file);
        return 0;
    }
    return fclose(file) == 0;
}

/*
 * 判断文本文件中是否包含指定子串。
 * path：文件路径；needle：待查找文本。
 * 返回值：包含返回 1，否则返回 0。
 */
int file_contains(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            found = 1;
            break;
        }
    }
    fclose(file);
    return found;
}

/*
 * 返回文本文件中第一处包含指定子串的行号。
 * path：文件路径；needle：待查找文本。
 * 返回值：找到返回从 1 开始的行号，未找到或打开失败返回 0。
 */
int file_line_with(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int number = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        ++number;
        if (strstr(line, needle) != NULL) {
            fclose(file);
            return number;
        }
    }
    fclose(file);
    return 0;
}

/*
 * 读取 DAT 文件中最后一次出现的指定节点结果块中的某节点数值。
 * path：文件路径；needle：块标题片段；node_id：节点号；components：分量数
 * （1 或 3）；values：输出数值数组。
 * 返回值：找到并读取成功返回 1，否则返回 0。
 */
int read_dat_last_node_values(const char *path, const char *needle,
                                     int node_id, int components,
                                     double *values)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            in_block = 1;
            continue;
        }
        if (in_block &&
            (strstr(line, " for set ") != NULL ||
             strstr(line, "INCREMENT") != NULL ||
             strstr(line, " S T E P") != NULL)) {
            in_block = 0;
            continue;
        }
        if (in_block) {
            long long id;
            double data[3];
            int parsed;

            memset(data, 0, sizeof(data));
            if (components == 3) {
                parsed = sscanf(line, "%lld %lf %lf %lf", &id, &data[0],
                                &data[1], &data[2]);
            } else if (components == 1) {
                parsed = sscanf(line, "%lld %lf", &id, &data[0]);
            } else {
                parsed = 0;
            }
            if (parsed == 1 + components && id == (long long)node_id) {
                int c;
                for (c = 0; c < components; ++c) {
                    values[c] = data[c];
                }
                found = 1;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 读取 FRD 文件中最后一次出现的指定节点结果块中某节点的单个分量。
 * path：文件路径；block：块名；node_id：节点号；component：从 0 开始的分量号；
 * value：输出数值。
 * 返回值：找到并读取成功返回 1，否则返回 0。
 */
int read_frd_last_node_value(const char *path, const char *block,
                                    int node_id, int component, double *value)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            char name[32];
            if (sscanf(line + 3, "%31s", name) == 1 &&
                strcmp(name, block) == 0) {
                in_block = 1;
            } else {
                in_block = 0;
            }
            continue;
        }
        if (in_block && strncmp(line, " -3", 3) == 0) {
            in_block = 0;
            continue;
        }
        if (in_block && strncmp(line, " -1", 3) == 0) {
            long id = strtol(line + 3, NULL, 10);
            if (id == (long)node_id) {
                char field[16];
                memcpy(field, line + 13 + 12 * component, 12);
                field[12] = '\0';
                *value = strtod(field, NULL);
                found = 1;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 解析并求解一个线性静力输入文本算例。
 * name：测试文件名；text：输入文本；model、spec、result：输出对象；
 * error：错误对象。返回值：成功返回 CCX_OK，解析或求解失败返回相应错误码。
 */
int run_static_text_case(const char *name, const char *text,
                                CcxModel *model, CcxAnalysisSpec *spec,
                                CcxStaticResult *result, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_text_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/*
 * 解析自建输入文本。
 * name：测试文件名；text：输入内容；model：已初始化模型；spec：已初始化分析请求；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，文件写入或解析失败返回相应错误码。
 */
int parse_text_case(const char *name, const char *text, CcxModel *model,
                           CcxAnalysisSpec *spec, CcxError *error)
{
    char path[1024];

    if (!write_input_text(name, text, path, sizeof(path))) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 断言给定自建输入在解析阶段失败，并且错误信息包含指定关键字。
 * name：测试文件名；text：输入内容；needle：错误信息中应出现的中文关键字。
 */
void expect_parse_failure(const char *name, const char *text,
                                 const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case(name, text, &model, &spec, &error);
    if (status == CCX_OK) {
        fprintf(stderr, "  输入 %s 意外解析成功\n", name);
    }
    CHECK(status != CCX_OK, "错误输入应被解析器拒绝");
    if (status != CCX_OK && needle != NULL) {
        if (strstr(error.message, needle) == NULL) {
            fprintf(stderr, "  输入 %s 的错误信息不符合预期：%s\n", name,
                    error.message);
        }
        CHECK(strstr(error.message, needle) != NULL, "错误信息未指出具体问题");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造带单个 C3D8 单元的离心载荷测试输入。
 * text：输出输入文本；size：缓冲区大小；pre_step：*STEP 前附加关键字文本；
 * density：*DENSITY 块文本，可为空；dload_block：步内 *DLOAD 块；
 * print_block：步内 *EL PRINT 或 *EL FILE 块。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
int build_centrifugal_cube(char *text, size_t size,
                                  const char *pre_step, const char *density,
                                  const char *dload_block,
                                  const char *print_block)
{
    int length;

    length = snprintf(
        text, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n%s\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
        "%s*STEP\n*STATIC\n%s%s*END STEP\n",
        density, pre_step, dload_block, print_block);
    return length > 0 && (size_t)length < size;
}
