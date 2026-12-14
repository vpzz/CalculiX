#include "output.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 在基础路径后追加扩展名并打开输出文件。
 * base：不含扩展名的输出路径；suffix：扩展名，包含点号；file：输出文件指针地址；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，路径分配或打开失败返回 CCX_ERR_IO。
 */
static int open_output_file(const char *base, const char *suffix, FILE **file,
                            CcxError *error)
{
    size_t length = strlen(base) + strlen(suffix) + 1;
    char *path = (char *)malloc(length);

    if (path == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配输出路径失败");
        return error->code;
    }
    snprintf(path, length, "%s%s", base, suffix);
    *file = fopen(path, "w");
    if (*file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "打开输出文件失败：%s", path);
        free(path);
        return error->code;
    }
    free(path);
    return CCX_OK;
}

/*
 * 检查并关闭输出文件，把写入错误转换为统一错误码。
 * file：待关闭文件；name：输出文件类别；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入或关闭失败返回 CCX_ERR_IO。
 */
static int close_output_file(FILE *file, const char *name, CcxError *error)
{
    int failed = ferror(file);

    if (fclose(file) != 0) {
        failed = 1;
    }
    if (failed) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 %s 文件失败", name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 输出 ASCII 二进制计算结果文件，检查每一步写入状态以便统一收尾。
 * stream：输出流；format：printf 格式串；后续参数：格式参数。
 * 返回值：成功返回 0；流已出错返回 EOF。
 */
static int write_text(FILE *stream, const char *format, ...)
{
    va_list args;
    int status;

    va_start(args, format);
    status = vfprintf(stream, format, args);
    va_end(args);
    if (status < 0 || ferror(stream)) {
        return EOF;
    }
    return status;
}

/*
 * 写出 FRD 网格节点块、单元块和材料表头。
 * model：模型；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
/*
 * 返回单元对应的 FRD 单元类型码；弹簧和阻尼器没有几何单元。
 * type：单元类型。
 * 返回值：FRD 类型码，无几何单元返回 0。
 */
static int frd_element_type(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_T3D2:
    case CCX_ELEMENT_B31:
        return 11;
    case CCX_ELEMENT_B32:
        return 12;
    case CCX_ELEMENT_CPS3:
    case CCX_ELEMENT_CPE3:
    case CCX_ELEMENT_S3:
        return 8;
    case CCX_ELEMENT_CPS4:
    case CCX_ELEMENT_CPE4:
    case CCX_ELEMENT_S4:
    case CCX_ELEMENT_S4R:
        return 7;
    case CCX_ELEMENT_CPS6:
    case CCX_ELEMENT_CPE6:
    case CCX_ELEMENT_S6:
        return 10;
    case CCX_ELEMENT_CPS8:
    case CCX_ELEMENT_CPE8:
    case CCX_ELEMENT_S8:
    case CCX_ELEMENT_S8R:
        return 9;
    case CCX_ELEMENT_C3D4:
        return 3;
    case CCX_ELEMENT_C3D8:
        return 1;
    case CCX_ELEMENT_C3D10:
        return 6;
    case CCX_ELEMENT_C3D20:
        return 4;
    case CCX_ELEMENT_C3D6:
        return 2;
    case CCX_ELEMENT_C3D15:
        return 5;
    default:
        return 0;
    }
}

/*
 * 写出 FRD 网格节点块、单元块和材料表头。
 * model：模型；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_mesh(const CcxModel *model, FILE *file, CcxError *error)
{
    size_t i;
    size_t j;
    size_t written_elements = 0;

    if (write_text(file, "    1C\n") == EOF) {
        goto failure;
    }
    if (write_text(file, "    1UPGM               CCX-C\n") == EOF ||
        write_text(file, "    1UVERSION           PHASE 3\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        if (write_text(file, "    1UMAT%5zu%-56s\n", i + 1,
                       model->materials[i].name) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, "    2C%30zu%38d\n", (size_t)model->node_count, 1) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, model->nodes[i].xyz[0],
                       model->nodes[i].xyz[1], model->nodes[i].xyz[2]) == EOF) {
            goto failure;
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        if (frd_element_type(model->elements[i].type) != 0) {
            ++written_elements;
        }
    }
    if (write_text(file, " -3\n") == EOF ||
        write_text(file, "    3C%30zu%38d\n", written_elements, 1) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        int frd_type = frd_element_type(element->type);
        if (frd_type == 0) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%5d%5d%5d\n",
                       element->id, frd_type, 0, 1) == EOF) {
            goto failure;
        }
        for (j = 0; j < (size_t)element->node_count; j += 10) {
            size_t k;
            size_t limit = j + 10;
            if (write_text(file, " -2") == EOF) {
                goto failure;
            }
            if (limit > (size_t)element->node_count) {
                limit = (size_t)element->node_count;
            }
            for (k = j; k < limit; ++k) {
                if (write_text(file, "%10" PRId64,
                               model->nodes[element->node_index[k]].id) == EOF) {
                    goto failure;
                }
            }
            if (write_text(file, "\n") == EOF) {
                goto failure;
            }
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 网格失败");
    return error->code;
}

/*
 * 写出 FRD 步长记录头，之后的每个结果块都引用该步。
 * spec：分析请求；model：模型；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_step_header(const CcxModel *model,
                                 const CcxAnalysisSpec *spec, FILE *file,
                                 CcxError *error)
{
    if (write_text(file, "    1PSTEP                         1           1"
                         "           1          \n") == EOF ||
        write_text(file, "  100CL  101 %11.9f%12zu                     0"
                         "    1           1\n",
                   spec->step_time, (size_t)model->node_count) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 步长头失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出 FRD 节点位移结果块。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_displacement(const CcxModel *model,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  DISP        4    1\n"
                         " -5  D1          1    2    1    0\n"
                         " -5  D2          1    2    2    0\n"
                         " -5  D3          1    2    3    0\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, result->displacements[i * 3],
                       result->displacements[i * 3 + 1],
                       result->displacements[i * 3 + 2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 位移结果失败");
    return error->code;
}

/*
 * 写出 FRD 节点反力结果块。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_reaction(const CcxModel *model,
                              const CcxStaticResult *result, FILE *file,
                              CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  FORC        4    1\n"
                         " -5  F1          1    2    1    0\n"
                         " -5  F2          1    2    2    0\n"
                         " -5  F3          1    2    3    0\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, result->reactions[i * 3],
                       result->reactions[i * 3 + 1],
                       result->reactions[i * 3 + 2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 反力结果失败");
    return error->code;
}

/*
 * 写出 FRD 节点应力结果块，内部顺序转换为 SXX、SYY、SZZ、SXY、SYZ、SZX。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_stress(const CcxModel *model, const CcxStaticResult *result,
                            FILE *file, CcxError *error)
{
    size_t i;
    const double *stress;

    if (write_text(file, " -4  STRESS      6    1\n"
                         " -5  SXX         1    4    1    1\n"
                         " -5  SYY         1    4    2    2\n"
                         " -5  SZZ         1    4    3    3\n"
                         " -5  SXY         1    4    1    2\n"
                         " -5  SYZ         1    4    2    3\n"
                         " -5  SZX         1    4    3    1\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        stress = &result->nodal_stress[i * 6];
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                             "%12.5E%12.5E\n",
                       model->nodes[i].id, stress[0], stress[1], stress[2],
                       stress[3], stress[5], stress[4]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 应力结果失败");
    return error->code;
}

/*
 * 写出 FRD 节点总应变结果块，分量顺序转换为 EXX、EYY、EZZ、EXY、EYZ、EZX。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_strain(const CcxModel *model, const CcxStaticResult *result,
                            FILE *file, CcxError *error)
{
    size_t i;
    const double *strain;

    if (write_text(file, " -4  TOSTRAIN    6    1\n"
                         " -5  EXX         1    4    1    1\n"
                         " -5  EYY         1    4    2    2\n"
                         " -5  EZZ         1    4    3    3\n"
                         " -5  EXY         1    4    1    2\n"
                         " -5  EYZ         1    4    2    3\n"
                         " -5  EZX         1    4    3    1\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        strain = &result->nodal_strain[i * 6];
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                             "%12.5E%12.5E\n",
                       model->nodes[i].id, strain[0], strain[1], strain[2],
                       strain[3], strain[5], strain[4]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 应变结果失败");
    return error->code;
}

/*
 * 写出完整 FRD 文件：网格、步长记录以及请求的位移、反力和应力块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_frd_file(const CcxModel *model, const CcxAnalysisSpec *spec,
                          const CcxStaticResult *result, FILE *file,
                          CcxError *error)
{
    int status;

    status = write_frd_mesh(model, file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (spec->node_file_u || spec->node_file_rf || spec->el_file_s ||
        spec->el_file_e) {
        status = write_frd_step_header(model, spec, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->node_file_u) {
        status = write_frd_displacement(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_file_s) {
        status = write_frd_stress(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_file_e) {
        status = write_frd_strain(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->node_file_rf) {
        status = write_frd_reaction(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 结束标记失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 遍历节点打印的节点范围，返回指定序号对应的节点索引。
 * model：模型；spec：分析请求；position：范围内序号；node_index：输出节点索引；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，集合无效或索引越界返回相应错误码。
 */
static int printed_node_at(const CcxModel *model, const CcxAnalysisSpec *spec,
                           size_t position, ccx_int *node_index,
                           CcxError *error)
{
    ccx_int set_index;
    ccx_int node_id;

    if (spec->node_print_nset[0] != '\0') {
        set_index = ccx_model_find_node_set(model, spec->node_print_nset);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印集合不存在");
            return error->code;
        }
        if (position >= (size_t)model->node_sets[set_index].count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印集合索引越界");
            return error->code;
        }
        node_id = model->node_sets[set_index].ids[position];
        *node_index = ccx_model_find_node(model, node_id);
    } else {
        if (position >= (size_t)model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印索引越界");
            return error->code;
        }
        *node_index = (ccx_int)position;
    }
    if (*node_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印引用了不存在的节点");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 获取节点打印范围内的节点数量。
 * model：模型；spec：分析请求；count：输出节点数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，集合无效返回相应错误码。
 */
static int printed_node_count(const CcxModel *model,
                              const CcxAnalysisSpec *spec, size_t *count,
                              CcxError *error)
{
    ccx_int set_index;

    if (spec->node_print_nset[0] != '\0') {
        set_index = ccx_model_find_node_set(model, spec->node_print_nset);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印集合不存在");
            return error->code;
        }
        *count = model->node_sets[set_index].count;
    } else {
        *count = model->node_count;
    }
    return CCX_OK;
}

/*
 * 在 .dat 文件中写出节点位移块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_displacement(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result, FILE *file,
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
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset : "ALL";
    if (write_text(file, "\n displacements (vx,vy,vz) for set %s and time"
                         " %14.7E\n\n"
                         "        node            vx            vy            vz\n",
                   set_name, spec->step_time) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E\n",
                       model->nodes[node_index].id,
                       result->displacements[node_index * 3],
                       result->displacements[node_index * 3 + 1],
                       result->displacements[node_index * 3 + 2]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 位移块失败");
    return error->code;
}

/*
 * 在 .dat 文件中写出节点反力块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_reaction(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              const CcxStaticResult *result, FILE *file,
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
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset : "ALL";
    if (write_text(file, "\n forces (fx,fy,fz) for set %s and time"
                         " %14.7E\n\n"
                         "        node            fx            fy            fz\n",
                   set_name, spec->step_time) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E\n",
                       model->nodes[node_index].id,
                       result->reactions[node_index * 3],
                       result->reactions[node_index * 3 + 1],
                       result->reactions[node_index * 3 + 2]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 反力块失败");
    return error->code;
}

/*
 * 判断单元是否属于 .dat 应力打印的筛选集合。
 * model：模型；spec：分析请求；element_index：单元索引；include：输出是否包含；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，集合无效返回相应错误码。
 */
static int element_in_print_set(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                ccx_int element_index, int *include,
                                CcxError *error)
{
    ccx_int set_index;
    size_t i;

    if (spec->el_print_elset[0] == '\0') {
        *include = 1;
        return CCX_OK;
    }
    set_index = ccx_model_find_element_set(model, spec->el_print_elset);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元打印集合不存在");
        return error->code;
    }
    *include = 0;
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        if (model->elements[element_index].id ==
            model->element_sets[set_index].ids[i]) {
            *include = 1;
            break;
        }
    }
    return CCX_OK;
}

/*
 * 在 .dat 文件中写出单元积分点应力块，按单元和积分点逐行输出。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_stress(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            const CcxStaticResult *result, FILE *file,
                            CcxError *error)
{
    size_t i;
    size_t point;
    ccx_int offset;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (write_text(file, "\n stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz)"
                         " for set %s and time %14.7E\n\n",
                   set_name, spec->step_time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        status = element_in_print_set(model, spec, (ccx_int)i, &include, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        offset = result->element_ip_offset[i];
        for (point = 0; point < (size_t)result->element_ip_count[i]; ++point) {
            const double *value =
                &result->element_stress[((size_t)offset + point) * 6];
            if (write_text(file, "%10" PRId64 " %3zu%14.6E%14.6E%14.6E"
                                 "%14.6E%14.6E%14.6E\n",
                           model->elements[i].id, point + 1,
                           value[0], value[1], value[2], value[3], value[4],
                           value[5]) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 应力块失败");
    return error->code;
}

/*
 * 在 .dat 文件中写出单元积分点总应变块，按单元和积分点逐行输出。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_strain(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            const CcxStaticResult *result, FILE *file,
                            CcxError *error)
{
    size_t i;
    size_t point;
    ccx_int offset;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (write_text(file, "\n strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz)"
                         " for set %s and time %14.7E\n\n",
                   set_name, spec->step_time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        status = element_in_print_set(model, spec, (ccx_int)i, &include, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        offset = result->element_ip_offset[i];
        for (point = 0; point < (size_t)result->element_ip_count[i]; ++point) {
            const double *value =
                &result->element_strain[((size_t)offset + point) * 6];
            if (write_text(file, "%10" PRId64 " %3zu%14.6E%14.6E%14.6E"
                                 "%14.6E%14.6E%14.6E\n",
                           model->elements[i].id, point + 1,
                           value[0], value[1], value[2], value[3], value[4],
                           value[5]) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 应变块失败");
    return error->code;
}

/*
 * 写出 .dat 文件，按请求包含节点位移、节点反力、单元应变和单元应力打印块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_file(const CcxModel *model, const CcxAnalysisSpec *spec,
                          const CcxStaticResult *result, FILE *file,
                          CcxError *error)
{
    int status;

    if (spec->node_print_u || spec->node_print_rf || spec->el_print_s ||
        spec->el_print_e) {
        if (write_text(file, "\n                        S T E P       1\n\n\n"
                             "                                INCREMENT     1\n")
                == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 步长头失败");
            return error->code;
        }
    }
    if (spec->node_print_u) {
        status = write_dat_displacement(model, spec, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->node_print_rf) {
        status = write_dat_reaction(model, spec, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_e) {
        status = write_dat_strain(model, spec, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_s) {
        status = write_dat_stress(model, spec, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 写出 .sta 静力步摘要文件。
 * spec：分析请求；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_file(const CcxAnalysisSpec *spec, FILE *file,
                          CcxError *error)
{
    double time = spec->step_time;

    if (write_text(file, "SUMMARY OF JOB INFORMATION\n"
                         "  STEP      INC     ATT  ITRS     TOT TIME"
                         "     STEP TIME      INC TIME\n"
                         "     1          1     1     1%14.6E%14.6E%14.6E\n",
                   time, time, time) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .sta 文件失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出 .cvg 收敛摘要表头；线性静力无迭代记录。
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_cvg_file(FILE *file, CcxError *error)
{
    if (write_text(file, "SUMMARY OF C0NVERGENCE INFORMATION\n"
                         "  STEP   INC  ATT   ITER     CONT.   RESID."
                         "        CORR.      RESID.      CORR.\n"
                         "                              EL.    FORCE"
                         "         DISP       FLUX        TEMP.\n"
                         "                              (#)     (%%)"
                         "           (%%)        (%%)        (%%)"
                         "         (%%) \n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .cvg 文件失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 生成阶段1全部结果文件：.dat、.frd、.sta 和 .cvg。
 * model：模型；spec：分析请求；result：静力结果；output_base：不含扩展名的输出路径；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_results(const CcxModel *model, const CcxAnalysisSpec *spec,
                             const CcxStaticResult *result,
                             const char *output_base, CcxError *error)
{
    FILE *file = NULL;
    int status;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_dat_file(model, spec, result, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "dat", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".frd", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_frd_file(model, spec, result, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "frd", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".sta", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_sta_file(spec, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "sta", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".cvg", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_cvg_file(file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }
    return status;
}

/*
 * 写出模态特征值或屈曲因子表到 .dat 文件。
 * model：模型；spec：分析请求；result：特征值结果；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_eigen_file(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                const CcxEigenResult *result, FILE *file,
                                CcxError *error)
{
    ccx_int mode;

    (void)model;
    (void)spec;
    if (result->is_buckling) {
        if (write_text(file,
                       "\n                        S T E P       1\n\n\n"
                       "     B U C K L I N G   F A C T O R   O U T P U T\n\n"
                       " MODE NO       BUCKLING\n"
                       "                FACTOR\n\n") == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入屈曲输出表头失败");
            return error->code;
        }
        for (mode = 0; mode < result->mode_count; ++mode) {
            if (write_text(file, "%7" PRId64 "   %12.7E\n",
                           mode + 1, result->eigenvalues[mode]) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0, "写入屈曲因子失败");
                return error->code;
            }
        }
    } else {
        if (write_text(file,
                       "\n                        S T E P       1\n\n\n"
                       "     E I G E N V A L U E   O U T P U T\n\n"
                       " MODE NO    EIGENVALUE                       FREQUENCY\n"
                       "                                     REAL PART"
                       "            IMAGINARY PART\n"
                       "                           (RAD/TIME)      "
                       "(CYCLES/TIME     (RAD/TIME)\n\n") == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入模态输出表头失败");
            return error->code;
        }
        for (mode = 0; mode < result->mode_count; ++mode) {
            if (write_text(file,
                           "%7" PRId64 "   %12.7E   %12.7E   %12.7E"
                           "   0.0000000E+00\n",
                           mode + 1, result->eigenvalues[mode],
                           result->omegas[mode],
                           result->frequencies[mode]) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0, "写入模态特征值失败");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 写出一个模态振型的 FRD 节点位移块。
 * model：模型；result：特征值结果；mode：模态索引；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_mode_displacement(const CcxModel *model,
                                       const CcxEigenResult *result,
                                       ccx_int mode, FILE *file,
                                       CcxError *error)
{
    size_t i;
    size_t global_dof_count = (size_t)model->node_count * 6;
    const double *mode_shape =
        &result->mode_shapes[(size_t)mode * global_dof_count];

    if (write_text(file, " -4  DISP        4    1\n"
                         " -5  D1          1    2    1    0\n"
                         " -5  D2          1    2    2    0\n"
                         " -5  D3          1    2    3    0\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, mode_shape[i * 6],
                       mode_shape[i * 6 + 1], mode_shape[i * 6 + 2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入模态振型失败");
    return error->code;
}

/*
 * 生成模态或屈曲结果文件：.dat 因子表、.frd 网格与可选振型、.sta 和 .cvg。
 * model：模型；spec：分析请求；result：特征值结果；output_base：不含扩展名的输出路径；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_eigen_results(const CcxModel *model,
                                   const CcxAnalysisSpec *spec,
                                   const CcxEigenResult *result,
                                   const char *output_base, CcxError *error)
{
    FILE *file = NULL;
    int status;
    ccx_int mode;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_dat_eigen_file(model, spec, result, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "dat", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".frd", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_frd_mesh(model, file, error);
    if (status == CCX_OK && spec->node_file_u) {
        for (mode = 0; mode < result->mode_count && status == CCX_OK; ++mode) {
            status = write_frd_step_header(model, spec, file, error);
            if (status == CCX_OK) {
                status = write_frd_mode_displacement(model, result, mode,
                                                     file, error);
            }
        }
    }
    if (status == CCX_OK &&
        write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 结束标记失败");
        status = error->code;
    }
    if (status == CCX_OK) {
        status = close_output_file(file, "frd", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".sta", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_sta_file(spec, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "sta", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".cvg", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_cvg_file(file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }
    return status;
}
