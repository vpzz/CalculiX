#include "analysis.h"
#include "dynamics.h"
#include "input.h"
#include "model.h"
#include "output.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 打印阶段1命令行用法。
 * program：程序名称。
 */
static void print_usage(const char *program)
{
    fprintf(stderr,
            "用法：%s [--output-dir 输出目录] 输入文件或作业名\n"
            "示例：%s --output-dir build/out truss\n"
            "输入参数不带 .inp 后缀时会自动补全；结果写到当前目录或指定输出目录。\n",
            program, program);
}

/*
 * 判断字符串是否以 .inp 结尾，比较不区分大小写。
 * text：待检查字符串。
 * 返回值：以 .inp 结尾返回 1，否则返回 0。
 */
static int has_inp_suffix(const char *text)
{
    size_t length = strlen(text);

    if (length < 4) {
        return 0;
    }
    return text[length - 4] == '.' &&
           (text[length - 3] == 'i' || text[length - 3] == 'I') &&
           (text[length - 2] == 'n' || text[length - 2] == 'N') &&
           (text[length - 1] == 'p' || text[length - 1] == 'P');
}

/*
 * 生成输入文件路径，必要时补上 .inp 扩展名。
 * argument：命令行输入；path：输出动态路径地址；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int build_input_path(const char *argument, char **path, CcxError *error)
{
    size_t length;

    if (has_inp_suffix(argument)) {
        length = strlen(argument) + 1;
        *path = (char *)malloc(length);
        if (*path != NULL) {
            snprintf(*path, length, "%s", argument);
        }
    } else {
        length = strlen(argument) + 5;
        *path = (char *)malloc(length);
        if (*path != NULL) {
            snprintf(*path, length, "%s.inp", argument);
        }
    }
    if (*path == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配输入路径失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 从输入路径提取作业名并拼出不含扩展名的结果输出路径。
 * input_path：输入文件路径；output_dir：输出目录，允许为 NULL；
 * output_base：输出动态路径地址；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int build_output_base(const char *input_path, const char *output_dir,
                             char **output_base, CcxError *error)
{
    const char *slash = strrchr(input_path, '/');
    const char *name = (slash == NULL) ? input_path : slash + 1;
    const char *dot = strrchr(name, '.');
    size_t stem_length = (dot == NULL) ? strlen(name) : (size_t)(dot - name);
    size_t dir_length;
    size_t total_length;

    if (stem_length == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "无法从输入路径得到作业名");
        return error->code;
    }
    if (output_dir == NULL) {
        total_length = stem_length + 1;
        *output_base = (char *)malloc(total_length);
        if (*output_base != NULL) {
            memcpy(*output_base, name, stem_length);
            (*output_base)[stem_length] = '\0';
        }
    } else {
        dir_length = strlen(output_dir);
        total_length = dir_length + 1 + stem_length + 1;
        *output_base = (char *)malloc(total_length);
        if (*output_base != NULL) {
            snprintf(*output_base, total_length, "%s/%.*s", output_dir,
                     (int)stem_length, name);
        }
    }
    if (*output_base == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配输出路径失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 阶段1命令行入口：解析输入、执行线性静力分析并写出结果文件。
 * argc：命令行参数个数；argv：命令行参数数组。
 * 返回值：分析成功返回 0，参数或计算失败返回非零错误码。
 */
int main(int argc, char *argv[])
{
    const char *input_argument = NULL;
    const char *output_dir = NULL;
    char *input_path = NULL;
    char *output_base = NULL;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult second_result;
    CcxStaticResult third_result;
    CcxStaticResult fourth_result;
    CcxStaticResult fifth_result;
    CcxEigenResult eigen_result;
    CcxSteadyStateResult steady_result;
    CcxHeatResult heat_result;
    CcxCoupledResult coupled_result;
    CcxCoupledSteadyResult coupled_steady_result;
    CcxError error;
    int status;
    int i;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_static_result_init(&second_result);
    ccx_static_result_init(&third_result);
    ccx_static_result_init(&fourth_result);
    ccx_static_result_init(&fifth_result);
    ccx_eigen_result_init(&eigen_result);
    ccx_steady_state_result_init(&steady_result);
    ccx_heat_result_init(&heat_result);
    ccx_coupled_result_init(&coupled_result);
    ccx_coupled_steady_result_init(&coupled_steady_result);

    for (i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        }
        if (strcmp(argv[i], "-o") == 0 ||
            strcmp(argv[i], "--output-dir") == 0) {
            if (i + 1 >= argc) {
                fprintf(stderr, "%s: 缺少输出目录参数\n", argv[0]);
                print_usage(argv[0]);
                return 1;
            }
            output_dir = argv[++i];
        } else if (strncmp(argv[i], "--output-dir=", 13) == 0) {
            output_dir = argv[i] + 13;
        } else if (input_argument == NULL) {
            input_argument = argv[i];
        } else {
            fprintf(stderr, "%s: 输入参数过多\n", argv[0]);
            print_usage(argv[0]);
            return 1;
        }
    }
    if (input_argument == NULL) {
        print_usage(argv[0]);
        return 1;
    }
    status = build_input_path(input_argument, &input_path, &error);
    if (status != CCX_OK) {
        goto failed;
    }
    status = build_output_base(input_path, output_dir, &output_base, &error);
    if (status != CCX_OK) {
        goto failed;
    }
    status = ccx_input_parse_file(input_path, &model, &spec, &error);
    if (status != CCX_OK) {
        goto failed;
    }
    if (spec.has_coupled && spec.coupled_steady_state) {
        status = ccx_analyze_coupled_steady(
            &model, &spec, &coupled_steady_result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_coupled_steady_results(
            &model, &spec, &coupled_steady_result, output_base, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，稳态耦合温度-位移增量 %" PRId64 "\n",
               model.node_count, model.element_count, model.material_count,
               coupled_steady_result.increment_count);
    } else if (spec.has_coupled) {
        status = ccx_analyze_coupled(&model, &spec, &coupled_result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_coupled_results(
            &model, &spec, &coupled_result, output_base, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，耦合温度-位移增量 %" PRId64 "\n",
               model.node_count, model.element_count, model.material_count,
               coupled_result.increment_count);
    } else if (spec.has_heat) {
        status = ccx_analyze_heat(&model, &spec, &heat_result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_heat_results(&model, &spec, &heat_result,
                                               output_base, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，稳态热传导自由方程 %" PRId64 "\n",
               model.node_count, model.element_count, model.material_count,
               heat_result.free_dof_count);
    } else if (spec.static_four_step_nlgeom ||
               spec.static_five_step_nlgeom) {
        CcxStaticResult *all_results[5] = {
            &result, &second_result, &third_result, &fourth_result,
            &fifth_result
        };
        const CcxStaticResult *const_results[5] = {
            &result, &second_result, &third_result, &fourth_result,
            &fifth_result
        };
        int step_count = spec.step_count;
        int step_index;

        status = ccx_analyze_geometric_static_multi_step(
            &model, &spec, all_results, step_count, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_geometric_multi_step_results(
            &model, &spec, const_results, output_base, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，%d 步几何非线性静力增量",
               model.node_count, model.element_count, model.material_count,
               step_count);
        for (step_index = 0; step_index < step_count; ++step_index) {
            printf("%s%" PRId64, (step_index == 0) ? " " : "/",
                   all_results[step_index]->increment_count);
        }
        printf("\n");
    } else if (spec.static_three_step_nlgeom) {
        status = ccx_analyze_geometric_static_three_step(
            &model, &spec, &result, &second_result, &third_result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_geometric_three_step_results(
            &model, &spec, &result, &second_result, &third_result,
            output_base, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，三步几何非线性静力增量 %" PRId64 "/%" PRId64 "/%" PRId64
               "\n",
               model.node_count, model.element_count, model.material_count,
               result.increment_count, second_result.increment_count,
               third_result.increment_count);
    } else if (spec.static_two_step_nlgeom) {
        status = ccx_analyze_geometric_static_two_step(
            &model, &spec, &result, &second_result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_geometric_two_step_results(
            &model, &spec, &result, &second_result, output_base, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，两步几何非线性静力增量 %" PRId64 "/%" PRId64 "\n",
               model.node_count, model.element_count, model.material_count,
               result.increment_count, second_result.increment_count);
    } else if (spec.static_two_step) {
        status = ccx_analyze_static_two_step(&model, &spec, &result,
                                             &second_result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_two_static_results(
            &model, &spec, &result, &second_result, output_base, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，两步线性静力自由方程 %" PRId64 "/%" PRId64 "\n",
               model.node_count, model.element_count, model.material_count,
               result.free_dof_count, second_result.free_dof_count);
    } else if (spec.has_steady_state) {
        status = ccx_analyze_steady_state(&model, &spec, &steady_result,
                                          &eigen_result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_steady_state_results(
            &model, &spec, &steady_result, &eigen_result, output_base,
            &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，稳态频响频率点 %" PRId64 "，模态 %" PRId64 "\n",
               model.node_count, model.element_count, model.material_count,
               steady_result.frequency_count, eigen_result.mode_count);
    } else if (spec.has_modal_dynamic) {
        status = ccx_analyze_modal_dynamic(&model, &spec, &result,
                                           &eigen_result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_modal_dynamic_results(
            &model, &spec, &result, &eigen_result, output_base, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，模态动力模态 %" PRId64 "，增量 %" PRId64 "\n",
               model.node_count, model.element_count, model.material_count,
               eigen_result.mode_count, result.dynamic_increment_count);
    } else if (spec.has_static) {
        status = ccx_analyze_static(&model, &spec, &result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_results(&model, &spec, &result, output_base,
                                          &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，自由方程 %" PRId64 "\n",
               model.node_count, model.element_count, model.material_count,
               result.free_dof_count);
    } else if (spec.static_explicit_two_step) {
        status = ccx_analyze_static_explicit_two_step(
            &model, &spec, &result, &second_result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_static_explicit_results(
            &model, &spec, &result, &second_result, output_base, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，静力预载+显式动力增量 %" PRId64 "/%" PRId64 "\n",
               model.node_count, model.element_count, model.material_count,
               result.increment_count,
               second_result.dynamic_increment_count);
    } else if (spec.has_dynamic) {
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_results(&model, &spec, &result, output_base,
                                          &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，自由方程 %" PRId64 "，%s动力学增量 %" PRId64 "\n",
               model.node_count, model.element_count, model.material_count,
               result.free_dof_count,
               result.is_explicit ? "显式" : "隐式",
               result.dynamic_increment_count);
    } else {
        status = ccx_analyze_eigen(&model, &spec, &eigen_result, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        status = ccx_output_write_eigen_results(&model, &spec, &eigen_result,
                                                output_base, &error);
        if (status != CCX_OK) {
            goto failed;
        }
        printf("ccx_c: 节点 %" PRId64 "，单元 %" PRId64 "，材料 %" PRId64
               "，自由方程 %" PRId64 "，输出 %" PRId64 " 个%s\n",
               model.node_count, model.element_count, model.material_count,
               eigen_result.free_dof_count, eigen_result.mode_count,
               eigen_result.is_buckling ? "屈曲因子" : "模态");
    }
    printf("ccx_c: 已写出 %s.dat、%s.frd、%s.sta、%s.cvg\n",
           output_base, output_base, output_base, output_base);
    free(output_base);
    free(input_path);
    ccx_steady_state_result_free(&steady_result);
    ccx_heat_result_free(&heat_result);
    ccx_coupled_result_free(&coupled_result);
    ccx_coupled_steady_result_free(&coupled_steady_result);
    ccx_eigen_result_free(&eigen_result);
    ccx_static_result_free(&third_result);
    ccx_static_result_free(&fourth_result);
    ccx_static_result_free(&fifth_result);
    ccx_static_result_free(&second_result);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return 0;

failed:
    if (input_path != NULL) {
        fprintf(stderr, "%s: 输入文件 %s", argv[0], input_path);
    } else {
        fprintf(stderr, "%s: 参数错误", argv[0]);
    }
    if (error.code != CCX_OK) {
        if (error.line != 0) {
            fprintf(stderr, "，第 %zu 行：%s\n", error.line, error.message);
        } else {
            fprintf(stderr, "：%s\n", error.message);
        }
    } else {
        fprintf(stderr, "\n");
    }
    free(output_base);
    free(input_path);
    ccx_steady_state_result_free(&steady_result);
    ccx_heat_result_free(&heat_result);
    ccx_coupled_result_free(&coupled_result);
    ccx_coupled_steady_result_free(&coupled_steady_result);
    ccx_eigen_result_free(&eigen_result);
    ccx_static_result_free(&third_result);
    ccx_static_result_free(&fourth_result);
    ccx_static_result_free(&fifth_result);
    ccx_static_result_free(&second_result);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return (error.code != CCX_OK) ? error.code : 1;
}
