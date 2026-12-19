/*
 * 结果输出：四步/五步几何非线性静力结果文件源文件。
 * 依据各步元素模型变更活动状态创建输出模型，按步快照与跨步继承规则
 * 组装打印/文件请求，并写出 .dat、.frd、.sta 与 .cvg 文件。
 */

#include "output_internal.h"

/*
 * 生成四步或五步几何非线性静力结果文件：.dat 逐步写出各收敛增量结果块
 * 及累计时间标题，.frd 逐步逐增量写出结果块，.sta 与 .cvg 逐增量记录；
 * 各步分别使用预载、第二、额外步与当前分析步的打印请求并按旧程序语义
 * 继承未重新定义的前一步输出请求。
 * model：模型；spec：多步分析请求；results：各步静力结果指针数组；
 * output_base：不含扩展名的输出路径；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_geometric_multi_step_results(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *const *results, const char *output_base,
    CcxError *error)
{
    CcxModel models[5];
    CcxElement *elements[5] = {NULL, NULL, NULL, NULL, NULL};
    CcxNode *nodes[5] = {NULL, NULL, NULL, NULL, NULL};
    const CcxModel *model_ptrs[5];
    CcxAnalysisSpec specs[5];
    const CcxAnalysisSpec *spec_ptrs[5];
    const CcxElementChange *change_arrays[5];
    ccx_int change_counts[5];
    unsigned char *element_states = NULL;
    double periods[5];
    double offsets[5];
    FILE *file = NULL;
    int step_count = spec->step_count;
    size_t element_count = (size_t)model->element_count;
    int step;
    int created = 0;
    int status;

    if (model == NULL || spec == NULL || results == NULL ||
        output_base == NULL || error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "多步几何非线性结果输出参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    if (step_count < 4 || step_count > 5) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "多步几何非线性结果输出只支持四步或五步");
        return error->code;
    }
    change_arrays[0] = spec->preload_element_changes;
    change_counts[0] = spec->preload_element_change_count;
    change_arrays[1] = spec->second_element_changes;
    change_counts[1] = spec->second_element_change_count;
    change_arrays[2] = spec->nlgeom_extra_steps[0].element_changes;
    change_counts[2] = spec->nlgeom_extra_steps[0].element_change_count;
    if (step_count == 5) {
        change_arrays[3] = spec->nlgeom_extra_steps[1].element_changes;
        change_counts[3] = spec->nlgeom_extra_steps[1].element_change_count;
        change_arrays[4] = spec->element_changes;
        change_counts[4] = spec->element_change_count;
    } else {
        change_arrays[3] = spec->element_changes;
        change_counts[3] = spec->element_change_count;
    }
    status = ccx_analysis_element_change_states_multi(
        model, change_arrays, change_counts, step_count, &element_states,
        error);
    if (status != CCX_OK) {
        return status;
    }
    for (step = 0; step < step_count; ++step) {
        status = ccx_analysis_create_step_model(
            model, element_states + (size_t)step * element_count,
            &models[step], &elements[step], &nodes[step], error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        ++created;
    }
    for (step = 0; step < step_count; ++step) {
        specs[step] = *spec;
        specs[step].has_preload = 0;
        specs[step].preload_from_static = 0;
        specs[step].static_two_step = 0;
        specs[step].static_two_step_nlgeom = 0;
        specs[step].static_three_step_nlgeom = 0;
        specs[step].static_four_step_nlgeom = 0;
        specs[step].static_five_step_nlgeom = 0;
        specs[step].step_count = step + 1;
        specs[step].output_step_number = step + 1;
        specs[step].nlgeom = 1;
        specs[step].contact_print_legacy = 1;
        if (step == 0) {
            apply_print_snapshot(&specs[step], &spec->preload_print);
            specs[step].temperatures =
                (CcxTemperatureEntry *)spec->preload_temperatures;
            specs[step].temperature_count =
                spec->preload_temperature_count;
            periods[step] = spec->preload_static_time_period;
        } else if (step == 1) {
            apply_print_snapshot(&specs[step], &spec->second_print);
            specs[step].temperatures =
                (CcxTemperatureEntry *)spec->second_temperatures;
            specs[step].temperature_count =
                spec->second_temperature_count;
            periods[step] = spec->second_static_time_period;
        } else if (step < step_count - 1) {
            const CcxNlgeomStepSnapshot *snapshot =
                &spec->nlgeom_extra_steps[step - 2];

            apply_print_snapshot(&specs[step], &snapshot->print);
            specs[step].temperatures =
                (CcxTemperatureEntry *)snapshot->temperatures;
            specs[step].temperature_count = snapshot->temperature_count;
            periods[step] = snapshot->static_time_period;
        } else {
            periods[step] = spec->static_time_period;
        }
        specs[step].step_time = periods[step];
        if (step > 0) {
            inherit_two_step_file_requests(&specs[step],
                                           &specs[step - 1]);
            inherit_dat_print_requests(&specs[step], &specs[step - 1]);
        }
        model_ptrs[step] = &models[step];
        spec_ptrs[step] = &specs[step];
    }
    offsets[0] = 0.0;
    for (step = 1; step < step_count; ++step) {
        offsets[step] = offsets[step - 1] + periods[step - 1];
    }

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (step = 0; step < step_count; ++step) {
        status = write_dat_nlgeom_increments(
            &models[step], &specs[step], results[step], file,
            offsets[step], step + 1, error);
        if (status != CCX_OK) {
            break;
        }
    }
    if (status == CCX_OK) {
        status = close_output_file(file, "dat", error);
        file = NULL;
    } else {
        fclose(file);
        file = NULL;
    }
    if (status != CCX_OK) {
        goto cleanup;
    }

    status = open_output_file(output_base, ".frd", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_frd_nlgeom_multi_step_file(
        model_ptrs, spec_ptrs, results, offsets, step_count, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "frd", error);
        file = NULL;
    } else {
        fclose(file);
        file = NULL;
    }
    if (status != CCX_OK) {
        goto cleanup;
    }

    status = open_output_file(output_base, ".sta", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_sta_geometric_steps_file(offsets, results, step_count,
                                            file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "sta", error);
        file = NULL;
    } else {
        fclose(file);
        file = NULL;
    }
    if (status != CCX_OK) {
        goto cleanup;
    }

    status = open_output_file(output_base, ".cvg", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_cvg_geometric_steps_file(results, step_count, file,
                                            error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
        file = NULL;
    } else {
        fclose(file);
        file = NULL;
    }

cleanup:
    if (file != NULL) {
        fclose(file);
    }
    for (step = created - 1; step >= 0; --step) {
        ccx_analysis_destroy_step_model(&models[step], elements[step],
                                        nodes[step]);
    }
    free(element_states);
    return status;
}
