#include "test_nlgeom_common.h"

/*
 * 阶段148：五步/四步几何非线性静力延续、MECHSTRAINTORESIDUAL、
 * *BOUNDARY,FIXED/OP=NEW、多步 DLOAD 压力与元素模型变更求解测试。
 */
#define S148_NODES                                                            \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,2,0,0\n10,2,1,0\n11,2,0,1\n12,2,1,1\n"                                 \
    "*NSET,NSET=LEFT\n1,4,5,8\n"                                              \
    "*NSET,NSET=MID\n2,3,6,7\n"                                               \
    "*NSET,NSET=RIGHT\n9,10,11,12\n"
#define S148_MESH                                                             \
    S148_NODES                                                                \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,6,11,12,7\n"                               \
    "*ELSET,ELSET=E2\n2\n"                                                    \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*BOUNDARY\nLEFT,1,3\n"
#define S148_PRINT "*EL PRINT,ELSET=E2\nS\n"

/*
 * 解析并求解四步或五步几何非线性静力序列。
 */
static int s148_run(const char *name, const char *text, CcxModel *model,
                    CcxAnalysisSpec *spec, CcxStaticResult results[5],
                    CcxError *error)
{
    CcxStaticResult *pointers[5];
    int step;
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    for (step = 0; step < 5; ++step) {
        ccx_static_result_init(&results[step]);
        pointers[step] = &results[step];
    }
    status = parse_nl_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_analyze_geometric_static_multi_step(
        model, spec, pointers, spec->step_count, error);
}

/*
 * 读取结果中指定单元全部积分点应力的最大绝对值。
 */
static double s148_element_max_stress(const CcxStaticResult *result,
                                      ccx_int element_index)
{
    ccx_int offset;
    int count;
    double maximum = 0.0;
    int point;
    int component;

    if (result->element_ip_count == NULL ||
        result->element_ip_count[element_index] <= 0) {
        return 0.0;
    }
    offset = result->element_ip_offset[element_index];
    count = result->element_ip_count[element_index];
    for (point = 0; point < count; ++point) {
        for (component = 0; component < 6; ++component) {
            double value = fabs(result->element_stress[
                ((size_t)offset + (size_t)point) * 6 +
                (size_t)component]);
            if (value > maximum) {
                maximum = value;
            }
        }
    }
    return maximum;
}

/*
 * 比较两个结果全部节点平移位移的最大绝对差。
 */
static double s148_max_disp_diff(const CcxStaticResult *left,
                                 const CcxStaticResult *right,
                                 ccx_int node_count)
{
    size_t i;
    double maximum = 0.0;

    for (i = 0; i < (size_t)node_count * 3; ++i) {
        double diff = fabs(left->displacements[i] - right->displacements[i]);
        if (diff > maximum) {
            maximum = diff;
        }
    }
    return maximum;
}

/*
 * 解析几何非线性 .dat，统计每个 STEP 块中指定单元 E2 的应力数据行数。
 * path：DAT 路径；steps/rows：输出各块步号与数据行数；max_blocks：容量。
 * 返回值：读取到的 STEP 块数量（超过容量时截断）。
 */
static int s148_dat_rows(const char *path, int *steps, int *rows,
                         int max_blocks)
{
    FILE *file = fopen(path, "r");
    char line[512];
    int block = -1;
    int in_stress = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        int value = 0;

        if (sscanf(line, "%*[^S]S T E P%9d", &value) == 1) {
            in_stress = 0;
            ++block;
            if (block < max_blocks) {
                steps[block] = value;
                rows[block] = 0;
            }
        } else if (strstr(line, "stresses (") != NULL) {
            in_stress = 1;
        } else if (in_stress && block >= 0 && block < max_blocks) {
            int element = 0;
            int point = 0;
            double values[6];
            if (sscanf(line, "%d %d %lf %lf %lf %lf %lf %lf", &element,
                       &point, &values[0], &values[1], &values[2],
                       &values[3], &values[4], &values[5]) == 8 &&
                element == 2) {
                ++rows[block];
            }
        }
    }
    fclose(file);
    return block + 1;
}

/*
 * 检查五步序列：DLOAD 压力持久、REMOVE、ADD=WITH STRAIN、FIXED 固定
 * 中面位移、MECHSTRAINTORESIDUAL 清零应力、OP=NEW 清除约束并再加载，
 * 以及逐步 DAT 输出包含 STEP1-5、time 1..5 与第 2 步空块。
 */
void test_stage148_five_step_mech_fixed_op(void)
{
    static const char *const text =
        S148_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\n2,1,0.5\n" S148_PRINT "*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\n2,1,1.\n*DLOAD\n1,P2,0.2\n"
        "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,ADD=WITH STRAIN\n2\n"
        "*BOUNDARY,FIXED\nMID,1,3\n"
        "*BOUNDARY\nRIGHT,1,3,0.\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,MECHSTRAINTORESIDUAL\n2\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*BOUNDARY,OP=NEW\nLEFT,1,3\n"
        "*CLOAD\n2,1,2.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult results[5];
    CcxError error;
    char base[1024];
    char dat_path[1100];
    const CcxStaticResult *result_ptrs[5];
    int steps[5] = {0};
    int rows[5] = {0};
    int status;
    int i;

    status = s148_run("stage148_five_step.inp", text, &model, &spec,
                      results, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.static_five_step_nlgeom == 1 &&
                 spec.preload_load_count == 1 &&
                 spec.second_load_count == 1 &&
                 spec.nlgeom_extra_steps[0].load_count == 1 &&
                 spec.nlgeom_extra_steps[1].load_count == 1 &&
                 model.load_count == 1 &&
                 fabs(model.loads[0].value - 2.0) < 1e-12 &&
                 model.dload_count == 1 &&
                 fabs(model.dloads[0].magnitude - 0.2) < 1e-12,
             "五步序列应继承 DLOAD 压力并保存各步集中力快照");
    NL_CHECK(results[0].element_ip_count[1] == 8 &&
                 results[1].element_ip_count[1] == 0 &&
                 results[2].element_ip_count[1] == 8 &&
                 results[3].element_ip_count[1] == 8 &&
                 results[4].element_ip_count[1] == 8,
             "五步活动单元应依次为双活动、移除单元 2、重新激活并保持");
    NL_CHECK(s148_element_max_stress(&results[0], 1) > 1.0e-3 &&
                 s148_element_max_stress(&results[1], 0) > 1.0e-3 &&
                 s148_element_max_stress(&results[2], 1) > 1.0e-3,
             "第 1/3 步活动单元应产生非零应力");
    NL_CHECK(s148_max_disp_diff(&results[1], &results[2], 12) < 1.0e-9,
             "*BOUNDARY,FIXED 应把中面固定在第 2 步末位移且位移保持");
    NL_CHECK(s148_element_max_stress(&results[3], 1) < 1.0e-8 &&
                 s148_max_disp_diff(&results[2], &results[3], 12) < 1.0e-9 &&
                 fabs(results[3].max_free_residual) < 1.0e-6,
             "MECHSTRAINTORESIDUAL 应把当前应变转为残余应变使应力近零且位移保持");
    NL_CHECK(s148_element_max_stress(&results[4], 1) > 1.0e-3 &&
                 s148_max_disp_diff(&results[3], &results[4], 12) > 1.0e-9 &&
                 fabs(results[4].max_free_residual) < 1.0e-6,
             "*BOUNDARY,OP=NEW 应清除旧约束且再加载后残余应变产生新应力");

    snprintf(base, sizeof(base), "%s/stage148_five_step", g_nl_workdir);
    for (i = 0; i < 5; ++i) {
        result_ptrs[i] = &results[i];
    }
    status = ccx_output_write_geometric_multi_step_results(
        &model, &spec, result_ptrs, base,
        &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    NL_CHECK(s148_dat_rows(dat_path, steps, rows, 5) == 5 &&
                 steps[0] == 1 && steps[4] == 5 &&
                 rows[0] == 8 && rows[1] == 0 && rows[2] == 8 &&
                 rows[3] == 8 && rows[4] == 8 &&
                 file_contains(dat_path, "time  5.0000000E+00"),
             "五步 DAT 应输出 STEP1-5、累计时间 1..5 与第 2 步空块");

    for (i = 0; i < 5; ++i) {
        ccx_static_result_free(&results[i]);
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查四步序列：应力-free ADD 激活后应力近零、DLOAD 同面覆盖、
 * 后续加载产生应力；以及所有单元移除时的无活动单元错误。
 */
void test_stage148_four_step_add_dload_rejections(void)
{
    static const char *const four =
        S148_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\n2,1,0.5\n*DLOAD\n1,P2,0.1\n" S148_PRINT "*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\n2,1,1.\n*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,ADD\n2\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*DLOAD\n1,P2,0.4\n*CLOAD\n2,1,2.\n*END STEP\n";
    static const char *const empty =
        S148_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1,2\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n*END STEP\n";
    static const char *const removed_dload =
        S148_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*DLOAD\n2,P2,0.5\n*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult results[5];
    CcxError error;
    int status;
    int i;

    status = s148_run("stage148_four_step.inp", four, &model, &spec,
                      results, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.static_four_step_nlgeom == 1 &&
                 results[0].element_ip_count[1] == 8 &&
                 results[1].element_ip_count[1] == 0 &&
                 results[2].element_ip_count[1] == 8 &&
                 results[3].element_ip_count[1] == 8,
             "四步序列应继承 NLGEOM 并正确推演元素活动状态");
    NL_CHECK(s148_element_max_stress(&results[2], 1) < 1.0e-8 &&
                 s148_max_disp_diff(&results[1], &results[2], 12) < 1.0e-9,
             "ADD 应力-free 激活应使重新激活单元应力近零且位移保持");
    NL_CHECK(s148_element_max_stress(&results[3], 1) > 1.0e-3 &&
                 s148_max_disp_diff(&results[2], &results[3], 12) > 1.0e-9 &&
                 model.dload_count == 1 &&
                 fabs(model.dloads[0].magnitude - 0.4) < 1e-12,
             "DLOAD 同面覆盖与后续加载应对应力-free 激活单元产生新应力");
    for (i = 0; i < 5; ++i) {
        ccx_static_result_free(&results[i]);
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = s148_run("stage148_empty.inp", empty, &model, &spec,
                      results, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "无活动单元") != NULL,
             "全部单元移除的分析步应明确报告无活动单元");
    for (i = 0; i < 5; ++i) {
        ccx_static_result_free(&results[i]);
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = s148_run("stage148_removed_dload.inp", removed_dload,
                      &model, &spec, results, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(s148_element_max_stress(&results[1], 0) < 1.0e-10 &&
                 s148_element_max_stress(&results[2], 0) < 1.0e-10,
             "作用于移除单元的 DLOAD 应被忽略且单元重新激活前不产生应力");
    for (i = 0; i < 5; ++i) {
        ccx_static_result_free(&results[i]);
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
