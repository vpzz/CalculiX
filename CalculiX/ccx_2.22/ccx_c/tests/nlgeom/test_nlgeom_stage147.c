#include "test_nlgeom_common.h"

/*
 * 阶段147：三步几何非线性静力延续与元素应力-free 重新激活求解测试。
 */
#define S147_NODES                                                            \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,2,0,0\n10,2,1,0\n11,2,0,1\n12,2,1,1\n"                                 \
    "*NSET,NSET=LEFT\n1,4,5,8\n"                                              \
    "*NSET,NSET=FACE1\n2,3,6,7\n"                                             \
    "*NSET,NSET=FACE2\n9,10,11,12\n"
#define S147_PROPS                                                            \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*BOUNDARY\nLEFT,1,3\n"
#define S147_ELEMENTS                                                         \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,6,11,12,7\n"                               \
    "*ELSET,ELSET=E1\n1\n*ELSET,ELSET=E2\n2\n"
#define S147_HEAD                                                             \
    S147_NODES S147_ELEMENTS S147_PROPS                                       \
    "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"                                   \
    "*CLOAD\nFACE1,1,1.\n*EL PRINT,ELSET=E2\nS\n*END STEP\n"                  \
    "*STEP\n*STATIC,DIRECT\n1.,1.\n"                                          \
    "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n*END STEP\n"
#define S147_STEP3(action, extra)                                             \
    "*STEP\n*STATIC,DIRECT\n1.,1.\n" extra                                    \
    "*MODEL CHANGE,TYPE=ELEMENT," action "\n2\n*END STEP\n"

/*
 * 解析并求解三步几何非线性静力算例。
 */
static int s147_run(const char *name, const char *text, CcxModel *model,
                    CcxAnalysisSpec *spec, CcxStaticResult *first,
                    CcxStaticResult *second, CcxStaticResult *third,
                    CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(first);
    ccx_static_result_init(second);
    ccx_static_result_init(third);
    status = parse_nl_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_analyze_geometric_static_three_step(
        model, spec, first, second, third, error);
}

/*
 * 读取三步结果中指定单元全部积分点应力的最大绝对值。
 */
static double s147_element_max_stress(const CcxStaticResult *result,
                                      ccx_int element_index)
{
    ccx_int offset = result->element_ip_offset[element_index];
    int count = result->element_ip_count[element_index];
    double maximum = 0.0;
    int point;
    int component;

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
static double s147_max_disp_diff(const CcxStaticResult *left,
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
 * 统计几何非线性 .dat 中每 STEP 块内单元 2 的应力数据行数量。
 * path：DAT 路径；steps：输出三个 STEP 块号；rows：输出每步数据行数。
 * 返回值：成功读取三个 STEP 块返回 1，否则返回 0。
 */
static int s147_dat_step_rows(const char *path, int steps[3], int rows[3])
{
    FILE *file = fopen(path, "r");
    char line[512];
    int block = -1;
    int in_stress = 0;

    if (file == NULL) {
        return 0;
    }
    steps[0] = steps[1] = steps[2] = 0;
    rows[0] = rows[1] = rows[2] = 0;
    while (fgets(line, sizeof(line), file) != NULL) {
        int value = 0;

        if (sscanf(line, "%*[^S]S T E P%9d", &value) == 1) {
            in_stress = 0;
            if (block + 1 < 3) {
                ++block;
                steps[block] = value;
            }
        } else if (strstr(line, "stresses (") != NULL) {
            in_stress = 1;
        } else if (in_stress && block >= 0 && block < 3) {
            int element = 0;
            int point = 0;
            double v1;
            double v2;
            double v3;
            double v4;
            double v5;
            double v6;

            if (sscanf(line, "%d %d %lf %lf %lf %lf %lf %lf", &element,
                       &point, &v1, &v2, &v3, &v4, &v5, &v6) == 8 &&
                element == 2) {
                ++rows[block];
            }
        }
    }
    fclose(file);
    return steps[0] == 1 && steps[1] == 2 && steps[2] == 3;
}

/*
 * 检查应力-free 重新激活：第一步加载变形、第二步移除单元 2、第三步
 * ADD=STRAINFREE 激活后单元 2 应力近零、位移保持不变且平衡满足；对照
 * ADD=WITH STRAIN 产生非零应力；第三步同时增加载荷时重新激活单元产生
 * 非零应力并满足平衡；检查三步输出 STEP 块与空块结构。
 */
void test_stage147_three_step_stress_free(void)
{
    char strain_free_text[4096];
    char with_strain_text[4096];
    char reload_text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxStaticResult third;
    CcxError error;
    char base[1024];
    char dat_path[1100];
    int steps[3] = {0};
    int rows[3] = {0};
    int status;

    snprintf(strain_free_text, sizeof(strain_free_text), "%s%s",
             S147_HEAD, S147_STEP3("ADD=STRAINFREE", ""));
    status = s147_run("stage147_stress_free.inp", strain_free_text, &model,
                      &spec, &first, &second, &third, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.static_three_step_nlgeom == 1 &&
                 spec.element_changes[0].action == CCX_ELEMENT_CHANGE_ADD,
             "第三步 ADD=STRAINFREE 应解析为应力-free 激活");
    NL_CHECK(first.element_ip_count[0] == 8 &&
                 first.element_ip_count[1] == 8 &&
                 second.element_ip_count[0] == 8 &&
                 second.element_ip_count[1] == 0 &&
                 third.element_ip_count[0] == 8 &&
                 third.element_ip_count[1] == 8,
             "三步活动单元应依次为双活动、移除单元 2、重新激活单元 2");
    NL_CHECK(s147_element_max_stress(&first, 0) > 1.0e-3 &&
                 s147_element_max_stress(&second, 0) > 1.0e-3,
             "第一/第二分析步活动单元 1 应承受非零应力");
    NL_CHECK(s147_element_max_stress(&third, 1) < 1.0e-8,
             "应力-free 激活后单元 2 应力应近零");
    NL_CHECK(s147_max_disp_diff(&second, &third, 12) < 1.0e-9,
             "第三步无载荷变化时位移应保持第二步末状态");
    NL_CHECK(fabs(third.max_free_residual) < 1.0e-6 &&
                 third.increment_count == 1,
             "应力-free 激活后平衡残差应满足并单增量收敛");
    NL_CHECK(spec.preload_load_count == 4 && spec.second_load_count == 4 &&
                 model.load_count == 4 &&
                 fabs(spec.second_loads[0].value - 1.0) < 1e-12 &&
                 fabs(model.loads[0].value - 1.0) < 1e-12,
             "三步载荷应保持持久且第二/第三步快照分别保存");

    snprintf(base, sizeof(base), "%s/stage147_three_step", g_nl_workdir);
    status = ccx_output_write_geometric_three_step_results(
        &model, &spec, &first, &second, &third, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    NL_CHECK(s147_dat_step_rows(dat_path, steps, rows) &&
                 rows[0] == 8 && rows[1] == 0 && rows[2] == 8,
             "三步 DAT 应写出 STEP1-3，第二步移除单元块为空、第一步和"
             "第三步含 8 个积分点行");

    ccx_static_result_free(&third);
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(with_strain_text, sizeof(with_strain_text), "%s%s",
             S147_HEAD, S147_STEP3("ADD=WITH STRAIN", ""));
    status = s147_run("stage147_with_strain.inp", with_strain_text, &model,
                      &spec, &first, &second, &third, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.element_changes[0].action ==
                 CCX_ELEMENT_CHANGE_ADD_WITH_STRAIN &&
                 s147_element_max_stress(&third, 1) > 1.0e-3,
             "ADD=WITH STRAIN 对照重新激活后单元 2 应产生非零应力");
    NL_CHECK(fabs(third.max_free_residual) < 1.0e-6 &&
                 third.increment_count == 1,
             "带应变重新激活后应单增量收敛并满足平衡");
    ccx_static_result_free(&third);
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(reload_text, sizeof(reload_text), "%s%s", S147_HEAD,
             S147_STEP3("ADD=STRAINFREE",
                        "*CLOAD\nFACE1,1,2.\n"));
    status = s147_run("stage147_reload.inp", reload_text, &model, &spec,
                      &first, &second, &third, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(s147_element_max_stress(&third, 1) > 1.0e-3,
             "应力-free 激活后继续加载应对重新激活单元产生非零应力");
    NL_CHECK(fabs(third.max_free_residual) < 1.0e-6 &&
                 s147_max_disp_diff(&second, &third, 12) > 1.0e-9,
             "激活后加载应改变位移并满足平衡残差");
    NL_CHECK(spec.second_load_count == 4 &&
                 fabs(spec.second_loads[0].value - 1.0) < 1e-12 &&
                 model.load_count == 4 &&
                 fabs(model.loads[0].value - 2.0) < 1e-12,
             "第三步载荷变化应保留第二步基线值 1 并更新目标值 2");
    ccx_static_result_free(&third);
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查三步几何非线性序列状态与支持范围拒绝：材料非线性、温度与
 * 非三维实体仍明确拒绝，三步应力-free 求解参数错误返回非零。
 */
void test_stage147_three_step_rejections(void)
{
    static const char *const plastic =
        S147_NODES S147_ELEMENTS
        "*MATERIAL,NAME=PL\n*ELASTIC\n1000.,0.3\n*PLASTIC\n10.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=PL\n"
        "*BOUNDARY\nLEFT,1,3\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n*CLOAD\nFACE1,1,1.\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*MODEL CHANGE,TYPE=ELEMENT,ADD=STRAINFREE\n2\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxStaticResult third;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("stage147_plastic.inp", plastic, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "材料非线性") != NULL,
             "三步应力-free 模型变更应与材料非线性明确拒绝");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    ccx_static_result_init(&third);
    status = ccx_analyze_geometric_static_three_step(NULL, NULL, &first,
                                                     &second, &third,
                                                     &error);
    NL_CHECK(status != CCX_OK && error.code != CCX_OK,
             "三步求解空参数应返回明确错误");
    ccx_static_result_free(&third);
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
}
