#include "test_nlgeom_common.h"

/*
 * 阶段150：多步几何非线性接触状态延续、*CHANGE SURFACE BEHAVIOR 与
 * *CHANGE FRICTION 求解、TIED→LINEAR 切换及接触+*EQUATION 测试。
 */
#define S150_MESH_PART                                                        \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"                                \
    "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"                               \
    "*NSET,NSET=NBASE\n1,2,3,4\n"                                             \
    "*NSET,NSET=NSLAV\n9,10,11,12\n"                                          \
    "*NSET,NSET=NTOP\n13,14,15,16\n"                                          \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"
#define S150_ELASTIC_PART                                                     \
    "*MATERIAL,NAME=EL\n*ELASTIC\n100000.,0.3\n"                              \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*BOUNDARY\nNBASE,1,3\n"
#define S150_CONTACT_PART                                                     \
    "*SURFACE,NAME=SMAST\n1,S2\n"                                             \
    "*SURFACE,NAME=SSLAV\n2,S1\n"                                             \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"                 \
    "SSLAV,SMAST\n"                                                           \
    "*SURFACE INTERACTION,NAME=SI1\n"
#define S150_GEOM                                                             \
    S150_MESH_PART S150_ELASTIC_PART S150_CONTACT_PART
#define S150_LINEAR_BEHAVIOR                                                   \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6\n"
#define S150_TIED_BEHAVIOR                                                     \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n1.e6\n"
#define S150_DIRECT_STEP                                                       \
    "*STEP,NLGEOM\n*STATIC,DIRECT\n0.25,1.\n"

/*
 * 解析并求解两步几何非线性接触序列，返回两步结果。
 */
static int s150_run_two_step(const char *name, const char *text,
                             CcxModel *model, CcxAnalysisSpec *spec,
                             CcxStaticResult *first, CcxStaticResult *second,
                             CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(first);
    ccx_static_result_init(second);
    status = parse_nl_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_analyze_geometric_static_two_step(
        model, spec, first, second, error);
}

/*
 * 计算接触状态中局部切向应力的最大模。
 */
static double s150_max_contact_traction(const CcxStaticResult *result)
{
    double maximum = 0.0;
    ccx_int i;

    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *status = &result->contact_statuses[i];
        double magnitude = sqrt(
            status->local_traction[0] * status->local_traction[0] +
            status->local_traction[1] * status->local_traction[1]);

        if (magnitude > maximum) {
            maximum = magnitude;
        }
    }
    return maximum;
}

/*
 * 计算接触状态中最大法向压力绝对值。
 */
static double s150_max_contact_pressure(const CcxStaticResult *result)
{
    double maximum = 0.0;
    ccx_int i;

    for (i = 0; i < result->contact_status_count; ++i) {
        double magnitude = fabs(result->contact_statuses[i].pressure);

        if (magnitude > maximum) {
            maximum = magnitude;
        }
    }
    return maximum;
}

/*
 * 统计文件中指定子串出现次数。
 */
static int s150_count_occurrences(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int count = 0;

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            ++count;
        }
    }
    fclose(file);
    return count;
}

/*
 * 检查两步 NLGEOM 接触 *CHANGE FRICTION：第 1 步不受变更影响、第 2 步
 * 摩擦系数生效使切向接触应力显著增大，且每步保存接触结果与 FRD 块。
 */
void test_stage150_change_friction_solve(void)
{
    static const char *const unchanged =
        S150_GEOM S150_LINEAR_BEHAVIOR "*FRICTION\n.001,1.e4\n"
        S150_DIRECT_STEP "*BOUNDARY\nNTOP,3,3,-.02\nNTOP,1,1,.002\n"
        "*NODE FILE,FREQUENCY=1\nU\n*CONTACT FILE\nCDISP,CSTRESS\n"
        "*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n0.25,1.\n"
        "*BOUNDARY\nNTOP,3,3,-.02\nNTOP,1,1,.004\n*END STEP\n";
    static const char *const changed =
        S150_GEOM S150_LINEAR_BEHAVIOR "*FRICTION\n.001,1.e4\n"
        S150_DIRECT_STEP "*BOUNDARY\nNTOP,3,3,-.02\nNTOP,1,1,.002\n"
        "*NODE FILE,FREQUENCY=1\nU\n*CONTACT FILE\nCDISP,CSTRESS\n"
        "*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n0.25,1.\n"
        "*BOUNDARY\nNTOP,3,3,-.02\nNTOP,1,1,.004\n"
        "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n0.5,1.e4\n"
        "*END STEP\n";
    CcxModel model_a;
    CcxModel model_b;
    CcxAnalysisSpec spec_a;
    CcxAnalysisSpec spec_b;
    CcxStaticResult first_a;
    CcxStaticResult first_b;
    CcxStaticResult second_a;
    CcxStaticResult second_b;
    CcxError error;
    char base[1024];
    char frd_path[1200];
    int status;

    status = s150_run_two_step("stage150_fric_base.inp", unchanged,
                               &model_a, &spec_a, &first_a, &second_a,
                               &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = s150_run_two_step("stage150_fric_change.inp", changed,
                               &model_b, &spec_b, &first_b, &second_b,
                               &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(first_a.contact_status_count > 0 &&
                 first_a.contact_status_count == first_b.contact_status_count,
             "接触延续两步均应保存接触状态");
    NL_CHECK(array_max_abs_difference(first_a.displacements,
                                      first_b.displacements,
                                      (size_t)model_a.node_count * 3) <
                 1.0e-12 &&
                 fabs(s150_max_contact_traction(&first_a) -
                      s150_max_contact_traction(&first_b)) < 1.0e-10,
             "第 2 步摩擦变更不得影响第 1 步位移与接触应力");
    NL_CHECK(s150_max_contact_traction(&second_b) >
                 10.0 * s150_max_contact_traction(&second_a) &&
                 s150_max_contact_traction(&second_b) > 1.0,
             "第 2 步高摩擦系数应使切向接触应力显著增大");
    NL_CHECK(fabs(model_b.interactions[0].friction_coefficient - 0.001) <
                 1e-15,
             "求解应按步副本应用摩擦变更且不修改模型原始参数");
    NL_CHECK(fabs(first_b.max_free_residual) < 1.0e-6 &&
                 fabs(second_b.max_free_residual) < 1.0e-6,
             "两步接触摩擦求解残差应收敛");
    snprintf(base, sizeof(base), "%s/stage150_fric_out", g_nl_workdir);
    status = ccx_output_write_geometric_two_step_results(
        &model_b, &spec_b, &first_b, &second_b, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    NL_CHECK(s150_count_occurrences(frd_path, " -4  CONTACT     6    1") >= 2 &&
                 s150_count_occurrences(frd_path, " -5  COPEN") >= 2,
             "两步 FRD 应分别输出接触结果块");
    ccx_static_result_free(&second_a);
    ccx_static_result_free(&first_a);
    ccx_static_result_free(&second_b);
    ccx_static_result_free(&first_b);
    ccx_analysis_spec_free(&spec_a);
    ccx_analysis_spec_free(&spec_b);
    ccx_model_free(&model_a);
    ccx_model_free(&model_b);
}

/*
 * 检查 *CHANGE SURFACE BEHAVIOR 的 TIED→LINEAR 切换：第 1 步 TIED 保持
 * 拉力接触并与单步结果一致，第 2 步 LINEAR 判据分离且压力清零。
 */
void test_stage150_change_behavior_tied_linear(void)
{
    static const char *const two_step =
        S150_GEOM S150_TIED_BEHAVIOR "*FRICTION\n.2,1.e4\n"
        S150_DIRECT_STEP "*BOUNDARY\nNTOP,1,2\nNTOP,3,3,.001\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n0.25,1.\n"
        "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI1\n"
        S150_LINEAR_BEHAVIOR "*END STEP\n";
    static const char *const single =
        S150_GEOM S150_TIED_BEHAVIOR "*FRICTION\n.2,1.e4\n"
        S150_DIRECT_STEP "*BOUNDARY\nNTOP,1,2\nNTOP,3,3,.001\n*END STEP\n";
    CcxModel model;
    CcxModel ref_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec ref_spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxStaticResult ref;
    CcxError error;
    CcxError ref_error;
    int status;
    int step1_active = 0;
    int step2_active = 0;
    ccx_int i;

    status = s150_run_two_step("stage150_behavior.inp", two_step, &model,
                               &spec, &first, &second, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = run_nl_case("stage150_behavior_single.inp", single, &ref_model,
                         &ref_spec, &ref, &ref_error);
    NL_REQUIRE(status == CCX_OK, ref_error.message);
    for (i = 0; i < first.contact_status_count; ++i) {
        if (first.contact_statuses[i].active) {
            ++step1_active;
        }
    }
    for (i = 0; i < second.contact_status_count; ++i) {
        if (second.contact_statuses[i].active) {
            ++step2_active;
        }
    }
    NL_CHECK(first.contact_status_count > 0 && step1_active > 0 &&
                 s150_max_contact_pressure(&first) > 1.0e-3,
             "第 1 步 TIED 应保持激活的拉力接触压力");
    NL_CHECK(step2_active == 0 && s150_max_contact_pressure(&second) == 0.0,
             "第 2 步 LINEAR 应分离并清零接触压力");
    NL_CHECK(array_max_abs_difference(first.displacements,
                                      ref.displacements,
                                      (size_t)model.node_count * 3) < 1.0e-9,
             "第 1 步 TIED 结果应与单步参考一致且不受后续变更影响");
    NL_CHECK(second.displacements[8 * 3 + 2] > 0.0009 &&
                 model.interactions[0].behavior_tied == 1,
             "分离后上块应随顶面位移移动且模型原始 TIED 行为保持不变");
    ccx_static_result_free(&ref);
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&ref_spec);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&ref_model);
    ccx_model_free(&model);
}

/*
 * 检查多步 NLGEOM 接触与用户 *EQUATION 共存求解且方程关系满足。
 */
void test_stage150_equation_contact_solve(void)
{
    static const char *const text =
        S150_MESH_PART S150_ELASTIC_PART
        "*EQUATION\n2\n9,3,1.,10,3,-1.\n2\n11,3,1.,12,3,-1.\n"
        S150_CONTACT_PART
        S150_LINEAR_BEHAVIOR "*FRICTION\n.2,1.e4\n"
        S150_DIRECT_STEP "*BOUNDARY\nNTOP,3,3,-.01\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n0.25,1.\n"
        "*BOUNDARY\nNTOP,3,3,-.02\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    int status;

    status = s150_run_two_step("stage150_equation_contact.inp", text,
                               &model, &spec, &first, &second, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(second.displacements[8 * 3 + 2] -
                  second.displacements[9 * 3 + 2]) < 1.0e-9 &&
                 fabs(second.displacements[10 * 3 + 2] -
                      second.displacements[11 * 3 + 2]) < 1.0e-9,
             "用户 *EQUATION 在接触多步求解中应保持成立");
    NL_CHECK(second.contact_status_count > 0 &&
                 s150_max_contact_pressure(&second) > 1.0 &&
                 fabs(second.max_free_residual) < 1.0e-6,
             "接触与方程组合两步求解应激活接触并收敛");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查接触变更序列对不支持材料、单元的明确拒绝。
 */
void test_stage150_solver_rejections(void)
{
    static const char *const plastic =
        S150_MESH_PART
        "*MATERIAL,NAME=EL\n*ELASTIC\n100000.,0.3\n*PLASTIC\n200.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nNBASE,1,3\n"
        S150_CONTACT_PART S150_LINEAR_BEHAVIOR
        "*FRICTION\n.2,1.e4\n"
        S150_DIRECT_STEP "*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n0.25,1.\n"
        "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n0.5,1.e4\n"
        "*END STEP\n";
    static const char *const c3d8i =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=SMAST\n1,S5\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n" S150_LINEAR_BEHAVIOR
        "*FRICTION\n.2,1.e4\n"
        S150_DIRECT_STEP "*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n0.25,1.\n"
        "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n0.5,1.e4\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_nl_case("stage150_plastic.inp", plastic, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "材料非线性") != NULL,
             "接触多步序列应拒绝材料非线性");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_nl_case("stage150_c3d8i.inp", c3d8i, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK &&
                 strstr(error.message, "三维线弹性实体单元") != NULL,
             "接触多步序列应拒绝 C3D8I 单元");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
