#include "test_nlgeom_common.h"
#include "contact.h"

/*
 * 阶段151：多步几何非线性接触 *MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE/ADD
 * 与温度/热膨胀多步接触求解、状态延续与输出测试。
 */
#define S151_OVERLAP_MESH                                                      \
    "*NODE,NSET=NALL\n"                                                        \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                  \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                  \
    "9,0,0,0.99\n10,1,0,0.99\n11,1,1,0.99\n12,0,1,0.99\n"                 \
    "13,0,0,1.99\n14,1,0,1.99\n15,1,1,1.99\n16,0,1,1.99\n"                 \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"                         \
    "*NSET,NSET=NBOT\n1,2,3,4\n*NSET,NSET=NTOP\n13,14,15,16\n"              \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.0\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*BOUNDARY\nNBOT,1,3\nNTOP,1,3\n"                                         \
    "*SURFACE,NAME=SMAST\n1,S2\n*SURFACE,NAME=SSLAV\n2,S1\n"                \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\nSSLAV,SMAST\n"    \
    "*SURFACE INTERACTION,NAME=SI1\n"                                         \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e7\n"
#define S151_PRINT "*NODE PRINT,NSET=NALL\nU\n"
#define S151_ADD "*MODEL CHANGE,TYPE=CONTACT PAIR,ADD\nSSLAV,SMAST\n"
#define S151_REMOVE                                                           \
    "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
#define S151_THERMAL_GRID                                                     \
    "*NODE,NSET=NALL\n"                                                        \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                  \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                  \
    "9,0,0,1.015\n10,1,0,1.015\n11,1,1,1.015\n12,0,1,1.015\n"              \
    "13,0,0,2.015\n14,1,0,2.015\n15,1,1,2.015\n16,0,1,2.015\n"             \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"                         \
    "*NSET,NSET=NBOT\n1,2,3,4\n*NSET,NSET=NTOP\n13,14,15,16\n"              \
    "*BOUNDARY\nNBOT,1,3\nNTOP,1,3\n"                                         \
    "*SURFACE,NAME=SMAST\n1,S2\n*SURFACE,NAME=SSLAV\n2,S1\n"                \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\nSSLAV,SMAST\n"    \
    "*SURFACE INTERACTION,NAME=SI1\n"                                         \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6\n"

/* 计算接触状态总法向压力合力（压力乘积分片面积之和）。 */
static double s151_contact_force(const CcxStaticResult *result)
{
    double total = 0.0;
    ccx_int i;

    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *status = &result->contact_statuses[i];
        total += status->pressure * status->slave_area;
    }
    return total;
}

/* 计算接触状态最大压力。 */
static double s151_max_pressure(const CcxStaticResult *result)
{
    double maximum = 0.0;
    ccx_int i;

    for (i = 0; i < result->contact_status_count; ++i) {
        if (result->contact_statuses[i].pressure > maximum) {
            maximum = result->contact_statuses[i].pressure;
        }
    }
    return maximum;
}

/* 解析并运行两步 NLGEOM 静力输入。 */
static int s151_run_two_step(const char *name, const char *text,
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
    return ccx_analyze_geometric_static_two_step(model, spec, first, second,
                                                  error);
}

/* 构造三步热膨胀接触输入；expansion 为 *EXPANSION 数据行文本。 */
static int s151_build_thermal(char *buffer, size_t size,
                              const char *expansion, int with_contact_change)
{
    int length = snprintf(
        buffer, size,
        "%s"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.0\n*EXPANSION\n%s\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.\n"
        "*TEMPERATURE\nNALL,1100.\n*END STEP\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n*END STEP\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n%s*END STEP\n",
        S151_THERMAL_GRID, expansion,
        with_contact_change ? S151_REMOVE : "");
    return length >= 0 && (size_t)length < size;
}

/* 检查两步 REMOVE→ADD 求解、ADD 激活间隙线性释放、CLEARANCE 与输出。 */
void test_stage151_contact_pair_remove_add_solve(void)
{
    const char *two_step = S151_OVERLAP_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n" S151_REMOVE S151_PRINT
        "*END STEP\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.\n" S151_ADD S151_PRINT
        "*END STEP\n";
    const char *clearance = S151_OVERLAP_MESH
        "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=-0.005\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n" S151_REMOVE "*END STEP\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.\n" S151_ADD "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    char base[1024];
    char dat_path[1200];
    int status;
    double expected = 1.0e7 * 0.01 / (1000.0 + 2.0e7);

    status = s151_run_two_step("stage151_remove_add.inp", two_step, &model,
                               &spec, &first, &second, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(first.contact_status_count == 0 &&
                 array_max_abs_value(first.displacements,
                                     (size_t)model.node_count * 3) < 1.0e-12,
             "第 1 步 REMOVE 后接触对不应装配、输出状态且位移为零");
    NL_CHECK(second.nl_snapshot_count == 2 &&
                 fabs(second.nl_snapshot_times[0] - 0.5) < 1e-12 &&
                 fabs(second.nl_snapshot_times[1] - 1.0) < 1e-12,
             "第 2 步 DIRECT 0.5,1. 应产生两个收敛增量快照");
    NL_CHECK(fabs(second.displacements[4 * 3 + 2] + expected) < 1.0e-4 &&
                 fabs(second.displacements[8 * 3 + 2] - expected) < 1.0e-4,
             "第 2 步 ADD 后两立方体界面位移应满足接触罚刚度串联解析解");
    NL_CHECK(fabs(second.nl_snapshots[0].displacements[8 * 3 + 2] -
                  0.5 * expected) < 2.0e-4,
             "ADD 激活步首个 0.5 增量应按步时间线性释放初始过盈");
    NL_CHECK(second.contact_status_count > 0 &&
                 fabs(s151_contact_force(&second) - 1000.0 * expected) <
                     0.05 &&
                 s151_max_pressure(&second) > 3.0,
             "第 2 步接触激活后接触压力合力应与解析解一致");
    snprintf(base, sizeof(base), "%s/stage151_two_out", g_nl_workdir);
    status = ccx_output_write_geometric_two_step_results(
        &model, &spec, &first, &second, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    NL_CHECK(file_contains(dat_path, "S T E P       1") &&
                 file_contains(dat_path, "S T E P       2") &&
                 file_contains(dat_path, "time  1.0000000E+00") &&
                 file_contains(dat_path, "time  1.5000000E+00") &&
                 file_contains(dat_path, "time  2.0000000E+00"),
             "两步 DAT 应输出两个 STEP 与累计时间 1.0/1.5/2.0");
    {
        CcxContactWorkspace workspace;
        CcxContactStateStore store;
        ccx_int pair_index;

        memset(&workspace, 0, sizeof(workspace));
        status = ccx_contact_workspace_build(&workspace, &model, 1, 1.0,
                                             &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        ccx_contact_state_store_init(&store);
        store.pair_count = (int)model.contact_pair_count + 1;
        store.pairs = (CcxContactPairState *)calloc(
            (size_t)store.pair_count, sizeof(*store.pairs));
        NL_REQUIRE(store.pairs != NULL, "分配状态存储测试数组失败");
        status = ccx_contact_workspace_import_state(&workspace, &store,
                                                     &error);
        NL_CHECK(status != CCX_OK && strstr(error.message, "数量") != NULL,
                 "接触状态接触对数量不匹配应明确报错");
        ccx_contact_state_store_free(&store);
        ccx_contact_state_store_init(&store);
        /* 验证禁用对状态捕获不保留移除前历史且输出状态计数为零。 */
        for (pair_index = 0; pair_index < workspace.pair_count;
             ++pair_index) {
            status = ccx_contact_workspace_set_pair_disabled(
                &workspace, pair_index, 1, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
        }
        status = ccx_contact_state_store_capture(&store, &workspace,
                                                  &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(store.pair_count == workspace.pair_count &&
                     store.pairs[0].slave_count == 0 &&
                     store.pairs[0].patch_count == 0,
                 "REMOVE 禁用接触对应捕获为空状态，重新 ADD 不继承旧历史");
        ccx_contact_state_store_free(&store);
        ccx_contact_workspace_free(&workspace);
    }
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = s151_run_two_step("stage151_clearance.inp", clearance, &model,
                               &spec, &first, &second, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(second.displacements[8 * 3 + 2] -
                  0.5 * expected) < 1.0e-4 &&
                 fabs(second.nl_snapshots[0].displacements[8 * 3 + 2] -
                      0.25 * expected) < 1.0e-4,
             "CLEARANCE VALUE=-0.005 应把初始有效过盈减半并使 ADD 增量释放");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查多步温度 ramp/持续、热膨胀接触解析、接触对移除及零热膨胀算例；
 * 并检查温度相关热膨胀多步接触组合的明确拒绝。
 */
void test_stage151_contact_temperature_three_step(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxStaticResult third;
    CcxError error;
    int status;
    double expansion_displacement = 0.0075;
    double contact_force = 2.5;

    NL_REQUIRE(s151_build_thermal(text, sizeof(text), "1.e-5", 1),
               "构造热膨胀三步输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    ccx_static_result_init(&third);
    status = parse_nl_case("stage151_thermal.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_geometric_static_three_step(
        &model, &spec, &first, &second, &third, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(first.nl_snapshot_count == 2 &&
                 fabs(first.nl_snapshot_times[0] - 0.5) < 1e-12 &&
                 fabs(first.displacements[4 * 3 + 2] -
                      expansion_displacement) < 2.0e-4 &&
                 fabs(first.displacements[8 * 3 + 2] +
                      expansion_displacement) < 2.0e-4,
             "第 1 步温度 ramp 至 1100 后热膨胀接触界面位移应符合解析解");
    NL_CHECK(fabs(first.nl_snapshots[0].displacements[8 * 3 + 2] + 0.005) <
                 2.0e-4 && s151_max_pressure(&first.nl_snapshots[0]) < 1e-6,
             "第 1 步 0.5 增量热膨胀尚未闭合间隙，应无接触力且位移自由膨胀");
    NL_CHECK(fabs(s151_contact_force(&first) - contact_force) < 0.1 &&
                 first.contact_status_count > 0,
             "第 1 步热膨胀接触压力合力应符合串联接触解析解");
    NL_CHECK(fabs(second.displacements[4 * 3 + 2] -
                  expansion_displacement) < 2.0e-4 &&
                 fabs(s151_contact_force(&second) - contact_force) < 0.1,
             "第 2 步未重定义温度时温度应持续并保持热膨胀接触状态");
    NL_CHECK(third.contact_status_count == 0 &&
                 fabs(third.displacements[4 * 3 + 2] - 0.01) < 2.0e-4 &&
                 fabs(third.displacements[8 * 3 + 2] + 0.01) < 2.0e-4,
             "第 3 步 REMOVE 后温度持续、接触对不输出状态且自由热膨胀");
    ccx_static_result_free(&third);
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(s151_build_thermal(text, sizeof(text), "0.", 1),
               "构造零热膨胀三步输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    ccx_static_result_init(&third);
    status = parse_nl_case("stage151_thermal_zero.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_geometric_static_three_step(
        &model, &spec, &first, &second, &third, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(array_max_abs_value(first.displacements,
                                 (size_t)model.node_count * 3) < 1.0e-10 &&
                 s151_max_pressure(&first) < 1.0e-9 &&
                 third.contact_status_count == 0 &&
                 array_max_abs_value(third.displacements,
                                     (size_t)model.node_count * 3) < 1e-10,
             "零热膨胀多步温度接触应保持零位移零接触压力且移除正常");
    ccx_static_result_free(&third);
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(s151_build_thermal(
                   text, sizeof(text), "1.e-5,0.\n2.e-5,1000.", 0),
               "构造温度相关热膨胀输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("stage151_thermal_bad.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK &&
                 strstr(error.message, "常值各向同性线弹性") != NULL,
             "多步接触温度相关热膨胀应明确拒绝");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
