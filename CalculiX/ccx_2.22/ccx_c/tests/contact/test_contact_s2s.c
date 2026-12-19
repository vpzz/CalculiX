#include "test_contact_common.h"

/* 面面接触双立方体线性压力-过盈相互作用文本。 */
static const char *const S2S_LINEAR =
    "*SURFACE INTERACTION,NAME=SI1\n"
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
    "1000000.\n";

/* 默认节点位移打印输出文本。 */
static const char *const S2S_DEFAULT_OUTPUTS =
    "*NODE PRINT,NSET=NSLAV\nU\n";

/*
 * 构造两个叠放立方体的 SURFACE TO SURFACE 面面接触输入文本。
 * buffer、size：输出缓冲区与容量；pair_extra：*CONTACT PAIR 追加选项；
 * interaction：*SURFACE INTERACTION/BEHAVIOR 文本；boundary：边界文本；
 * pre_step：*STEP 前附加关键字；step_options：*STEP 选项；increment：
 * *STATIC 数据行；loads：*CLOAD 数据（空串则省略 *CLOAD）；outputs：*END
 * STEP 前附加输出关键字。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_s2s_case(char *buffer, size_t size, const char *pair_extra,
                          const char *interaction, const char *boundary,
                          const char *pre_step, const char *step_options,
                          const char *increment, const char *loads,
                          const char *outputs)
{
    char load_block[2048];
    int length;

    if (loads != NULL && loads[0] != '\0') {
        snprintf(load_block, sizeof(load_block), "*CLOAD\n%s", loads);
    } else {
        load_block[0] = '\0';
    }
    length = snprintf(
        buffer, size,
        "%s%s%s%s"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV\n2,S1\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE%s\n"
        "SSLAV,SMAST\n"
        "%s%s"
        "*STEP%s\n*STATIC\n%s%s%s*END STEP\n",
        CT_STACK_PREFIX, CT_ELEMENTS, boundary, CT_PROPERTIES, pair_extra,
        interaction, pre_step, step_options, increment, load_block, outputs);
    return length >= 0 && (size_t)length < size;
}

/*
 * 构造含 NSET 定义和指定 *CONTACT PAIR 选项的简单面面输入文本。
 * buffer、size：输出缓冲区与容量；pair_extra：*CONTACT PAIR 追加选项；
 * extra_keywords：额外位于接触定义前的关键字文本。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_s2s_simple(char *buffer, size_t size, const char *pair_extra,
                            const char *extra_keywords)
{
    int length = snprintf(
        buffer, size,
        "%s%s%s%s%s"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV\n2,S1\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE%s\n"
        "SSLAV,SMAST\n%s"
        "*STEP\n*STATIC\n*CLOAD\nNTOP,3,-2.5\n*END STEP\n",
        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK, CT_PROPERTIES,
        extra_keywords, pair_extra, S2S_LINEAR);
    return length >= 0 && (size_t)length < size;
}

/*
 * 统计面面接触积分片面积、压力合力 z 分量、接触能总和与压力范围。
 * result：静力结果；area、force_z、energy：输出累计量；
 * pressure_min、pressure_max：输出压力最小/最大值。
 */
static void s2s_aggregate(const CcxStaticResult *result, double *area,
                          double *force_z, double *energy,
                          double *pressure_min, double *pressure_max)
{
    ccx_int i;

    *area = 0.0;
    *force_z = 0.0;
    *energy = 0.0;
    *pressure_min = 1.0e300;
    *pressure_max = -1.0e300;
    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *state = &result->contact_statuses[i];
        double a = state->slave_area;

        *area += a;
        *force_z += a * state->pressure * state->normal[2];
        *energy += state->contact_energy;
        if (state->pressure < *pressure_min) {
            *pressure_min = state->pressure;
        }
        if (state->pressure > *pressure_max) {
            *pressure_max = state->pressure;
        }
    }
}

/*
 * 检查面面接触状态全部为激活积分片记录且几何字段正确。
 * result：静力结果；count：期望积分片数；message：断言说明。
 */
static void check_s2s_patches(const CcxStaticResult *result, ccx_int count,
                              const char *message)
{
    ccx_int i;
    int ok = 1;

    CT_REQUIRE(result->contact_status_count == count, message);
    for (i = 0; i < count; ++i) {
        const CcxContactStatus *state = &result->contact_statuses[i];

        if (state->surface_to_surface != 1 ||
            state->slave_node_index != -1 ||
            state->slave_element_index != 1 ||
            state->slave_face != 1 ||
            state->slave_face_node_count != 4 ||
            state->active != 1 || !(state->slave_area > 0.0)) {
            ok = 0;
        }
    }
    CT_CHECK(ok, message);
}

/*
 * 测试 SURFACE TO SURFACE 接触对类型、ADJUST 与 *CLEARANCE 解析正反例，
 * 节点从面和二维面面接触的明确拒绝以及三维 MORTAR 类型接受。
 */
void test_contact_s2s_parser_validation(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    CT_REQUIRE(build_s2s_simple(text, sizeof(text), ",ADJUST=0.005", ""),
               "构造面面接触 ADJUST 解析输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case("ct_s2s_adjust.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(model.contact_pair_count == 1 &&
                 model.contact_pairs[0].type == 2 &&
                 model.contact_pairs[0].adjust_mode == 1 &&
                 fabs(model.contact_pairs[0].adjust_value - 0.005) < 1e-12,
             "面面接触类型与数值 ADJUST 应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    CT_REQUIRE(build_s2s_simple(text, sizeof(text), ",ADJUST=NADJ",
                                "*NSET,NSET=NADJ\n9,10,11,12\n"),
               "构造节点集 ADJUST 输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case("ct_s2s_adjust_set.inp", text, &model,
                                &spec, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(model.contact_pairs[0].adjust_mode == 2 &&
                 strcmp(model.contact_pairs[0].adjust_nset, "NADJ") == 0,
             "面面接触节点集 ADJUST 应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s%s%s%s*SURFACE,NAME=SMAST\n1,S2\n"
             "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
             "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
             "SSLAV,SMAST\n%s*STEP\n*STATIC\n*CLOAD\nNTOP,3,-2.5\n"
             "*END STEP\n",
             CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK, CT_PROPERTIES,
             S2S_LINEAR);
    expect_parse_error("ct_s2s_node_slave.inp", text, "SURFACE TO SURFACE",
                       "面面接触节点从面应明确报错");
    snprintf(text, sizeof(text),
             "%s%s%s%s*SURFACE,NAME=SMAST\n1,S2\n"
             "*SURFACE,NAME=SSLAV\n2,S1\n"
             "*CONTACT PAIR,INTERACTION=SI1,TYPE=MORTAR\nSSLAV,SMAST\n"
             "%s*STEP\n*STATIC\n*CLOAD\nNTOP,3,-2.5\n*END STEP\n",
             CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK, CT_PROPERTIES,
             S2S_LINEAR);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case("ct_s2s_mortar.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(model.contact_pair_count == 1 &&
                 model.contact_pairs[0].type == 4,
             "三维实体 TYPE=MORTAR 接触对应被正确解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    CT_REQUIRE(build_s2s_simple(text, sizeof(text), ",ADJUST=MAYBE", ""),
               "构造非法 ADJUST 输入失败");
    expect_parse_error("ct_s2s_adjust_bad.inp", text, "ADJUST",
                       "非法 ADJUST 取值应明确报错");
    CT_REQUIRE(build_s2s_case(
                   text, sizeof(text), ",ADJUST=0.005", S2S_LINEAR,
                   CT_BOUNDARY_STACK,
                   "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=0.001\n",
                   "", "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n",
                   S2S_DEFAULT_OUTPUTS),
               "构造 ADJUST 与 CLEARANCE 冲突输入失败");
    expect_parse_error("ct_s2s_adjust_clear.inp", text, "ADJUST",
                       "ADJUST 与 CLEARANCE 组合应明确报错");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n"
             "7,1,2\n8,0,2\n"
             "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,1,2\n4,1,2\n"
             "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV\n2,S1\n"
             "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
             "SSLAV,SMAST\n%s*STEP\n*STATIC\n*END STEP\n", S2S_LINEAR);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case("ct_s2s_2d.inp", text, &model, &spec,
                                &error);
    CT_CHECK(status == CCX_OK && model.contact_pair_count == 1 &&
                 model.contact_pairs[0].type == 2,
             "二维实体面面接触应正确解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试面面接触端到端求解：LINEAR/HARD/EXPONENTIAL/TABULAR、摩擦粘着与
 * 滑动、NLGEOM、ADJUST/CLEARANCE 以及接触打印/文件输出和能量统计。
 */
void test_contact_s2s_analysis(void)
{
    char text[16384];
    char path[1200];
    char interaction[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxStaticResult result;
    CcxError error;
    double area;
    double force_z;
    double energy;
    double pmin;
    double pmax;
    double reaction = 0.0;
    ccx_int i;
    int status;

    CT_REQUIRE(build_s2s_case(
                   text, sizeof(text), "", S2S_LINEAR, CT_BOUNDARY_STACK,
                   "", "", "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n",
                   "*NODE PRINT,NSET=NSLAV\nU\n"
                   "*CONTACT PRINT,TOTALS=YES\n"
                   "CDIS,CSTR,CELS,CNUM,CF,CFN,CFS\n"
                   "*CONTACT FILE\nCDIS,CSTR,CELS\n"),
               "构造面面 LINEAR 输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct_s2s_linear.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    check_s2s_patches(&result, 28, "面面 LINEAR 应产生 28 个激活积分片");
    s2s_aggregate(&result, &area, &force_z, &energy, &pmin, &pmax);
    CT_CHECK(fabs(area - 1.0) < 1e-12 && fabs(force_z - 10.0) < 1e-6 &&
                 fabs(energy - 5.0e-5) < 1e-9 &&
                 fabs(pmin - 10.0) < 1e-6 && fabs(pmax - 10.0) < 1e-6 &&
                 fabs(result.contact_statuses[0].gap + 1.0e-5) < 1e-9,
             "面面 LINEAR 面积、压力、间隙与接触能应满足解析");
    for (i = 0; i < 4; ++i) {
        reaction += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction - 10.0) < 1e-5 && result.increment_count > 1 &&
                 result.max_free_residual < 1e-6,
             "面面 LINEAR 反力平衡且多增量线搜索收敛");
    snprintf(path, sizeof(path), "%s/ct_s2s_linear_out", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s/ct_s2s_linear_out.dat", g_ct_workdir);
    CT_CHECK(file_contains(path, "relative contact displacement (slave element+face") &&
                 file_contains(path, "contact stress (slave element+face") &&
                 file_contains(path, "contact spring energy (slave element+face") &&
                 file_contains(path, "total number of contact elements") &&
                 file_contains(path, "total surface force") &&
                 file_contains(path, "total contact spring energy"),
             "面面接触 DAT 应写出面面格式接触输出块");
    snprintf(path, sizeof(path), "%s/ct_s2s_linear_out.frd", g_ct_workdir);
    CT_CHECK(file_contains(path, " -4  CONTACT     6    1") &&
                 file_contains(path, " -4  CELS        1    1") &&
                 count_frd_contact_rows(path) == 4,
             "面面接触 FRD 应写出 CONTACT/CELS 块及四个从面节点行");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const char *const laws[3] = {
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n",
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n"
            "1.e-4,10.\n",
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,0.\n10.,1.e-4\n"
        };
        static const char *const names[3] = {
            "ct_s2s_hard.inp", "ct_s2s_exponential.inp",
            "ct_s2s_tabular.inp"};
        int law_index;

        for (law_index = 0; law_index < 3; ++law_index) {
            CT_REQUIRE(build_s2s_case(
                           text, sizeof(text), "", laws[law_index],
                           CT_BOUNDARY_STACK, "", "", "0.1,1.,1e-6,0.1\n",
                           "NTOP,3,-2.5\n", S2S_DEFAULT_OUTPUTS),
                       "构造面面接触律输入失败");
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_static_result_init(&result);
            ccx_error_init(&error);
            status = run_contact_case(names[law_index], text, &model, &spec,
                                      &result, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            check_s2s_patches(&result, 28, "面面接触律应产生激活积分片");
            s2s_aggregate(&result, &area, &force_z, &energy, &pmin, &pmax);
            reaction = 0.0;
            for (i = 0; i < 4; ++i) {
                reaction += result.reactions[i * 3 + 2];
            }
            CT_CHECK(fabs(area - 1.0) < 1e-12 &&
                         fabs(force_z - 10.0) < 1e-3 &&
                         fabs(reaction - 10.0) < 1e-3 &&
                         pmax > 0.0,
                     "面面 HARD/EXPONENTIAL/TABULAR 应平衡载荷");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    {
        const char *boundary =
            "*BOUNDARY\nNBOTALL,1,3\nNTOP,1,1,0.05\n"
            "NTOP,2,2,0.\nNTOP,3,3,-0.05\n";
        const double mus[2] = {50.0, 0.05};
        int case_index;

        for (case_index = 0; case_index < 2; ++case_index) {
            int sliding = 0;

            snprintf(interaction, sizeof(interaction),
                     "%s*FRICTION\n%.3g,100000.\n", S2S_LINEAR,
                     mus[case_index]);
            CT_REQUIRE(build_s2s_case(
                           text, sizeof(text), "", interaction, boundary,
                           "", "", "", "", S2S_DEFAULT_OUTPUTS),
                       "构造面面摩擦输入失败");
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_static_result_init(&result);
            ccx_error_init(&error);
            status = run_contact_case(case_index == 0 ? "ct_s2s_stick.inp"
                                                      : "ct_s2s_slip.inp",
                                      text, &model, &spec, &result, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            check_s2s_patches(&result, 28, "面面摩擦接触应产生激活积分片");
            for (i = 0; i < result.contact_status_count; ++i) {
                const CcxContactStatus *state = &result.contact_statuses[i];

                if (state->stick == 0 && state->slip > 0.0) {
                    ++sliding;
                }
                if (case_index == 0) {
                    if (state->stick != 1 || fabs(state->slip) >= 1e-12) {
                        sliding = -1;
                    }
                } else if (!(state->pressure > 0.0) ||
                           vector_length(state->traction) >
                               mus[case_index] * state->pressure * 1.0001 +
                                   1e-6) {
                    sliding = -1;
                }
            }
            CT_CHECK(case_index == 0 ? sliding == 0 : sliding > 0,
                     "面面接触粘着/滑动状态应正确");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    CT_REQUIRE(build_s2s_case(text, sizeof(text), "", S2S_LINEAR,
                              CT_BOUNDARY_STACK, "", ",NLGEOM",
                              "0.5,1.\n", "NTOP,3,-2.5\n",
                              S2S_DEFAULT_OUTPUTS),
               "构造面面 NLGEOM 输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct_s2s_nlgeom.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    check_s2s_patches(&result, 28, "面面 NLGEOM 应产生激活积分片");
    s2s_aggregate(&result, &area, &force_z, &energy, &pmin, &pmax);
    CT_CHECK(fabs(force_z - 10.0) < 1e-4 && fabs(area - 1.0) < 1e-8 &&
                 fabs(energy - 5.0e-5) < 1e-8 &&
                 result.max_free_residual < 1e-6,
             "面面 NLGEOM 压力、面积、接触能与残差应保持");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        double *u_zero;
        CtLawSink sink;
        double *force;
        double *tangent;
        ccx_int dof_count;
        const char *clearance =
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=-0.001\n";

        CT_REQUIRE(build_s2s_case(text, sizeof(text), "", S2S_LINEAR,
                                  CT_BOUNDARY_STACK, clearance, "",
                                  "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n",
                                  S2S_DEFAULT_OUTPUTS),
                   "构造面面 CLEARANCE 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_s2s_clearance.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        for (i = 8; i < 16; ++i) {
            model.nodes[i].xyz[2] += 0.002;
        }
        memset(&workspace, 0, sizeof(workspace));
        status = ccx_contact_workspace_build(&workspace, &model, 0, 1.0,
                                             &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        dof_count = (ccx_int)model.node_count * 6;
        u_zero = (double *)calloc((size_t)dof_count, sizeof(*u_zero));
        force = (double *)calloc((size_t)dof_count, sizeof(*force));
        tangent = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                   sizeof(*tangent));
        CT_REQUIRE(u_zero != NULL && force != NULL && tangent != NULL,
                   "分配面面 CLEARANCE 工作区数组失败");
        sink.dof_count = dof_count;
        sink.force = force;
        sink.tangent = tangent;
        status = ccx_contact_assemble(&workspace, u_zero, 1,
                                      ct_law_force_sink, ct_law_entry_sink,
                                      &sink, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(workspace.pairs[0].patches[0].trial.gap + 0.001) <
                     1e-10 &&
                     fabs(workspace.pairs[0].patches[0].trial.pressure -
                          1000.0) < 1e-3,
                 "面面 CLEARANCE 应将原始间隙平移为目标间隙");
        free(u_zero);
        free(force);
        free(tangent);
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        CT_REQUIRE(build_s2s_case(text, sizeof(text), ",ADJUST=0.005",
                                  S2S_LINEAR, CT_BOUNDARY_STACK, "", "",
                                  "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n",
                                  S2S_DEFAULT_OUTPUTS),
                   "构造面面 ADJUST 端到端输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = parse_contact_case("ct_s2s_adjust_run.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        for (i = 8; i < 16; ++i) {
            model.nodes[i].xyz[2] += 0.002;
        }
        status = ccx_analyze_static(&model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        check_s2s_patches(&result, 28, "面面 ADJUST 应产生激活积分片");
        s2s_aggregate(&result, &area, &force_z, &energy, &pmin, &pmax);
        CT_CHECK(fabs(force_z - 10.0) < 1e-4 &&
                     fabs(pmax - 10.0) < 1e-3 &&
                     fabs(energy - 5.0e-5) < 1e-7,
                 "面面 ADJUST 应移除初始间隙并恢复正常接触解");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
