#include "test_nlgeom_common.h"

/*
 * 阶段136：NLGEOM 有限转动刚性体 *RIGID BODY 解析、运动学、求解与拒绝测试。
 */

/* 用 Rodrigues 公式独立计算测试用有限转动矩阵，不调用被测实现。 */
static void stage136_rotation(const double w[3], double R[3][3])
{
    double theta = sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    double c = cos(theta);
    double s = sin(theta);
    double v = 1.0 - c;
    double x;
    double y;
    double z;
    int i;
    int j;

    if (theta < 1.0e-12) {
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                R[i][j] = (i == j) ? 1.0 : 0.0;
            }
        }
        R[0][1] = -w[2];
        R[0][2] = w[1];
        R[1][0] = w[2];
        R[1][2] = -w[0];
        R[2][0] = -w[1];
        R[2][1] = w[0];
        return;
    }
    x = w[0] / theta;
    y = w[1] / theta;
    z = w[2] / theta;
    R[0][0] = c + x * x * v;
    R[0][1] = x * y * v - z * s;
    R[0][2] = x * z * v + y * s;
    R[1][0] = y * x * v + z * s;
    R[1][1] = c + y * y * v;
    R[1][2] = y * z * v - x * s;
    R[2][0] = z * x * v - y * s;
    R[2][1] = z * y * v + x * s;
    R[2][2] = c + z * z * v;
}

/* 构造含额外 REF/ROT 节点的单 C3D8 立方体输入文本。 */
static int stage136_build_cube(char *buffer, size_t size,
                               const char *rigid_line, const char *step_text)
{
    int n = snprintf(
        buffer, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0.5,0.5,0.5\n10,0,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "%s\n%s",
        rigid_line, step_text);
    return n > 0 && (size_t)n < size;
}

/* 构造 4 单元 C3D8 悬臂梁与端面刚性体输入文本。 */
static int stage136_build_cantilever(char *buffer, size_t size,
                                     const char *step_keyword,
                                     const char *step_data)
{
    int n = snprintf(
        buffer, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"
        "13,0,0,3\n14,1,0,3\n15,1,1,3\n16,0,1,3\n"
        "17,0,0,4\n18,1,0,4\n19,1,1,4\n20,0,1,4\n"
        "21,0.5,0.5,4\n22,0,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n"
        "2,5,6,7,8,9,10,11,12\n"
        "3,9,10,11,12,13,14,15,16\n"
        "4,13,14,15,16,17,18,19,20\n"
        "*NSET,NSET=TOP\n17,18,19,20\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*RIGID BODY,NSET=TOP,REF NODE=21,ROT NODE=22\n"
        "*BOUNDARY\nBOT,1,3\n"
        "%s\n*STATIC\n%s\n*END STEP\n",
        step_keyword, step_data);
    return n > 0 && (size_t)n < size;
}

/* 检查解析失败文本的错误信息包含指定关键字。 */
static void stage136_expect_parse_failure(const char *name,
                                          const char *label,
                                          const char *text,
                                          const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case(name, text, &model, &spec, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, needle) != NULL,
             label);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 验证纯刚体有限转动位移场、距离保持和零应力。 */
static void stage136_check_rigid_cube(const char *name,
                                      const char *rigid_line,
                                      const double w[3],
                                      const double u_ref[3])
{
    char text[4096];
    char step[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double R[3][3];
    double center[3] = {0.5, 0.5, 0.5};
    double max_node_error = 0.0;
    double max_master_error = 0.0;
    int status;
    int i;
    int j;
    int m;

    snprintf(step, sizeof(step),
             "*STEP,NLGEOM\n*STATIC\n*BOUNDARY\n"
             "9,1,1,%.17g\n9,2,2,%.17g\n9,3,3,%.17g\n"
             "10,1,1,%.17g\n10,2,2,%.17g\n10,3,3,%.17g\n"
             "*END STEP\n",
             u_ref[0], u_ref[1], u_ref[2], w[0], w[1], w[2]);
    NL_REQUIRE(stage136_build_cube(text, sizeof(text), rigid_line, step),
               "构造纯刚体输入失败");
    status = run_nl_case(name, text, &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(model.rigid_body_count == 1 && model.equation_count == 24,
             "三维实体刚性体应生成 3*8 个方程");
    NL_CHECK(result.is_nonlinear == 1 && result.max_free_residual < 1.0e-8,
             "纯刚体转动求解应静止收敛");
    stage136_rotation(w, R);
    for (i = 0; i < 8; ++i) {
        ccx_int node = ccx_model_find_node(&model, i + 1);
        double r[3];

        for (j = 0; j < 3; ++j) {
            r[j] = model.nodes[node].xyz[j] - center[j];
        }
        for (j = 0; j < 3; ++j) {
            double expected = u_ref[j];
            for (m = 0; m < 3; ++m) {
                expected += (R[j][m] - ((j == m) ? 1.0 : 0.0)) * r[m];
            }
            if (fabs(result.displacements[node * 3 + j] - expected) >
                max_node_error) {
                max_node_error =
                    fabs(result.displacements[node * 3 + j] - expected);
            }
        }
    }
    NL_CHECK(max_node_error < 1.0e-12,
             "从节点位移应精确满足 u_ref+(R(w)-I)r");
    {
        ccx_int ref = ccx_model_find_node(&model, 9);
        ccx_int rot = ccx_model_find_node(&model, 10);
        ccx_int n1 = ccx_model_find_node(&model, 1);
        ccx_int n7 = ccx_model_find_node(&model, 7);
        double d0[3];
        double len0 = 0.0;
        double len1 = 0.0;
        double max_stress = 0.0;
        int all_finite = 1;
        size_t stress_count;
        size_t s;

        for (j = 0; j < 3; ++j) {
            double ref_error =
                fabs(result.displacements[ref * 3 + j] - u_ref[j]);
            double rot_error =
                fabs(result.displacements[rot * 3 + j] - w[j]);

            if (ref_error > max_master_error) {
                max_master_error = ref_error;
            }
            if (rot_error > max_master_error) {
                max_master_error = rot_error;
            }
            d0[j] = model.nodes[n1].xyz[j];
        }
        NL_CHECK(max_master_error < 1.0e-12,
                 "REF 平移与 ROT 有限转动向量应保持一致");
        for (j = 0; j < 3; ++j) {
            double x0 = model.nodes[n1].xyz[j] +
                        result.displacements[n1 * 3 + j];
            double x1 = model.nodes[n7].xyz[j] +
                        result.displacements[n7 * 3 + j];
            len0 += (model.nodes[n7].xyz[j] - d0[j]) *
                    (model.nodes[n7].xyz[j] - d0[j]);
            len1 += (x1 - x0) * (x1 - x0);
        }
        NL_CHECK(fabs(len1 - len0) < 1.0e-10,
                 "刚体有限转动应保持节点距离");
        stress_count = (size_t)result.element_ip_offset[model.element_count] * 6;
        for (s = 0; s < stress_count; ++s) {
            double value = result.element_stress[s];
            if (!isfinite(value)) {
                all_finite = 0;
            }
            if (fabs(value) > max_stress) {
                max_stress = fabs(value);
            }
        }
        NL_CHECK(all_finite && stress_count > 0 && max_stress < 1.0e-6,
                 "纯刚体有限转动应无变形且应力近零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 NSET/ELSET 在 NLGEOM 下的 90 度与任意轴有限转动运动学。 */
void test_stage136_nlgeom_rigid_kinematics(void)
{
    const double w90[3] = {0.0, 0.0, CCX_NL_PI / 2.0};
    const double u90[3] = {-1.0, 0.0, 0.0};
    const double wany[3] = {0.05, -0.1, 0.3};
    const double uany[3] = {0.1, -0.2, 0.3};

    stage136_check_rigid_cube("stage136_rb_nset.inp",
                              "*RIGID BODY,NSET=NALL,REF NODE=9,ROT NODE=10",
                              w90, u90);
    stage136_check_rigid_cube("stage136_rb_elset.inp",
                              "*RIGID BODY,ELSET=EALL,REF NODE=9,ROT NODE=10",
                              wany, uany);
}

/* 检查 C3D8 悬臂端面刚性体的有限转动求解、应力与广义反力输出。 */
void test_stage136_nlgeom_rigid_solve(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int ref;
    ccx_int rot;
    ccx_int top[4];
    double theta = 0.1;
    double u_ref[3];
    double R[3][3];
    double torque = 0.0;
    double sum_ref[3] = {0.0, 0.0, 0.0};
    double max_stress = 0.0;
    double max_top_error = 0.0;
    double max_ref_error = 0.0;
    int all_finite = 1;
    int status;
    int i;
    int j;
    size_t s;
    size_t stress_count;

    NL_REQUIRE(stage136_build_cantilever(
                   text, sizeof(text), "*STEP,NLGEOM",
                   "*BOUNDARY\n22,3,3,0.1\n"),
               "构造刚性端面悬臂输入失败");
    status = run_nl_case("stage136_cant_rot.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.max_free_residual < 1.0e-8,
             "端面刚性体大转动悬臂应收敛");
    ref = ccx_model_find_node(&model, 21);
    rot = ccx_model_find_node(&model, 22);
    for (i = 0; i < 4; ++i) {
        top[i] = ccx_model_find_node(&model, 17 + i);
    }
    NL_CHECK(fabs(result.displacements[rot * 3 + 2] - theta) < 1.0e-12,
             "ROT 节点 z 自由度应等于 prescribed 转角");
    for (j = 0; j < 3; ++j) {
        u_ref[j] = result.displacements[ref * 3 + j];
    }
    {
        double w[3] = {0.0, 0.0, theta};
        stage136_rotation(w, R);
    }
    for (i = 0; i < 4; ++i) {
        ccx_int node = top[i];
        double r[3];
        double d[3];
        int m;

        for (j = 0; j < 3; ++j) {
            r[j] = model.nodes[node].xyz[j] - model.nodes[ref].xyz[j];
        }
        d[0] = -sin(theta) * r[0] - cos(theta) * r[1];
        d[1] = cos(theta) * r[0] - sin(theta) * r[1];
        d[2] = 0.0;
        for (j = 0; j < 3; ++j) {
            double expected = u_ref[j];
            double force = result.internal_forces[node * 3 + j];

            for (m = 0; m < 3; ++m) {
                expected += (R[j][m] - ((j == m) ? 1.0 : 0.0)) * r[m];
            }
            if (fabs(result.displacements[node * 3 + j] - expected) >
                max_top_error) {
                max_top_error =
                    fabs(result.displacements[node * 3 + j] - expected);
            }
            sum_ref[j] += force;
            torque += force * d[j];
        }
    }
    NL_CHECK(max_top_error < 1.0e-10,
             "端面从节点应满足有限转动约束");
    for (j = 0; j < 3; ++j) {
        double error =
            fabs(result.internal_forces[ref * 3 + j] - sum_ref[j]);
        if (error > max_ref_error) {
            max_ref_error = error;
        }
    }
    NL_CHECK(max_ref_error < 1.0e-6,
             "REF 节点广义力应等于从节点同向内力之和");
    NL_CHECK(fabs(result.internal_forces[rot * 3 + 2] - torque) <
                 1.0e-6 * fmax(1.0, fabs(torque)) &&
                 fabs(result.internal_forces[rot * 3 + 2]) > 1.0 &&
                 isfinite(result.internal_forces[rot * 3 + 2]),
             "ROT 节点广义力矩应等于从节点内力与转动切线的乘积之和");
    stress_count = (size_t)result.element_ip_offset[model.element_count] * 6;
    for (s = 0; s < stress_count; ++s) {
        double value = result.element_stress[s];
        if (!isfinite(value)) {
            all_finite = 0;
        }
        if (fabs(value) > max_stress) {
            max_stress = fabs(value);
        }
    }
    NL_CHECK(all_finite && max_stress > 1.0,
             "刚性端面悬臂应产生有限且非零的应力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查小载荷下 NLGEOM 与线性静力刚性体位移场一致（小转动极限）。 */
void test_stage136_nlgeom_rigid_small_rotation(void)
{
    char text_lin[4096];
    char text_nl[4096];
    CcxModel model_lin;
    CcxModel model_nl;
    CcxAnalysisSpec spec_lin;
    CcxAnalysisSpec spec_nl;
    CcxStaticResult result_lin;
    CcxStaticResult result_nl;
    CcxError error;
    double max_diff = 0.0;
    double max_disp = 0.0;
    size_t count;
    size_t i;
    int status;
    const char *load = "*CLOAD\n22,3,0.01\n";

    NL_REQUIRE(stage136_build_cantilever(
                   text_lin, sizeof(text_lin), "*STEP", load),
               "构造线性小转动悬臂输入失败");
    NL_REQUIRE(stage136_build_cantilever(
                   text_nl, sizeof(text_nl), "*STEP,NLGEOM", load),
               "构造非线性小转动悬臂输入失败");
    status = run_nl_case("stage136_cant_small_lin.inp", text_lin,
                         &model_lin, &spec_lin, &result_lin, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = run_nl_case("stage136_cant_small_nl.inp", text_nl,
                         &model_nl, &spec_nl, &result_nl, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(model_lin.node_count == model_nl.node_count &&
                 model_lin.element_count == model_nl.element_count,
             "小转动对比模型应一致");
    count = (size_t)model_nl.node_count * 3;
    for (i = 0; i < count; ++i) {
        double diff = fabs(result_nl.displacements[i] -
                           result_lin.displacements[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
        if (fabs(result_lin.displacements[i]) > max_disp) {
            max_disp = fabs(result_lin.displacements[i]);
        }
    }
    NL_CHECK(max_disp > 1.0e-8 && max_diff < 1.0e-9,
             "小转动 NLGEOM 应与既有线性刚性体位移一致");
    ccx_static_result_free(&result_nl);
    ccx_static_result_free(&result_lin);
    ccx_analysis_spec_free(&spec_nl);
    ccx_analysis_spec_free(&spec_lin);
    ccx_model_free(&model_nl);
    ccx_model_free(&model_lin);
}

/* 解析合法 NLGEOM 刚性体输入后按 kind 修改请求，检查组合拒绝。 */
static void stage136_check_mutation(const char *label, int kind)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    const double raw[6] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    int status;

    NL_REQUIRE(stage136_build_cube(
                   text, sizeof(text),
                   "*RIGID BODY,NSET=NALL,REF NODE=9,ROT NODE=10",
                   "*STEP,NLGEOM\n*STATIC\n*END STEP\n"),
               "构造刚性体校验输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case("stage136_mutate.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    if (kind == 1) {
        spec.has_static = 0;
        spec.has_frequency = 1;
    } else if (kind == 2) {
        spec.has_static = 0;
        spec.has_buckle = 1;
    } else if (kind == 3) {
        spec.has_static = 0;
        spec.has_dynamic = 1;
    } else if (kind == 4) {
        spec.has_static = 0;
        spec.has_modal_dynamic = 1;
    } else if (kind == 5) {
        spec.has_static = 0;
        spec.has_steady_state = 1;
    } else if (kind == 6) {
        spec.has_visco = 1;
    } else if (kind == 7) {
        spec.step_count = 2;
    } else if (kind == 8) {
        spec.has_preload = 1;
    } else if (kind == 9) {
        spec.perturbation = 1;
    } else if (kind == 10) {
        spec.dynamic_explicit = 1;
    } else if (kind == 11) {
        model.contact_pair_count = 1;
    } else if (kind == 12) {
        model.tie_count = 1;
    } else if (kind == 13) {
        model.pretension.defined = 1;
    } else if (kind == 14) {
        model.coupling_definition_count = 1;
    } else if (kind == 15) {
        model.distributing_coupling_count = 1;
    } else if (kind == 16) {
        status = ccx_analysis_spec_add_temperature(&spec, 0, 100.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
    } else if (kind == 17) {
        status = ccx_model_add_transform(&model, "NALL", 1, raw, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
    }
    status = ccx_analysis_validate_model(&model, &spec, &error);
    model.contact_pair_count = 0;
    model.tie_count = 0;
    model.pretension.defined = 0;
    model.coupling_definition_count = 0;
    model.distributing_coupling_count = 0;
    NL_CHECK(status != CCX_OK && strstr(error.message, "刚性体") != NULL,
             label);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查不支持的组合、从节点类型、REF/ROT 冲突与边界冲突拒绝。 */
void test_stage136_nlgeom_rigid_rejections(void)
{
    char text[4096];
    char base[4096];
    char plastic[4600];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int kind;
    const char *labels[] = {
        "频率分析刚性体应拒绝", "屈曲分析刚性体应拒绝",
        "动力分析刚性体应拒绝", "模态动力刚性体应拒绝",
        "稳态频响刚性体应拒绝", "VISCO 刚性体应拒绝",
        "多分析步刚性体应拒绝", "预载刚性体应拒绝",
        "扰动刚性体应拒绝", "显式动力刚性体应拒绝",
        "接触刚性体应拒绝", "绑定刚性体应拒绝",
        "预紧刚性体应拒绝", "运动耦合刚性体应拒绝",
        "分布耦合刚性体应拒绝", "温度刚性体应拒绝",
        "变换刚性体应拒绝"
    };

    NL_REQUIRE(stage136_build_cube(
                   base, sizeof(base),
                   "*RIGID BODY,NSET=NALL,REF NODE=9,ROT NODE=10",
                   "*STEP,NLGEOM\n*STATIC\n*END STEP\n"),
               "构造拒绝测试基础输入失败");
    NL_REQUIRE(stage136_build_cube(
                   text, sizeof(text),
                   "*RIGID BODY,NSET=NALL,ROT NODE=10",
                   "*STEP,NLGEOM\n*STATIC\n*END STEP\n"),
               "构造缺少 REF NODE 输入失败");
    stage136_expect_parse_failure("stage136_no_ref.inp", "缺少 REF NODE 应报错",
                                  text, "REF NODE");
    NL_REQUIRE(stage136_build_cube(
                   text, sizeof(text),
                   "*RIGID BODY,NSET=NALL,REF NODE=9",
                   "*STEP,NLGEOM\n*STATIC\n*END STEP\n"),
               "构造缺少 ROT NODE 输入失败");
    stage136_expect_parse_failure("stage136_no_rot.inp", "缺少 ROT NODE 应报错",
                                  text, "ROT NODE");
    NL_REQUIRE(stage136_build_cube(
                   text, sizeof(text),
                   "*RIGID BODY,NSET=NALL,REF NODE=9,ROT NODE=9",
                   "*STEP,NLGEOM\n*STATIC\n*END STEP\n"),
               "构造 REF/ROT 同节点输入失败");
    stage136_expect_parse_failure("stage136_same_node.inp",
                                  "REF/ROT 同节点应报错", text, "同一节点");
    NL_REQUIRE(replace_substring_copy(
                   plastic, sizeof(plastic), base,
                   "*ELASTIC\n1000.,0.3\n",
                   "*ELASTIC\n1000.,0.3\n*PLASTIC\n100.,0.\n"),
               "构造材料非线性输入失败");
    stage136_expect_parse_failure("stage136_plastic.inp",
                                  "材料非线性刚性体应拒绝", plastic,
                                  "材料非线性");
    {
        const char *beam =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n"
            "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
            "*NSET,NSET=TOP\n2\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
            "0.1,0.1\n0.,1.,0.\n"
            "*RIGID BODY,NSET=TOP,REF NODE=3,ROT NODE=4\n"
            "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
        const char *shell =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,0\n6,0,0,0\n"
            "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
            "*RIGID BODY,ELSET=EALL,REF NODE=5,ROT NODE=6\n"
            "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
        const char *plane =
            "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,2\n6,0,3\n"
            "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
            "*NSET,NSET=TOP\n3\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
            "*RIGID BODY,NSET=TOP,REF NODE=5,ROT NODE=6\n"
            "*STEP,NLGEOM\n*STATIC\n*END STEP\n";

        stage136_expect_parse_failure("stage136_beam.inp",
                                      "梁从节点 NLGEOM 刚性体应拒绝", beam,
                                      "三维实体");
        stage136_expect_parse_failure("stage136_shell.inp",
                                      "壳从节点 NLGEOM 刚性体应拒绝", shell,
                                      "三维实体");
        stage136_expect_parse_failure("stage136_plane.inp",
                                      "二维实体从节点 NLGEOM 刚性体应拒绝",
                                      plane, "二维实体");
    }
    {
        const char *multi =
            "*NODE,NSET=NALL\n"
            "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "9,0.5,0.5,0.5\n10,0,0,0\n11,0.5,0.5,0\n12,0,0,0\n"
            "*NSET,NSET=TOP\n5,6,7,8\n*NSET,NSET=BOT\n1,2,3,4\n"
            "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
            "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n"
            "*RIGID BODY,NSET=BOT,REF NODE=11,ROT NODE=12\n"
            "*STEP,NLGEOM\n*STATIC\n*END STEP\n";

        stage136_expect_parse_failure("stage136_multi.inp",
                                      "多个刚性体 NLGEOM 应拒绝", multi,
                                      "多个");
    }
    for (kind = 1; kind <= 17; ++kind) {
        stage136_check_mutation(labels[kind - 1], kind);
    }
    NL_REQUIRE(replace_substring_copy(
                   text, sizeof(text), base,
                   "*STEP,NLGEOM\n*STATIC\n",
                   "*STEP,NLGEOM\n*STATIC\n*BOUNDARY\n1,3,3,0.1\n"),
               "构造从节点边界冲突输入失败");
    status = run_nl_case("stage136_boundary_conflict.inp", text, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK &&
                 strstr(error.message, "多点约束") != NULL,
             "从节点依赖自由度被 *BOUNDARY 固定应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
