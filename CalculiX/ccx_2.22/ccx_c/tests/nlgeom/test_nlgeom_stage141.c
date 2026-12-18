#include "test_nlgeom_common.h"

/*
 * 阶段141：MEANROT 平均转动约束的线性静力与几何非线性求解测试。
 */
#define S141_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"                                \
    "13,0,0,1\n14,0.5,0.5,2\n"                                                \
    "*NSET,NSET=BOT\n1,2,3,4\n"                                              \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,5,6,7,8,9,10,11,12\n"                              \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S141_MPC \
    "*MPC\nMEANROT,9,9,9,10,10,10,11,11,11,12,12,12,13\n"
#define S141_CONTROLS \
    "*CONTROLS,PARAMETERS=FIELD\n0.25,0.25,0.01,,0.02,1.E-5,1.E-3,1.E-8\n"

/*
 * 由网格、可选参数覆盖文本和步文本构造输入。
 */
static int s141_build(char *buffer, size_t size, const char *mesh,
                      const char *mpc, const char *step_keyword,
                      const char *step_body)
{
    int n = snprintf(buffer, size, "%s%s*STEP%s\n*STATIC\n%s*END STEP\n",
                     mesh, mpc, step_keyword, step_body);

    return n > 0 && (size_t)n < size;
}

/*
 * 计算 MEANROT 节点云当前几何平均转角与残差。
 * model、result：模型与求解结果；axis_id、nkn、cloud_ids：转轴与节点云；
 * theta：转轴角位移；mean_out：输出平均转角；residual_out：输出相对 theta 残差。
 */
static void s141_mean_angle(const CcxModel *model,
                            const CcxStaticResult *result, ccx_int axis_id,
                            ccx_int nkn, const ccx_int *cloud_ids,
                            double theta, double *mean_out,
                            double *residual_out,
                            double *linear_mean_out)
{
    double aa[3];
    double cgx[3] = {0.0, 0.0, 0.0};
    double cgu[3] = {0.0, 0.0, 0.0};
    double sumsq = 0.0;
    double stdev_sq;
    double sum_angle = 0.0;
    double sum_linear = 0.0;
    ccx_int axis = ccx_model_find_node(model, axis_id);
    ccx_int k;
    int j;

    for (j = 0; j < 3; ++j) {
        aa[j] = model->nodes[axis].xyz[j];
    }
    {
        double norm = sqrt(aa[0] * aa[0] + aa[1] * aa[1] + aa[2] * aa[2]);

        for (j = 0; j < 3; ++j) {
            aa[j] /= norm;
        }
    }
    for (k = 0; k < nkn; ++k) {
        ccx_int node = ccx_model_find_node(model, cloud_ids[k]);

        for (j = 0; j < 3; ++j) {
            cgx[j] += model->nodes[node].xyz[j];
            cgu[j] += result->displacements[(size_t)node * 3 + (size_t)j];
        }
    }
    for (j = 0; j < 3; ++j) {
        cgx[j] /= (double)nkn;
        cgu[j] /= (double)nkn;
    }
    for (k = 0; k < nkn; ++k) {
        ccx_int node = ccx_model_find_node(model, cloud_ids[k]);

        for (j = 0; j < 3; ++j) {
            double d = model->nodes[node].xyz[j] - cgx[j];

            sumsq += d * d;
        }
    }
    stdev_sq = sumsq / (double)nkn;
    for (k = 0; k < nkn; ++k) {
        ccx_int node = ccx_model_find_node(model, cloud_ids[k]);
        double pi[3];
        double xi[3];
        double c1dot;
        double c1;
        double c3;
        double al;
        double linear = 0.0;

        for (j = 0; j < 3; ++j) {
            pi[j] = model->nodes[node].xyz[j] - cgx[j];
            xi[j] = result->displacements[(size_t)node * 3 + (size_t)j] -
                    cgu[j] + pi[j];
        }
        c1dot = pi[0] * aa[0] + pi[1] * aa[1] + pi[2] * aa[2];
        for (j = 0; j < 3; ++j) {
            pi[j] -= c1dot * aa[j];
        }
        c1dot = xi[0] * aa[0] + xi[1] * aa[1] + xi[2] * aa[2];
        for (j = 0; j < 3; ++j) {
            xi[j] -= c1dot * aa[j];
        }
        c1 = pi[0] * pi[0] + pi[1] * pi[1] + pi[2] * pi[2];
        if (c1 < stdev_sq * 1.0e-10) {
            continue;
        }
        c3 = xi[0] * xi[0] + xi[1] * xi[1] + xi[2] * xi[2];
        al = (aa[0] * (pi[1] * xi[2] - pi[2] * xi[1]) +
              aa[1] * (pi[2] * xi[0] - pi[0] * xi[2]) +
              aa[2] * (pi[0] * xi[1] - pi[1] * xi[0])) /
             sqrt(c1 * c3);
        sum_angle += asin(al);
        for (j = 0; j < 3; ++j) {
            double c4;
            double c9;
            double urel = result->displacements[
                               (size_t)node * 3 + (size_t)j] -
                           cgu[j];

            if (j == 0) {
                c4 = aa[1] * pi[2] - aa[2] * pi[1];
            } else if (j == 1) {
                c4 = aa[2] * pi[0] - aa[0] * pi[2];
            } else {
                c4 = aa[0] * pi[1] - aa[1] * pi[0];
            }
            c9 = c4 / c1;
            linear += c9 * urel;
        }
        sum_linear += linear;
    }
    *mean_out = sum_angle / (double)nkn;
    *residual_out = *mean_out - theta;
    *linear_mean_out = sum_linear / (double)nkn;
}

/*
 * 检查线性小转动 MEANROT：约束方程/平均小转角/转轴指定位移与反力关系。
 */
void test_stage141_linear_meanrot(void)
{
    static const ccx_int cloud[4] = {9, 10, 11, 12};
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int axis;
    ccx_int dep_node;
    int dep_dof;
    int status;
    double mean = 0.0;
    double residual = 0.0;
    double linear_mean = 0.0;
    double c_dep;
    double c_axis = 0.0;
    double r_dep;
    double expected_force;
    int t;

    NL_REQUIRE(s141_build(text, sizeof(text), S141_MESH, S141_MPC, "",
                          "*BOUNDARY\nBOT,1,3\n13,1,1,0.05\n"),
               "构造线性 MEANROT 输入失败");
    status = run_nl_case("stage141_linear.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.nlgeom == 0 && result.is_nonlinear == 0 &&
                 result.increment_count == 1,
             "MEANROT 无 NLGEOM 输入应走线性静力路径");
    axis = ccx_model_find_node(&model, 13);
    NL_CHECK(fabs(result.displacements[(size_t)axis * 3] - 0.05) < 1.0e-12,
             "转轴节点 13 自由度 1 指定位移应保持为 0.05");
    s141_mean_angle(&model, &result, 13, 4, cloud, 0.05, &mean,
                    &residual, &linear_mean);
    NL_CHECK(fabs(linear_mean - 0.05) < 1.0e-10,
             "线性 MEANROT 节点云小转角平均值应等于指定位移 0.05");
    dep_node = model.equations[0].terms[0].node_index;
    dep_dof = model.equations[0].terms[0].dof - 1;
    c_dep = model.equations[0].terms[0].coefficient;
    for (t = 1; t < model.equations[0].term_count; ++t) {
        if (model.equations[0].terms[t].node_index == axis &&
            model.equations[0].terms[t].dof == 1) {
            c_axis = model.equations[0].terms[t].coefficient;
        }
    }
    r_dep = result.internal_forces[(size_t)dep_node * 3 + (size_t)dep_dof];
    expected_force = -(c_axis / c_dep) * r_dep;
    NL_CHECK(fabs(c_axis + 4.0) < 1.0e-12 &&
                 fabs(result.internal_forces[(size_t)axis * 3] -
                      expected_force) < 1.0e-8 &&
                 fabs(expected_force) > 1.0e-6,
             "线性 MEANROT 转轴节点广义反力应满足 -(c_axis/c_dep)*r_dep");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 NLGEOM 大转动 MEANROT、FIELD 控制参数接受及倾斜转轴。
 */
void test_stage141_nlgeom_meanrot(void)
{
    static const ccx_int cloud[4] = {9, 10, 11, 12};
    char text[4096];
    char text2[4096];
    char tilted_mesh[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxModel model2;
    CcxAnalysisSpec spec2;
    CcxStaticResult result2;
    CcxError error;
    CcxError error2;
    int status;
    int i;
    double mean = 0.0;
    double residual = 0.0;
    double linear_mean = 0.0;
    double maxdiff = 0.0;
    ccx_int node9;

    NL_REQUIRE(s141_build(text, sizeof(text), S141_MESH, S141_MPC,
                          ",NLGEOM",
                          "*BOUNDARY\nBOT,1,3\n13,1,1,0.5\n"),
               "构造非线性 MEANROT 输入失败");
    status = run_nl_case("stage141_nl.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.nlgeom == 1 && result.is_nonlinear == 1 &&
                 result.increment_count >= 1 &&
                 result.final_load_factor == 1.0,
             "MEANROT 显式 NLGEOM 应完成几何非线性加载");
    s141_mean_angle(&model, &result, 13, 4, cloud, 0.5, &mean,
                    &residual, &linear_mean);
    NL_CHECK(fabs(residual) < 1.0e-7,
             "非线性 MEANROT 当前构型几何平均转角应等于 0.5 rad");
    node9 = ccx_model_find_node(&model, 9);
    NL_CHECK(fabs(result.displacements[(size_t)node9 * 3]) > 0.05 &&
                 fabs(result.displacements[(size_t)node9 * 3 + 1]) > 0.05,
             "大转动下节点云节点 9 应产生显著面内平移");

    NL_REQUIRE(s141_build(text2, sizeof(text2), S141_MESH, S141_MPC,
                          ",NLGEOM",
                          S141_CONTROLS "*BOUNDARY\nBOT,1,3\n13,1,1,0.5\n"),
               "构造 FIELD 控制 MEANROT 输入失败");
    status = run_nl_case("stage141_nl_field.inp", text2, &model2, &spec2,
                         &result2, &error2);
    NL_REQUIRE(status == CCX_OK, error2.message);
    NL_CHECK(spec2.controls_field_defined == 1 &&
                 fabs(spec2.controls_field[0] - 0.25) < 1.0e-12,
             "MEANROT 步内 *CONTROLS,PARAMETERS=FIELD 应被接受保存");
    for (i = 0; i < (int)(model2.node_count * 3); ++i) {
        double d = fabs(result.displacements[i] -
                        result2.displacements[i]);

        if (d > maxdiff) {
            maxdiff = d;
        }
    }
    NL_CHECK(maxdiff < 1.0e-10,
             "FIELD 参数不改变 NL 求解结果（与无 FIELD 输入一致）");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_static_result_free(&result2);
    ccx_analysis_spec_free(&spec2);
    ccx_model_free(&model2);
    /* 释放源文件错误变量结构使用；无资源所有权。 */
    (void)error;

    NL_REQUIRE(replace_substring_copy(tilted_mesh, sizeof(tilted_mesh),
                                      S141_MESH, "13,0,0,1", "13,1,1,1"),
               "构造倾斜转轴网格失败");
    NL_REQUIRE(s141_build(text, sizeof(text), tilted_mesh, S141_MPC,
                          ",NLGEOM",
                          "*BOUNDARY\nBOT,1,3\n13,1,1,0.2\n"),
               "构造倾斜转轴 MEANROT 输入失败");
    status = run_nl_case("stage141_nl_tilt.inp", text, &model, &spec,
                         &result, &error2);
    NL_REQUIRE(status == CCX_OK, error.message);
    s141_mean_angle(&model, &result, 13, 4, cloud, 0.2, &mean,
                    &residual, &linear_mean);
    NL_CHECK(fabs(residual) < 1.0e-7 && result.is_nonlinear == 1,
             "倾斜转轴方向归一化后平均转角约束仍应满足 theta=0.2");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 MEANROT 零轴、依赖冲突、非三维实体、材料非线性及刚性体组合
 * 的明确拒绝。
 */
void test_stage141_nlgeom_rejections(void)
{
    static const char *const needles[] = {
        "转轴向量长度为零", "依赖自由度", "三维实体",
        "常值各向同性线弹性", "*RIGID BODY", "接触或绑定"
    };
    char text[4096];
    char mesh[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    for (i = 0; i < 6; ++i) {
        if (i == 0) {
            NL_REQUIRE(replace_substring_copy(mesh, sizeof(mesh),
                                              S141_MESH, "13,0,0,1",
                                              "13,0,0,0"),
                       "构造零轴网格失败");
            NL_REQUIRE(s141_build(text, sizeof(text), mesh, S141_MPC, "",
                                  "*BOUNDARY\nBOT,1,3\n13,1,1,0.1\n"),
                       "构造零轴输入失败");
        } else if (i == 1) {
            NL_REQUIRE(s141_build(
                           text, sizeof(text), S141_MESH,
                           "*BOUNDARY\n9,1,3\n10,1,3\n11,1,3\n12,1,3\n" S141_MPC,
                           "", "*BOUNDARY\nBOT,1,3\n13,1,1,0.1\n"),
                       "构造依赖冲突输入失败");
        } else if (i == 2) {
            static const char *const cps_mesh =
                "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                "5,0,0,1\n"
                "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
                "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n";

            NL_REQUIRE(s141_build(
                           text, sizeof(text), cps_mesh,
                           "*MPC\nMEANROT,1,1,1,2,2,2,3,3,3,4,4,4,5\n",
                           "", ""),
                       "构造二维输入失败");
        } else if (i == 3) {
            static const char *const plastic_mesh =
                "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
                "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n13,0,0,1\n"
                "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
                "1,1,2,3,4,5,6,7,8\n2,5,6,7,8,9,10,11,12\n"
                "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*PLASTIC\n200.,0.\n"
                "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n";

            NL_REQUIRE(s141_build(text, sizeof(text), plastic_mesh, S141_MPC,
                                  "",
                                  "*BOUNDARY\n1,1,3\n13,1,1,0.1\n"),
                       "构造塑性输入失败");
        } else if (i == 4) {
            NL_REQUIRE(s141_build(
                           text, sizeof(text), S141_MESH,
                           "*NSET,NSET=RB\n1,2,3,4\n"
                           "*RIGID BODY,NSET=RB,REF NODE=13,ROT NODE=14\n"
                           S141_MPC,
                           "", "*BOUNDARY\nBOT,1,3\n13,1,1,0.1\n"),
                       "构造刚性体组合输入失败");
        } else {
            NL_REQUIRE(s141_build(
                           text, sizeof(text), S141_MESH,
                           "*NSET,NSET=NSLAV\n9,10,11,12\n"
                           "*SURFACE,NAME=SMAST\n1,S2\n"
                           "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
                           "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n" S141_MPC,
                           "", "*BOUNDARY\nBOT,1,3\n13,1,1,0.1\n"),
                       "构造绑定组合输入失败");
        }
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_nl_case("stage141_reject.inp", text, &model, &spec,
                             &result, &error);
        if (status == CCX_OK ||
            strstr(error.message, needles[i]) == NULL) {
            fprintf(stderr, "MEANROT 拒绝用例 %d 状态 %d 信息：%s\n", i,
                    status, error.message);
        }
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, needles[i]) != NULL,
                 "MEANROT 应明确拒绝零轴/依赖冲突/二维/塑性/刚性体组合");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
