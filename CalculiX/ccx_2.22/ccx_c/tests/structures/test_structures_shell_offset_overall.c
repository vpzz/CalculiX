#include "test_structures_common.h"

/*
 * 检查壳截面偏移的整体静力行为：偏心轴载弯曲解析对比、偏移符号与比例、
 * 横向载荷中面位移等价、自由热膨胀零应力、压力与离心平衡、DSLOAD 等价性
 * 以及几何非线性组合拒绝。
 */
void test_shell_offset_overall(void)
{
    char text[65536];
    size_t used = 0;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int elements = 4;
    double length = 1.0;
    double width = 1.0;
    double thickness = 0.1;
    double offset_values[4] = {0.0, 0.25, -0.25, 0.5};
    double tip_w[4] = {0.0, 0.0, 0.0, 0.0};
    double force_total = 0.01;
    double bending_stiffness =
        1000.0 * thickness * thickness * thickness / 12.0;
    int status;
    int i;
    int j;

    ccx_error_init(&error);
    for (i = 0; i < 4; ++i) {
        double e = offset_values[i] * thickness;
        double expected = e * force_total * length * length /
                          (2.0 * bending_stiffness);
        used = 0;
        STRUCT_REQUIRE(build_shell_offset_strip(
                           text, sizeof(text), &used, elements, length, width,
                           thickness, offset_values[i], 1000.0, 0.0, 0.0,
                           0.0),
                       "构造偏移弯曲条带输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                           "%d,1,%.17g\n%d,1,%.17g\n*END STEP\n",
                           2 * elements + 1, 0.5 * force_total,
                           2 * elements + 2, 0.5 * force_total),
                       "追加偏移弯曲载荷失败");
        status = run_structure_case("offset_bending.inp", text, &model, &spec,
                                    &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        tip_w[i] = result.displacements[(2 * elements) * 3 + 2];
        STRUCT_CHECK(fabs(tip_w[i] - expected) <
                         1.0e-6 * fmax(fabs(expected), 1.0e-9),
                     "偏心轴载下偏移壳端部位移应与解析弯曲解一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    STRUCT_CHECK(fabs(tip_w[0]) < 1.0e-12,
                 "零偏移壳在参考面轴载下不应产生横向弯曲");
    STRUCT_CHECK(tip_w[1] > 0.0 && tip_w[2] < 0.0 &&
                     fabs(tip_w[1] + tip_w[2]) < 1.0e-9 * fabs(tip_w[1]),
                 "正负偏移应产生符号相反、幅值相同的横向弯曲");
    STRUCT_CHECK(fabs(tip_w[3] - 2.0 * tip_w[1]) <
                     1.0e-9 * fabs(tip_w[1]),
                 "横向弯曲应与偏移比例成正比");

    {
        double transverse_w[2] = {0.0, 0.0};
        double transverse_theta[2] = {0.0, 0.0};
        double offsets[2] = {0.0, 0.25};
        for (i = 0; i < 2; ++i) {
            used = 0;
            STRUCT_REQUIRE(build_shell_offset_strip(
                               text, sizeof(text), &used, elements, length,
                               width, thickness, offsets[i], 1000.0, 0.0, 0.0,
                               0.0),
                           "构造偏移横向载荷条带输入失败");
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n"
                               "*CLOAD\n%d,3,0.005\n%d,3,0.005\n"
                               "*END STEP\n",
                               2 * elements + 1, 2 * elements + 2),
                           "追加偏移横向载荷失败");
            status = run_structure_case("offset_transverse.inp", text, &model,
                                        &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            transverse_w[i] = result.displacements[(2 * elements) * 3 + 2];
            transverse_theta[i] =
                result.rotations[(2 * elements) * 3 + 1];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(transverse_w[0]) > 1.0e-8,
                     "横向载荷条带应产生非零弯曲位移");
        STRUCT_CHECK(fabs(transverse_w[1] - transverse_w[0]) <
                         1.0e-10 * fabs(transverse_w[0]),
                     "同一横向中面载荷下偏移壳中面位移应与无偏移一致");
        STRUCT_CHECK(fabs(transverse_theta[1] - transverse_theta[0]) <
                         1.0e-10 * fmax(fabs(transverse_theta[0]), 1.0e-12),
                     "同一横向载荷下偏移壳转角应与无偏移一致");
    }

    {
        size_t total_ip;
        used = 0;
        STRUCT_REQUIRE(build_shell_offset_strip(
                           text, sizeof(text), &used, 2, 1.0, 1.0, 0.1, 0.25,
                           1000.0, 0.3, 0.0, 1.0e-5),
                       "构造偏移热膨胀输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                           "*BOUNDARY\n1,1,2\n2,1,1\nNALL,3,6\n"
                           "*STEP\n*STATIC\n"
                           "*TEMPERATURE\nNALL,100.\n*END STEP\n"),
                       "追加偏移热膨胀边界失败");
        status = run_structure_case("offset_thermal.inp", text, &model, &spec,
                                    &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(result.displacements[4 * 3 + 0] - 1.0e-3) <
                         1.0e-12 &&
                         fabs(result.displacements[5 * 3 + 0] - 1.0e-3) <
                             1.0e-12 &&
                         fabs(result.displacements[5 * 3 + 1] - 1.0e-3) <
                             1.0e-12,
                     "偏移壳自由热膨胀位移应为 alpha*T*坐标");
        total_ip = (size_t)result.element_ip_offset[model.element_count];
        for (j = 0; (size_t)j < total_ip * 6; ++j) {
            if (fabs(result.element_stress[j]) > 1.0e-8) {
                break;
            }
        }
        STRUCT_CHECK((size_t)j == total_ip * 6,
                     "偏移壳自由热膨胀应力应接近零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        double offsets[3] = {0.0, 0.25, -0.25};
        double reactions[3] = {0.0, 0.0, 0.0};
        for (i = 0; i < 3; ++i) {
            double sum_x = 0.0;
            double sum_y = 0.0;
            double sum_z = 0.0;
            used = 0;
            STRUCT_REQUIRE(build_shell_offset_strip(
                               text, sizeof(text), &used, 2, 1.0, 1.0, 0.1,
                               offsets[i], 1000.0, 0.3, 0.0, 0.0),
                           "构造偏移压力条带输入失败");
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
                               "*DLOAD\nEALL,P,1.5\n*END STEP\n"),
                           "追加偏移压力载荷失败");
            status = run_structure_case("offset_pressure.inp", text, &model,
                                        &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                sum_x += result.reactions[j * 3 + 0];
                sum_y += result.reactions[j * 3 + 1];
                sum_z += result.reactions[j * 3 + 2];
            }
            STRUCT_CHECK(fabs(sum_x) < 1.0e-9 && fabs(sum_y) < 1.0e-9 &&
                             fabs(sum_z - 1.5) < 1.0e-9,
                         "偏移壳压力总反力应等于压力乘面积");
            reactions[i] = sum_z;
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(reactions[1] - reactions[0]) < 1.0e-10 &&
                         fabs(reactions[2] - reactions[0]) < 1.0e-10,
                     "偏移不应改变壳压力总反力");
    }

    {
        static const char *const shell_prefix =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.25\n0.1\n";
        static const char *const dsload =
            "*SURFACE,NAME=TOP\n1,S1\n"
            "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
            "*DSLOAD\nTOP,P,1.5\n*END STEP\n";
        static const char *const dload =
            "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
            "*DLOAD\n1,P,1.5\n*END STEP\n";
        double reaction_sum[2] = {0.0, 0.0};
        for (i = 0; i < 2; ++i) {
            used = 0;
            STRUCT_REQUIRE(struct_append(text, sizeof(text), &used, "%s%s",
                                         shell_prefix,
                                         (i == 0) ? dsload : dload),
                           "构造偏移 DSLOAD 输入失败");
            status = run_structure_case(
                (i == 0) ? "offset_dsload.inp" : "offset_dload.inp", text,
                &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                reaction_sum[i] += result.reactions[j * 3 + 2];
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(reaction_sum[0] - 1.5) < 1.0e-9 &&
                         fabs(reaction_sum[1] - 1.5) < 1.0e-9 &&
                         fabs(reaction_sum[0] - reaction_sum[1]) < 1.0e-12,
                     "偏移壳 DSLOAD 压力应与 DLOAD 等价");
    }

    {
        double offsets[2] = {0.0, 0.25};
        double total_force = 2.0 * 0.1 * 1.0 * 1.0 * 9.81;
        for (i = 0; i < 2; ++i) {
            double e = offsets[i] * 0.1;
            double sum_fx = 0.0;
            double sum_my = 0.0;
            used = 0;
            STRUCT_REQUIRE(build_shell_offset_strip(
                               text, sizeof(text), &used, 2, 1.0, 1.0, 0.1,
                               offsets[i], 1000.0, 0.3, 2.0, 0.0),
                           "构造偏移重力条带输入失败");
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
                               "*DLOAD\nEALL,GRAV,9.81,1.,0.,0.\n"
                               "*END STEP\n"),
                           "追加偏移重力载荷失败");
            status = run_structure_case("offset_gravity.inp", text, &model,
                                        &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                sum_fx += result.reactions[j * 3 + 0];
                sum_my += result.reaction_moments[j * 3 + 1];
            }
            STRUCT_CHECK(fabs(sum_fx + total_force) < 1.0e-8,
                         "偏移壳重力总反力应等于体力合力");
            STRUCT_CHECK(fabs(sum_my + e * total_force) < 1.0e-8,
                         "偏移壳重力反力矩应等于偏移叉乘合力");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    {
        double offsets[2] = {0.0, 0.25};
        double reaction_x[2] = {0.0, 0.0};
        double reaction_y[2] = {0.0, 0.0};
        for (i = 0; i < 2; ++i) {
            double sum_x = 0.0;
            double sum_y = 0.0;
            used = 0;
            STRUCT_REQUIRE(build_shell_offset_strip(
                               text, sizeof(text), &used, 4, 1.0, 1.0, 0.1,
                               offsets[i], 1000.0, 0.3, 2.0, 0.0),
                           "构造偏移离心条带输入失败");
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,2,2\nNALL,3,6\nLEFT,1,1\n"
                               "*STEP\n*STATIC\n*DLOAD\n"
                               "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
                               "*END STEP\n"),
                           "追加偏移离心载荷失败");
            status = run_structure_case("offset_centrif.inp", text, &model,
                                        &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                sum_x += result.reactions[j * 3 + 0];
                sum_y += result.reactions[j * 3 + 1];
            }
            STRUCT_CHECK(fabs(sum_x + 0.3) < 1.0e-8 &&
                             fabs(sum_y + 0.3) < 1.0e-8,
                         "偏移壳离心总反力应与解析体力合力平衡");
            STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                         "偏移壳离心自由方程残差过大");
            reaction_x[i] = sum_x;
            reaction_y[i] = sum_y;
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(reaction_x[1] - reaction_x[0]) < 1.0e-9 &&
                         fabs(reaction_y[1] - reaction_y[0]) < 1.0e-9,
                     "绕法向轴离心反力应与偏移无关");
    }

    {
        used = 0;
        STRUCT_REQUIRE(build_shell_offset_strip(
                           text, sizeof(text), &used, 1, 1.0, 1.0, 0.1, 0.25,
                           1000.0, 0.3, 0.0, 0.0),
                       "构造偏移非线性拒绝输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nLEFT,1,6\n*STEP,NLGEOM\n*STATIC\n"
                           "*CLOAD\n3,1,0.001\n4,1,0.001\n*END STEP\n"),
                       "追加偏移非线性分析步失败");
        status = run_structure_case("offset_nlgeom.inp", text, &model, &spec,
                                    &result, &error);
        STRUCT_CHECK(status != CCX_OK &&
                         strstr(error.message, "OFFSET") != NULL,
                     "几何非线性与壳偏移组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查壳非零偏移与节点厚度组合的整体静力行为：均匀节点厚度偏移与阶段23
 * 等厚偏移解析一致、变厚度偏移自由热膨胀零应力、重力/离心偏移力矩解析、
 * 压力及 DSLOAD 与 DLOAD 等价。
 */
void test_shell_variable_offset_overall(void)
{
    char text[65536];
    size_t used;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int elements = 4;
    double length = 1.0;
    double width = 1.0;
    double thickness = 0.1;
    double offset = 0.25;
    double force_total = 0.01;
    int status;
    int i;
    int variant;
    double tip_w[2] = {0.0, 0.0};
    double tip_theta[2] = {0.0, 0.0};

    for (variant = 0; variant < 2; ++variant) {
        double e = offset * thickness;
        double bending_stiffness =
            1000.0 * thickness * thickness * thickness / 12.0;
        double expected = e * force_total * length * length /
                          (2.0 * bending_stiffness);

        used = 0;
        STRUCT_REQUIRE(build_shell_strip_offset(
                           text, sizeof(text), &used, elements, length, width,
                           thickness, thickness, thickness, offset,
                           (variant != 0), 1000.0, 0.0, 0.0, 0.0),
                       "构造均匀节点厚度偏移条带输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                           "%d,1,%.17g\n%d,1,%.17g\n*END STEP\n",
                           2 * elements + 1, 0.5 * force_total,
                           2 * elements + 2, 0.5 * force_total),
                       "追加均匀节点厚度偏移弯曲载荷失败");
        status = run_structure_case("shell_offset_nodal_bending.inp", text,
                                    &model, &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        tip_w[variant] = result.displacements[(2 * elements) * 3 + 2];
        tip_theta[variant] = result.rotations[(2 * elements) * 3 + 1];
        STRUCT_CHECK(fabs(tip_w[variant] - expected) <
                         1.0e-6 * fmax(fabs(expected), 1.0e-9),
                     "均匀节点厚度偏移壳偏心轴载端部位移应与阶段23解析解一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    STRUCT_CHECK(fabs(tip_w[0] - tip_w[1]) <
                     1.0e-10 * fmax(fabs(tip_w[0]), 1.0e-12) &&
                     fabs(tip_theta[0] - tip_theta[1]) <
                         1.0e-10 * fmax(fabs(tip_theta[0]), 1.0e-12),
                 "均匀节点厚度偏移与阶段23等厚偏移整体结果应一致");

    {
        size_t total_ip;
        used = 0;
        STRUCT_REQUIRE(build_shell_strip_offset(
                           text, sizeof(text), &used, 2, 2.0, 1.0, 0.1, 0.2,
                           0.5, 0.25, 1, 1000.0, 0.3, 2.0, 1.0e-5),
                       "构造变厚度偏移热膨胀输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                           "*BOUNDARY\n1,1,2\n2,1,1\nNALL,3,6\n"
                           "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                           "*END STEP\n"),
                       "追加变厚度偏移热膨胀边界失败");
        status = run_structure_case("shell_variable_offset_thermal.inp", text,
                                    &model, &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(result.displacements[4 * 3 + 0] - 2.0e-3) <
                         1.0e-12 &&
                         fabs(result.displacements[5 * 3 + 0] - 2.0e-3) <
                             1.0e-12 &&
                         fabs(result.displacements[5 * 3 + 1] - 1.0e-3) <
                             1.0e-12,
                     "变厚度偏移壳自由热膨胀位移应为 alpha*T*坐标");
        total_ip = (size_t)result.element_ip_offset[model.element_count];
        for (i = 0; (size_t)i < total_ip * 6; ++i) {
            if (fabs(result.element_stress[i]) > 1.0e-8) {
                break;
            }
        }
        STRUCT_CHECK((size_t)i == total_ip * 6,
                     "变厚度偏移壳自由热膨胀应力应接近零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        double total_force = 2.0 * 9.81 * (0.1 + 0.2 * 0.5);
        double moment_y = 2.0 * 9.81 * 0.25 *
                          (0.01 + 0.02 + 0.04 / 3.0);
        double sum_fx = 0.0;
        double sum_my = 0.0;
        used = 0;
        STRUCT_REQUIRE(build_shell_strip_offset(
                           text, sizeof(text), &used, 1, 1.0, 1.0, 0.1, 0.3,
                           0.5, 0.25, 1, 1000.0, 0.3, 2.0, 0.0),
                       "构造变厚度偏移重力方块输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DLOAD\n"
                           "EALL,GRAV,9.81,1.,0.,0.\n*END STEP\n"),
                       "追加变厚度偏移重力分析步失败");
        status = run_structure_case("shell_variable_offset_gravity.inp", text,
                                    &model, &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < model.node_count; ++i) {
            sum_fx += result.reactions[i * 3 + 0];
            sum_my += result.reaction_moments[i * 3 + 1];
        }
        STRUCT_CHECK(fabs(sum_fx + total_force) < 1.0e-8,
                     "变厚度偏移壳重力总反力应等于密度乘厚度积分乘加速度");
        STRUCT_CHECK(fabs(sum_my + moment_y) < 1.0e-8,
                     "变厚度偏移壳重力反力矩应等于偏移乘t²积分乘加速度");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        double expected_fx = -2.0 * 3.0 *
                             (0.1 * 0.5 + 0.2 * (1.0 / 3.0));
        double expected_fy = -2.0 * 3.0 *
                             (0.1 * 0.5 + 0.2 * 0.25);
        double expected_my = -2.0 * 3.0 * 0.25 *
                             (0.01 * 0.5 + 0.04 * (1.0 / 3.0) +
                              0.04 * 0.25);
        double expected_mx = 2.0 * 3.0 * 0.25 *
                             (0.01 * 0.5 + 0.04 * 0.25 +
                              0.04 * (1.0 / 6.0));
        double sum_fx = 0.0;
        double sum_fy = 0.0;
        double sum_mx = 0.0;
        double sum_my = 0.0;
        used = 0;
        STRUCT_REQUIRE(build_shell_strip_offset(
                           text, sizeof(text), &used, 1, 1.0, 1.0, 0.1, 0.3,
                           0.5, 0.25, 1, 1000.0, 0.3, 2.0, 0.0),
                       "构造变厚度偏移离心方块输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DLOAD\n"
                           "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                       "追加变厚度偏移离心分析步失败");
        status = run_structure_case("shell_variable_offset_centrif.inp", text,
                                    &model, &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < model.node_count; ++i) {
            sum_fx += result.reactions[i * 3 + 0];
            sum_fy += result.reactions[i * 3 + 1];
            sum_mx += result.reaction_moments[i * 3 + 0];
            sum_my += result.reaction_moments[i * 3 + 1];
        }
        STRUCT_CHECK(fabs(sum_fx - expected_fx) < 1.0e-8 &&
                         fabs(sum_fy - expected_fy) < 1.0e-8,
                     "变厚度偏移壳离心总反力应与解析体力积分平衡");
        STRUCT_CHECK(fabs(sum_mx - expected_mx) < 1.0e-8 &&
                         fabs(sum_my - expected_my) < 1.0e-8,
                     "变厚度偏移壳离心反力矩应与偏移乘t²坐标积分平衡");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        double reaction_dload = 0.0;
        double reaction_dsload = 0.0;
        double sum[2] = {0.0, 0.0};
        for (variant = 0; variant < 2; ++variant) {
            used = 0;
            STRUCT_REQUIRE(build_shell_strip_offset(
                               text, sizeof(text), &used, 1, 1.0, 1.0, 0.1,
                               0.3, 0.5, 0.25, 1, 1000.0, 0.3, 0.0, 0.0),
                           "构造变厚度偏移压力方块输入失败");
            if (variant == 1 &&
                !struct_append(text, sizeof(text), &used,
                               "*SURFACE,NAME=TOPS\n1,S1\n")) {
                STRUCT_REQUIRE(0, "追加压力表面失败");
            }
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n%s\n"
                               "*END STEP\n",
                               variant == 0 ? "*DLOAD\n1,P,1.5"
                                            : "*DSLOAD\nTOPS,P,1.5"),
                           "追加重力载荷分析步失败");
            status = run_structure_case(
                variant == 0 ? "shell_variable_offset_dload.inp"
                             : "shell_variable_offset_dsload.inp",
                text, &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (i = 0; i < model.node_count; ++i) {
                sum[variant] += result.reactions[i * 3 + 2];
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        reaction_dload = sum[0];
        reaction_dsload = sum[1];
        STRUCT_CHECK(fabs(reaction_dload - 1.5) < 1.0e-9 &&
                         fabs(reaction_dsload - 1.5) < 1.0e-9 &&
                         fabs(reaction_dload - reaction_dsload) < 1.0e-12,
                     "变厚度偏移壳压力与 DSLOAD 总反力应一致且等于压力乘面积");
    }
}

