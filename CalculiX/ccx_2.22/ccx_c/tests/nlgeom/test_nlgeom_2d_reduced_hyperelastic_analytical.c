#include "test_nlgeom_common.h"

/*
 * 测试二维减缩超弹性解析与大变形：CPE4R 平面应变双轴/单轴/简单剪切、
 * CPS4R 平面应力单轴有限变形、CAX4R/CAX8R 轴对称均匀拉伸的
 * Green-Lagrange 应变、Cauchy 应力、厚度伸长和反力虚功恒等式；
 * 参考应力由测试内独立 Neo-Hooke 解析公式计算。
 */
void test_2d_reduced_hyperelastic_analytical(void)
{
    const double c10 = 50.0;
    const double d1 = 0.001;
    const double pi = 3.14159265358979323846;
    char cpe4r_mesh[4096];
    char cps4r_mesh[4096];
    char input[16384];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    double sum_right;
    double sum_left;
    double sum_top;
    double expected;
    double scale;
    double lambda_x;
    double lambda_y;
    double lateral;
    const int right_nodes[3] = {3, 6, 9};
    const int left_nodes[3] = {1, 4, 7};
    const int top_nodes[3] = {7, 8, 9};
    int status;
    int i;

    NL_REQUIRE(replace_substring_copy(cpe4r_mesh, sizeof(cpe4r_mesh),
                                      nl_2d_block_mesh_text, "CPE4", "CPE4R"),
               "替换 CPE4R 块体网格失败");
    NL_REQUIRE(replace_substring_copy(cps4r_mesh, sizeof(cps4r_mesh),
                                      nl_2d_cps_block_mesh_text, "CPS4",
                                      "CPS4R"),
               "替换 CPS4R 块体网格失败");

    /* CPE4R 平面应变双轴。 */
    lambda_x = 1.075;
    lambda_y = 0.95;
    NL_REQUIRE(build_2d_nl_case_text(
                   input, sizeof(input), cpe4r_mesh, NULL, NULL,
                   "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                   "50.,0.001\n",
                   "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n", "",
                   "*NODE PRINT,NSET=NALL\nU,RF\n"
                   "*EL PRINT,ELSET=E\nS,E\n"),
               "构造 CPE4R 双轴输入失败");
    status = run_nl_case("nl_2d_red_hyper_cpe4r_biaxial.inp", input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.element_ip_count[0] == 1,
             "CPE4R 超弹性应保持单点积分");
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lambda_x;
    deformation[1][1] = lambda_y;
    deformation[2][2] = 1.0;
    nl_test_neohooke_reference(c10, d1,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lambda_x * lambda_x - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[1] -
                      0.5 * (lambda_y * lambda_y - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12 &&
                 fabs(result.element_strain[3]) < 1.0e-9,
             "CPE4R 双轴 Green-Lagrange 应变应与解析解一致");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-7 * scale,
                 "CPE4R 双轴 Cauchy 应力应与解析解一致");
    }
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lambda_x * second_piola[0] * 2.0;
    NL_CHECK(fabs(sum_right - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)) &&
                 fabs(sum_left + expected) <
                     1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 双轴左右边界反力应与 λx*Sxx*H*t 平衡");
    expected = lambda_y * second_piola[1] * 2.0;
    NL_CHECK(fabs(sum_top - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 双轴顶边反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "CPE4R 双轴自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CPE4R 平面应变单轴横向自由。 */
    lambda_y = 1.1;
    NL_REQUIRE(build_2d_nl_case_text(
                   input, sizeof(input), cpe4r_mesh, NULL, NULL,
                   "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                   "50.,0.001\n",
                   "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nTOP,2,2,0.2\n", "",
                   "*NODE PRINT,NSET=NALL\nU,RF\n"
                   "*EL PRINT,ELSET=E\nS,E\n"),
               "构造 CPE4R 单轴输入失败");
    status = run_nl_case("nl_2d_red_hyper_cpe4r_uniaxial.inp", input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    lateral = nl_test_neohooke_lateral_stretch(c10, d1, lambda_y, 1);
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lateral;
    deformation[1][1] = lambda_y;
    deformation[2][2] = 1.0;
    nl_test_neohooke_reference(c10, d1,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (lateral - 1.0) * 2.0) < 1.0e-9,
             "CPE4R 单轴横向自由位移应与解析横向伸长一致");
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lateral * lateral - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[1] - 0.105) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12,
             "CPE4R 单轴 Green-Lagrange 应变应与解析解一致");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-7 * scale,
                 "CPE4R 单轴 Cauchy 应力应与解析解一致");
    }
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-7,
             "CPE4R 单轴自由侧边 x 反力应为零");
    expected = lambda_y * second_piola[1] * 2.0;
    NL_CHECK(fabs(sum_top - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 单轴顶边反力应与解析解一致");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "CPE4R 单轴自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CPE4R 平面应变简单剪切。 */
    {
        char shear_input[16384];
        size_t used = 0;
        const double gamma = 0.2;
        int node;
        int row;
        int column;

        append_format(shear_input, sizeof(shear_input), &used, "%s",
                      cpe4r_mesh);
        append_format(shear_input, sizeof(shear_input), &used,
                      "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                      "50.,0.001\n"
                      "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                      "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
                      "*BOUNDARY\n");
        for (row = 0; row < 3; ++row) {
            for (column = 0; column < 3; ++column) {
                double ux = gamma * (double)row;

                node = row * 3 + column + 1;
                if (node == 5) {
                    continue;
                }
                append_format(shear_input, sizeof(shear_input), &used,
                              "%d,1,1,%.12f\n%d,2,2,0.\n", node, ux,
                              node);
            }
        }
        append_format(shear_input, sizeof(shear_input), &used,
                      "*NODE PRINT,NSET=NALL\nU,RF\n"
                      "*EL PRINT,ELSET=E\nS,E\n*END STEP\n");
        status = run_nl_case("nl_2d_red_hyper_cpe4r_shear.inp",
                             shear_input, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memset(deformation, 0, sizeof(deformation));
        deformation[0][0] = 1.0;
        deformation[0][1] = gamma;
        deformation[1][1] = 1.0;
        deformation[2][2] = 1.0;
        nl_test_neohooke_reference(c10, d1,
                                   (const double (*)[3])deformation,
                                   second_piola, cauchy);
        NL_CHECK(fabs(result.element_strain[0]) < 1.0e-10 &&
                     fabs(result.element_strain[1] -
                          0.5 * gamma * gamma) < 1.0e-10 &&
                     fabs(result.element_strain[3] - gamma) < 1.0e-10,
                 "CPE4R 简单剪切 Green-Lagrange 应变应与解析解一致");
        scale = 1.0;
        for (i = 0; i < 6; ++i) {
            scale = fmax(scale, fabs(cauchy[i]));
        }
        for (i = 0; i < 6; ++i) {
            NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                         1.0e-7 * scale,
                     "CPE4R 简单剪切 Cauchy 应力应与解析解一致");
        }
        NL_CHECK(result.max_free_residual < 1.0e-8,
                 "CPE4R 简单剪切残差应收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* CPS4R 平面应力单轴有限变形：逐伸长运行规定顶边位移。 */
    {
        static const double stretches[3] = {0.9, 1.1, 1.3};
        int level;

        for (level = 0; level < 3; ++level) {
            char top_boundary[128];

            lambda_y = stretches[level];
            snprintf(top_boundary, sizeof(top_boundary),
                     "*BOUNDARY\nTOP,2,2,%.17g\n",
                     (lambda_y - 1.0) * 2.0);
            NL_REQUIRE(build_2d_nl_case_text(
                           input, sizeof(input), cps4r_mesh, NULL, NULL,
                           "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                           "50.,0.001\n",
                           "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                           "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                           "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                           top_boundary, "",
                           "*NODE PRINT,NSET=NALL\nU,RF\n"
                           "*EL PRINT,ELSET=E\nS,E\n"),
                       "构造 CPS4R 单轴输入失败");
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_cps4r_uniaxial_%d.inp", level);
            status = run_nl_case(name, input, &model, &spec, &result,
                                 &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(result.element_ip_count[0] == 1,
                     "CPS4R 超弹性应保持单点积分");
            lateral =
                nl_test_neohooke_lateral_stretch(c10, d1, lambda_y, 0);
            memset(deformation, 0, sizeof(deformation));
            deformation[0][0] = lateral;
            deformation[1][1] = lambda_y;
            deformation[2][2] = lateral;
            nl_test_neohooke_reference(c10, d1,
                                       (const double (*)[3])deformation,
                                       second_piola, cauchy);
            NL_CHECK(fabs(result.element_strain[0] -
                          0.5 * (lateral * lateral - 1.0)) < 1.0e-8 &&
                         fabs(result.element_strain[1] -
                              0.5 * (lambda_y * lambda_y - 1.0)) <
                             1.0e-8 &&
                         fabs(result.element_strain[2] -
                              0.5 * (lateral * lateral - 1.0)) < 1.0e-8,
                     "CPS4R 单轴 Green-Lagrange 应变应含 Szz=0 确定的 Ezz");
            scale = 1.0;
            for (i = 0; i < 6; ++i) {
                scale = fmax(scale, fabs(cauchy[i]));
            }
            for (i = 0; i < 6; ++i) {
                NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                             1.0e-6 * scale,
                         "CPS4R 单轴 Cauchy 应力应与解析解一致");
            }
            NL_CHECK(fabs(result.element_stress[2]) <= 1.0e-6 * scale,
                     "CPS4R 平面应力超弹性 σzz 应约为零");
            NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                          (lateral - 1.0) * 2.0) < 1.0e-8,
                     "CPS4R 单轴横向位移应与解析 λz 一致");
            NL_CHECK(fabs(1.0 + 2.0 * result.element_strain[2] -
                          lateral * lateral) < 1.0e-9 &&
                         lateral > 0.0,
                     "CPS4R 厚度伸长应满足 λz=sqrt(1+2*Ezz)");
            sum_right = 0.0;
            sum_top = 0.0;
            for (i = 0; i < 3; ++i) {
                sum_right +=
                    result.reactions[(right_nodes[i] - 1) * 3 + 0];
                sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
            }
            NL_CHECK(fabs(sum_right) < 1.0e-7,
                     "CPS4R 平面应力单轴侧边自由反力应为零");
            expected = lambda_y * second_piola[1] * 2.0;
            NL_CHECK(fabs(sum_top - expected) <
                         1.0e-7 * fmax(1.0, fabs(expected)),
                     "CPS4R 平面应力单轴顶边反力应与解析解一致");
            NL_CHECK(result.max_free_residual < 1.0e-8,
                     "CPS4R 平面应力单轴自由方程残差应收敛");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    /* CAX4R 与 CAX8R 轴对称均匀拉伸解析。 */
    {
        const double lr = 1.1;
        const double lz = 1.05;
        const double volume0 = 3.0 * pi;
        int group;

        for (group = 0; group < 2; ++group) {
            const char *element_type = (group == 0) ? "CAX4R" : "CAX8R";
            const int expected_per_element = (group == 0) ? 1 : 4;
            char base[16384];
            char hyper_material[256];
            double radial_sum = 0.0;
            double axial_sum = 0.0;
            long node_index;
            int point_count;

            NL_REQUIRE(build_2d_axisym_patch_input(
                           base, sizeof(base), element_type, lr, lz),
                       "构造轴对称减缩超弹性均匀拉伸输入失败");
            snprintf(hyper_material, sizeof(hyper_material),
                     "*MATERIAL,NAME=M\n%s",
                     nl_hyperelastic_material_texts[0]);
            NL_REQUIRE(replace_substring_copy(
                           input, sizeof(input), base,
                           "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                           hyper_material),
                       "替换轴对称减缩超弹性材料失败");
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_axisym_%s.inp", element_type);
            status = run_nl_case(name, input, &model, &spec, &result,
                                 &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(result.element_ip_count[0] == expected_per_element,
                     "对称轴减缩超弹性积分点数量应与减缩规则一致");
            memset(deformation, 0, sizeof(deformation));
            deformation[0][0] = lr;
            deformation[1][1] = lz;
            deformation[2][2] = lr;
            nl_test_neohooke_reference(
                c10, d1, (const double (*)[3])deformation, second_piola,
                cauchy);
            point_count =
                (int)result.element_ip_offset[model.element_count];
            for (i = 0; i < point_count; ++i) {
                NL_CHECK(fabs(result.element_strain[i * 6 + 0] -
                              0.5 * (lr * lr - 1.0)) < 1.0e-9 &&
                             fabs(result.element_strain[i * 6 + 1] -
                                  0.5 * (lz * lz - 1.0)) < 1.0e-9 &&
                             fabs(result.element_strain[i * 6 + 2] -
                                  0.5 * (lr * lr - 1.0)) < 1.0e-9,
                         "轴对称减缩超弹性积分点应变应为均匀解析值");
                scale = 1.0;
                {
                    int component;

                    for (component = 0; component < 6; ++component) {
                        scale = fmax(scale, fabs(cauchy[component]));
                    }
                    for (component = 0; component < 6; ++component) {
                        NL_CHECK(
                            fabs(result.element_stress[i * 6 + component] -
                                 cauchy[component]) <=
                                1.0e-7 * scale,
                            "轴对称减缩超弹性 Cauchy 应力应与解析解一致");
                    }
                }
            }
            for (node_index = 0; node_index < model.node_count;
                 ++node_index) {
                radial_sum +=
                    result.reactions[node_index * 3 + 0] *
                    model.nodes[node_index].xyz[0];
                axial_sum +=
                    result.reactions[node_index * 3 + 1] *
                    model.nodes[node_index].xyz[1];
            }
            expected =
                lr * (second_piola[0] + second_piola[2]) * volume0;
            NL_CHECK(fabs(radial_sum - expected) <
                         1.0e-7 * fmax(1.0, fabs(expected)),
                     "轴对称减缩超弹性径向反力应满足虚功恒等式");
            expected = lz * second_piola[1] * volume0;
            NL_CHECK(fabs(axial_sum - expected) <
                         1.0e-7 * fmax(1.0, fabs(expected)),
                     "轴对称减缩超弹性轴向反力应满足虚功恒等式");
            NL_CHECK(result.max_free_residual < 1.0e-7,
                     "轴对称减缩超弹性均匀拉伸残差应收敛");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 测试二维减缩超弹性载荷与增量控制：CPS4R/CPE4R 死压力振幅与
 * *STEP,INC=2、*STATIC,DIRECT 联合、INC 上限拒绝、重力与离心参考体力
 * 反力平衡，以及 CPS4R 大压缩自动增量回退与线搜索收敛。
 */
void test_2d_reduced_hyperelastic_loads_increments(void)
{
    char cps4r_mesh[4096];
    char cpe4r_mesh[4096];
    char hyper_input[8192];
    char limited_input[8192];
    char gravity_input[8192];
    char centrifugal_input[8192];
    char compression_input[8192];
    const char *block_meshes[2];
    const char *hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    int mesh_index;
    int status;

    NL_REQUIRE(replace_substring_copy(cps4r_mesh, sizeof(cps4r_mesh),
                                      nl_2d_cps_block_mesh_text, "CPS4",
                                      "CPS4R"),
               "替换 CPS4R 块体网格失败");
    NL_REQUIRE(replace_substring_copy(cpe4r_mesh, sizeof(cpe4r_mesh),
                                      nl_2d_block_mesh_text, "CPE4", "CPE4R"),
               "替换 CPE4R 块体网格失败");
    block_meshes[0] = cps4r_mesh;
    block_meshes[1] = cpe4r_mesh;

    for (mesh_index = 0; mesh_index < 2; ++mesh_index) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        double sum_x;
        double sum_y;
        int node;

        NL_REQUIRE(build_2d_nl_case_text(
                       hyper_input, sizeof(hyper_input),
                       block_meshes[mesh_index], NULL, NULL,
                       hyper_material,
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n",
                       "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,1.\n",
                       ",NLGEOM,INC=2",
                       "*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n", "",
                       "*DLOAD,AMPLITUDE=A1\nTOPEL,P3,10.\n",
                       print_text),
                   "构造减缩超弹性压力振幅输入失败");
        status = run_nl_case("nl_2d_red_hyper_pressure.inp", hyper_input,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 &&
                     result.increment_count == 2 &&
                     result.history_count == 2 &&
                     fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                     fabs(result.history_times[1] - 1.0) < 1.0e-12,
                 "减缩超弹性 *STEP,INC=2 与 *STATIC,DIRECT 应完成两个固定增量");
        NL_CHECK(result.element_ip_count[0] == 1,
                 "减缩超弹性块体应保持单点积分输出");
        sum_y = 0.0;
        for (node = 0; node < model.node_count; ++node) {
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_y - 10.0 *
                              (2.0 + result.displacements[8 * 3 + 0] -
                               result.displacements[6 * 3 + 0])) < 1.0e-5,
                 "减缩超弹性随动压力顶边合力应与当前顶边水平投影平衡");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(replace_substring_copy(
                       limited_input, sizeof(limited_input), hyper_input,
                       "*STEP,NLGEOM,INC=2", "*STEP,NLGEOM,INC=1"),
                   "构造减缩超弹性 INC 上限输入失败");
        status = run_nl_case("nl_2d_red_hyper_inc_limit.inp",
                             limited_input, &model, &spec, &result,
                             &error);
        NL_CHECK(status != CCX_OK && strstr(error.message, "INC") != NULL,
                 "减缩超弹性应遵守 *STEP,INC 增量上限并明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_2d_nl_case_text(
                       gravity_input, sizeof(gravity_input),
                       block_meshes[mesh_index], NULL, NULL,
                       "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                       "50.,0.001\n*DENSITY\n2.\n",
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                       "*STATIC\n", "",
                       "*DLOAD\nE,GRAV,9.81,0.,-1.,0.\n",
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造减缩超弹性重力输入失败");
        status = run_nl_case("nl_2d_red_hyper_gravity.inp", gravity_input,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        sum_y = 0.0;
        for (node = 0; node < model.node_count; ++node) {
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_y - 78.48) < 1.0e-5,
                 "减缩超弹性重力总反力应等于参考体积 rho*g*V");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_2d_nl_case_text(
                       centrifugal_input, sizeof(centrifugal_input),
                       block_meshes[mesh_index], NULL, NULL,
                       "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                       "50.,0.001\n*DENSITY\n2.\n",
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                       "*STATIC\n", "",
                       "*DLOAD\nE,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n",
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造减缩超弹性离心输入失败");
        status = run_nl_case("nl_2d_red_hyper_centrifugal.inp",
                             centrifugal_input, &model, &spec, &result,
                             &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        sum_x = 0.0;
        sum_y = 0.0;
        for (node = 0; node < model.node_count; ++node) {
            sum_x += result.reactions[node * 3 + 0];
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_x + 0.08) < 1.0e-7 &&
                     fabs(sum_y + 0.08) < 1.0e-7,
                 "减缩超弹性离心死载荷总反力应等于参考体力积分的相反数");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;

        NL_REQUIRE(build_2d_nl_case_text(
                       compression_input, sizeof(compression_input),
                       cps4r_mesh, NULL, NULL, hyper_material,
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                       "*STATIC\n1.,1.,1.e-6,1.\n",
                       "*BOUNDARY\nTOP,2,2,-1.2\n", "",
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造 CPS4R 超弹性大压缩输入失败");
        status = run_nl_case("nl_2d_red_hyper_cps4r_compress.inp",
                             compression_input, &model, &spec, &result,
                             &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.increment_count >= 2,
                 "CPS4R 超弹性大压缩未单增量收敛时应自动回退增量");
        NL_CHECK(fabs(result.displacements[(9 - 1) * 3 + 1] + 1.2) <
                     1.0e-8,
                 "CPS4R 超弹性大压缩最终顶边位移应达到规定值");
        NL_CHECK(result.max_free_residual < 1.0e-7,
                 "CPS4R 超弹性大压缩回退收敛后残差应满足容差");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维减缩超弹性结果输出：CPS4R 单点 Green-Lagrange/Cauchy（含
 * 平面应力 Ezz 与 σzz≈0）、常值外推和两个增量历史，CAX8R 2x2 四点均匀
 * 场与双线性外推，以及 .dat/.frd/.sta/.cvg 输出块。
 */
void test_2d_reduced_hyperelastic_output(void)
{
    const double lambda_y = 1.1;
    const double lateral =
        nl_test_neohooke_lateral_stretch(50.0, 0.001, lambda_y, 0);
    char cps4r_mesh[4096];
    char input[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    double scale;
    int node;
    int status;
    int i;

    NL_REQUIRE(replace_substring_copy(cps4r_mesh, sizeof(cps4r_mesh),
                                      nl_2d_cps_block_mesh_text, "CPS4",
                                      "CPS4R"),
               "替换 CPS4R 块体网格失败");
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lateral;
    deformation[1][1] = lambda_y;
    deformation[2][2] = lateral;
    nl_test_neohooke_reference(50.0, 0.001,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_REQUIRE(build_2d_nl_case_text(
                   input, sizeof(input), cps4r_mesh, NULL, NULL,
                   "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                   "50.,0.001\n",
                   "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n",
                   "*BOUNDARY\nTOP,2,2,0.2\n", "",
                   "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
                   "*EL PRINT,ELSET=E\nS,E\n"
                   "*NODE FILE\nU,RF,ROT,NT\n*EL FILE\nS,E\n"),
               "构造 CPS4R 超弹性输出输入失败");
    status = run_nl_case("nl_2d_red_hyper_output.inp", input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count == 2 &&
                 result.history_count == 2 &&
                 result.element_ip_count[0] == 1,
             "CPS4R 超弹性输出应完成两个增量、单点积分并保存历史");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lateral * lateral - 1.0)) < 1.0e-8 &&
                 fabs(result.element_strain[1] - 0.105) < 1.0e-8 &&
                 fabs(result.element_strain[2] -
                      0.5 * (lateral * lateral - 1.0)) < 1.0e-8,
             "CPS4R 平面应力超弹性积分点应变应与解析解一致");
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-6 * scale,
                 "CPS4R 平面应力超弹性积分点 Cauchy 应力应与解析解一致");
    }
    for (node = 0; node < model.node_count; ++node) {
        NL_CHECK(fabs(result.nodal_strain[node * 6 + 2] -
                      0.5 * (lateral * lateral - 1.0)) < 1.0e-6 &&
                     fabs(result.nodal_stress[node * 6 + 1] -
                          cauchy[1]) <= 1.0e-6 * scale &&
                     fabs(result.nodal_stress[node * 6 + 2]) <
                         1.0e-6 * scale,
                 "CPS4R 单点常值外推节点应变和应力应与解析值一致");
    }
    snprintf(base, sizeof(base), "%s/nl_2d_red_hyper_output",
             g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base,
                                      &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path,
                           "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path,
                               "forces (fx,fy,fz) for set NALL") &&
                 file_contains(
                     path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "CPS4R 超弹性 DAT 应包含位移、反力、转角、温度、应力和应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "CPS4R 超弹性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/"
             "TOSTRAIN 块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "CPS4R 超弹性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "CPS4R 超弹性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CAX8R 2x2 四点均匀场与双线性外推。 */
    {
        const double lr = 1.1;
        const double lz = 1.05;
        const double err = 0.5 * (lr * lr - 1.0);
        const double ezz = 0.5 * (lz * lz - 1.0);
        char patch[16384];
        char hyper_material[256];
        int point_count;
        int node_index;

        NL_REQUIRE(build_2d_axisym_patch_input(
                       patch, sizeof(patch), "CAX8R", lr, lz),
                   "构造 CAX8R 超弹性输出输入失败");
        snprintf(hyper_material, sizeof(hyper_material),
                 "*MATERIAL,NAME=M\n%s",
                 nl_hyperelastic_material_texts[0]);
        NL_REQUIRE(replace_substring_copy(
                       input, sizeof(input), patch,
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                       hyper_material),
                   "替换 CAX8R 超弹性材料失败");
        status = run_nl_case("nl_2d_red_hyper_cax8r_output.inp", input,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 &&
                     result.element_ip_count[0] == 4,
                 "CAX8R 超弹性应保持 2x2 四点积分结果");
        point_count =
            (int)result.element_ip_offset[model.element_count];
        for (i = 0; i < point_count; ++i) {
            NL_CHECK(fabs(result.element_strain[i * 6 + 0] - err) <
                         1.0e-9 &&
                         fabs(result.element_strain[i * 6 + 1] - ezz) <
                             1.0e-9 &&
                         fabs(result.element_strain[i * 6 + 2] - err) <
                             1.0e-9,
                     "CAX8R 四点积分超弹性应变应为均匀解析值");
        }
        for (node_index = 0; node_index < model.node_count; ++node_index) {
            NL_CHECK(fabs(result.nodal_strain[node_index * 6] - err) <
                         1.0e-8 &&
                         fabs(result.nodal_strain[node_index * 6 + 1] -
                              ezz) < 1.0e-8 &&
                         fabs(result.nodal_strain[node_index * 6 + 2] -
                              err) < 1.0e-8,
                     "CAX8R 四点双线性外推在均匀超弹性场下应还原节点应变");
        }
        snprintf(base, sizeof(base), "%s/nl_2d_red_hyper_cax8r_output",
                 g_nl_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(path, sizeof(path), "%s.dat", base);
        NL_CHECK(file_contains(path, "stresses (elem, integ.pnt.") &&
                     file_contains(path, "strains (elem, integ.pnt."),
                 "CAX8R 超弹性 DAT 应写出积分点应力应变块");
        snprintf(path, sizeof(path), "%s.frd", base);
        NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                     file_contains(path, " -4  STRESS      6    1") &&
                     file_contains(path, " -4  TOSTRAIN    6    1"),
                 "CAX8R 超弹性 FRD 应写出位移和应力应变块");
        snprintf(path, sizeof(path), "%s.sta", base);
        NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
                 "CAX8R 超弹性应写出 .sta 增量摘要");
        snprintf(path, sizeof(path), "%s.cvg", base);
        NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
                 "CAX8R 超弹性应写出 .cvg 收敛摘要");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维减缩超弹性错误边界：与塑性/蠕变材料共存、温度场、接触/绑定
 * 组合、无效超弹性参数（D_i=0、温度相关数据、N>3）和未启用 NLGEOM
 * 均明确报错；同时确认二维减缩单元 + 线弹性与 StVK 路径回归不受影响。
 */
void test_2d_reduced_hyperelastic_rejections(void)
{
    static const char *const extra_materials[2] = {
        "*ELASTIC\n1000.,0.3\n*PLASTIC\n10.,0.\n20.,0.1\n",
        "*ELASTIC\n1000.,0.3\n*CREEP,LAW=NORTON\n1.e-5,1.,0.\n"
    };
    static const char *const invalid_materials[4] = {
        "*HYPERELASTIC,NEO HOOKE\n50.,-0.1\n",
        "*HYPERELASTIC,NEO HOOKE\n50.,0.001,300.\n",
        "*HYPERELASTIC,OGDEN,N=4\n"
        "1.,2.,1.,2.,1.,2.,0.001,0.002,0.003\n",
        "*HYPERELASTIC,POLYNOMIAL,N=2\n"
        "30.,20.,1.,1.,1.,0.001,0.002,300.\n"
    };
    static const char *const invalid_tokens[4] = {
        "D1", "温度", "N 必须", "温度"
    };
    static const char *const tie_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const contact_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const no_nlgeom_input =
        "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
        "*ELEMENT,TYPE=CPE4R,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    char text[8192];
    char hyper_material[256];
    char name[160];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int type_index;
    int material_index;
    int status;

    snprintf(hyper_material, sizeof(hyper_material),
             "*MATERIAL,NAME=M\n%s", nl_hyperelastic_material_texts[0]);
    for (type_index = 0; type_index < 4; ++type_index) {
        for (material_index = 0; material_index < 2; ++material_index) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                     "50.,0.001\n"
                     "*MATERIAL,NAME=P\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                     "*BOUNDARY\n1,2,2\n"
                     "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                     nl_2d_reduced_meshes[type_index],
                     extra_materials[material_index],
                     nl_2d_reduced_sections[type_index]);
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_reject_%s_mat%d.inp",
                     nl_2d_reduced_type_names[type_index],
                     material_index);
            status = run_nl_case(name, text, &model, &spec, &result,
                                 &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, "塑性或蠕变") != NULL,
                     "二维减缩超弹性与塑性或蠕变材料组合应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        snprintf(text, sizeof(text),
                 "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                 "50.,0.001\n*EXPANSION\n1.e-5\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                 "*BOUNDARY\n%s"
                 "*STEP,NLGEOM\n*STATIC\n"
                 "*TEMPERATURE\nNALL,100.\n*END STEP\n",
                 nl_2d_reduced_meshes[type_index],
                 nl_2d_reduced_sections[type_index],
                 nl_2d_reduced_boundaries[type_index]);
        snprintf(name, sizeof(name), "nl_2d_red_hyper_reject_%s_temp.inp",
                 nl_2d_reduced_type_names[type_index]);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, "温度载荷") != NULL,
                 "二维减缩超弹性与温度载荷组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        for (material_index = 0; material_index < 4; ++material_index) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                     "*BOUNDARY\n%s"
                     "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                     nl_2d_reduced_meshes[type_index],
                     invalid_materials[material_index],
                     nl_2d_reduced_sections[type_index],
                     nl_2d_reduced_boundaries[type_index]);
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_reject_%s_bad%d.inp",
                     nl_2d_reduced_type_names[type_index],
                     material_index);
            status = run_nl_case(name, text, &model, &spec, &result,
                                 &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message,
                                invalid_tokens[material_index]) != NULL,
                     "二维减缩超弹性应按既有规则拒绝无效参数/温度/N>3");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    status = run_nl_case("nl_2d_red_hyper_reject_no_nlgeom.inp",
                         no_nlgeom_input, &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "NLGEOM") != NULL,
             "二维减缩超弹性未启用 *STEP,NLGEOM 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        const char *templates[2] = {tie_input, contact_input};
        int template_index;

        for (template_index = 0; template_index < 2; ++template_index) {
            for (type_index = 0; type_index < 4; ++type_index) {
                char replaced_type[8192];

                if (type_index == 3) {
                    char with_midnodes[8192];

                    NL_REQUIRE(replace_substring_copy(
                                   with_midnodes, sizeof(with_midnodes),
                                   templates[template_index],
                                   "12,5,1,0\n",
                                   "12,5,1,0\n13,5.5,0,0\n14,6,0,0\n"
                                   "15,6,0,0\n16,5,0,0\n"),
                               "添加 CAX8R 边中节点失败");
                    NL_REQUIRE(replace_substring_copy(
                                   replaced_type, sizeof(replaced_type),
                                   with_midnodes,
                                   "*ELEMENT,TYPE=CPE4,ELSET=E2\n"
                                   "2,9,10,11,12\n",
                                   "*ELEMENT,TYPE=CAX8R,ELSET=E2\n"
                                   "2,9,10,11,12,13,14,15,16\n"),
                               "替换 CAX8R 接触拒绝单元失败");
                } else {
                    NL_REQUIRE(replace_substring_copy(
                                   replaced_type, sizeof(replaced_type),
                                   templates[template_index], "CPE4",
                                   nl_2d_reduced_type_names[type_index]),
                               "替换二维减缩接触拒绝单元类型失败");
                }
                NL_REQUIRE(replace_substring_copy(
                               text, sizeof(text), replaced_type,
                               "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                               hyper_material),
                           "替换二维减缩接触拒绝超弹性材料失败");
                snprintf(name, sizeof(name),
                         "nl_2d_red_hyper_reject_contact_%d_%s.inp",
                         template_index,
                         nl_2d_reduced_type_names[type_index]);
                status = run_nl_case(name, text, &model, &spec, &result,
                                     &error);
                NL_CHECK(status != CCX_OK &&
                             strstr(error.message, "接触或绑定") != NULL,
                         "二维减缩超弹性与接触/绑定组合应明确报错");
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
}

/*
 * 测试轴对称减缩单元 CAX4R/CAX8R 超弹性厚壁圆筒大变形内压：与同网格
 * 完全积分 CAX4/CAX8 对比内壁径向位移，核对积分点数量（CAX4R 单点、
 * CAX8R 2x2 四点）、轴向反力平衡与自由方程残差收敛。
 */
void test_2d_reduced_hyperelastic_cylinder(void)
{
    const int radial_count = 4;
    const double pressure = 50.0;
    char base[16384];
    char text[16384];
    char hyper_material[256];
    double inner_displacement[4];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int group;
    int status;

    snprintf(hyper_material, sizeof(hyper_material),
             "*MATERIAL,NAME=M\n%s", nl_hyperelastic_material_texts[0]);
    for (group = 0; group < 4; ++group) {
        int expected_points;

        if (group == 0) {
            expected_points = 1;
        } else if (group == 1) {
            expected_points = 4;
        } else if (group == 2) {
            expected_points = 4;
        } else {
            expected_points = 9;
        }

        if (group < 2) {
            NL_REQUIRE(build_2d_axisym_cylinder_input(
                           base, sizeof(base), radial_count, pressure),
                       "构造轴对称超弹性厚壁圆筒输入失败");
            NL_REQUIRE(replace_substring_copy(
                           text, sizeof(text), base,
                           "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                           hyper_material),
                       "替换轴对称超弹性厚壁圆筒材料失败");
            if (group == 0) {
                NL_REQUIRE(replace_substring_copy(
                               base, sizeof(base), text, "TYPE=CAX4,",
                               "TYPE=CAX4R,"),
                           "替换 CAX4R 圆筒单元类型失败");
                snprintf(text, sizeof(text), "%s", base);
            }
        } else {
            NL_REQUIRE(build_2d_axisym_cylinder_cax8_input(
                           base, sizeof(base), radial_count, pressure),
                       "构造轴对称超弹性 CAX8R 圆筒输入失败");
            NL_REQUIRE(replace_substring_copy(
                           text, sizeof(text), base,
                           "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                           hyper_material),
                       "替换轴对称超弹性 CAX8R 圆筒材料失败");
            if (group == 3) {
                NL_REQUIRE(replace_substring_copy(
                               base, sizeof(base), text, "TYPE=CAX8R,",
                               "TYPE=CAX8,"),
                           "替换 CAX8 圆筒单元类型失败");
                snprintf(text, sizeof(text), "%s", base);
            }
        }
        status = run_nl_case("nl_2d_red_hyper_cylinder.inp", text,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 &&
                     result.element_ip_count[0] == expected_points &&
                     result.max_free_residual < 1.0e-4,
                 "轴对称减缩超弹性厚壁圆筒应使用减缩积分并收敛");
        NL_CHECK(result.displacements[0] > 0.03 &&
                     fabs(result.reactions[1]) < 1.0e-4,
                 "轴对称减缩超弹性厚壁圆筒内压应产生正径向位移且轴向"
                 "反力为零");
        inner_displacement[group] = result.displacements[0];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    NL_CHECK(fabs(inner_displacement[0] - inner_displacement[1]) <=
                 5.0e-2 * fmax(1.0, fabs(inner_displacement[1])),
             "CAX4R 超弹性厚壁圆筒内壁位移应与 CAX4 完全积分一致");
    NL_CHECK(fabs(inner_displacement[2] - inner_displacement[3]) <=
                 5.0e-2 * fmax(1.0, fabs(inner_displacement[3])),
             "CAX8R 超弹性厚壁圆筒内壁位移应与 CAX8 完全积分一致");
}
