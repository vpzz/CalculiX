#include "test_nlgeom_common.h"

/*
 * 构造单 M3D4 方膜单轴拉伸输入并运行。
 * name：测试文件名；nlgeom：非零时使用 *STEP,NLGEOM；load：右端总 x 载荷；
 * model、spec、result：输出对象；error：错误对象。
 * 返回值：分析成功返回 CCX_OK，否则返回相应错误码。
 */
static int membrane_run_axial(const char *name, int nlgeom, double load,
                              CcxModel *model, CcxAnalysisSpec *spec,
                              CcxStaticResult *result, CcxError *error)
{
    char text[2048];

    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=M3D4,ELSET=EALL\n1,1,2,3,4\n"
             "*NSET,NSET=LEFT\n1,4\n"
             "*NSET,NSET=RIGHT\n2,3\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\nNALL,3,3\nLEFT,1,1\n1,2,2\n"
             "*STEP%s\n*STATIC\n*CLOAD\n2,1,%.17g\n3,1,%.17g\n"
             "*END STEP\n", nlgeom ? ",NLGEOM" : "", load * 0.5,
             load * 0.5);
    return run_nl_case(name, text, model, spec, result, error);
}

/*
 * 检查薄膜单元小载荷 NLGEOM 与线性一致、大变形 Green-Lagrange 解析应力、
 * 四象限固定方膜横向加载收敛/平衡/非线性刚度趋势。
 * 无参数、无返回值；检查结果计入 nlgeom 测试计数。
 */
void test_nlgeom_membrane(void)
{
    CcxModel linear_model;
    CcxModel nl_model;
    CcxModel model;
    CcxAnalysisSpec linear_spec;
    CcxAnalysisSpec nl_spec;
    CcxAnalysisSpec spec;
    CcxStaticResult linear_result;
    CcxStaticResult nl_result;
    CcxStaticResult result;
    CcxError error;
    double max_diff;
    double deflections[2];
    double loads[2] = {-1.0e-3, -2.0e-3};
    char text[4096];
    char bc[2048];
    size_t used;
    int status;
    int i;
    int step;
    double lambda_x = 1.2;
    double e11 = 0.5 * (lambda_x * lambda_x - 1.0);
    double e22 = -0.3 * e11;
    double lambda_y = sqrt(1.0 + 2.0 * e22);
    double xy[4][2] = {{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}};

    status = membrane_run_axial("membrane_nl_linear.inp", 0, 1.0e-4,
                                &linear_model, &linear_spec, &linear_result,
                                &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = membrane_run_axial("membrane_nl_small.inp", 1, 1.0e-4,
                                &nl_model, &nl_spec, &nl_result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(nl_result.is_nonlinear == 1,
             "薄膜 *STEP,NLGEOM 结果应标记为非线性分析");
    max_diff = array_max_abs_difference(linear_result.displacements,
                                        nl_result.displacements,
                                        (size_t)linear_model.node_count * 3);
    NL_CHECK(max_diff < 1.0e-9,
             "薄膜小载荷 NLGEOM 位移应与线性膜结果一致");
    ccx_static_result_free(&nl_result);
    ccx_analysis_spec_free(&nl_spec);
    ccx_model_free(&nl_model);
    ccx_static_result_free(&linear_result);
    ccx_analysis_spec_free(&linear_spec);
    ccx_model_free(&linear_model);

    used = 0;
    for (i = 0; i < 4; ++i) {
        double ux = (lambda_x - 1.0) * xy[i][0];
        double uy = (lambda_y - 1.0) * xy[i][1];
        append_format(bc, sizeof(bc), &used,
                      "%d,1,1,%.17g\n%d,2,2,%.17g\n", i + 1, ux, i + 1, uy);
    }
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=M3D4,ELSET=EALL\n1,1,2,3,4\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\nNALL,3,3\n%s"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bc);
    status = run_nl_case("membrane_nl_green.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.nodal_stress[0] - 1000.0 * e11) < 1.0e-3 &&
                 fabs(result.nodal_stress[1]) < 1.0e-3,
             "薄膜大变形二阶 PK 应力应满足 S11=E*E11、S22=0");
    NL_CHECK(fabs(result.nodal_strain[0] - e11) < 1.0e-9 &&
                 fabs(result.nodal_strain[1] - e22) < 1.0e-9,
             "薄膜大变形结果应输出 Green-Lagrange 面内应变");
    NL_CHECK(fabs(result.displacements[3] - (lambda_x - 1.0)) < 1.0e-9 &&
                 fabs(result.displacements[7] - (lambda_y - 1.0)) < 1.0e-9,
             "薄膜大变形指定位移应保持给定均匀伸缩");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    used = 0;
    append_format(bc, sizeof(bc), &used,
                  "*NODE,NSET=NALL\n"
                  "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                  "5,-1,1,0\n6,-1,0,0\n7,-1,-1,0\n8,0,-1,0\n9,1,-1,0\n"
                  "*ELEMENT,TYPE=M3D4,ELSET=EALL\n"
                  "1,1,2,3,4\n2,1,4,5,6\n3,1,6,7,8\n4,1,8,9,2\n"
                  "*NSET,NSET=NFIX\n2,3,4,5,6,7,8,9\n"
                  "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
                  "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.01\n"
                  "*BOUNDARY\nNFIX,1,3\n");
    for (step = 0; step < 2; ++step) {
        char case_text[4096];
        size_t case_used = 0;

        append_format(case_text, sizeof(case_text), &case_used, "%s", bc);
        append_format(case_text, sizeof(case_text), &case_used,
                      "*STEP,NLGEOM\n*STATIC\n*CLOAD\n1,3,%.17g\n"
                      "*END STEP\n", loads[step]);
        status = run_nl_case("membrane_nl_transverse.inp", case_text,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 &&
                     result.max_free_residual < 1.0e-6,
                 "四象限方膜横向载荷应非线性收敛且残差较小");
        {
            double reaction_sum = 0.0;
            for (i = 0; i < model.node_count; ++i) {
                reaction_sum += result.reactions[i * 3 + 2];
            }
            NL_CHECK(fabs(reaction_sum - (-loads[step])) < 1.0e-6,
                     "四象限方膜横向载荷支反力合力应平衡外加集中力");
        }
        NL_CHECK(fabs(result.displacements[0]) < 1.0e-10 &&
                     fabs(result.displacements[1]) < 1.0e-10,
                 "对称四象限方膜中心面内位移应为零");
        deflections[step] = result.displacements[2];
        NL_CHECK(deflections[step] < -1.0e-4 &&
                     deflections[step] > -5.0e-2,
                 "四象限方膜中心横向位移应为有限负值");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    NL_CHECK(fabs(deflections[1]) > fabs(deflections[0]) &&
                 fabs(deflections[1]) < 1.6 * fabs(deflections[0]),
             "横向载荷加倍时薄膜挠度应增大但小于线性比例（几何非线性刚化）");
}
