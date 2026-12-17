#include "test_nlgeom_common.h"

/* 构造单 C3D8I 单位立方体顶面压力算例；plastic 非零时附加 *PLASTIC。 */
static int stage115_cube_input(char *buffer, size_t size,
                               const char *step_option, double pressure,
                               int plastic)
{
    int length = snprintf(
        buffer, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n%s"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
        "*STEP%s\n*STATIC\n0.1,1.0,1e-8\n*DLOAD\nEALL,P2,%.17g\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
        plastic ? "*PLASTIC\n100.,0.\n" : "", step_option, pressure);
    return length > 0 && (size_t)length < size;
}

/* 检查 C3D8I NLGEOM 小/中载荷收敛、线性一致性及材料非线性拒绝。 */
void test_stage115_nlgeom_c3d8i(void)
{
    char linear_text[2048];
    char nl_text[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;
    double diff = 0.0;
    double scale = 0.0;

    if (!stage115_cube_input(linear_text, sizeof(linear_text), "", 1.0e-3, 0) ||
        !stage115_cube_input(nl_text, sizeof(nl_text), ",NLGEOM", 1.0e-3, 0)) {
        NL_REQUIRE(0, "构造 C3D8I NLGEOM 输入失败");
    }
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_nl_case("stage115_c3d8i_lin.inp", linear_text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    {
        CcxModel nl_model;
        CcxAnalysisSpec nl_spec;
        CcxStaticResult nl_result;
        int count;

        ccx_error_init(&error);
        ccx_model_init(&nl_model);
        ccx_analysis_spec_init(&nl_spec);
        ccx_static_result_init(&nl_result);
        status = run_nl_case("stage115_c3d8i_nl.inp", nl_text, &nl_model,
                             &nl_spec, &nl_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(nl_model.node_count == 11 && nl_result.is_nonlinear &&
                     nl_result.internal_forces != NULL &&
                     nl_result.max_free_residual < 1.0e-8,
                 "C3D8I NLGEOM 小载荷应生成内部节点、收敛并保存内部反力");
        count = (int)nl_model.node_count * 3;
        for (i = 0; i < count; ++i) {
            double d = fabs(nl_result.displacements[i] -
                            result.displacements[i]);
            if (d > diff) {
                diff = d;
            }
            if (fabs(result.displacements[i]) > scale) {
                scale = fabs(result.displacements[i]);
            }
        }
        NL_CHECK(diff < 1.0e-6 * fmax(1.0, scale),
                 "C3D8I 小载荷 NLGEOM 位移应与线性静力一致");
        ccx_static_result_free(&nl_result);
        ccx_analysis_spec_free(&nl_spec);
        ccx_model_free(&nl_model);
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    if (!stage115_cube_input(nl_text, sizeof(nl_text), ",NLGEOM", 20.0, 0)) {
        NL_REQUIRE(0, "构造 C3D8I 中等压力输入失败");
    }
    status = run_nl_case("stage115_c3d8i_nl_big.inp", nl_text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear && result.increment_count >= 1 &&
                 isfinite(result.displacements[5 * 3 + 2]) &&
                 fabs(result.displacements[5 * 3 + 2]) > 1.0e-3,
             "C3D8I NLGEOM 中等压力应得到非零收敛变形");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    if (!stage115_cube_input(nl_text, sizeof(nl_text), ",NLGEOM", 1.0e-3, 1)) {
        NL_REQUIRE(0, "构造 C3D8I 塑性拒绝输入失败");
    }
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_nl_case("stage115_c3d8i_plastic.inp", nl_text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "C3D8I") != NULL &&
                 strstr(error.message, "材料非线性") != NULL,
             "C3D8I 与材料非线性组合应明确拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
