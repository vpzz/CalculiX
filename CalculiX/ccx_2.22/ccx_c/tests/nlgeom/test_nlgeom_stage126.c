#include "test_nlgeom_common.h"

/*
 * 构造三维单单元立方体输入。
 * buffer：输出缓冲区；size：缓冲区大小；material：材料块；
 * step_keyword：*STEP 后附加选项；step_block：分析步额外内容。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int s126_build_case(char *buffer, size_t size, const char *material,
                           const char *step_keyword,
                           const char *step_block)
{
    int length = snprintf(
        buffer, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "%s"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP%s\n*STATIC\n1.,1.\n%s*NODE PRINT,NSET=NALL\nU,RF\n"
        "*END STEP\n",
        material, step_keyword, step_block);
    return length > 0 && (size_t)length < size;
}

/*
 * 测试阶段126几何/材料非线性边界：各向异性弹性与塑性组合仅支持三维实体
 * 小应变静力，NLGEOM 明确拒绝；小应变非线性静力压力按参考构型死载荷计算。
 */
void test_stage126_anisotropic_plastic_boundaries(void)
{
    static const char *const anisotropic_plastic =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1200.,400.,1200.,400.,400.,1200.,500.,600.,700.\n"
        "*PLASTIC\n100.,0.\n200.,0.1\n";
    static const char *const anisotropic_elastic =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1200.,400.,1200.,400.,400.,1200.,500.,600.,700.\n";
    static const char *const isotropic_high_yield =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*PLASTIC\n1.e9,0.\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    int i;
    int status;

    NL_REQUIRE(s126_build_case(text, sizeof(text), anisotropic_plastic,
                               ",NLGEOM", ""),
               "构造各向异性塑性 NLGEOM 输入失败");
    status = run_nl_case("nl_s126_aniso_plastic.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK &&
                 (strstr(error.message, "NLGEOM") != NULL ||
                  strstr(error.message, "几何非线性") != NULL),
             "各向异性弹性与 *PLASTIC 组合应明确拒绝 NLGEOM");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(s126_build_case(text, sizeof(text), anisotropic_elastic,
                               ",NLGEOM", ""),
               "构造各向异性弹性 NLGEOM 输入失败");
    status = run_nl_case("nl_s126_aniso_elastic.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK &&
                 (strstr(error.message, "NLGEOM") != NULL ||
                  strstr(error.message, "几何非线性") != NULL),
             "各向异性线弹性仍应明确拒绝 NLGEOM");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(s126_build_case(text, sizeof(text), isotropic_high_yield, "",
                               "*DLOAD\n1,P2,100.\n"),
               "构造小应变非线性压力输入失败");
    status = run_nl_case("nl_s126_dead_pressure.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    NL_CHECK(fabs(fabs(reaction_sum) - 100.0) < 1.0e-4 &&
                 result.is_material_nonlinear == 1,
             "小应变材料非线性压力应使用参考构型面积死载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
