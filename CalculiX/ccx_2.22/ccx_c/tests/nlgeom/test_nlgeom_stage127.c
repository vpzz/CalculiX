#include "test_nlgeom_common.h"

/*
 * 构造三维单单元立方体输入。
 * buffer：输出缓冲区；size：缓冲区大小；material：材料块；
 * step_keyword：*STEP 后附加选项；step_block：分析步额外内容。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int s127_build_case(char *buffer, size_t size, const char *material,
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
 * 构造二维平面应变单四边形各向异性蠕变输入。
 * buffer：输出缓冲区；size：缓冲区大小；material：材料块。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int s127_build_plane(char *buffer, size_t size, const char *material)
{
    int length = snprintf(
        buffer, size,
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n"
        "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*STEP\n*STATIC\n*END STEP\n",
        material);
    return length > 0 && (size_t)length < size;
}

/*
 * 测试阶段127边界：各向异性弹性+*CREEP 的 NLGEOM 明确拒绝，二维实体
 * 各向异性+*CREEP 组合在小应变入口明确拒绝。
 */
void test_stage127_anisotropic_creep_boundaries(void)
{
    static const char *const anisotropic_creep =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1000.,0.,1200.,0.,0.,900.,500.,400.,450.\n"
        "*CREEP\n1.e-3,1.,0.\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    NL_REQUIRE(s127_build_case(text, sizeof(text), anisotropic_creep,
                               ",NLGEOM", ""),
               "构造各向异性蠕变 NLGEOM 输入失败");
    status = run_nl_case("nl_s127_ani_creep_nlgeom.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK &&
                 (strstr(error.message, "NLGEOM") != NULL ||
                  strstr(error.message, "几何非线性") != NULL),
             "各向异性弹性与 *CREEP 组合应明确拒绝 NLGEOM");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(s127_build_plane(text, sizeof(text), anisotropic_creep),
               "构造二维各向异性蠕变拒绝输入失败");
    status = run_nl_case("nl_s127_2d_creep_reject.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "CREEP") != NULL,
             "二维实体各向异性弹性与 *CREEP 组合应明确拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
