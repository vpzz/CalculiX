#include "test_nlgeom_common.h"

/*
 * 非线性静力对 ORTHO/ANISO 热膨胀材料的明确拒绝测试。
 * 覆盖几何非线性 NLGEOM、小应变非线性入口、J2 塑性、Norton 蠕变、
 * 接触对与绑定组合，验证错误信息清晰且不静默继续计算。
 */

static const char *const nl_exp_mesh3d =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";

/*
 * 解析并断言输入失败且错误信息包含指定关键字。
 * name：输入文件名；text：完整输入；needle：错误信息关键字。
 */
static void expect_nl_expansion_parse_failure(const char *name,
                                              const char *text,
                                              const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case(name, text, &model, &spec, &error);
    NL_CHECK(status != CCX_OK, "各向异性热膨胀非线性组合应被明确拒绝");
    if (status != CCX_OK && needle != NULL) {
        if (strstr(error.message, needle) == NULL) {
            fprintf(stderr, "  输入 %s 错误信息不符合预期：%s\n", name,
                    error.message);
        }
        NL_CHECK(strstr(error.message, needle) != NULL,
                 "错误信息应指出具体拒绝原因");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 NLGEOM/J2/蠕变/接触/绑定与 ORTHO/ANISO 膨胀组合的拒绝。
 */
void test_nlgeom_anisotropic_expansion_rejections(void)
{
    static const char *const mesh = nl_exp_mesh3d;
    static const char *const ortho_elastic =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n";
    static const char *const aniso_elastic =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ANISO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,4e-6,5e-6,6e-6\n";
    static const char *const j2_block =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    static const char *const creep_block =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ANISO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,0.,0.,0.\n"
        "*CREEP,LAW=NORTON\n1.,2.\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int length;
    int status;

    /* NLGEOM 几何非线性输入解析拒绝。 */
    length = snprintf(text, sizeof(text),
                      "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                      "*BOUNDARY\n1,1,3\n2,2,3\n3,3,3\n"
                      "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                      "*END STEP\n",
                      mesh, ortho_elastic);
    NL_REQUIRE(length > 0 && (size_t)length < sizeof(text),
               "构造 NLGEOM ORTHO 输入失败");
    expect_nl_expansion_parse_failure("nl_exp_nlgeom_ortho.inp", text,
                                      "线性静力");

    /* 直接调用非线性静力入口（即使未设置 NLGEOM 标志）也明确拒绝。 */
    length = snprintf(text, sizeof(text),
                      "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                      "*BOUNDARY\n1,1,3\n2,2,3\n3,3,3\n"
                      "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                      "*END STEP\n",
                      mesh, aniso_elastic);
    NL_REQUIRE(length > 0 && (size_t)length < sizeof(text),
               "构造线性静力 ANISO 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_nl_case("nl_exp_direct_entry.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_geometric_static(&model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "非线性") != NULL,
             "非线性静力入口应直接拒绝各向异性热膨胀材料");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* J2 塑性、蠕变与非弹性材料组合解析拒绝。 */
    length = snprintf(text, sizeof(text),
                      "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                      "*BOUNDARY\n1,1,3\n2,2,3\n3,3,3\n"
                      "*STEP\n*STATIC\n*END STEP\n",
                      mesh, j2_block);
    NL_REQUIRE(length > 0 && (size_t)length < sizeof(text),
               "构造 J2 膨胀组合输入失败");
    expect_nl_expansion_parse_failure("nl_exp_j2.inp", text, "PLASTIC");
    length = snprintf(text, sizeof(text),
                      "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                      "*BOUNDARY\n1,1,3\n2,2,3\n3,3,3\n"
                      "*STEP\n*STATIC\n*END STEP\n",
                      mesh, creep_block);
    NL_REQUIRE(length > 0 && (size_t)length < sizeof(text),
               "构造蠕变膨胀组合输入失败");
    expect_nl_expansion_parse_failure("nl_exp_creep.inp", text, "CREEP");

    /* 绑定与接触对组合解析拒绝。 */
    length = snprintf(
        text, sizeof(text),
        "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNALL\n"
        "*SURFACE,NAME=SMAST\n1,S1\n"
        "*TIE,NAME=T1\nSSLAV,SMAST\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,3,3\n"
        "*STEP\n*STATIC\n*END STEP\n",
        mesh, ortho_elastic);
    NL_REQUIRE(length > 0 && (size_t)length < sizeof(text),
               "构造绑定膨胀组合输入失败");
    expect_nl_expansion_parse_failure("nl_exp_tie.inp", text, "接触或绑定");
    length = snprintf(
        text, sizeof(text),
        "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNALL\n"
        "*SURFACE,NAME=SMAST\n1,S1\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,3,3\n"
        "*STEP\n*STATIC\n*END STEP\n",
        mesh, aniso_elastic);
    NL_REQUIRE(length > 0 && (size_t)length < sizeof(text),
               "构造接触膨胀组合输入失败");
    expect_nl_expansion_parse_failure("nl_exp_contact.inp", text,
                                      "接触或绑定");

    /* 二维实体 NLGEOM 组合同样拒绝各向异性膨胀。 */
    length = snprintf(
        text, sizeof(text),
        "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n"
        "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
        ortho_elastic);
    NL_REQUIRE(length > 0 && (size_t)length < sizeof(text),
               "构造二维 NLGEOM 膨胀组合输入失败");
    expect_nl_expansion_parse_failure("nl_exp_2d_nlgeom.inp", text,
                                      "线性静力");

    /* 各向同性 ISO 膨胀仍允许使用 NLGEOM（回归）。 */
    length = snprintf(
        text, sizeof(text),
        "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ISO,ZERO=0.\n1e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,3,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,10.\n*END STEP\n",
        mesh);
    NL_REQUIRE(length > 0 && (size_t)length < sizeof(text),
               "构造 ISO NLGEOM 回归输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_nl_case("nl_exp_iso_nlgeom_ok.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    NL_CHECK(status == CCX_OK,
             "各向同性 *EXPANSION 的 NLGEOM 路径应保持可用");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
