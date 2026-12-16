#include "test_core_common.h"
#include "material.h"

/*
 * 阶段103测试用最小材料模型前缀：两节点桁架单元与材料定义，密度块由
 * 各用例在材料块后插入；后缀给出截面与静力步。
 */
static const char *const stage103_prefix =
    "*NODE\n1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";

static const char *const stage103_suffix =
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n"
    "*STEP\n*STATIC\n*END STEP\n";

/*
 * 测试温度相关 *DENSITY 的解析、材料密度温度插值与错误边界。
 * 无参数、无返回值；检查结果计入核心测试计数。
 */
void test_stage103_density_temperature(void)
{
    static const char *const density_ok =
        "*DENSITY\n7.8E-9,0.\n1.0E-8,500.\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxMaterial resolved;
    double density = 0.0;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", stage103_prefix,
                     density_ok, stage103_suffix) < (int)sizeof(text),
            "构造温度相关密度解析输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_text_case("stage103_density_ok.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.material_count == 1 &&
              model.materials[0].density_temperature_dependent == 1 &&
              model.materials[0].density_point_count == 2 &&
              fabs(model.materials[0].density - 7.8E-9) < 1.0e-20,
          "温度相关 *DENSITY 应保存两个数据点及首点常值密度");
    status = ccx_material_density_temperature(&model.materials[0], 250.0,
                                              &density, &error);
    CHECK(status == CCX_OK && fabs(density - 8.9E-9) < 1.0e-18,
          "密度应随温度线性插值");
    status = ccx_material_density_temperature(&model.materials[0], 2000.0,
                                              &density, &error);
    CHECK(status == CCX_OK && fabs(density - 1.0E-8) < 1.0e-19,
          "超过最高温度数据点应取端点密度");
    status = ccx_material_resolve_temperature(&model.materials[0], 250.0,
                                              &resolved, &error);
    CHECK(status == CCX_OK && fabs(resolved.density - 8.9E-9) < 1.0e-18,
          "材料温度解析应更新解析副本密度");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const char *const density_constant = "*DENSITY\n2.5\n";
        REQUIRE(snprintf(text, sizeof(text), "%s%s%s", stage103_prefix,
                         density_constant, stage103_suffix) <
                    (int)sizeof(text),
                "构造常值密度解析输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_text_case("stage103_density_const.inp", text, &model,
                                 &spec, &error);
        CHECK(status == CCX_OK &&
                  model.materials[0].density_temperature_dependent == 0 &&
                  fabs(model.materials[0].density - 2.5) < 1.0e-12,
              "单字段 *DENSITY 应保持常值密度语义");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        static const struct {
            const char *name;
            const char *density;
            const char *needle;
        } cases[] = {
            {"stage103_density_order.inp", "*DENSITY\n1.,0.\n0.5,0.\n",
             "严格递增"},
            {"stage103_density_mix.inp", "*DENSITY\n1.\n2.,500.\n",
             "混合"},
            {"stage103_density_dup.inp", "*DENSITY\n1.\n2.\n", "只能有一行"},
            {"stage103_density_fields.inp", "*DENSITY\n1.,0.,2.\n", "密度"},
            {"stage103_density_nonpos.inp", "*DENSITY\n0.\n", "正"}
        };
        int i;

        for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); ++i) {
            REQUIRE(snprintf(text, sizeof(text), "%s%s%s", stage103_prefix,
                             cases[i].density, stage103_suffix) <
                        (int)sizeof(text),
                    "构造密度错误用例失败");
            expect_parse_failure(cases[i].name, text, cases[i].needle);
        }
    }
}

/*
 * 测试 *CONTACT FILE,CELS 组合解析、频率与节点集过滤，以及未实现分量和
 * 缺少分量行的明确拒绝。
 * 无参数、无返回值；检查结果计入核心测试计数。
 */
void test_stage103_contact_file_cels_parser(void)
{
    static const char *const base =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text),
                     "%s*STEP\n*STATIC\n*CONTACT FILE,FREQUENCY=2,NSET=NSLAV\n"
                     "CDIS,CSTRESS,CELS\n*END STEP\n", base) <
                (int)sizeof(text),
            "构造 CONTACT FILE CELS 组合输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_text_case("stage103_cfile_ok.inp", text, &model, &spec,
                             &error);
    CHECK(status == CCX_OK && spec.contact_file_cdisp == 1 &&
              spec.contact_file_cstress == 1 && spec.contact_file_cels == 1 &&
              fabs(spec.contact_file_frequency - 2.0) < 1.0e-12 &&
              strcmp(spec.contact_file_nset, "NSLAV") == 0,
          "*CONTACT FILE 应组合解析 CDIS/CSTRESS/CELS、频率与 NSET");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    {
        static const struct {
            const char *name;
            const char *step;
            const char *needle;
        } cases[] = {
            {"stage103_cfile_cnum.inp",
             "*STEP\n*STATIC\n*CONTACT FILE\nCNUM\n*END STEP\n", "尚未实现"},
            {"stage103_cfile_cf.inp",
             "*STEP\n*STATIC\n*CONTACT FILE\nCF,CELS\n*END STEP\n", "尚未实现"},
            {"stage103_cfile_unknown.inp",
             "*STEP\n*STATIC\n*CONTACT FILE\nCBOGUS\n*END STEP\n", "不支持"},
            {"stage103_cfile_missing.inp",
             "*STEP\n*STATIC\n*CONTACT FILE\n*END STEP\n", "缺少输出分量行"}
        };
        int i;

        for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); ++i) {
            REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                             cases[i].step) < (int)sizeof(text),
                    "构造 CONTACT FILE 错误用例失败");
            expect_parse_failure(cases[i].name, text, cases[i].needle);
        }
    }
}
