#include "test_core_common.h"

/*
 * 阶段133 *MOHR COULOMB 与 *MOHR COULOMB HARDENING 解析及错误边界测试。
 */
#define S133_MESH                                                            \
    "*NODE,NSET=NALL\n"                                                      \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                  \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                  \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
#define S133_STEP "*STEP\n*STATIC\n*END STEP\n"

/*
 * 解析由网格、材料、截面和分析步组成的输入文本。
 * name：测试文件名；material：材料块文本；step_block：分析步文本（可为
 * 完整 *STEP 块或步内额外关键字）；model、spec：输出模型与分析请求；
 * error：错误对象。返回值：解析成功返回 CCX_OK，否则返回错误码。
 */
static int s133_parse_case(const char *name, const char *material,
                           const char *step_block, CcxModel *model,
                           CcxAnalysisSpec *spec, CcxError *error)
{
    char text[4096];
    int length;

    length = snprintf(text, sizeof(text),
                      "%s%s"
                      "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                      "%s",
                      S133_MESH, material, step_block);
    if (length < 0 || (size_t)length >= sizeof(text)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "构造阶段133输入失败");
        return error->code;
    }
    return parse_text_case(name, text, model, spec, error);
}

/* 检查官方格式、多点硬化曲线及不同 phi/psi 的 k、m 换算与保存。 */
void test_stage133_mohr_coulomb_parser_positive(void)
{
    static const char *const official_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
        "*MOHR COULOMB\n20.,0.\n"
        "*MOHR COULOMB HARDENING\n0.,0.\n0.,1.\n";
    static const char *const hardening_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n21000.,0.26\n"
        "*MOHR COULOMB\n10.,10.\n"
        "*MOHR COULOMB HARDENING\n10.,0.\n50.,0.2\n100.,1.\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = s133_parse_case("stage133_official.inp", official_material,
                             S133_STEP, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.material_count == 1, "应解析出一个材料");
    CHECK(model.materials[0].mohr_coulomb_defined == 1 &&
              model.materials[0].mohr_hardening_defined == 1 &&
              model.materials[0].mohr_point_count == 2,
          "官方 Mohr-Coulomb 材料标记与曲线点数应正确");
    CHECK(fabs(model.materials[0].mohr_coulomb_k - 2.039606729) < 1.0e-8 &&
              fabs(model.materials[0].mohr_coulomb_m - 1.0) < 1.0e-12,
          "phi=20、psi=0 应换算 k=2.039606729、m=1");
    CHECK(model.materials[0].mohr_points[0].yield_stress == 0.0 &&
              model.materials[0].mohr_points[0].plastic_strain == 0.0 &&
              model.materials[0].mohr_points[1].yield_stress == 0.0 &&
              model.materials[0].mohr_points[1].plastic_strain == 1.0,
          "官方硬化曲线 (0,0)、(0,1) 应按粘聚力、应变顺序保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = s133_parse_case("stage133_hardening.inp", hardening_material,
                             S133_STEP, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].mohr_point_count == 3 &&
              model.materials[0].mohr_points[1].yield_stress == 50.0 &&
              fabs(model.materials[0].mohr_points[1].plastic_strain - 0.2) <
                  1.0e-12 &&
              model.materials[0].mohr_points[2].yield_stress == 100.0 &&
              model.materials[0].mohr_points[2].plastic_strain == 1.0,
          "多点硬化曲线应按输入顺序完整保存");
    CHECK(fabs(model.materials[0].mohr_coulomb_k - 1.420276626) < 1.0e-8 &&
              fabs(model.materials[0].mohr_coulomb_m - 1.420276626) <
                  1.0e-8,
          "phi=psi=10 应换算相同的 k、m=1.420276626");
    CHECK(fabs(model.materials[0].young - 21000.0) < 1.0e-12 &&
              fabs(model.materials[0].poisson - 0.26) < 1.0e-12,
          "Mohr-Coulomb 应与同材料 *ELASTIC 常量组合");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查关键字位置、选项、字段、数值、角度、曲线及材料组合错误边界。 */
void test_stage133_mohr_coulomb_parser_errors(void)
{
    typedef struct S133ErrorCase {
        const char *name;
        const char *material;
        const char *step_block;
        const char *token;
    } S133ErrorCase;
    static const S133ErrorCase cases[] = {
        {"stage133_in_step.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n",
         "*STEP\n*STATIC\n*MOHR COULOMB\n20.,0.\n*END STEP\n",
         "所有 *STEP 之前"},
        {"stage133_after_step.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n0.,0.\n",
         S133_STEP "*MOHR COULOMB\n20.,0.\n", "结束"},
        {"stage133_no_material.inp", "",
         "*MOHR COULOMB\n20.,0.\n" S133_STEP, "MATERIAL"},
        {"stage133_duplicate.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n0.,0.\n"
         "*MOHR COULOMB\n10.,0.\n", S133_STEP, "重复"},
        {"stage133_option.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB,FOO=1\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n0.,0.\n", S133_STEP,
         "不支持选项"},
        {"stage133_short.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.\n"
         "*MOHR COULOMB HARDENING\n0.,0.\n", S133_STEP, "两个字段"},
        {"stage133_long.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.,100.\n"
         "*MOHR COULOMB HARDENING\n0.,0.\n", S133_STEP, "两个字段"},
        {"stage133_nonnumeric.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\nx,0.\n", S133_STEP, "有限数"},
        {"stage133_nonfinite.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n1.e999,0.\n", S133_STEP, "有限数"},
        {"stage133_phi_zero.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n0.,0.\n", S133_STEP, "内摩擦角"},
        {"stage133_phi_90.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n90.,0.\n", S133_STEP, "内摩擦角"},
        {"stage133_psi_neg.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,-1.\n", S133_STEP, "剪胀角"},
        {"stage133_psi_90.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,90.\n", S133_STEP, "剪胀角"},
        {"stage133_missing_curve.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n", S133_STEP,
         "缺少 *MOHR COULOMB HARDENING"},
        {"stage133_hardening_no_mohr.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB HARDENING\n10.,0.\n", S133_STEP, "必须紧跟"},
        {"stage133_hardening_dup.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n10.,0.\n"
         "*MOHR COULOMB HARDENING\n10.,0.\n", S133_STEP, "重复"},
        {"stage133_hardening_empty.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n", S133_STEP, "缺少数据行"},
        {"stage133_hardening_fields.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n10.,0.,100.\n", S133_STEP,
         "两个字段"},
        {"stage133_hardening_nonnumeric.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\nx,0.\n", S133_STEP, "有限数"},
        {"stage133_hardening_neg_cohesion.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n-1.,0.\n", S133_STEP, "粘聚力"},
        {"stage133_hardening_neg_strain.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n10.,-0.1\n", S133_STEP,
         "等效塑性应变"},
        {"stage133_hardening_first_strain.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n10.,0.1\n", S133_STEP,
         "第一个数据点"},
        {"stage133_hardening_order.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n10.,0.\n20.,0.\n", S133_STEP,
         "严格递增"},
        {"stage133_with_plastic.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n0.,0.\n"
         "*PLASTIC\n200.,0.\n", S133_STEP, "MOHR COULOMB"},
        {"stage133_plastic_before.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*PLASTIC\n200.,0.\n*MOHR COULOMB\n20.,0.\n", S133_STEP,
         "MOHR COULOMB"},
        {"stage133_with_creep.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n0.,0.\n"
         "*CREEP\n1.,1.\n", S133_STEP, "MOHR COULOMB"},
        {"stage133_with_hyper.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.\n"
         "*MOHR COULOMB\n20.,0.\n"
         "*MOHR COULOMB HARDENING\n0.,0.\n"
         "*HYPERELASTIC,NEO HOOKE\n50.,0.001\n", S133_STEP,
         "HYPERELASTIC"},
        {"stage133_temp_elastic.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.,20.\n100000.,0.,100.\n"
         "*MOHR COULOMB\n20.,0.\n", S133_STEP, "温度相关"}
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxError error;
        int status;

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = s133_parse_case(cases[i].name, cases[i].material,
                                 cases[i].step_block, &model, &spec, &error);
        CHECK(status != CCX_OK, "错误输入应被解析器拒绝");
        if (status != CCX_OK && strstr(error.message, cases[i].token) == NULL) {
            fprintf(stderr, "  输入 %s 的错误信息不符合预期：%s\n",
                    cases[i].name, error.message);
        }
        CHECK(status != CCX_OK &&
                  strstr(error.message, cases[i].token) != NULL,
              "错误信息未指出具体问题");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
