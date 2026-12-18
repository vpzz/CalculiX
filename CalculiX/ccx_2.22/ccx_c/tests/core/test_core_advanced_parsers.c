#include "test_core_common.h"

/*
 * 检查 *ELASTIC,TYPE=ENGINEERING CONSTANTS 的工程常数顺序、柔度求逆得到的
 * 刚度矩阵、旧格式 8+1 数据行、单行/别名、温度数据、方向/分布组合以及
 * 字段、数值、正定、温度和材料组合错误边界。
 */
void test_engineering_constants_parser(void)
{
    static const char *const mesh3d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    static const char *const section_step =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const old_format =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.\n";
    static const char *const single_format =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n";
    static const char *const isotropic_equivalent =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,1000.,1000.,0.3,0.3,0.3,384.61538461538464,"
        "384.61538461538464\n"
        "384.61538461538464\n";
    static const char *const temperature_material =
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.,20.\n"
        "2000.,4000.,6000.,0.2,0.1,0.15,800.,1000.\n"
        "1200.,80.\n";
    static const char *const single_temperature_material =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.,20.\n";
    static const char *const orientation_material =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n";
    static const char *const oriented_section =
        "*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const distributed_section =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const bad_nonpositive_e =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "0.,2000.,3000.,0.2,0.1,0.15,400.,500.\n600.\n";
    static const char *const bad_nonpositive_g =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,-500.\n600.\n";
    static const char *const bad_poisson =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,1000.,1000.,1.1,0.,0.,400.,500.\n600.\n";
    static const char *const nonincreasing_temperature =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.,100.\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.,50.\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    /* 旧程序格式：第一行 8 个常数，第二行 G23，检查柔度求逆后的全部项。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, old_format, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_old_format.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.material_count == 1, "应解析一个工程常数材料");
    CHECK(model.materials[0].elastic_defined &&
              model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
              model.materials[0].young == 0.0 &&
              model.materials[0].poisson == 0.0,
          "工程常数材料应保存 ENGINEERING 类型并清零各向同性参数");
    CHECK(fabs(model.materials[0].elastic_matrix[0] - 1152.6990754548165) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[1] - 530.8678795108858) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[2] - 465.2549955263943) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[7] - 2314.345362362064) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[8] - 679.9880703847302) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[14] -
                   3292.5738144944826) < 1.0e-9,
          "工程常数正应力刚度项应与柔度矩阵求逆一致");
    CHECK(fabs(model.materials[0].elastic_matrix[6] -
               model.materials[0].elastic_matrix[1]) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[12] -
                   model.materials[0].elastic_matrix[2]) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[13] -
                   model.materials[0].elastic_matrix[8]) < 1.0e-12 &&
              model.materials[0].elastic_matrix[3] == 0.0 &&
              model.materials[0].elastic_matrix[4] == 0.0 &&
              model.materials[0].elastic_matrix[5] == 0.0,
          "工程常数刚度矩阵应保持对称且无正应力-剪应力耦合");
    CHECK(fabs(model.materials[0].elastic_matrix[21] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[28] - 500.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[35] - 600.0) < 1.0e-12,
          "工程常数 G12、G13、G23 应映射到三个剪切对角元");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 单行 9 常数与不带空格别名应得到同一矩阵。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, single_format,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_single_line.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
              fabs(model.materials[0].elastic_matrix[0] - 1152.6990754548165) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[35] - 600.0) < 1.0e-12,
          "单行 9 个工程常数应按旧顺序解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERINGCONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n%s",
             mesh3d, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_alias.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
              fabs(model.materials[0].elastic_matrix[14] -
                   3292.5738144944826) < 1.0e-9,
          "不带空格的 ENGINEERINGCONSTANTS 别名应按工程常数解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向同性等效工程常数应与 E、nu 公式矩阵一致。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, isotropic_equivalent,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_isotropic.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(model.materials[0].elastic_matrix[0] - 1346.1538461538462) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[1] - 576.9230769230769) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[7] - 1346.1538461538462) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[14] -
                   1346.1538461538462) < 1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[21] - 384.61538461538464) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[35] - 384.61538461538464) <
                  1.0e-9,
          "各向同性等效工程常数应还原 E、nu 各向同性刚度矩阵");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 温度列、多温度点与单行带温度列。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, temperature_material,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_temperature.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_temperature_dependent == 1 &&
              model.materials[0].elastic_matrix_point_count == 2 &&
              fabs(model.materials[0].elastic_matrix_points[0].temperature -
                   20.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix_points[1].temperature -
                   80.0) < 1.0e-12,
          "工程常数应保存严格递增的两个温度点");
    CHECK(fabs(model.materials[0].elastic_matrix_points[0].matrix[0] -
               1152.6990754548165) < 1.0e-9 &&
              fabs(model.materials[0].elastic_matrix_points[1].matrix[0] -
                   2305.398150909633) < 1.0e-9 &&
              fabs(model.materials[0].elastic_matrix_points[1].matrix[35] -
                   1200.0) < 1.0e-9,
          "工程常数温度点应按各自常数转换为刚度矩阵");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", mesh3d,
             single_temperature_material,
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_single_temperature.inp", text,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_temperature_dependent == 1 &&
              model.materials[0].elastic_matrix_point_count == 1 &&
              fabs(model.materials[0].elastic_matrix_points[0].temperature -
                   20.0) < 1.0e-12,
          "单行 9 常数加温度列应解析为一个温度点");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 与 *ORIENTATION 和 *DISTRIBUTION 组合应解析通过并保存引用。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, orientation_material,
             oriented_section);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_orientation.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.orientation_count == 1 &&
              model.sections[0].orientation_index == 0 &&
              model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING,
          "工程常数材料应可与矩形 *ORIENTATION 组合");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, orientation_material,
             distributed_section);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_distribution.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.distribution_count == 1 && model.orientation_count == 1 &&
              model.orientations[0].distribution_index == 0,
          "工程常数材料应可与分布方向 *DISTRIBUTION 组合");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 字段不足、字段过多、非数值和非有限值。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_missing.inp", text, "数据不完整");
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, single_format,
             section_step);
    {
        char extra[1024];
        snprintf(extra, sizeof(extra),
                 "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
                 "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.,20.,1.\n%s",
                 mesh3d, section_step);
        expect_parse_failure("engineering_extra.inp", extra, "只接受 9");
    }
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,abc,0.15,400.,500.\n600.\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_non_numeric.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,1e999.\n600.\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_non_finite.inp", text, "有限数");

    /* E/G 非正、泊松比破坏柔度正定、温度非递增和常值/温度混用。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, bad_nonpositive_e,
             section_step);
    expect_parse_failure("engineering_bad_e.inp", text, "必须大于 0");
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, bad_nonpositive_g,
             section_step);
    expect_parse_failure("engineering_bad_g.inp", text, "必须大于 0");
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, bad_poisson,
             section_step);
    expect_parse_failure("engineering_bad_poisson.inp", text, "正定");
    snprintf(text, sizeof(text), "%s%s%s", mesh3d,
             nonincreasing_temperature, section_step);
    expect_parse_failure("engineering_temp_order.inp", text, "严格递增");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.,20.\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_mixed_temp.inp", text,
                         "不能混合常值和温度相关");

    /* 重复定义、与非线性/膨胀组合、非三维实体、温度载荷和绑定拒绝。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n"
             "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_duplicate.inp", text, "重复定义");
    snprintf(text, sizeof(text),
             "%s%s*PLASTIC\n300.,0.\n%s", mesh3d, single_format,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_plastic_ok.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
              model.materials[0].plastic_defined == 1,
          "三维实体工程常数线弹性应接受 *PLASTIC");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s%s*CREEP,LAW=NORTON\n1.,2.\n%s", mesh3d, single_format,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_creep_ok.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
              model.materials[0].creep_defined == 1 &&
              fabs(model.materials[0].creep_a - 1.0) < 1.0e-15 &&
              fabs(model.materials[0].creep_n - 2.0) < 1.0e-15,
          "三维实体工程常数线弹性应接受 *CREEP 并保存 Norton 参数");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s%s*EXPANSION\n1e-5\n%s", mesh3d, single_format,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_expansion_ok.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
              model.materials[0].expansion_defined == 1,
          "工程常数实体应接受 *EXPANSION");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s%s*HYPERELASTIC,NEO HOOKE\n0.5,0.01\n%s", mesh3d,
             single_format, section_step);
    expect_parse_failure("engineering_hyperelastic.inp", text,
                         "HYPERELASTIC");
    snprintf(text, sizeof(text),
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             mesh3d, single_format);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_temperature_ok.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.temperature_count == model.node_count &&
              model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING,
          "工程常数实体应接受温度载荷输入");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*SURFACE,NAME=SSLAV,TYPE=NODE\nNALL\n"
             "*SURFACE,NAME=SMAST\n1,S1\n"
             "*TIE,NAME=T1\nSSLAV,SMAST\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, single_format);
    expect_parse_failure("engineering_tie.inp", text, "接触或绑定");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
             "%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             single_format);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_plane_stress.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.material_count == 1 &&
              model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING,
          "工程常数材料应允许用于平面应力实体单元");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=UNKNOWN\n1000.,0.3\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_unknown_option.inp", text, "不支持");
}

/*
 * 检查 *ORIENTATION 矩形方向解析、*SOLID SECTION 方向引用以及各向异性/
 * 正交各向异性弹性温度数据格式的正例和错误边界。
 */
void test_orientation_and_anisotropic_temperature_parser(void)
{
    static const char *const mesh3d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    static const char *const iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";
    static const char *const section_step =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const or_section =
        "*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*STEP\n*STATIC\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;

    /* 默认矩形方向：局部 1 轴为整体 z，局部 2 轴为整体 x，局部 3 轴为整体 y。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, iso_material, or_section);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation_basic.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.orientation_count == 1, "应解析一个材料方向");
    CHECK(strcmp(model.orientations[0].name, "OR") == 0 &&
              model.orientations[0].system == 1,
          "材料方向名称和默认矩形坐标系应正确保存");
    {
        static const double expected[9] = {
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
            1.0, 0.0, 0.0
        };
        for (i = 0; i < 9; ++i) {
            CHECK(fabs(model.orientations[0].axes[i] - expected[i]) <
                      1.0e-12,
                  "矩形方向方向余弦构造错误");
        }
    }
    CHECK(model.section_count == 1 &&
              model.sections[0].orientation_index == 0,
          "截面应保存方向索引 0");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式 SYSTEM=RECTANGULAR 和可选旋转行（绕局部 3 轴 90 度）。 */
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=ROT,SYSTEM=RECTANGULAR\n"
             "1.,0.,0.,0.,1.,0.\n3,90.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=ROT\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, iso_material);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation_rotated.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.orientation_count == 1, "应解析一个带旋转的方向");
    {
        static const double expected[9] = {
            0.0, -1.0, 0.0,
            1.0, 0.0, 0.0,
            0.0, 0.0, 1.0
        };
        for (i = 0; i < 9; ++i) {
            CHECK(fabs(model.orientations[0].axes[i] - expected[i]) <
                      1.0e-12,
                  "绕局部 3 轴 90 度旋转方向余弦错误");
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 多个方向按名称选择，截面保存第二个方向索引。 */
    snprintf(text, sizeof(text),
             "%s%s"
             "*ORIENTATION,NAME=OR1\n1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR2\n0.,0.,1.,0.,1.,0.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR2\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, iso_material);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.orientation_count == 2 &&
              model.sections[0].orientation_index == 1 &&
              fabs(model.orientations[1].axes[0]) < 1.0e-12 &&
              fabs(model.orientations[1].axes[6] - 1.0) < 1.0e-12,
          "多方向定义和截面方向选择错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 方向格式错误边界。 */
    snprintf(text, sizeof(text), "%s%s*ORIENTATION\n0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_missing_name.inp", text, "NAME");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR,BOGUS=1\n0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_unknown_option.inp", text, "不支持选项");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
             "*ORIENTATION,NAME=or\n1.,0.,0.,0.,1.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_duplicate.inp", text, "重复定义");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, iso_material);
    expect_parse_failure("orientation_missing_data.inp", text, "缺少六个");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_bad_count.inp", text, "六个");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,1e999\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_nonfinite.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n0.,0.,0.,1.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_zero_axis.inp", text, "退化");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n1.,0.,0.,1.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_parallel_axis.inp", text, "平行");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n4,90.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_bad_rotation_axis.inp", text, "1、2 或 3");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n3,90.\n1,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_extra_line.inp", text, "最多两行");
    /* 圆柱坐标系方向：两点定义轴，保存轴点和归一化轴向。 */
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n"
             "0.,0.,0.,0.,0.,2.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CYL\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, iso_material);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation_cylindrical.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.orientation_count == 1, "应解析一个圆柱材料方向");
    CHECK(model.orientations[0].system == 2 &&
              fabs(model.orientations[0].cylindrical_origin[0]) < 1.0e-12 &&
              fabs(model.orientations[0].cylindrical_origin[1]) < 1.0e-12 &&
              fabs(model.orientations[0].cylindrical_origin[2]) < 1.0e-12 &&
              fabs(model.orientations[0].cylindrical_axis[0]) < 1.0e-12 &&
              fabs(model.orientations[0].cylindrical_axis[1]) < 1.0e-12 &&
              fabs(model.orientations[0].cylindrical_axis[2] - 1.0) <
                  1.0e-12,
          "圆柱方向应保存轴点和归一化轴向");
    {
        double axes[9];
        double origin[3];
        double direction[3];
        int system = 0;

        status = ccx_model_orientation_definition_for_element(
            &model, 0, 1, &system, axes, origin, direction, &error);
        CHECK(status == CCX_OK && system == 2 &&
                  fabs(direction[2] - 1.0) < 1.0e-12,
              "圆柱方向应通过定义查询返回坐标系和轴向");
        status = ccx_model_orientation_axes_for_element(
            &model, 0, 1, axes, &error);
        CHECK(status != CCX_OK && strstr(error.message, "按点") != NULL,
              "圆柱方向不应通过常量方向查询接口返回固定正交基");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 圆柱方向轴退化、额外旋转和分布引用错误边界。 */
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n"
             "0.,0.,0.,0.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_cylindrical_zero_axis.inp", text,
                         "轴向退化");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n"
             "0.,0.,0.,0.,0.,1.\n3,90.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_cylindrical_rotation.inp", text,
                         "不支持额外旋转");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n"
             ",1.,0.,0.,0.,1.,0.\nEALL,0.,1.,0.,-1.,0.,0.\n"
             "*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\nDI\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_cylindrical_distribution.inp", text,
                         "分布");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR,SYSTEM=SPHERICAL\n"
             "0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_unknown_system.inp", text, "不支持");
    snprintf(text, sizeof(text),
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=NONE\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, iso_material);
    expect_parse_failure("orientation_undefined_ref.inp", text,
                         "不存在的材料方向");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
             "*STEP\n*STATIC\n*ORIENTATION,NAME=OR2\n0.,0.,1.,1.,0.,0.\n"
             "*END STEP\n",
             mesh3d, iso_material);
    expect_parse_failure("orientation_inside_step.inp", text, "*STEP");

    /* 二维平面实体截面接受面内 ORIENTATION，桁架等非实体仍拒绝。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n%s"
             "*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             iso_material);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation_plane.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.section_count == 1 &&
              model.sections[0].orientation_index == 0,
          "CPS4 截面应接受并保存 ORIENTATION 索引");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n%s"
             "*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             iso_material);
    expect_parse_failure("orientation_truss.inp", text,
                         "ORIENTATION 只支持实体单元");

    /* 正交各向异性温度数据：旧格式两行 8+1 常数，第二行附温度列。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHOTROPIC\n"
             "500000.,157200.,400000.,157200.,157200.,300000.,126200.,126200.,\n"
             "126200.,294.\n%s",
             mesh3d, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("ortho_temperature_single.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.materials[0].elastic_matrix_point_count == 1,
            "单温度点正交数据应保存一个温度点");
    CHECK(model.materials[0].elastic_temperature_dependent == 1 &&
              model.materials[0].elastic_type == CCX_ELASTIC_ORTHOTROPIC,
          "正交温度数据应标记温度相关类型");
    CHECK(fabs(model.materials[0].elastic_matrix_points[0].temperature -
               294.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix_points[0].matrix[0] -
                   500000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix_points[0].matrix[35] -
                   126200.0) < 1.0e-6,
          "正交温度点温度和矩阵应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 一般各向异性温度数据：旧格式三行 8+8+5 常数，最后一行附温度列。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
             "300000.,110000.,320000.,130000.,140000.,350000.,160000.,170000.,\n"
             "180000.,390000.,200000.,210000.,220000.,230000.,440000.,250000.,\n"
             "260000.,270000.,280000.,290000.,500000.,294.\n%s",
             mesh3d, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_temperature_single.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_matrix_point_count == 1 &&
              fabs(model.materials[0].elastic_matrix_points[0].matrix[21] -
                   390000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix_points[0].temperature -
                   294.0) < 1.0e-12,
          "各向异性温度点和矩阵应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 多个温度点（每点一行 9 常数+温度）。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100.\n"
             "2000,800,4000,800,800,6000,1000,1200,1400,200.\n%s",
             mesh3d, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("ortho_temperature_multi.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_matrix_point_count == 2 &&
              fabs(model.materials[0].elastic_matrix_points[1].temperature -
                   200.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix_points[1].matrix[0] -
                   2000.0) < 1.0e-6,
          "多温度点数据应按温度严格递增保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 温度数据错误边界。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,200.\n"
             "2000,800,4000,800,800,6000,1000,1200,1400,100.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_decreasing.inp", text,
                         "严格递增");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700\n"
             "2000,800,4000,800,800,6000,1000,1200,1400,100.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_mixed.inp", text, "混合");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100.\n"
             "2000,800,4000,800,800,6000,1000,1200,1400\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_mixed2.inp", text, "混合");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100,1.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_extra.inp", text, "只接受 9");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,abc.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_non_numeric.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100.\n"
             "1000,2000,1000,0,0,1000,500,600,700,200.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_non_pd.inp", text, "正定");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100.\n"
             "2000,800,4000,800,800\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_incomplete.inp", text,
                         "数据不完整");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700.\n1.0\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_extra_line.inp", text,
                         "只接受 9");

    /* 非零初始温度现在可用于温度相关各向异性矩阵求值。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,150.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("ortho_temperature_initial.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(model.nodes[0].initial_temperature - 150.0) < 1.0e-12,
          "各向异性材料应允许非零初始温度");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *DISTRIBUTION 默认方向/单元集覆盖方向解析、*ORIENTATION 分布名称
 * 引用（含额外旋转）、前向单元集引用的 *SOLID SECTION 以及逐单元方向查询
 * 的正例和错误边界。
 */
void test_distribution_parser(void)
{
    static const char *const mesh3d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    static const char *const ortho_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n";
    static const char *const iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";
    static const char *const step =
        "*STEP\n*STATIC\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    double axes[9];
    int status;

    /* 默认方向 + 稍后定义的单元集 E2 覆盖方向，截面与方向均前向引用单元集。 */
    snprintf(text, sizeof(text),
             "%s%s"
             "*DISTRIBUTION,NAME=DI\n"
             ",1.,0.,0.,0.,1.,0.\n"
             "E2,0.,0.,1.,1.,0.,0.\n"
             "*ORIENTATION,NAME=OR\n"
             "DI\n"
             "*SOLID SECTION,ELSET=LATE,MATERIAL=EL,ORIENTATION=OR\n"
             "*ELSET,ELSET=LATE\n1\n"
             "*ELSET,ELSET=E2\n1\n"
             "%s",
             mesh3d, ortho_material, step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distribution_basic.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.distribution_count == 1, "应解析一个分布方向");
    CHECK(strcmp(model.distributions[0].name, "DI") == 0 &&
              model.distributions[0].has_default == 1,
          "分布名称与默认方向标记应正确保存");
    CHECK(fabs(model.distributions[0].default_raw[0] - 1.0) < 1.0e-14 &&
              fabs(model.distributions[0].default_raw[4] - 1.0) < 1.0e-14,
          "分布默认方向六个数据应正确保存");
    REQUIRE(model.distributions[0].entry_count == 1,
            "应保存一个单元集覆盖方向");
    CHECK(strcmp(model.distributions[0].entries[0].elset, "E2") == 0 &&
              model.distributions[0].entries[0].elset_index >= 0,
          "覆盖方向单元集名称应在输入结束时解析为索引");
    REQUIRE(model.orientation_count == 1, "应解析一个引用分布的方向");
    CHECK(model.orientations[0].distribution_index == 0 &&
              model.sections[0].orientation_index == 0 &&
              model.section_count == 1,
          "方向应保存分布索引且前向引用截面应成功绑定");
    status = ccx_model_orientation_axes_for_element(
        &model, 0, 1, axes, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(axes[6] - 1.0) < 1.0e-12 && fabs(axes[1] - 1.0) < 1.0e-12 &&
              fabs(axes[5] - 1.0) < 1.0e-12,
          "单元属于覆盖单元集时应采用覆盖方向正交基");
    status = ccx_model_orientation_axes_for_element(
        &model, 0, 999, axes, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(axes[0] - 1.0) < 1.0e-12 && fabs(axes[4] - 1.0) < 1.0e-12 &&
              fabs(axes[8] - 1.0) < 1.0e-12,
          "不在覆盖单元集中的单元应采用默认方向");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 分布名称引用允许追加第二行旋转，逐单元方向在默认方向上应用旋转。 */
    snprintf(text, sizeof(text),
             "%s%s"
             "*DISTRIBUTION,NAME=DI\n"
             ",1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\n"
             "DI\n"
             "3,90.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
             "%s",
             mesh3d, ortho_material, step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distribution_rotation.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.orientation_count == 1 &&
              model.orientations[0].rotation_axis == 3 &&
              fabs(model.orientations[0].rotation_angle - 90.0) < 1.0e-12,
          "分布引用方向应保存额外旋转轴和角度");
    status = ccx_model_orientation_axes_for_element(
        &model, 0, 1, axes, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(axes[3] - 1.0) < 1.0e-12 && fabs(axes[0]) < 1.0e-12 &&
              fabs(axes[1] + 1.0) < 1.0e-12,
          "分布引用方向的额外旋转应作用于有效方向");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 多分布、多方向：每个方向分别记录对应分布索引。 */
    snprintf(text, sizeof(text),
             "%s%s"
             "*DISTRIBUTION,NAME=DI1\n"
             ",1.,0.,0.,0.,1.,0.\n"
             "*DISTRIBUTION,NAME=DI2\n"
             ",0.,0.,1.,1.,0.,0.\n"
             "*ORIENTATION,NAME=OR1\nDI1\n"
             "*ORIENTATION,NAME=OR2\nDI2\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR2\n"
             "%s",
             mesh3d, ortho_material, step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distribution_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.distribution_count == 2 &&
              model.orientations[0].distribution_index == 0 &&
              model.orientations[1].distribution_index == 1 &&
              model.sections[0].orientation_index == 1,
          "多分布与多方向引用索引应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向同性材料配合分布方向解析。 */
    snprintf(text, sizeof(text),
             "%s%s"
             "*DISTRIBUTION,NAME=DI\n"
             ",1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\nDI\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
             "%s",
             mesh3d, iso_material, step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distribution_isotropic.inp", text, &model,
                             &spec, &error);
    CHECK(status == CCX_OK, "各向同性材料应允许分布方向解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* *DISTRIBUTION 关键字的正反例。 */
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION\n,1.,0.,0.,0.,1.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_missing_name.inp", text, "NAME");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI,BOGUS=1\n,1.,0.,0.,0.,1.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_unknown_option.inp", text,
                         "不支持选项");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI,LOCATION=1\n"
             ",1.,0.,0.,0.,1.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_location_option.inp", text,
                         "不支持选项");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*DISTRIBUTION,NAME=di\n,1.,0.,0.,0.,1.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_duplicate.inp", text, "重复定义");
    snprintf(text, sizeof(text),
             "%s%s*STEP\n*STATIC\n*DISTRIBUTION,NAME=DI\n"
             ",1.,0.,0.,0.,1.,0.\n*END STEP\n",
             mesh3d, iso_material);
    expect_parse_failure("distribution_inside_step.inp", text, "*STEP");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_missing_data.inp", text,
                         "缺少默认方向行");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n"
             "E1,0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_missing_default.inp", text,
                         "缺少默认方向行");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             ",0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_duplicate_default.inp", text,
                         "默认方向行");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "EALL,0.,0.,1.,1.,0.,0.\n"
             "EALL,0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_duplicate_elset.inp", text,
                         "覆盖重复");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_bad_count.inp", text,
                         "6 个方向数");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,1e999\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_nonfinite.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,0.,0.,0.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_zero_axis.inp", text, "退化");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_parallel_axis.inp", text, "平行");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "E9,0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_unknown_elset.inp", text,
                         "不存在的单元集");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "E1,0.,0.,0.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_zero_override.inp", text, "退化");

    /* *ORIENTATION 分布引用与格式错误边界。 */
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\nNOPE\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("orientation_unknown_distribution.inp", text,
                         "不存在的分布方向");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\n1.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("orientation_numeric_single.inp", text, "六个");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\nDI,EXTRA\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("orientation_distribution_extra_field.inp", text,
                         "六个");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\nDI\n3,90.\n2,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("orientation_distribution_extra_line.inp", text,
                         "最多两行");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR,SYSTEM=CYLINDRICAL\nDI\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_cylindrical.inp", text, "圆柱");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\nDI\n"
             "*ORIENTATION,NAME=or\nDI\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_orientation_duplicate.inp", text,
                         "重复定义");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR1\nDI\n"
             "*ORIENTATION,NAME=OR2\nDI\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_orientation_multiple_ref.inp", text,
                         "已被其他材料方向引用");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n%s"
             "*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\nDI\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n"
             "%s",
             iso_material, step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distribution_orientation_plane.inp", text,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.section_count == 1 &&
              model.sections[0].orientation_index == 0,
          "CPS4 截面应接受分布方向引用");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *EL PRINT,COORD 解析以及三维实体积分点整体坐标块写出。
 */
void test_coord_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n"
        "*STEP\n*STATIC\n"
        "*CLOAD\n5,3,0.25\n6,3,0.25\n7,3,0.25\n8,3,0.25\n"
        "*EL PRINT,ELSET=EALL\nS,COORD\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char output_base[512];
    char path[1024];
    int length;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case("coord_output.inp", input, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_print_coord && spec.el_print_s,
          "*EL PRINT 应登记 COORD 和 S 输出请求");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    length = snprintf(output_base, sizeof(output_base), "%s/coord_output",
                      g_workdir);
    REQUIRE(length >= 0 && (size_t)length < sizeof(output_base),
            "坐标输出路径过长");
    status = ccx_output_write_results(&model, &spec, &result, output_base,
                                      &error);
    REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", output_base);
    CHECK(file_contains(path,
                        "global coordinates (elem, integ.pnt.,x,y,z) for "
                        "set EALL"),
          ".dat 缺少积分点整体坐标块");
    CHECK(file_contains(path, "2.113249E-01"),
          ".dat 积分点整体坐标数值错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
