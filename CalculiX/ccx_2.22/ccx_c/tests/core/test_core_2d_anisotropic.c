#include "test_core_common.h"

/*
 * 检查二维实体各向异性/正交各向异性/工程常数材料输入的解析接受、
 * 温度数据点保存以及与 ORIENTATION、DISTRIBUTION、塑性、蠕变、膨胀、
 * 温度载荷、接触/绑定的组合拒绝。
 */
void test_2d_anisotropic_parser(void)
{
    static const char *const plane_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n";
    static const char *const plane_stress_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n";
    static const char *const axisym_mesh =
        "*NODE,NSET=NALL\n"
        "1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n";
    static const char *const aniso_constants =
        "1000,200,1100,100,150,1200,50,-30,20,400,10,15,-5,25,500,5,-10,8,"
        "-12,18,600\n";
    static const char *const aniso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n";
    static const char *const ortho_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1200,400,1200,400,400,1200,400,400\n400\n";
    static const char *const engineering_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n600.\n";
    static const char *const section_plane =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n";
    static const char *const section_axisym =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n";
    static const char *const step =
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonpd =
        "1000,2000,1000,0,0,1000,0,0,0,400,0,0,0,0,500,0,0,0,0,0,600\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int length;

    /* 平面应变、平面应力和轴对称均接受三种各向异性弹性类型。 */
    length = snprintf(text, sizeof(text), "%s%s%s%s%s",
                      plane_mesh, aniso_material, aniso_constants,
                      section_plane, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造平面应变各向异性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso2d_cpe.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC &&
              fabs(model.materials[0].elastic_matrix[0] - 1000.0) < 1.0e-12,
          "平面应变实体应接受各向异性材料并保存矩阵");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    length = snprintf(text, sizeof(text), "%s%s%s%s",
                      plane_stress_mesh, ortho_material, section_plane,
                      step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造平面应力正交各向异性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso2d_cps_ortho.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ORTHOTROPIC,
          "平面应力实体应接受正交各向异性材料");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    length = snprintf(text, sizeof(text), "%s%s%s%s",
                      axisym_mesh, engineering_material, section_axisym,
                      step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造轴对称工程常数输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso2d_cax_engineering.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING,
          "轴对称实体应接受工程常数材料");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 平面应变与平面应力、轴对称各向异性温度数据点解析。 */
    length = snprintf(
        text, sizeof(text),
        "%s*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,200.\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,200,1100,100,150,1200,50,-30,20,400,10,15,-5,25,500,5,-10,8,"
        "-12,18,600,100.\n"
        "2000,400,2200,200,300,2400,100,-60,40,800,20,30,-10,50,1000,10,"
        "-20,16,-24,36,1200,300.\n%s%s",
        plane_mesh, section_plane, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维各向异性温度数据输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso2d_temperature_points.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_temperature_dependent == 1 &&
              model.materials[0].elastic_matrix_point_count == 2 &&
              model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC,
          "二维各向异性温度数据点应保存两个温度点");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 二维实体与面内 ORIENTATION / DISTRIBUTION 组合应接受并保存方向索引。 */
    length = snprintf(
        text, sizeof(text),
        "%s%s%s*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n%s",
        plane_mesh, aniso_material, aniso_constants, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维 ORIENTATION 拒绝输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso2d_orientation.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.section_count == 1 &&
              model.sections[0].orientation_index == 0,
          "二维各向异性截面应接受 ORIENTATION");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 二维实体通过 ORIENTATION 引用 *DISTRIBUTION。 */
    length = snprintf(
        text, sizeof(text),
        "%s%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n%s",
        plane_mesh, aniso_material, aniso_constants, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维 DISTRIBUTION 拒绝输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso2d_distribution.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.section_count == 1 &&
              model.sections[0].orientation_index == 0,
          "二维各向异性截面应接受分布方向");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 二维各向异性与塑性、蠕变组合明确拒绝；膨胀与温度载荷接受。 */
    length = snprintf(text, sizeof(text), "%s%s%s*PLASTIC\n300.,0.\n%s%s",
                      plane_mesh, aniso_material, aniso_constants,
                      section_plane, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维塑性拒绝输入失败");
    expect_parse_failure("aniso2d_plastic.inp", text, "PLASTIC");
    length = snprintf(text, sizeof(text),
                      "%s%s%s*CREEP,LAW=NORTON\n1.,2.\n%s%s",
                      plane_mesh, aniso_material, aniso_constants,
                      section_plane, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维蠕变拒绝输入失败");
    expect_parse_failure("aniso2d_creep.inp", text, "CREEP");
    length = snprintf(text, sizeof(text),
                      "%s%s%s*EXPANSION\n1e-5\n%s%s",
                      plane_mesh, aniso_material, aniso_constants,
                      section_plane, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维膨胀输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso2d_expansion_ok.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_defined == 1,
          "二维各向异性实体应接受 *EXPANSION");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    length = snprintf(text, sizeof(text),
                      "%s%s%s%s*STEP\n*STATIC\n*TEMPERATURE\nNALL,50.\n"
                      "*END STEP\n",
                      plane_mesh, aniso_material, aniso_constants,
                      section_plane);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维温度载荷输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso2d_temperature_ok.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.temperature_count == model.node_count,
          "二维各向异性实体应接受温度载荷输入");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 二维各向异性与绑定组合明确拒绝（使用三维主面与二维从面混合模型）。 */
    length = snprintf(
        text, sizeof(text),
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
        "*MATERIAL,NAME=M3\n*ELASTIC\n1000.,0.3\n"
        "*MATERIAL,NAME=M2\n*ELASTIC,TYPE=ANISOTROPIC\n%s"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M3\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M2\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP\n*STATIC\n*END STEP\n",
        aniso_constants);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维绑定拒绝输入失败");
    expect_parse_failure("aniso2d_tie.inp", text, "接触或绑定");

    /* 二维各向异性与接触对组合同样明确拒绝。 */
    length = snprintf(
        text, sizeof(text),
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*MATERIAL,NAME=M3\n*ELASTIC\n1000.,0.3\n"
        "*MATERIAL,NAME=M2\n*ELASTIC,TYPE=ANISOTROPIC\n%s"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M3\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M2\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP\n*STATIC\n*END STEP\n",
        aniso_constants);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维接触对拒绝输入失败");
    expect_parse_failure("aniso2d_contact.inp", text, "接触或绑定");

    /* 二维非正定和非有限常数明确拒绝。 */
    length = snprintf(text, sizeof(text), "%s%s%s%s%s", plane_mesh,
                      aniso_material, nonpd, section_plane, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维非正定输入失败");
    expect_parse_failure("aniso2d_nonpd.inp", text, "正定");
    length = snprintf(text, sizeof(text),
                      "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
                      "1000,1e999,1100,100,150,1200,50,-30,20,400,10,15,-5,"
                      "25,500,5,-10,8,-12,18,600\n%s%s",
                      plane_mesh, section_plane, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造二维非有限输入失败");
    expect_parse_failure("aniso2d_nonfinite.inp", text, "有限数");
}
