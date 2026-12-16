#include "test_core_common.h"
/* 检查二维实体材料方向解析正例（CPE/CPS/CAX 矩形/分布/圆柱、温度相关）及负例。 */
void test_2d_orientation_parser(void)
{
    static const char *const plane_mesh =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n";
    static const char *const stress_mesh =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n";
    static const char *const axisym_mesh =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n";
    static const char *const temp_ortho =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,2000,0,0,3000,400,500,\n600,100.\n"
        "2000,0,4000,0,0,6000,800,1000,\n1200,200.\n";
    static const char *const iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";
    static const char *const step = "*STEP\n*STATIC\n*END STEP\n";
    char text[8192];
    CcxModel model; CcxAnalysisSpec spec; CcxError error;
    double axes[9]; int status; int length;
    /* CPE4 矩形 90 度方向 + 温度相关正交各向异性材料。 */
    length = snprintf(
        text, sizeof(text),
        "%s%s*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n%s",
        plane_mesh, temp_ortho, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text), "构造 CPE4 方向输入失败");
    ccx_error_init(&error); ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation2d_cpe.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.section_count == 1 && model.sections[0].orientation_index == 0 &&
              model.materials[0].elastic_temperature_dependent == 1 &&
              model.materials[0].elastic_matrix_point_count == 2,
          "CPE4 应接受方向与温度相关各向异性材料");
    ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    /* CPS4 + *DISTRIBUTION 默认/覆盖方向逐单元查询。 */
    length = snprintf(
        text, sizeof(text),
        "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n%s",
        stress_mesh, iso_material, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text), "构造 CPS4 分布方向输入失败");
    ccx_error_init(&error); ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation2d_cps_dist.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    status = ccx_model_orientation_axes_for_element(
        &model, model.sections[0].orientation_index, 1, axes, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(axes[1] + 1.0) < 1.0e-12 && fabs(axes[3] - 1.0) < 1.0e-12 &&
              fabs(axes[8] - 1.0) < 1.0e-12,
          "CPS4 分布方向覆盖应选中 90 度面内基");
    ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    /* CPE4 圆柱轴沿 z，CAX4 圆柱轴沿 y 且原点在对称轴上。 */
    length = snprintf(
        text, sizeof(text),
        "%s%s*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n0.,0.,0.,0.,0.,1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CYL\n1.\n%s",
        plane_mesh, iso_material, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text), "构造 CPE4 圆柱方向输入失败");
    ccx_error_init(&error); ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation2d_cpe_cyl.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.orientations[0].system == 2 &&
              fabs(model.orientations[0].cylindrical_axis[2] - 1.0) < 1.0e-12,
          "CPE4 应接受沿 z 的圆柱方向");
    ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    length = snprintf(
        text, sizeof(text),
        "%s%s*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n0.,0.,0.,0.,1.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CYL\n%s",
        axisym_mesh, iso_material, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text), "构造 CAX4 圆柱方向输入失败");
    ccx_error_init(&error); ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation2d_cax_cyl.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.sections[0].orientation_index == 0 && model.orientations[0].system == 2,
          "CAX4 应接受沿对称轴的圆柱方向");
    ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    /* 负例：面外倾斜、圆柱轴不平行 z、CAX 矩形、偏斜轴与偏心轴。 */
    length = snprintf(
        text, sizeof(text),
        "%s%s*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n%s",
        stress_mesh, iso_material, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text), "构造面外倾斜输入失败");
    expect_parse_failure("orientation2d_tilt.inp", text, "局部 3 轴");
    length = snprintf(
        text, sizeof(text),
        "%s%s*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n0.,0.,0.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CYL\n1.\n%s",
        plane_mesh, iso_material, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text), "构造平面偏斜圆柱输入失败");
    expect_parse_failure("orientation2d_cyl_x.inp", text, "平行整体 z 轴");
    length = snprintf(
        text, sizeof(text),
        "%s%s*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n%s",
        axisym_mesh, iso_material, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text), "构造轴对称矩形方向输入失败");
    expect_parse_failure("orientation2d_cax_rect.inp", text, "只支持圆柱");
    length = snprintf(
        text, sizeof(text),
        "%s%s*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n0.,0.,0.,1.,1.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CYL\n%s",
        axisym_mesh, iso_material, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text), "构造轴对称偏斜圆柱输入失败");
    expect_parse_failure("orientation2d_cax_skew.inp", text, "平行整体 y 轴");
    length = snprintf(
        text, sizeof(text),
        "%s%s*ORIENTATION,NAME=CYL,SYSTEM=CYLINDRICAL\n1.,0.,0.,1.,1.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CYL\n%s",
        axisym_mesh, iso_material, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text), "构造轴对称偏心圆柱输入失败");
    expect_parse_failure("orientation2d_cax_offaxis.inp", text, "原点必须位于");
}
