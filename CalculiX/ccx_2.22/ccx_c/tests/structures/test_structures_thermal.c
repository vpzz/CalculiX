#include "test_structures_common.h"

/*
 * 测试桁架、梁和壳在均匀温度变化下的自由热膨胀解析解。
 */
void test_thermal_extended(void)
{
    static const char *const truss_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n"
        "*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const beam31_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n"
        "*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const beam32_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.5\n3,0,0,1\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n"
        "*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const shell_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal_strain = 1.0e-5 * 100.0;
    int status;
    int i;

    status = run_structure_case("s3_truss_thermal.inp", truss_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - thermal_strain) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "桁架自由热膨胀位移应等于 alpha*T*L 且应力为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_beam31_thermal.inp", beam31_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[5] - thermal_strain) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "B31 轴向自由热膨胀位移应等于 alpha*T*L 且应力为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_beam32_thermal.inp", beam32_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[8] - thermal_strain) < 1.0e-12 &&
                     fabs(result.displacements[5] -
                          0.5 * thermal_strain) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "B32 自由热膨胀位移应为线性分布且应力为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_shell_thermal.inp", shell_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[0]) < 1.0e-12 &&
                     fabs(result.displacements[3] - thermal_strain) < 1.0e-12 &&
                     fabs(result.displacements[6] - thermal_strain) < 1.0e-12 &&
                     fabs(result.displacements[7] - thermal_strain) < 1.0e-12 &&
                     fabs(result.displacements[10] - thermal_strain) < 1.0e-12,
                 "S4 壳自由热膨胀位移应为均匀面内膨胀");
    for (i = 0; i < 4 * 6; ++i) {
        STRUCT_CHECK(fabs(result.element_stress[i]) < 1.0e-10,
                     "S4 壳自由热膨胀应力应接近零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查桁架、梁和壳在线性静力中的温度相关材料参数和 *HEADING/GENERATE 输入。
 */
void test_temperature_dependent_structures(void)
{
    static const char *const truss_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const truss_load_initial_temperature =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    static const char *const beam_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const beam_load_initial_temperature =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "1.,1.\n1.,0.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,3,1.\n*END STEP\n";
    static const char *const shell_membrane =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.,0.\n500.,0.,100.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n2,2,6\n3,2,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n3,1,5.\n*END STEP\n";
    static const char *const shell_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const heading_generate =
        "*HEADING\nTemperature material and set generate check\n"
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*NSET,NSET=FIX,GENERATE\n1,1\n"
        "*ELSET,ELSET=RODS,GENERATE\n1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=RODS,MATERIAL=EL\n1.\n"
        "*BOUNDARY\nFIX,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*STATIC\n*CLOAD\n3,1,1.\n*END STEP\n";
    static const char *const bad_generate_range =
        "*NODE\n1,0,0,0\n*NSET,NSET=A,GENERATE\n2,1\n*END STEP\n";
    static const char *const bad_generate_step =
        "*NODE\n1,0,0,0\n*ELSET,ELSET=A,GENERATE\n1,2,0\n*END STEP\n";
    static const char *const bad_heading_after_step =
        "*NODE\n1,0,0,0\n*STEP\n*HEADING\nTitle\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal_strain = 2.0e-5 * 100.0;
    int status;

    status = run_structure_case("s3_truss_temp_thermal.inp", truss_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - thermal_strain) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "桁架温度相关自由热膨胀位移或应力错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_truss_temp_load.inp",
                                truss_load_initial_temperature, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 1.0 / 500.0) < 1.0e-12,
                 "桁架初始温度处弹性模量应取 E(100)=500");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_beam_temp_thermal.inp", beam_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[5] - thermal_strain) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "梁温度相关自由热膨胀位移或应力错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_beam_temp_load.inp",
                                beam_load_initial_temperature, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[5] - 1.0 / 500.0) < 1.0e-12,
                 "梁初始温度处弹性模量应取 E(100)=500");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_shell_temp_membrane.inp", shell_membrane,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 0.2) < 1.0e-10 &&
                     fabs(result.displacements[6] - 0.2) < 1.0e-10,
                 "壳初始温度处弹性模量应取 E(100)=500");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_shell_temp_thermal.inp", shell_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[0]) < 1.0e-12 &&
                     fabs(result.displacements[3] - thermal_strain) <
                         1.0e-12 &&
                     fabs(result.displacements[7] - thermal_strain) <
                         1.0e-12,
                 "壳温度相关自由热膨胀位移错误");
    {
        int i;
        for (i = 0; i < 4 * 6; ++i) {
            STRUCT_CHECK(fabs(result.element_stress[i]) < 1.0e-10,
                         "壳温度相关自由热膨胀应力应接近零");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_heading_generate.inp", heading_generate,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.element_set_count == 2 &&
                     model.node_set_count == 2 &&
                     fabs(result.displacements[6] - 0.002) < 1.0e-11,
                 "*HEADING 与 NSET/ELSET GENERATE 输入结果错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_bad_generate_range.inp",
                                bad_generate_range, &model, &spec, &result,
                                &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "GENERATE") != NULL,
                 "非法 GENERATE 范围应报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_bad_generate_step.inp",
                                bad_generate_step, &model, &spec, &result,
                                &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "GENERATE") != NULL,
                 "零增量 GENERATE 应报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_bad_heading_step.inp",
                                bad_heading_after_step, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "HEADING") != NULL,
                 "*HEADING 位于 *STEP 之后应报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查桁架、梁和壳离心体力模块合力以及整体旋转杆解析/平衡算例。
 */
void test_centrifugal_structures(void)
{
    static const char *const truss_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const b31_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.2\n0.,0.,-1.\n*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const b32_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.2\n0.,0.,-1.\n*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const shell_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,0,0.5,0\n3,0.5,0,0\n4,0.5,0.5,0\n"
        "5,1,0,0\n6,1,0.5,0\n7,1.5,0,0\n8,1.5,0.5,0\n"
        "9,2,0,0\n10,2,0.5,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n"
        "1,1,3,4,2\n2,3,5,6,4\n3,5,7,8,6\n4,7,9,10,8\n"
        "*NSET,NSET=X0\n1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nNALL,2,2\nNALL,3,6\nX0,1,1\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterial material;
    CcxSection section;
    CcxTrussGeometry truss_geometry;
    CcxBeamGeometry beam_geometry;
    CcxShellGeometry shell_geometry;
    CcxElementType shell_types[6] = {
        CCX_ELEMENT_S3, CCX_ELEMENT_S4, CCX_ELEMENT_S4R,
        CCX_ELEMENT_S6, CCX_ELEMENT_S8, CCX_ELEMENT_S8R
    };
    double truss_coords[2][3] = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}};
    double beam_coords[3][3] = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}
    };
    double load[CCX_MAX_ELEMENT_DOFS];
    double sum[3];
    double reaction_sum;
    double torque;
    int i;
    int type_index;
    int status;

    ccx_error_init(&error);
    init_test_material(&material, 1000.0, 0.3);
    material.density = 2.0;
    material.density_defined = 1;
    memset(&section, 0, sizeof(section));
    section.kind = CCX_SECTION_BEAM;
    section.beam_shape = 1;
    section.beam_dim1 = 0.1;
    section.beam_dim2 = 0.2;
    section.area = 0.02;
    section.beam_axis[0] = 0.0;
    section.beam_axis[1] = 0.0;
    section.beam_axis[2] = -1.0;
    status = ccx_truss_geometry(truss_coords[0], truss_coords[1],
                                &truss_geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    memset(load, 0, sizeof(load));
    status = ccx_truss_centrifugal_load(
        (const double (*)[3])truss_coords, &truss_geometry, &material, 0.5,
        3.0, (const double[3]){0.0, 0.0, 0.0},
        (const double[3]){0.0, 0.0, 1.0}, load, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(load[0] - 2.0) < 1.0e-10 &&
                     fabs(load[3] - 4.0) < 1.0e-10,
                 "桁架离心体力一致节点力应等于形函数积分值");
    STRUCT_CHECK(fabs(load[1]) < 1.0e-10 && fabs(load[2]) < 1.0e-10 &&
                     fabs(load[4]) < 1.0e-10 &&
                     fabs(load[5]) < 1.0e-10,
                 "桁架轴向离心载荷不应产生横向节点力");

    memset(&beam_geometry, 0, sizeof(beam_geometry));
    status = ccx_beam_geometry(CCX_ELEMENT_B31, (const double (*)[3])beam_coords,
                               2, section.beam_axis, &beam_geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    memset(load, 0, sizeof(load));
    status = ccx_beam_centrifugal_load(
        CCX_ELEMENT_B31, &beam_geometry, &section,
        (const double (*)[3])beam_coords, 2.0, 3.0,
        (const double[3]){0.0, 0.0, 0.0},
        (const double[3]){0.0, 0.0, 1.0}, load, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    sum[0] = sum[1] = sum[2] = 0.0;
    for (i = 0; i < 2 * 6; ++i) {
        if (i % 6 < 3) {
            sum[i % 6] += load[i];
        }
    }
    STRUCT_CHECK(fabs(sum[0] - 0.06) < 1.0e-10 &&
                     fabs(sum[1]) < 1.0e-10 &&
                     fabs(sum[2]) < 1.0e-10,
                 "B31 离心体力合力应等于密度乘面积乘 ω² 乘轴线积分");
    memset(&beam_geometry, 0, sizeof(beam_geometry));
    status = ccx_beam_geometry(CCX_ELEMENT_B32, (const double (*)[3])beam_coords,
                               3, section.beam_axis, &beam_geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    memset(load, 0, sizeof(load));
    status = ccx_beam_centrifugal_load(
        CCX_ELEMENT_B32, &beam_geometry, &section,
        (const double (*)[3])beam_coords, 2.0, 3.0,
        (const double[3]){0.0, 0.0, 0.0},
        (const double[3]){0.0, 0.0, 1.0}, load, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    sum[0] = sum[1] = sum[2] = 0.0;
    for (i = 0; i < 3 * 6; ++i) {
        if (i % 6 < 3) {
            sum[i % 6] += load[i];
        }
    }
    STRUCT_CHECK(fabs(sum[0] - 0.24) < 1.0e-10 &&
                     fabs(sum[1]) < 1.0e-10 &&
                     fabs(sum[2]) < 1.0e-10,
                 "B32 离心体力合力应等于密度乘面积乘 ω² 乘轴线积分");

    for (type_index = 0; type_index < 6; ++type_index) {
        CcxElementType type = shell_types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        const double (*source)[3] =
            (info->family == CCX_SHAPE_TRI3 ||
             info->family == CCX_SHAPE_TRI6)
                ? tri_unit_coords
                : quad_unit_coords;
        double area = (info->family == CCX_SHAPE_TRI3 ||
                       info->family == CCX_SHAPE_TRI6)
                          ? 0.5
                          : 1.0;
        double centroid = (info->family == CCX_SHAPE_TRI3 ||
                           info->family == CCX_SHAPE_TRI6)
                              ? 1.0 / 3.0
                              : 0.5;

        status = ccx_shell_geometry_init(type,
                                         (const double (*)[3])source,
                                         info->node_count, 0.1,
                                         &shell_geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        memset(load, 0, sizeof(load));
        status = ccx_shell_centrifugal_load(
            &shell_geometry, 2.0, 3.0,
            (const double[3]){0.0, 0.0, 0.0},
            (const double[3]){0.0, 0.0, 1.0}, load, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        sum[0] = sum[1] = sum[2] = 0.0;
        torque = 0.0;
        for (i = 0; i < info->node_count; ++i) {
            sum[0] += load[i * 6];
            sum[1] += load[i * 6 + 1];
            sum[2] += load[i * 6 + 2];
            torque += source[i][0] * load[i * 6 + 1] -
                      source[i][1] * load[i * 6];
        }
        STRUCT_CHECK(fabs(sum[0] - 2.0 * 0.1 * 3.0 * area * centroid) <
                         1.0e-10 &&
                         fabs(sum[1] - 2.0 * 0.1 * 3.0 * area * centroid) <
                             1.0e-10 &&
                         fabs(sum[2]) < 1.0e-10,
                     "壳离心体力合力应等于密度乘厚度乘 ω² 乘面积分");
        STRUCT_CHECK(fabs(torque) < 1.0e-10,
                     "壳径向离心体力应产生零绕轴力矩");
    }

    status = run_structure_case("centrif_truss_bar.inp", truss_input, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 0.016) < 1.0e-10 &&
                     fabs(result.displacements[4]) < 1.0e-12 &&
                     fabs(result.displacements[5]) < 1.0e-12,
                 "旋转桁架端部位移应为 ρω²L³/(3E)");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 6.0) < 1.0e-8,
                 "旋转桁架固定端总反力应等于体力合力");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "旋转桁架自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("centrif_b31_bar.inp", b31_input, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 0.016) < 1.0e-10,
                 "旋转 B31 悬臂梁端部轴向位移应为 ρω²L³/(3E)");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 0.24) < 1.0e-8,
                 "旋转 B31 悬臂梁固定端总反力应等于体力合力");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "旋转 B31 悬臂梁自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("centrif_b32_bar.inp", b32_input, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 0.24) < 1.0e-6,
                 "旋转 B32 悬臂梁固定端总反力应与体力合力平衡");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "旋转 B32 悬臂梁自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("centrif_s4_strip.inp", shell_input, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[8 * 3] - 0.01456) < 1.0e-9,
                 "旋转 S4 条带端部膜位移应为 ρω²L³(1-ν²)/(3E)");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 0.6) < 1.0e-8,
                 "旋转 S4 条带固定边总反力应等于体力合力");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "旋转 S4 条带自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

