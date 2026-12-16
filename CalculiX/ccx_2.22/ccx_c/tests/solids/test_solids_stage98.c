#include "test_solids_common.h"

/*
 * 检查三维实体单轴、纯剪及二维/轴对称单元的能量密度、单元内能和体积解析值。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
static void test_stage98_solid_energy_analytical(void)
{
    static const char *const uniaxial =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,1\n4,1,1\n5,1,1\n8,1,1\n"
        "2,1,1,0.01\n3,1,1,0.01\n6,1,1,0.01\n7,1,1,0.01\n"
        "1,2,2\n2,2,2\n5,2,2\n6,2,2\n1,3,3\n2,3,3\n3,3,3\n4,3,3\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS,ENER,ELSE,EVOL\n"
        "*END STEP\n";
    static const char *const shear =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.25\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,1\n2,1,1\n5,1,1\n6,1,1\n"
        "3,1,1,0.01\n4,1,1,0.01\n7,1,1,0.01\n8,1,1,0.01\n"
        "NALL,2,2\n1,3,3\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS,ENER,ELSE,EVOL\n"
        "*END STEP\n";
    static const char *const plane =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.5\n"
        "*BOUNDARY\n1,1,1\n4,1,1\n2,1,1,0.01\n3,1,1,0.01\n"
        "1,2,2\n2,2,2\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS,ENER,ELSE,EVOL\n"
        "*END STEP\n";
    static const char *const axisym =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,2,2\n2,2,2\n3,2,2,0.01\n4,2,2,0.01\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS,ENER,ELSE,EVOL\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("stage98_uniaxial.inp", uniaxial, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.element_energy_density[0] - 0.05) < 1.0e-12,
                "单轴能量密度应为 0.5*sigma*epsilon");
    SOLID_CHECK(fabs(result.element_internal_energy[0] - 0.05) < 1.0e-12 &&
                    fabs(result.element_volume[0] - 1.0) < 1.0e-12,
                "单轴单元内能应为密度乘体积且体积为 1");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("stage98_shear.inp", shear, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.element_energy_density[0] - 0.02) < 1.0e-12,
                "纯剪能量密度应为 0.5*sigma_xy*gamma_xy（剪切因子核验）");
    SOLID_CHECK(fabs(result.element_internal_energy[0] - 0.02) < 1.0e-12,
                "纯剪单元内能应为 0.02");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("stage98_plane.inp", plane, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.element_energy_density[0] - 0.05) < 1.0e-12 &&
                    fabs(result.element_volume[0] - 0.5) < 1.0e-12,
                "平面应力单元能量密度与厚度体积应正确");
    SOLID_CHECK(fabs(result.element_internal_energy[0] - 0.025) < 1.0e-12,
                "平面应力单元内能应为能量密度乘厚度体积");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("stage98_axisym.inp", axisym, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.element_volume[0] - 3.0 * solid_test_pi) <
                    1.0e-10,
                "轴对称单元体积应为 2*pi*r 积分得到 3*pi");
    SOLID_CHECK(fabs(result.element_energy_density[0] - 0.05) < 1.0e-12 &&
                    fabs(result.element_internal_energy[0] -
                         0.05 * 3.0 * solid_test_pi) < 1.0e-10,
                "轴对称单元能量密度与环向体积积分应正确");
    for (i = 0; i < result.element_ip_count[0]; ++i) {
        SOLID_CHECK(fabs(result.element_energy_density[i] - 0.05) < 1.0e-12,
                    "轴对称各积分点能量密度应为 0.05");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查温升约束实体的能量密度按机械应变（总应变减热应变）计算。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
static void test_stage98_thermal_energy_mechanical(void)
{
    static const char *const heated =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION\n1.e-4\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\nNALL,1,1\n1,2,3\n3,3,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*EL PRINT,ELSET=EALL\nS,ENER\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double max_diff = 0.0;
    double max_total_diff = 0.0;
    int status;
    int point;
    int c;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("stage98_heated.inp", heated, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (point = 0; point < result.element_ip_count[0]; ++point) {
        double mechanical = 0.0;
        double total = 0.0;

        for (c = 0; c < 6; ++c) {
            double stress =
                result.element_stress[(size_t)point * 6 + (size_t)c];
            mechanical += stress *
                result.element_mechanical_strain[(size_t)point * 6 +
                                                (size_t)c];
            total += stress *
                result.element_strain[(size_t)point * 6 + (size_t)c];
        }
        mechanical *= 0.5;
        total *= 0.5;
        if (fabs(result.element_energy_density[point] - mechanical) > max_diff) {
            max_diff = fabs(result.element_energy_density[point] - mechanical);
        }
        if (fabs(result.element_energy_density[point] - total) > max_total_diff) {
            max_total_diff =
                fabs(result.element_energy_density[point] - total);
        }
    }
    SOLID_CHECK(max_diff < 1.0e-12,
                "温升实体能量密度应等于 0.5*sigma:机械应变");
    SOLID_CHECK(max_total_diff > 1.0e-6,
                "温升实体能量应扣除热应变而非使用总应变");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 P2NP 静态压力与等效常压 P2 模型位移一致，覆盖实体和二维单元。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
static void test_stage98_pressure_node_static(void)
{
    static const char *const solid_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n";
    static const char *const plane_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,2,0,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.5\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n";
    char text_a[4096];
    char text_b[4096];
    CcxModel model_a;
    CcxAnalysisSpec spec_a;
    CcxStaticResult result_a;
    CcxModel model_b;
    CcxAnalysisSpec spec_b;
    CcxStaticResult result_b;
    CcxError error;
    double max_diff = 0.0;
    int status;
    int node;

    snprintf(text_a, sizeof(text_a),
             "%s*STEP\n*STATIC\n*DLOAD\n1,P2NP,9\n"
             "*BOUNDARY\n9,2,2,-1.\n*END STEP\n", solid_prefix);
    snprintf(text_b, sizeof(text_b),
             "%s*STEP\n*STATIC\n*DLOAD\n1,P2,-1.\n*END STEP\n",
             solid_prefix);
    ccx_error_init(&error);
    ccx_model_init(&model_a);
    ccx_analysis_spec_init(&spec_a);
    ccx_static_result_init(&result_a);
    ccx_model_init(&model_b);
    ccx_analysis_spec_init(&spec_b);
    ccx_static_result_init(&result_b);
    status = parse_solid_case("stage98_pnp_solid_a.inp", text_a, &model_a,
                              &spec_a, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model_a, &spec_a, &result_a, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    status = parse_solid_case("stage98_pnp_solid_b.inp", text_b, &model_b,
                              &spec_b, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model_b, &spec_b, &result_b, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 8; ++node) {
        for (int c = 0; c < 3; ++c) {
            double diff = fabs(result_a.displacements[node * 3 + c] -
                               result_b.displacements[node * 3 + c]);
            if (diff > max_diff) {
                max_diff = diff;
            }
        }
    }
    SOLID_CHECK(max_diff < 1.0e-12,
                "P2NP 实体压力应与等效 P2 压力给出相同位移");
    SOLID_CHECK(fabs(result_a.displacements[8 * 3 + 1] + 1.0) < 1.0e-12,
                "P2NP 引用节点应保持指定位移 -1");
    ccx_static_result_free(&result_a);
    ccx_analysis_spec_free(&spec_a);
    ccx_model_free(&model_a);
    ccx_static_result_free(&result_b);
    ccx_analysis_spec_free(&spec_b);
    ccx_model_free(&model_b);

    snprintf(text_a, sizeof(text_a),
             "%s*STEP\n*STATIC\n*DLOAD\n1,P3NP,5\n"
             "*BOUNDARY\n5,2,2,-1.\n*END STEP\n", plane_prefix);
    snprintf(text_b, sizeof(text_b),
             "%s*STEP\n*STATIC\n*DLOAD\n1,P3,-1.\n*END STEP\n",
             plane_prefix);
    ccx_error_init(&error);
    ccx_model_init(&model_a);
    ccx_analysis_spec_init(&spec_a);
    ccx_static_result_init(&result_a);
    ccx_model_init(&model_b);
    ccx_analysis_spec_init(&spec_b);
    ccx_static_result_init(&result_b);
    status = parse_solid_case("stage98_pnp_plane_a.inp", text_a, &model_a,
                              &spec_a, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model_a, &spec_a, &result_a, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    status = parse_solid_case("stage98_pnp_plane_b.inp", text_b, &model_b,
                              &spec_b, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model_b, &spec_b, &result_b, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (node = 0; node < 4; ++node) {
        for (int c = 0; c < 2; ++c) {
            double diff = fabs(result_a.displacements[node * 3 + c] -
                               result_b.displacements[node * 3 + c]);
            if (diff > max_diff) {
                max_diff = diff;
            }
        }
    }
    SOLID_CHECK(max_diff < 1.0e-12,
                "P3NP 平面压力应与等效 P3 压力给出相同位移");
    ccx_static_result_free(&result_a);
    ccx_analysis_spec_free(&spec_a);
    ccx_model_free(&model_a);
    ccx_static_result_free(&result_b);
    ccx_analysis_spec_free(&spec_b);
    ccx_model_free(&model_b);
}

/*
 * 运行阶段98实体能量与 P?NP 数值测试。
 * 无参数、无返回值。
 */
void test_stage98_solid_energy(void)
{
    test_stage98_solid_energy_analytical();
    test_stage98_thermal_energy_mechanical();
    test_stage98_pressure_node_static();
}
