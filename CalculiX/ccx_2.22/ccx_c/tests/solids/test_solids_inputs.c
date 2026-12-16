#include "test_solids_common.h"

/*
 * 检查 C3D8 顶面压力输入的位移、应力、反力与静力平衡。
 */
void test_c3d8_pressure_input(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ISOTROPIC\n1000,0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DLOAD\n1,P2,10\n"
        "*EL PRINT,ELSET=EALL\nS\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("c3d8_pressure.inp", input, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] + 0.01) < 1.0e-10,
                    "C3D8 压力输入顶面 z 位移错误");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] + 10.0) < 1.0e-8,
                    "C3D8 压力输入 σzz 应为 -10");
        SOLID_CHECK(fabs(result.element_stress[i * 6]) < 1.0e-8,
                    "C3D8 单向压力下 σxx 应为零");
    }
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    SOLID_CHECK(fabs(reaction_sum - 10.0) < 1.0e-7,
                "C3D8 压力输入总反力应与压力合力平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "C3D8 压力输入自由节点残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *DSLOAD 表面压力在 C3D8 和 C3D20R 实体上的展开、解析结果一致性。
 */
void test_dsload_solid_inputs(void)
{
    static const char *const c3d8_dsload =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ISOTROPIC\n1000,0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DSLOAD\nTOP,P,10.\n"
        "*EL PRINT,ELSET=EALL\nS\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const c3d8_dload =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ISOTROPIC\n1000,0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DLOAD\n1,P2,10.\n"
        "*EL PRINT,ELSET=EALL\nS\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const c3d20r_dsload =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0.5,0,0\n10,1,0.5,0\n11,0.5,1,0\n12,0,0.5,0\n"
        "13,0.5,0,1\n14,1,0.5,1\n15,0.5,1,1\n16,0,0.5,1\n"
        "17,0,0,0.5\n18,1,0,0.5\n19,1,1,0.5\n20,0,1,0.5\n"
        "*ELEMENT,TYPE=C3D20R,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20\n"
        "*NSET,NSET=X0\n1,4,5,8,12,16,17,20\n"
        "*NSET,NSET=Y0\n1,2,5,6,9,13,17,18\n"
        "*NSET,NSET=Z0\n1,2,3,4,9,10,11,12\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DSLOAD\nTOP,P,10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxModel reference_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec reference_spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double reaction_sum;
    double max_disp_diff = 0.0;
    double max_react_diff = 0.0;
    double max_stress_diff = 0.0;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("dsload_c3d8.inp", c3d8_dsload, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] + 0.01) < 1.0e-10,
                    "C3D8 DSLOAD 顶面 z 位移错误");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] + 10.0) < 1.0e-8,
                    "C3D8 DSLOAD 顶面压力 σzz 应为 -10");
        SOLID_CHECK(fabs(result.element_stress[i * 6]) < 1.0e-8,
                    "C3D8 DSLOAD 单向压力下 σxx 应为零");
    }
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    SOLID_CHECK(fabs(reaction_sum - 10.0) < 1.0e-7,
                "C3D8 DSLOAD 总反力应与表面压力合力平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "C3D8 DSLOAD 自由节点残差过大");

    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("dload_c3d8_equiv.inp", c3d8_dload,
                              &reference_model, &reference_spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&reference_model, &reference_spec,
                                &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        double diff = fabs(result.displacements[i] -
                           reference.displacements[i]);
        double diff_r = fabs(result.reactions[i] - reference.reactions[i]);
        if (diff > max_disp_diff) {
            max_disp_diff = diff;
        }
        if (diff_r > max_react_diff) {
            max_react_diff = diff_r;
        }
    }
    for (i = 0; i < 48; ++i) {
        double diff = fabs(result.element_stress[i] -
                           reference.element_stress[i]);
        if (diff > max_stress_diff) {
            max_stress_diff = diff;
        }
    }
    SOLID_CHECK(max_disp_diff < 1.0e-12 && max_react_diff < 1.0e-9 &&
                    max_stress_diff < 1.0e-9,
                "DSLOAD 与等价 DLOAD 压力结果应一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&model);
    ccx_model_free(&reference_model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("dsload_c3d20r.inp", c3d20r_dsload, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count; ++i) {
        if ((i >= 4 && i <= 7) || (i >= 12 && i <= 15)) {
            SOLID_CHECK(fabs(result.displacements[i * 3 + 2] + 0.01) <
                            1.0e-10,
                        "C3D20R DSLOAD 顶面 z 位移错误");
        }
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] + 10.0) <
                        1.0e-8,
                    "C3D20R DSLOAD 顶面压力 σzz 应为 -10");
        SOLID_CHECK(fabs(result.element_stress[i * 6]) < 1.0e-8,
                    "C3D20R DSLOAD 单向压力下 σxx 应为零");
    }
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    SOLID_CHECK(fabs(reaction_sum - 10.0) < 1.0e-7,
                "C3D20R DSLOAD 总反力应与表面压力合力平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "C3D20R DSLOAD 自由节点残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 C3D8 重力体力输入的等效总载荷和底面反力平衡。
 */
void test_c3d8_gravity_input(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOTTOM\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0\n*DENSITY\n2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOTTOM,1,3\n"
        "*STEP\n*STATIC\n*DLOAD\nEALL,GRAV,10,0,0,-1\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum[3] = {0.0, 0.0, 0.0};
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("c3d8_gravity.inp", input, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum[0] += result.reactions[i * 3];
        reaction_sum[1] += result.reactions[i * 3 + 1];
        reaction_sum[2] += result.reactions[i * 3 + 2];
    }
    SOLID_CHECK(fabs(reaction_sum[0]) < 1.0e-8 &&
                    fabs(reaction_sum[1]) < 1.0e-8,
                "重力体力不应产生横向总反力");
    SOLID_CHECK(fabs(reaction_sum[2] - 20.0) < 1.0e-7,
                "重力体力总反力应等于密度乘体积乘重力");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "重力体力自由节点残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 C3D8 升温自由膨胀输入的位移、零应力和零反力。
 */
void test_c3d8_temperature_input(void)
{
    static const char *const input =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ISO\n1000,0.3\n"
        "*EXPANSION,TYPE=ISO,ZERO=0.\n1E-5\n"
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n4,3,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100\n"
        "*EL PRINT,ELSET=EALL\nS,E\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("c3d8_temperature.inp", input, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3] -
                         geometry_component(&model, i, 0)) < 1.0e-11,
                    "温度输入 x 位移错误");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 1] -
                         geometry_component(&model, i, 1)) < 1.0e-11,
                    "温度输入 y 位移错误");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] -
                         geometry_component(&model, i, 2)) < 1.0e-11,
                    "温度输入 z 位移错误");
    }
    for (i = 0; i < 48; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i]) < 1.0e-7,
                    "自由热膨胀应力应接近零");
    }
    for (i = 0; i < model.node_count; ++i) {
        reaction = fabs(result.reactions[i * 3]) +
                   fabs(result.reactions[i * 3 + 1]) +
                   fabs(result.reactions[i * 3 + 2]);
        SOLID_CHECK(reaction < 1.0e-7, "自由热膨胀反力应接近零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查单点减缩积分类型信息、积分点、沙漏刚度对称性、正交性和材料缩放。
 */
void test_reduced_hourglass_stiffness(void)
{
    static const CcxElementType types[3] = {
        CCX_ELEMENT_CPS4R, CCX_ELEMENT_CPE4R, CCX_ELEMENT_C3D8R
    };
    static const char *const names[3] = {"CPS4R", "CPE4R", "C3D8R"};
    static const double weights[3] = {4.0, 4.0, 8.0};
    static const double distorted_quad[4][3] = {
        {0.0, 0.0, 0.0}, {1.25, 0.1, 0.0},
        {1.05, 1.15, 0.0}, {-0.15, 0.95, 0.0}
    };
    static const double distorted_hex[8][3] = {
        {0.0, 0.0, 0.0}, {1.12, 0.06, -0.03},
        {1.06, 1.1, 0.02}, {-0.04, 1.04, 0.03},
        {0.03, -0.02, 1.07}, {1.14, 0.04, 1.12},
        {1.03, 1.11, 1.04}, {-0.06, 0.96, 1.09}
    };
    CcxMaterial material;
    size_t type_index;

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    for (type_index = 0; type_index < 3; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        CcxSolidGeometry geometry;
        CcxSolidGeometry distorted;
        CcxError error;
        const CcxQuadratureRule *rule;
        double *stiffness;
        double *scaled;
        double *linear;
        double displacement[CCX_MAX_ELEMENT_DOFS];
        double residual;
        double energy;
        double scaled_energy;
        double max_entry = 0.0;
        double max_asymmetry = 0.0;
        double max_residual = 0.0;
        double coordinate[CCX_MAX_ELEMENT_NODES][3];
        int dof_count;
        int node;
        int axis;
        int i;
        int j;
        int status;
        const double (*distorted_source)[3] =
            (type == CCX_ELEMENT_C3D8R) ? distorted_hex : distorted_quad;

        ccx_error_init(&error);
        SOLID_REQUIRE(info != NULL && strcmp(info->name, names[type_index]) == 0,
                      "减缩单元类型名称错误");
        SOLID_CHECK(info->integration_point_count == 1,
                    "减缩单元积分点数应为 1");
        SOLID_REQUIRE(create_unit_geometry(type, 1.0, &geometry) == CCX_OK,
                      "减缩单元单位几何创建失败");
        rule = ccx_solid_quadrature(type);
        SOLID_REQUIRE(rule != NULL && rule->point_count == 1,
                      "减缩单元积分规则缺失");
        SOLID_CHECK(fabs(rule->points[0].natural[0]) < 1.0e-14 &&
                        fabs(rule->points[0].natural[1]) < 1.0e-14 &&
                        fabs(rule->points[0].natural[2]) < 1.0e-14,
                    "减缩积分点应位于自然坐标原点");
        SOLID_CHECK(fabs(rule->points[0].weight - weights[type_index]) <
                        1.0e-14,
                    "减缩积分点权重错误");
        dof_count = geometry.node_count * geometry.dof_per_node;
        stiffness = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*stiffness));
        scaled = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                  sizeof(*scaled));
        linear = (double *)calloc((size_t)dof_count, sizeof(*linear));
        SOLID_REQUIRE(stiffness != NULL && scaled != NULL && linear != NULL,
                      "分配沙漏测试数组失败");
        status = ccx_solid_hourglass_stiffness(&geometry, &material,
                                               stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = stiffness[i * dof_count + j];
                double asym = fabs(value - stiffness[j * dof_count + i]);
                if (fabs(value) > max_entry) {
                    max_entry = fabs(value);
                }
                if (asym > max_asymmetry) {
                    max_asymmetry = asym;
                }
            }
        }
        SOLID_CHECK(max_entry > 1.0e-8, "减缩单元沙漏刚度应为非零");
        SOLID_CHECK(max_asymmetry <= 1.0e-12 * max_entry,
                    "沙漏刚度应保持对称");
        for (node = 0; node < geometry.node_count; ++node) {
            const double *x = geometry.node_coordinates[node];
            if (geometry.dimension == 2) {
                linear[node * 2] = 0.002 * x[0] + 0.0004 * x[1];
                linear[node * 2 + 1] = -0.0005 * x[0] + 0.001 * x[1];
            } else {
                linear[node * 3] =
                    0.002 * x[0] + 0.0007 * x[1] - 0.0003 * x[2];
                linear[node * 3 + 1] =
                    -0.0005 * x[0] + 0.001 * x[1] + 0.0004 * x[2];
                linear[node * 3 + 2] =
                    0.0002 * x[0] - 0.0006 * x[1] + 0.0015 * x[2];
            }
        }
        for (i = 0; i < dof_count; ++i) {
            residual = 0.0;
            for (j = 0; j < dof_count; ++j) {
                residual += stiffness[i * dof_count + j] * linear[j];
            }
            if (fabs(residual) > max_residual) {
                max_residual = fabs(residual);
            }
        }
        SOLID_CHECK(max_residual <= 1.0e-10 * max_entry,
                    "沙漏刚度不应对线性位移场产生节点力");
        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < geometry.node_count; ++node) {
            displacement[node * geometry.dof_per_node] =
                (node % 2 == 0) ? 1.0 : -1.0;
        }
        energy = 0.0;
        for (i = 0; i < dof_count; ++i) {
            residual = 0.0;
            for (j = 0; j < dof_count; ++j) {
                residual += stiffness[i * dof_count + j] * displacement[j];
            }
            energy += displacement[i] * residual;
        }
        SOLID_CHECK(energy > 1.0e-8, "沙漏模态应具有正稳定能量");
        {
            CcxMaterial doubled = material;
            doubled.young = 2000.0;
            status = ccx_solid_hourglass_stiffness(&geometry, &doubled,
                                                   scaled, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            scaled_energy = 0.0;
            for (i = 0; i < dof_count; ++i) {
                residual = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    residual += scaled[i * dof_count + j] * displacement[j];
                }
                scaled_energy += displacement[i] * residual;
            }
            SOLID_CHECK(fabs(scaled_energy - 2.0 * energy) <=
                            1.0e-8 * fabs(scaled_energy + energy) + 1.0e-12,
                        "沙漏刚度应与剪切模量成正比");
        }
        for (node = 0; node < geometry.node_count; ++node) {
            for (axis = 0; axis < 3; ++axis) {
                coordinate[node][axis] = distorted_source[node][axis];
            }
        }
        status = ccx_solid_geometry_init(type,
                                         (const double (*)[3])coordinate,
                                         geometry.node_count, 1.0, &distorted,
                                         &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memset(stiffness, 0,
               (size_t)dof_count * (size_t)dof_count * sizeof(*stiffness));
        status = ccx_solid_hourglass_stiffness(&distorted, &material,
                                               stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_entry = 0.0;
        max_asymmetry = 0.0;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = stiffness[i * dof_count + j];
                double asym = fabs(value - stiffness[j * dof_count + i]);
                if (fabs(value) > max_entry) {
                    max_entry = fabs(value);
                }
                if (asym > max_asymmetry) {
                    max_asymmetry = asym;
                }
            }
        }
        SOLID_CHECK(max_entry > 1.0e-8, "畸变单元沙漏刚度应为非零");
        SOLID_CHECK(max_asymmetry <= 1.0e-12 * max_entry,
                    "畸变单元沙漏刚度应保持对称");
        for (node = 0; node < distorted.node_count; ++node) {
            const double *x = distorted.node_coordinates[node];
            if (distorted.dimension == 2) {
                linear[node * 2] = 0.002 * x[0] + 0.0007 * x[1];
                linear[node * 2 + 1] = -0.0005 * x[0] + 0.001 * x[1];
            } else {
                linear[node * 3] =
                    0.002 * x[0] + 0.0007 * x[1] - 0.0003 * x[2];
                linear[node * 3 + 1] =
                    -0.0005 * x[0] + 0.001 * x[1] + 0.0004 * x[2];
                linear[node * 3 + 2] =
                    0.0002 * x[0] - 0.0006 * x[1] + 0.0015 * x[2];
            }
        }
        max_residual = 0.0;
        for (i = 0; i < dof_count; ++i) {
            residual = 0.0;
            for (j = 0; j < dof_count; ++j) {
                residual += stiffness[i * dof_count + j] * linear[j];
            }
            if (fabs(residual) > max_residual) {
                max_residual = fabs(residual);
            }
        }
        SOLID_CHECK(max_residual <= 1.0e-10 * max_entry,
                    "畸变单元沙漏刚度不应对线性位移场产力");
        free(stiffness);
        free(scaled);
        free(linear);
    }
    {
        CcxSolidGeometry geometry;
        CcxError error;
        double stiffness[24 * 24];
        int status;

        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_C3D8, 1.0, &geometry) ==
                          CCX_OK,
                      "C3D8 单位几何创建失败");
        status = ccx_solid_hourglass_stiffness(&geometry, &material,
                                               stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        {
            int i;
            double maximum = 0.0;
            for (i = 0; i < 24 * 24; ++i) {
                if (fabs(stiffness[i]) > maximum) {
                    maximum = fabs(stiffness[i]);
                }
            }
            SOLID_CHECK(maximum == 0.0,
                        "完全积分单元不应对应沙漏稳定刚度");
        }
    }
    {
        CcxSolidGeometry geometry;
        CcxMaterial hyperelastic;
        CcxError error;
        double stiffness[24 * 24];
        double maximum = 0.0;
        int i;
        int status;

        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_C3D8R, 1.0, &geometry) ==
                          CCX_OK,
                      "C3D8R 单位几何创建失败");
        memset(&hyperelastic, 0, sizeof(hyperelastic));
        snprintf(hyperelastic.name, sizeof(hyperelastic.name), "HY");
        hyperelastic.hyperelastic_defined = 1;
        hyperelastic.hyperelastic_model = 1;
        hyperelastic.hyperelastic_c10 = 50.0;
        hyperelastic.hyperelastic_d1 = 0.001;
        status = ccx_solid_hourglass_stiffness(&geometry, &hyperelastic,
                                               stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 24 * 24; ++i) {
            if (fabs(stiffness[i]) > maximum) {
                maximum = fabs(stiffness[i]);
            }
        }
        SOLID_CHECK(maximum > 1.0e-8,
                    "超弹性材料减缩单元应具有沙漏刚度");
    }
}

/*
 * 检查 C3D8R 压力、CPS4R 平面应力和 CPE4R 平面应变单轴输入的解。
 */
void test_reduced_static_inputs(void)
{
    static const char *const c3d8r_pressure =
        "*NODE,NSET=NALL\n"
        "1\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ISOTROPIC\n1000,0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DLOAD\n1,P2,10\n"
        "*EL PRINT,ELSET=EALL\nS\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const cps4r_tension =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,500.\n3,1,500.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    static const char *const cpe4r_tension =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPE4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,500.\n3,1,500.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("c3d8r_pressure.inp", c3d8r_pressure, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] + 0.01) < 1.0e-10,
                    "C3D8R 压力输入顶面 z 位移错误");
    }
    SOLID_CHECK(fabs(result.element_stress[2] + 10.0) < 1.0e-8,
                "C3D8R 压力输入 σzz 应为 -10");
    SOLID_CHECK(fabs(result.element_stress[0]) < 1.0e-8,
                "C3D8R 单向压力下 σxx 应为零");
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.nodal_stress[i * 6 + 2] + 10.0) < 1.0e-8,
                    "C3D8R 压力输入节点 σzz 应为 -10");
        SOLID_CHECK(fabs(result.nodal_stress[i * 6]) < 1.0e-8,
                    "C3D8R 压力输入节点 σxx 应为零");
    }
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    SOLID_CHECK(fabs(reaction_sum - 10.0) < 1.0e-7,
                "C3D8R 压力输入总反力应与压力合力平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "C3D8R 压力输入自由节点残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("cps4r_tension.inp", cps4r_tension, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.displacements[1 * 3] - 1.0) < 1.0e-9,
                "CPS4R 单轴节点 2 x 位移错误");
    SOLID_CHECK(fabs(result.displacements[1 * 3 + 1]) < 1.0e-9,
                "CPS4R 单轴节点 2 y 位移错误");
    SOLID_CHECK(fabs(result.displacements[2 * 3] - 1.0) < 1.0e-9,
                "CPS4R 单轴节点 3 x 位移错误");
    SOLID_CHECK(fabs(result.displacements[2 * 3 + 1] + 0.3) < 1.0e-9,
                "CPS4R 单轴节点 3 y 位移错误");
    SOLID_CHECK(fabs(result.displacements[3 * 3 + 1] + 0.3) < 1.0e-9,
                "CPS4R 单轴节点 4 y 位移错误");
    SOLID_CHECK(fabs(result.element_stress[0] - 1000.0) < 1.0e-7,
                "CPS4R 单轴 σxx 错误");
    SOLID_CHECK(fabs(result.element_stress[1]) < 1.0e-7 &&
                    fabs(result.element_stress[2]) < 1.0e-7 &&
                    fabs(result.element_stress[3]) < 1.0e-7,
                "CPS4R 单轴其余应力应为零");
    SOLID_CHECK(fabs(result.element_strain[0] - 1.0) < 1.0e-9 &&
                    fabs(result.element_strain[1] + 0.3) < 1.0e-9,
                "CPS4R 单轴应变错误");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "CPS4R 单轴残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("cpe4r_tension.inp", cpe4r_tension, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.displacements[1 * 3] - 0.91) < 1.0e-9,
                "CPE4R 单轴节点 2 x 位移错误");
    SOLID_CHECK(fabs(result.displacements[2 * 3] - 0.91) < 1.0e-9,
                "CPE4R 单轴节点 3 x 位移错误");
    SOLID_CHECK(fabs(result.displacements[2 * 3 + 1] + 0.39) < 1.0e-9,
                "CPE4R 单轴节点 3 y 位移错误");
    SOLID_CHECK(fabs(result.displacements[3 * 3 + 1] + 0.39) < 1.0e-9,
                "CPE4R 单轴节点 4 y 位移错误");
    SOLID_CHECK(fabs(result.element_stress[0] - 1000.0) < 1.0e-7,
                "CPE4R 单轴 σxx 错误");
    SOLID_CHECK(fabs(result.element_stress[1]) < 1.0e-7,
                "CPE4R 单轴 σyy 应为零");
    SOLID_CHECK(fabs(result.element_stress[2] - 300.0) < 1.0e-7,
                "CPE4R 单轴 σzz 应为 300");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "CPE4R 单轴残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查温度相关 *ELASTIC 与 *EXPANSION 的解析、插值和错误边界。
 */
void test_temperature_dependent_parser(void)
{
    static const char *const valid_block =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC,TYPE=ISO\n"
        "1000.,0.3,0.\n"
        "500.,0.25,200.\n"
        "*EXPANSION,TYPE=ISO,ZERO=20.\n"
        "1.e-5,0.\n"
        "2.e-5,200.\n";
    static const char *const bad_blocks[] = {
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3,0.,1.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n500.,0.3,100.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3,100.\n500.,0.3,100.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3,200.\n500.,0.3,100.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*ELASTIC\n500.,0.3\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n0.,0.3,0.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.6,0.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3,abc\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n"
        "1.e-5\n1.e-5,100.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n"
        "1.e-5,100.\n2.e-5,100.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n"
        "1.e-5,100.\n0.5e-5,50.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n"
        "1.e-5\n*EXPANSION\n2.e-5\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n"
        "1.e-5,0.,1.\n"
    };
    char text[4096];
    char name[64];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    const CcxMaterial *material;
    CcxMaterial constant_material;
    CcxMaterial resolved;
    double young;
    double poisson;
    double expansion;
    double strain[6];
    size_t i;
    int status;

    SOLID_REQUIRE(solid_parse_material_block("temp_material_valid.inp",
                                             valid_block) == CCX_OK,
                  "温度相关材料输入应解析成功");
    SOLID_REQUIRE(snprintf(
                      text, sizeof(text),
                      "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
                      "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
                      "%s"
                      "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
                      "*STEP\n*STATIC\n*END STEP\n",
                      valid_block) < (int)sizeof(text),
                  "构造温度相关材料输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_solid_case("temp_material_read.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    material = &model.materials[0];
    SOLID_CHECK(material->elastic_temperature_dependent == 1 &&
                    material->elastic_point_count == 2,
                "温度相关弹性标志与数据点数量错误");
    SOLID_CHECK(fabs(material->elastic_points[0].temperature) < 1.0e-14 &&
                    fabs(material->elastic_points[0].young - 1000.0) <
                        1.0e-12 &&
                    fabs(material->elastic_points[1].temperature - 200.0) <
                        1.0e-12 &&
                    fabs(material->elastic_points[1].poisson - 0.25) <
                        1.0e-12,
                "温度相关弹性数据点保存错误");
    SOLID_CHECK(material->expansion_temperature_dependent == 1 &&
                    material->expansion_point_count == 2 &&
                    fabs(material->expansion_zero - 20.0) < 1.0e-12,
                "温度相关膨胀标志、数据点或 ZERO 保存错误");
    status = ccx_material_elastic_properties(material, -50.0, &young,
                                             &poisson, &error);
    SOLID_CHECK(status == CCX_OK && fabs(young - 1000.0) < 1.0e-10 &&
                    fabs(poisson - 0.3) < 1.0e-12,
                "低于首点温度应取首点弹性常数");
    status = ccx_material_elastic_properties(material, 100.0, &young,
                                             &poisson, &error);
    SOLID_CHECK(status == CCX_OK && fabs(young - 750.0) < 1.0e-10 &&
                    fabs(poisson - 0.275) < 1.0e-12,
                "弹性常数温度线性插值错误");
    status = ccx_material_elastic_properties(material, 500.0, &young,
                                             &poisson, &error);
    SOLID_CHECK(status == CCX_OK && fabs(young - 500.0) < 1.0e-10 &&
                    fabs(poisson - 0.25) < 1.0e-12,
                "高于末点温度应取末点弹性常数");
    status = ccx_material_expansion_coefficient(material, 100.0, &expansion,
                                                &error);
    SOLID_CHECK(status == CCX_OK && fabs(expansion - 1.5e-5) < 1.0e-16,
                "膨胀系数温度线性插值错误");
    status = ccx_material_expansion_coefficient(material, -10.0, &expansion,
                                                &error);
    SOLID_CHECK(status == CCX_OK && fabs(expansion - 1.0e-5) < 1.0e-16,
                "低温端膨胀系数应取首点值");
    status = ccx_material_resolve_temperature(material, 100.0, &resolved,
                                              &error);
    SOLID_CHECK(status == CCX_OK && fabs(resolved.young - 750.0) < 1.0e-10 &&
                    fabs(resolved.poisson - 0.275) < 1.0e-12 &&
                    fabs(resolved.expansion - 1.5e-5) < 1.0e-16,
                "材料温度解析副本字段错误");
    status = ccx_elastic_thermal_strain_temperature(
        material, 100.0, 20.0, strain, &error);
    SOLID_CHECK(status == CCX_OK &&
                    fabs(strain[0] - 1.2e-3) < 1.0e-15 &&
                    fabs(strain[1] - 1.2e-3) < 1.0e-15 &&
                    fabs(strain[2] - 1.2e-3) < 1.0e-15 &&
                    fabs(strain[3]) < 1.0e-18 &&
                    fabs(strain[4]) < 1.0e-18 &&
                    fabs(strain[5]) < 1.0e-18,
                "温度相关热应变 secant 公式错误");
    memset(&constant_material, 0, sizeof(constant_material));
    snprintf(constant_material.name, sizeof(constant_material.name), "C");
    constant_material.elastic_defined = 1;
    constant_material.young = 1000.0;
    constant_material.poisson = 0.3;
    constant_material.expansion_defined = 1;
    constant_material.expansion = 3.0e-5;
    constant_material.expansion_zero = 20.0;
    status = ccx_elastic_thermal_strain_temperature(
        &constant_material, 60.0, 40.0, strain, &error);
    SOLID_CHECK(status == CCX_OK && fabs(strain[0] - 6.0e-4) < 1.0e-16,
                "常膨胀系数热应变应与 ZERO 无关");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < sizeof(bad_blocks) / sizeof(bad_blocks[0]); ++i) {
        snprintf(name, sizeof(name), "temp_material_bad_%zu.inp", i);
        SOLID_CHECK(solid_parse_material_block(name, bad_blocks[i]) != CCX_OK,
                    "非法温度相关材料输入应报错");
    }
}

/*
 * 检查实体单元按节点温度求刚度、热载荷和积分点结果的一致性。
 */
void test_solid_temperature_properties(void)
{
    CcxElasticPoint elastic_points[2] = {
        {0.0, 1000.0, 0.3},
        {100.0, 500.0, 0.25}
    };
    CcxExpansionPoint expansion_points[2] = {
        {0.0, 1.0e-5, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}},
        {100.0, 2.0e-5, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}}
    };
    CcxMaterial variable_material;
    CcxMaterial constant_material;
    CcxSolidGeometry geometry;
    CcxSolidGeometry no_temperature;
    CcxSolidPointResult points[8];
    CcxError error;
    double stiffness_variable[24 * 24];
    double stiffness_constant[24 * 24];
    double load_variable[24];
    double load_constant[24];
    double nodal_temperature[8];
    double temperature_change[8];
    double displacement[24];
    double thermal_strain = 2.0e-3;
    double max_difference = 0.0;
    int point_count = 0;
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    memset(&variable_material, 0, sizeof(variable_material));
    memset(&constant_material, 0, sizeof(constant_material));
    snprintf(variable_material.name, sizeof(variable_material.name), "TEMP");
    variable_material.elastic_defined = 1;
    variable_material.elastic_temperature_dependent = 1;
    variable_material.elastic_points = elastic_points;
    variable_material.elastic_point_count = 2;
    variable_material.young = 1000.0;
    variable_material.poisson = 0.3;
    variable_material.expansion_defined = 1;
    variable_material.expansion_temperature_dependent = 1;
    variable_material.expansion_points = expansion_points;
    variable_material.expansion_point_count = 2;
    variable_material.expansion_zero = 0.0;
    variable_material.expansion = 1.0e-5;
    snprintf(constant_material.name, sizeof(constant_material.name), "CONST");
    constant_material.elastic_defined = 1;
    constant_material.young = 500.0;
    constant_material.poisson = 0.25;
    constant_material.expansion_defined = 1;
    constant_material.expansion = 2.0e-5;
    constant_material.expansion_zero = 0.0;

    SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_C3D8, 1.0, &geometry) ==
                      CCX_OK,
                  "构造温度实体测试几何失败");
    for (i = 0; i < 8; ++i) {
        nodal_temperature[i] = 100.0;
        temperature_change[i] = 100.0;
    }
    status = ccx_solid_geometry_set_temperature(&geometry, nodal_temperature,
                                                8, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(geometry.temperature_defined == 1 &&
                    fabs(geometry.node_temperature[7] - 100.0) < 1.0e-12,
                "实体几何节点温度保存错误");
    no_temperature = geometry;
    nodal_temperature[0] = NAN;
    status = ccx_solid_geometry_set_temperature(&no_temperature,
                                                nodal_temperature, 8, &error);
    SOLID_CHECK(status != CCX_OK, "非有限节点温度应报错");
    status = ccx_solid_geometry_set_temperature(&no_temperature,
                                                nodal_temperature, 4, &error);
    SOLID_CHECK(status != CCX_OK, "节点温度数量不符应报错");
    status = ccx_solid_geometry_set_temperature(NULL, nodal_temperature, 8,
                                                &error);
    SOLID_CHECK(status != CCX_OK, "空几何温度设置应报错");

    status = ccx_solid_stiffness(&geometry, &variable_material,
                                 stiffness_variable, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_stiffness(&geometry, &constant_material,
                                 stiffness_constant, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 24 * 24; ++i) {
        double difference = fabs(stiffness_variable[i] -
                                 stiffness_constant[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    SOLID_CHECK(max_difference < 1.0e-9,
                "100 度时温度相关刚度应等于 E=500、nu=0.25 常值刚度");

    status = ccx_solid_thermal_load(&geometry, &variable_material,
                                    temperature_change, load_variable, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_thermal_load(&geometry, &constant_material,
                                    temperature_change, load_constant, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_difference = 0.0;
    for (i = 0; i < 24; ++i) {
        double difference = fabs(load_variable[i] - load_constant[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    SOLID_CHECK(max_difference < 1.0e-10,
                "100 度时温度相关热载荷应等于常值等效热载荷");

    for (i = 0; i < 8; ++i) {
        displacement[i * 3] = thermal_strain *
                              geometry.node_coordinates[i][0];
        displacement[i * 3 + 1] = thermal_strain *
                                  geometry.node_coordinates[i][1];
        displacement[i * 3 + 2] = thermal_strain *
                                  geometry.node_coordinates[i][2];
    }
    status = ccx_solid_integration_results(
        &geometry, &variable_material, displacement, temperature_change,
        points, 8, &point_count, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(point_count == 8, "C3D8 积分点结果数量错误");
    for (i = 0; i < point_count; ++i) {
        for (j = 0; j < 6; ++j) {
            SOLID_CHECK(fabs(points[i].stress[j]) < 1.0e-7,
                        "温度相关自由热膨胀积分点应力应接近零");
        }
        SOLID_CHECK(fabs(points[i].strain[0] - thermal_strain) < 1.0e-10 &&
                        fabs(points[i].strain[1] - thermal_strain) < 1.0e-10 &&
                        fabs(points[i].strain[2] - thermal_strain) < 1.0e-10,
                    "温度相关自由热膨胀总应变应等于热应变");
    }
}

/*
 * 检查线性静力中温度相关材料和 ZERO 参考温度的整体输入结果。
 */
void test_temperature_dependent_static_inputs(void)
{
    static const char *const free_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=20.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n4,3,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    static const char *const constrained_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\nNALL,1,1\n1,2,3\n4,3,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal_strain;
    double reaction_sum;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("temp_static_free.inp", free_input, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    thermal_strain = 2.0e-5 * (100.0 - 20.0);
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3] -
                         thermal_strain * model.nodes[i].xyz[0]) < 1.0e-11 &&
                        fabs(result.displacements[i * 3 + 1] -
                             thermal_strain * model.nodes[i].xyz[1]) <
                            1.0e-11 &&
                        fabs(result.displacements[i * 3 + 2] -
                             thermal_strain * model.nodes[i].xyz[2]) <
                            1.0e-11,
                    "温度相关自由热膨胀位移错误");
    }
    for (i = 0; i < 48; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i]) < 1.0e-7,
                    "温度相关自由热膨胀应力应接近零");
    }
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "温度相关自由热膨胀残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("temp_static_constrained.inp", constrained_input,
                              &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    thermal_strain = 2.0e-5 * 100.0;
    for (i = 0; i < 8 * 6; ++i) {
        if (i % 6 == 0) {
            SOLID_CHECK(fabs(result.element_stress[i] + 1.0) < 1.0e-7,
                        "约束热膨胀 σxx 应为 -E(T)*eps_th");
        } else {
            SOLID_CHECK(fabs(result.element_stress[i]) < 1.0e-7,
                        "约束热膨胀横向应力应接近零");
        }
    }
    SOLID_CHECK(fabs(result.displacements[3 * 3 + 1] -
                     1.3 * thermal_strain) < 1.0e-10 &&
                    fabs(result.displacements[4 * 3 + 2] -
                         1.3 * thermal_strain) < 1.0e-10,
                "约束热膨胀横向总应变应为 (1+nu)*eps_th");
    reaction_sum = 0.0;
    for (i = 0; i < 8; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    SOLID_CHECK(fabs(reaction_sum) < 1.0e-7,
                "全节点 x 约束的总反力应平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "约束热膨胀残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

