#include "test_solids_common.h"

/*
 * 计算两个等长数组对应元素的最大绝对差。
 * left、right：输入数组；count：元素数量。
 * 返回值：最大绝对差，输入为空或数量非正返回 0。
 */
static double stage96_max_difference(const double *left, const double *right,
                                     int count)
{
    double maximum = 0.0;
    int i;

    if (left == NULL || right == NULL || count <= 0) {
        return 0.0;
    }
    for (i = 0; i < count; ++i) {
        double difference = fabs(left[i] - right[i]);

        if (difference > maximum) {
            maximum = difference;
        }
    }
    return maximum;
}

/*
 * 检查 CPS4/CPE4/CPS8R/CPE8R 节点厚度等厚退化及线性变厚度的刚度能量、
 * 总质量、重力/离心/热载荷和压力边载荷解析积分，并检查几何设置错误。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_solid_nodal_thickness_modules(void)
{
    static const CcxElementType types[4] = {
        CCX_ELEMENT_CPS4, CCX_ELEMENT_CPE4,
        CCX_ELEMENT_CPS8R, CCX_ELEMENT_CPE8R
    };
    int type_index;

    for (type_index = 0; type_index < 4; ++type_index) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(types[type_index]);
        CcxError error;
        CcxMaterial material;
        CcxSolidGeometry constant;
        CcxSolidGeometry nodal_uniform;
        CcxSolidGeometry variable;
        double coords[CCX_MAX_ELEMENT_NODES][3];
        double uniform_thickness[CCX_MAX_ELEMENT_NODES];
        double variable_thickness[CCX_MAX_ELEMENT_NODES];
        double stiffness_constant[CCX_MAX_ELEMENT_DOFS *
                                  CCX_MAX_ELEMENT_DOFS];
        double stiffness_nodal[CCX_MAX_ELEMENT_DOFS *
                               CCX_MAX_ELEMENT_DOFS];
        double mass_constant[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double mass_nodal[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double stiffness_variable[CCX_MAX_ELEMENT_DOFS *
                                  CCX_MAX_ELEMENT_DOFS];
        double mass_variable[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double gravity_load[CCX_MAX_ELEMENT_DOFS];
        double centrifugal_load[CCX_MAX_ELEMENT_DOFS];
        double thermal_load[CCX_MAX_ELEMENT_DOFS];
        double pressure_load[CCX_MAX_ELEMENT_DOFS];
        double displacement[CCX_MAX_ELEMENT_DOFS];
        double temperature_change[CCX_MAX_ELEMENT_NODES];
        double energy = 0.0;
        double total_mass = 0.0;
        double gravity_sum = 0.0;
        double centrif_x = 0.0;
        double centrif_y = 0.0;
        double thermal_work = 0.0;
        double pressure_sum = 0.0;
        double expected_energy;
        double expected_centrif_x;
        double expected_centrif_y;
        int node_count = info->node_count;
        int dof_count = node_count * 2;
        int i;
        int j;
        int status;

        ccx_error_init(&error);
        memset(&material, 0, sizeof(material));
        material.young = 1000.0;
        material.poisson = 0.0;
        material.elastic_defined = 1;
        material.density = 2.0;
        material.density_defined = 1;
        material.expansion = 1.0e-5;
        material.expansion_defined = 1;
        for (i = 0; i < node_count; ++i) {
            coords[i][0] = quad_unit_coords[i][0];
            coords[i][1] = quad_unit_coords[i][1];
            coords[i][2] = 0.0;
            uniform_thickness[i] = 0.2;
            variable_thickness[i] = 0.1 + 0.2 * coords[i][0];
            temperature_change[i] = 100.0;
        }
        status = ccx_solid_geometry_init(
            types[type_index], (const double (*)[3])coords, node_count, 0.2,
            &constant, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_geometry_init(
            types[type_index], (const double (*)[3])coords, node_count, 0.5,
            &nodal_uniform, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_geometry_set_nodal_thickness(
            &nodal_uniform, uniform_thickness, node_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(nodal_uniform.variable_thickness == 0 &&
                        fabs(nodal_uniform.thickness - 0.2) < 1.0e-14,
                    "均匀节点厚度应退化为常厚度");
        status = ccx_solid_geometry_init(
            types[type_index], (const double (*)[3])coords, node_count, 0.5,
            &variable, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_geometry_set_nodal_thickness(
            &variable, variable_thickness, node_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(variable.variable_thickness == 1 &&
                        fabs(variable.thickness - 0.5) < 1.0e-14,
                    "非均匀节点厚度应保留名义厚度并启用插值");

        memset(stiffness_constant, 0, sizeof(stiffness_constant));
        memset(stiffness_nodal, 0, sizeof(stiffness_nodal));
        memset(mass_constant, 0, sizeof(mass_constant));
        memset(mass_nodal, 0, sizeof(mass_nodal));
        status = ccx_solid_stiffness(&constant, &material, stiffness_constant,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&nodal_uniform, &material,
                                     stiffness_nodal, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_mass(&constant, &material, mass_constant, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_mass(&nodal_uniform, &material, mass_nodal,
                                &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(stage96_max_difference(stiffness_constant,
                                           stiffness_nodal,
                                           dof_count * dof_count) < 1.0e-12 &&
                        stage96_max_difference(mass_constant, mass_nodal,
                                               dof_count * dof_count) <
                            1.0e-12,
                    "均匀节点厚度刚度/质量应与等厚实体一致");

        memset(stiffness_variable, 0, sizeof(stiffness_variable));
        memset(mass_variable, 0, sizeof(mass_variable));
        memset(displacement, 0, sizeof(displacement));
        status = ccx_solid_stiffness(&variable, &material,
                                     stiffness_variable, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_mass(&variable, &material, mass_variable, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(stage96_max_difference(stiffness_constant,
                                           stiffness_variable,
                                           dof_count * dof_count) > 1.0e-6,
                    "变厚度实体刚度矩阵应与等厚实体不同");
        for (i = 0; i < node_count; ++i) {
            displacement[i * 2] = 1.0e-3 * coords[i][0];
        }
        for (i = 0; i < dof_count; ++i) {
            double product = 0.0;

            for (j = 0; j < dof_count; ++j) {
                product += stiffness_variable[i * dof_count + j] *
                           displacement[j];
            }
            energy += 0.5 * displacement[i] * product;
        }
        expected_energy = 0.5 * material.young * 1.0e-6 * 0.2;
        SOLID_CHECK(fabs(energy - expected_energy) < 1.0e-12,
                    "变厚度实体轴向应变能应等于 E*eps^2/2*∫t dA");
        for (i = 0; i < node_count; ++i) {
            for (j = 0; j < node_count; ++j) {
                total_mass +=
                    mass_variable[(i * 2) * dof_count + (j * 2)];
            }
        }
        SOLID_CHECK(fabs(total_mass - 0.4) < 1.0e-12,
                    "变厚度实体总质量应等于密度乘厚度积分");

        memset(gravity_load, 0, sizeof(gravity_load));
        status = ccx_solid_body_load(
            &variable, material.density, (const double[3]){10.0, 0.0, 0.0},
            gravity_load, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            gravity_sum += gravity_load[i * 2];
        }
        SOLID_CHECK(fabs(gravity_sum - 4.0) < 1.0e-12,
                    "变厚度实体重力合力应等于 ρg∫t dA");

        memset(centrifugal_load, 0, sizeof(centrifugal_load));
        status = ccx_solid_centrifugal_load(
            &variable, material.density, 3.0,
            (const double[3]){0.0, 0.0, 0.0},
            (const double[3]){0.0, 0.0, 1.0}, centrifugal_load, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            centrif_x += centrifugal_load[i * 2];
            centrif_y += centrifugal_load[i * 2 + 1];
        }
        expected_centrif_x = 2.0 * 3.0 * (0.1 * 0.5 + 0.2 / 3.0);
        expected_centrif_y = 2.0 * 3.0 * (0.1 * 0.5 + 0.2 * 0.25);
        SOLID_CHECK(fabs(centrif_x - expected_centrif_x) < 1.0e-12 &&
                        fabs(centrif_y - expected_centrif_y) < 1.0e-12,
                    "变厚度实体离心体力合力应等于解析积分");

        memset(thermal_load, 0, sizeof(thermal_load));
        status = ccx_solid_thermal_load(&variable, &material,
                                        temperature_change, thermal_load,
                                        &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            thermal_work += thermal_load[i * 2] * coords[i][0];
        }
        SOLID_CHECK(fabs(thermal_work - 0.2) < 1.0e-12,
                    "变厚度实体热载荷在均匀轴向应变模态上的功应为 "
                    "EαΔT∫t dA");

        memset(pressure_load, 0, sizeof(pressure_load));
        status = ccx_solid_pressure_load(&variable, 1, 5.0, pressure_load,
                                         &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            pressure_sum += pressure_load[i * 2 + 1];
        }
        SOLID_CHECK(fabs(pressure_sum - 1.0) < 1.0e-12,
                    "变厚度实体压力边合力应等于压力乘插值厚度边积分");
    }

    {
        CcxError error;
        CcxSolidGeometry geometry;
        double nodal_thickness[CCX_MAX_ELEMENT_NODES];
        int i;
        int status;

        ccx_error_init(&error);
        for (i = 0; i < CCX_MAX_ELEMENT_NODES; ++i) {
            nodal_thickness[i] = 0.2;
        }
        status = create_unit_geometry(CCX_ELEMENT_C3D8, 1.0, &geometry);
        SOLID_REQUIRE(status == CCX_OK, "构造三维实体几何失败");
        SOLID_CHECK(ccx_solid_geometry_set_nodal_thickness(
                        &geometry, nodal_thickness, 8, &error) != CCX_OK,
                    "三维实体应拒绝节点厚度");
        status = create_axisym_geometry(CCX_ELEMENT_CAX4, 1.0, 1.0,
                                        &geometry);
        SOLID_REQUIRE(status == CCX_OK, "构造轴对称实体几何失败");
        SOLID_CHECK(ccx_solid_geometry_set_nodal_thickness(
                        &geometry, nodal_thickness, 4, &error) != CCX_OK,
                    "轴对称实体应拒绝节点厚度");
        status = create_unit_geometry(CCX_ELEMENT_CPS4, 0.2, &geometry);
        SOLID_REQUIRE(status == CCX_OK, "构造平面实体几何失败");
        SOLID_CHECK(ccx_solid_geometry_set_nodal_thickness(
                        &geometry, nodal_thickness, 3, &error) != CCX_OK,
                    "节点厚度数量与单元节点数不符应报错");
        nodal_thickness[0] = 0.0;
        SOLID_CHECK(ccx_solid_geometry_set_nodal_thickness(
                        &geometry, nodal_thickness, 4, &error) != CCX_OK,
                    "非正节点厚度应报错");
    }
}

/*
 * 检查二维平面实体节点厚度在线性静力、温度、模态和动力学路径中的整体
 * 行为：轴向位移受控反力解析、均匀节点厚度等价常厚度、变厚度模态差异。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_solid_nodal_thickness_static_modal(void)
{
    static const char *const types[4] = {
        "CPS4", "CPE4", "CPS8R", "CPE8R"
    };
    static const char *const four_nodes =
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n";
    static const char *const eight_nodes =
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n";
    static const char *const eight_mid_thickness =
        "5,0.1\n6,0.2\n7,0.3\n8,0.2\n";
    char text[4096];
    int i;

    for (i = 0; i < 4; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        double right_sum = 0.0;
        double left_sum = 0.0;
        int eight = (i >= 2);
        int node;
        int status;

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        snprintf(text, sizeof(text),
                 "*NODE,NSET=NALL\n%s"
                 "*ELEMENT,TYPE=%s,ELSET=EALL\n1,%s\n"
                 "*NSET,NSET=LEFT\n%s\n*NSET,NSET=RIGHT\n%s\n"
                 "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
                 "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n"
                 "*NODAL THICKNESS\n1,0.1\n2,0.1\n3,0.3\n4,0.3\n%s"
                 "*BOUNDARY\nLEFT,1,1\n1,2,2\nRIGHT,1,1,0.001\n"
                 "*STEP\n*STATIC\n*END STEP\n",
                 eight ? eight_nodes : four_nodes, types[i],
                 eight ? "1,2,3,4,5,6,7,8" : "1,2,3,4",
                 eight ? "1,4,8" : "1,4", eight ? "2,3,6" : "2,3",
                 eight ? eight_mid_thickness : "");
        status = parse_solid_case("stage96_static.inp", text, &model, &spec,
                                  &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < model.node_count; ++node) {
            int on_right = (node == 1 || node == 2 ||
                            (eight && node == 5));
            int on_left = (node == 0 || node == 3 ||
                           (eight && node == 7));

            if (on_right) {
                right_sum += result.reactions[node * 3];
            }
            if (on_left) {
                left_sum += result.reactions[node * 3];
            }
        }
        SOLID_CHECK(fabs(fabs(right_sum) - 0.2) < 1.0e-8 &&
                        fabs(right_sum + left_sum) < 1.0e-8,
                    "变厚度二维实体轴向受控反力应与 E*delta*∫t dA 解析一致");
        SOLID_CHECK(result.max_free_residual < 1.0e-8,
                    "变厚度二维实体静力自由残差过大");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        static const char *const variable_tail =
            "*BOUNDARY\nLEFT,1,2\n*STEP\n*FREQUENCY\n1\n*END STEP\n";
        static const char *const uniform_nodal_tail =
            "*BOUNDARY\nLEFT,1,2\n*STEP\n*FREQUENCY\n1\n*END STEP\n";
        static const char *const section_tail =
            "*BOUNDARY\nLEFT,1,2\n*STEP\n*FREQUENCY\n1\n*END STEP\n";
        const char *section_blocks[3] = {
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n",
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n",
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.2\n"
        };
        const char *nodal_blocks[3] = {
            "*NODAL THICKNESS\n1,0.1\n2,0.3\n3,0.3\n4,0.1\n",
            "*NODAL THICKNESS\n1,0.2\n2,0.2\n3,0.2\n4,0.2\n",
            ""
        };
        const char *tails[3] = {variable_tail, uniform_nodal_tail,
                                section_tail};
        double eigenvalues[3];
        int case_index;

        for (case_index = 0; case_index < 3; ++case_index) {
            CcxModel model;
            CcxAnalysisSpec spec;
            CcxEigenResult eigen;
            CcxError error;
            int status;

            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_eigen_result_init(&eigen);
            snprintf(text, sizeof(text),
                     "*NODE,NSET=NALL\n%s"
                     "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
                     "*NSET,NSET=LEFT\n1,4\n"
                     "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
                     "%s%s%s",
                     four_nodes, section_blocks[case_index],
                     nodal_blocks[case_index], tails[case_index]);
            status = parse_solid_case("stage96_eigen.inp", text, &model,
                                      &spec, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_analyze_eigen(&model, &spec, &eigen, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            SOLID_REQUIRE(eigen.mode_count >= 1,
                          "二维实体节点厚度模态应返回至少一阶模态");
            eigenvalues[case_index] = eigen.eigenvalues[0];
            ccx_eigen_result_free(&eigen);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        SOLID_CHECK(fabs(eigenvalues[1] - eigenvalues[2]) <=
                        1.0e-9 * fabs(eigenvalues[2]),
                    "均匀节点厚度模态应与等厚截面一致");
        SOLID_CHECK(fabs(eigenvalues[0] - eigenvalues[2]) >
                        1.0e-4 * fabs(eigenvalues[2]),
                    "变厚度二维实体模态应不同于等厚截面");
    }
}
