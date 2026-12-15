#include "test_structures_common.h"

/*
 * 检查全部壳单元类型的等厚节点厚度等价性和变厚度插值、质量、载荷、
 * 几何刚度、压力与结果行为。
 */
void test_nodal_thickness_shell_modules(void)
{
    CcxElementType types[6] = {
        CCX_ELEMENT_S3, CCX_ELEMENT_S4, CCX_ELEMENT_S4R,
        CCX_ELEMENT_S6, CCX_ELEMENT_S8, CCX_ELEMENT_S8R
    };
    int type_index;
    CcxError error;
    CcxMaterial material;

    memset(&material, 0, sizeof(material));
    init_test_material(&material, 1000.0, 0.3);
    material.density = 2.0;
    material.density_defined = 1;
    material.expansion = 1.0e-5;
    material.expansion_defined = 1;
    for (type_index = 0; type_index < 6; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        const double (*source)[3] =
            (info->family == CCX_SHAPE_TRI3 ||
             info->family == CCX_SHAPE_TRI6)
                ? tri_unit_coords
                : quad_unit_coords;
        int node_count = info->node_count;
        int dof_count = node_count * 6;
        double coords[8][3];
        double uniform_thickness[CCX_MAX_ELEMENT_NODES];
        double variable_thickness[CCX_MAX_ELEMENT_NODES];
        double pressure_uniform[CCX_MAX_ELEMENT_DOFS];
        double pressure_variable[CCX_MAX_ELEMENT_DOFS];
        double geometric_uniform[CCX_MAX_ELEMENT_DOFS *
                                  CCX_MAX_ELEMENT_DOFS];
        double geometric_variable[CCX_MAX_ELEMENT_DOFS *
                                   CCX_MAX_ELEMENT_DOFS];
        double point_stresses[27 * 6];
        double gravity[CCX_MAX_ELEMENT_DOFS];
        double centrifugal[CCX_MAX_ELEMENT_DOFS];
        double thermal[CCX_MAX_ELEMENT_DOFS];
        double displacement[CCX_MAX_ELEMENT_DOFS];
        double stiffness[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double mass[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double stiffness_uniform[CCX_MAX_ELEMENT_DOFS *
                                 CCX_MAX_ELEMENT_DOFS];
        double mass_uniform[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double thickness;
        double energy = 0.0;
        double expected_mass;
        double expected_gravity;
        double expected_centrif_x;
        double expected_centrif_y;
        double sum_x = 0.0;
        double sum_y = 0.0;
        double centroid_x;
        double second_moment;
        double area = (info->family == CCX_SHAPE_TRI3 ||
                       info->family == CCX_SHAPE_TRI6)
                          ? 0.5
                          : 1.0;
        int status;
        int i;
        int j;

        ccx_error_init(&error);
        for (i = 0; i < node_count; ++i) {
            coords[i][0] = source[i][0];
            coords[i][1] = source[i][1];
            coords[i][2] = source[i][2];
            uniform_thickness[i] = 0.1;
            variable_thickness[i] = 0.1 + 0.2 * source[i][0];
            for (j = 0; j < 6; ++j) {
                point_stresses[i * 6 + j] = 0.0;
            }
            point_stresses[i * 6] = 1.0;
        }
        {
            CcxShellGeometry uniform;
            CcxShellGeometry nodal_uniform;
            CcxShellGeometry nominal;
            CcxShellGeometry variable;
            double pressure[CCX_MAX_ELEMENT_DOFS] = {0.0};
            double temperature_change[CCX_MAX_ELEMENT_NODES];
            int geometry_stress_count = info->integration_point_count;

            status = ccx_shell_geometry_init(
                type, (const double (*)[3])coords, node_count, 0.1,
                &uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_geometry_init_nodal(
                type, (const double (*)[3])coords, node_count, 0.5,
                uniform_thickness, &nodal_uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(nodal_uniform.variable_thickness == 0 &&
                             fabs(nodal_uniform.thickness - 0.1) < 1.0e-14,
                         "均匀节点厚度应退化为统一厚度");
            for (i = 0; i < node_count; ++i) {
                temperature_change[i] = 10.0;
            }
            status = ccx_shell_geometry_init(
                type, (const double (*)[3])coords, node_count, 0.5,
                &nominal, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_geometry_init_nodal(
                type, (const double (*)[3])coords, node_count, 0.5,
                variable_thickness, &variable, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(variable.variable_thickness == 1 &&
                             fabs(variable.thickness - 0.5) < 1.0e-14,
                         "非均匀节点厚度应保留名义厚度并启用插值");
            status = ccx_shell_thickness_at(
                &variable, 0.2, 0.3, &thickness, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            {
                double physical_x = (info->family == CCX_SHAPE_TRI3 ||
                                     info->family == CCX_SHAPE_TRI6)
                                        ? 0.2
                                        : 0.6;
                STRUCT_CHECK(fabs(thickness - (0.1 + 0.2 * physical_x)) <
                                 1.0e-12,
                             "变厚度壳自然坐标厚度插值应准确");
            }
            {
                double corner_r = (info->family == CCX_SHAPE_TRI3 ||
                                   info->family == CCX_SHAPE_TRI6)
                                      ? 0.0
                                      : -1.0;
                double corner_s = corner_r;
                status = ccx_shell_thickness_at(
                    &variable, corner_r, corner_s, &thickness, &error);
            }
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(fabs(thickness - (0.1 + 0.2 * source[0][0])) <
                             1.0e-12,
                         "壳节点角点厚度应等于节点定义值");

            memset(stiffness, 0, sizeof(stiffness));
            memset(stiffness_uniform, 0, sizeof(stiffness_uniform));
            memset(mass, 0, sizeof(mass));
            memset(mass_uniform, 0, sizeof(mass_uniform));
            memset(gravity, 0, sizeof(gravity));
            memset(centrifugal, 0, sizeof(centrifugal));
            memset(thermal, 0, sizeof(thermal));
            memset(pressure_uniform, 0, sizeof(pressure_uniform));
            memset(pressure_variable, 0, sizeof(pressure_variable));
            memset(displacement, 0, sizeof(displacement));
            status = ccx_shell_stiffness(&uniform, &material,
                                         stiffness_uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_stiffness(&nodal_uniform, &material,
                                         stiffness, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(max_array_difference(
                             stiffness, stiffness_uniform,
                             dof_count * dof_count) < 1.0e-14,
                         "均匀节点厚度刚度应与等厚壳一致");
            memset(stiffness, 0, sizeof(stiffness));
            status = ccx_shell_stiffness(&variable, &material, stiffness,
                                         &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(max_array_difference(
                             stiffness, stiffness_uniform,
                             dof_count * dof_count) > 1.0e-6,
                         "变厚度壳刚度应与名义厚度等厚壳不同");
            {
                int symmetric = 1;
                int diagonal_positive = 1;
                for (i = 0; i < dof_count; ++i) {
                    if (!(stiffness[i * dof_count + i] > 0.0)) {
                        diagonal_positive = 0;
                    }
                    for (j = 0; j < dof_count; ++j) {
                        if (fabs(stiffness[i * dof_count + j] -
                                 stiffness[j * dof_count + i]) >
                            1.0e-9) {
                            symmetric = 0;
                        }
                    }
                }
                STRUCT_CHECK(symmetric, "变厚度壳刚度应保持对称");
                STRUCT_CHECK(diagonal_positive, "变厚度壳刚度对角分量应为正");
            }
            for (i = 0; i < node_count; ++i) {
                displacement[i * 6 + 0] = 0.001 * source[i][0];
                displacement[i * 6 + 1] = 0.0005 * source[i][1];
            }
            status = ccx_shell_stiffness(&variable, &material, stiffness,
                                         &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            energy = 0.0;
            for (i = 0; i < dof_count; ++i) {
                double product = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    product += stiffness[i * dof_count + j] *
                               displacement[j];
                }
                energy += 0.5 * displacement[i] * product;
            }
            STRUCT_CHECK(energy > 0.0, "变厚度壳非刚体位移应变能应为正");

            status = ccx_shell_mass(&uniform, &material, mass_uniform,
                                    &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_mass(&nodal_uniform, &material, mass, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(max_array_difference(
                             mass, mass_uniform,
                             dof_count * dof_count) < 1.0e-14,
                         "均匀节点厚度质量应与等厚壳一致");
            memset(mass, 0, sizeof(mass));
            status = ccx_shell_mass(&variable, &material, mass, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            centroid_x = (info->family == CCX_SHAPE_TRI3 ||
                          info->family == CCX_SHAPE_TRI6)
                             ? 1.0 / 3.0
                             : 0.5;
            expected_mass = material.density * area *
                            (0.1 + 0.2 * centroid_x);
            sum_x = 0.0;
            for (i = 0; i < node_count; ++i) {
                for (j = 0; j < node_count; ++j) {
                    sum_x += mass[(i * 6) * dof_count + (j * 6)];
                }
            }
            STRUCT_CHECK(fabs(sum_x - expected_mass) < 1.0e-10,
                         "线性变厚度壳总质量应等于密度乘厚度面积分");

            status = ccx_shell_gravity_load(
                &variable, material.density,
                (const double[3]){10.0, 0.0, 0.0}, gravity, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            expected_gravity = material.density * area *
                               (0.1 + 0.2 * centroid_x) * 10.0;
            sum_x = 0.0;
            for (i = 0; i < node_count * 6; ++i) {
                if (i % 6 == 0) {
                    sum_x += gravity[i];
                }
            }
            STRUCT_CHECK(fabs(sum_x - expected_gravity) < 1.0e-10,
                         "变厚度壳重力合力应等于密度乘厚度面积分");

            status = ccx_shell_centrifugal_load(
                &variable, material.density, 3.0,
                (const double[3]){0.0, 0.0, 0.0},
                (const double[3]){0.0, 0.0, 1.0}, centrifugal, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            second_moment = (info->family == CCX_SHAPE_TRI3 ||
                             info->family == CCX_SHAPE_TRI6)
                                ? 1.0 / 12.0
                                : 1.0 / 3.0;
            if (type == CCX_ELEMENT_S3) {
                /* S3 使用单点质心规则，二次被积函数按规则值比较。 */
                double t_centroid = 0.1 + 0.2 * centroid_x;
                expected_centrif_x = material.density * 3.0 * area *
                                     t_centroid * centroid_x;
                expected_centrif_y = expected_centrif_x;
            } else {
                expected_centrif_x = material.density * 3.0 *
                                     (0.1 * area * centroid_x +
                                      0.2 * second_moment);
                {
                    double cross_moment =
                        (info->family == CCX_SHAPE_TRI3 ||
                         info->family == CCX_SHAPE_TRI6)
                            ? 1.0 / 24.0
                            : 1.0 / 4.0;
                    expected_centrif_y = material.density * 3.0 *
                                         (0.1 * area * centroid_x +
                                          0.2 * cross_moment);
                }
            }
            sum_x = 0.0;
            sum_y = 0.0;
            for (i = 0; i < node_count * 6; ++i) {
                if (i % 6 == 0) {
                    sum_x += centrifugal[i];
                } else if (i % 6 == 1) {
                    sum_y += centrifugal[i];
                }
            }
            STRUCT_CHECK(fabs(sum_x - expected_centrif_x) < 1.0e-10 &&
                             fabs(sum_y - expected_centrif_y) < 1.0e-10,
                         "变厚度壳离心体力合力应等于解析积分");

            status = ccx_shell_thermal_load(
                &variable, &material, temperature_change, thermal, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            sum_x = 0.0;
            sum_y = 0.0;
            for (i = 0; i < node_count * 6; ++i) {
                if (i % 6 == 0) {
                    sum_x += thermal[i];
                } else if (i % 6 == 1) {
                    sum_y += thermal[i];
                }
            }
            STRUCT_CHECK(fabs(sum_x) < 1.0e-9 && fabs(sum_y) < 1.0e-9,
                         "变厚度壳均匀升温热载荷合力应为零");

            status = ccx_shell_pressure_load(&variable, 0.7, pressure,
                                             &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_pressure_load(&uniform, 0.7,
                                             pressure_uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_pressure_load(&variable, 0.7,
                                             pressure_variable, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(max_array_difference(
                             pressure_uniform, pressure_variable,
                             dof_count) < 1.0e-14,
                         "壳压力载荷不应依赖厚度");

            memset(geometric_uniform, 0, sizeof(geometric_uniform));
            memset(geometric_variable, 0, sizeof(geometric_variable));
            status = ccx_shell_geometric_stiffness(
                &nominal, &material, point_stresses,
                geometry_stress_count, geometric_uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_geometric_stiffness(
                &variable, &material, point_stresses,
                geometry_stress_count, geometric_variable, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(max_array_difference(
                             geometric_uniform, geometric_variable,
                             dof_count * dof_count) > 1.0e-6,
                         "变厚度壳几何刚度应使用局部厚度");
        }
    }
}

/*
 * 检查 S8/S8R 变厚度壳的膜、弯曲和横向剪切应变能解析值。
 */
void test_nodal_thickness_analytic_quad(void)
{
    CcxElementType types[2] = {CCX_ELEMENT_S8, CCX_ELEMENT_S8R};
    int type_index;
    CcxError error;
    CcxMaterial material;
    double thickness_values[8];
    int i;

    memset(&material, 0, sizeof(material));
    init_test_material(&material, 1000.0, 0.3);
    for (i = 0; i < 8; ++i) {
        thickness_values[i] = 0.1 + 0.2 * quad_unit_coords[i][0];
    }
    for (type_index = 0; type_index < 2; ++type_index) {
        CcxShellGeometry geometry;
        double displacement[48];
        double energy = 0.0;
        double d00 = material.young /
                     (1.0 - material.poisson * material.poisson);
        double shear_modulus = material.young /
                               (2.0 * (1.0 + material.poisson));
        double integral_t = 0.2;
        double integral_t3 = 0.01;
        double epsilon_membrane = 0.001;
        double curvature = 0.01;
        double gamma = 0.001;
        int status;

        ccx_error_init(&error);
        status = ccx_shell_geometry_init_nodal(
            types[type_index], (const double (*)[3])quad_unit_coords, 8,
            0.5, thickness_values, &geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(geometry.variable_thickness == 1,
                     "S8/S8R 变厚度几何应启用厚度插值");

        memset(displacement, 0, sizeof(displacement));
        for (i = 0; i < 8; ++i) {
            displacement[i * 6 + 0] = epsilon_membrane * quad_unit_coords[i][0];
        }
        status = shell_quadratic_energy(&geometry, &material, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(energy - 0.5 * d00 * epsilon_membrane *
                                      epsilon_membrane * integral_t) <
                         1.0e-12,
                     "变厚度壳膜应变能应与解析膜刚度一致");

        memset(displacement, 0, sizeof(displacement));
        for (i = 0; i < 8; ++i) {
            double x = quad_unit_coords[i][0];
            displacement[i * 6 + 2] = -0.5 * curvature * x * x;
            displacement[i * 6 + 4] = curvature * x;
        }
        status = shell_quadratic_energy(&geometry, &material, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(energy - 0.5 * d00 * curvature * curvature *
                                      integral_t3 / 12.0) <
                         1.0e-12,
                     "变厚度壳弯曲应变能应与解析弯曲刚度一致");

        memset(displacement, 0, sizeof(displacement));
        for (i = 0; i < 8; ++i) {
            displacement[i * 6 + 4] = gamma;
        }
        status = shell_quadratic_energy(&geometry, &material, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(energy - 0.5 * (5.0 / 6.0) * shear_modulus *
                                      gamma * gamma * integral_t) <
                         1.0e-12,
                     "变厚度壳横向剪切应变能应与解析剪切刚度一致");
    }
}

/*
 * 检查变厚度壳整体算例：膜条带解析位移、均匀厚度等价性、自由热膨胀、
 * 离心/压力平衡、非线性几何一致性和均匀厚度缩放。
 */
void test_nodal_thickness_overall(void)
{
    char text[65536];
    char ngeom[65536];
    size_t used = 0;
    size_t used_nl = 0;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected_discrete;
    double expected_continuous;
    double uniform_displacement;
    double nl_displacement;
    double reaction_sum;
    int elements = 16;
    int i;
    int status;

    ccx_error_init(&error);
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, elements, 2.0,
                                     1.0, 0.1, 0.2, 0.5, 1, 1000.0, 0.0,
                                     0.0, 0.0),
                   "构造变厚度膜条带输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                       "%d,1,0.5\n%d,1,0.5\n*END STEP\n",
                       2 * elements + 1, 2 * elements + 2),
                   "追加膜条带边界和载荷失败");
    status = run_structure_case("nodal_strip_membrane.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    expected_discrete = 0.0;
    for (i = 0; i < elements; ++i) {
        double t_mid = 0.1 + 0.05 * (2.0 * i + 1.0) / (double)elements;
        expected_discrete += (2.0 / (double)elements) / (1000.0 * t_mid);
    }
    expected_continuous = 2.0 / (1000.0 * 0.1) * log(0.2 / 0.1);
    STRUCT_CHECK(fabs(result.displacements[(2 * elements) * 3] -
                      expected_discrete) < 1.0e-9,
                 "变厚度膜条带端部位移应与离散解析值一致");
    STRUCT_CHECK(fabs(result.displacements[(2 * elements) * 3] /
                          expected_continuous - 1.0) < 1.0e-3,
                 "变厚度膜条带端部位移应收敛于连续解析值");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    used = 0;
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, elements, 2.0,
                                     1.0, 0.1, 0.2, 0.5, 0, 1000.0, 0.0,
                                     0.0, 0.0),
                   "构造名义厚度膜条带输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                       "%d,1,0.5\n%d,1,0.5\n*END STEP\n",
                       2 * elements + 1, 2 * elements + 2),
                   "追加名义厚度条带载荷失败");
    status = run_structure_case("nominal_strip_membrane.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    uniform_displacement = result.displacements[(2 * elements) * 3];
    STRUCT_CHECK(fabs(uniform_displacement -
                      result.displacements[(2 * elements + 1) * 3]) <
                     1.0e-12,
                 "等厚条带两节点位移应相同");
    STRUCT_CHECK(fabs(uniform_displacement -
                      expected_discrete) > 0.5 * expected_discrete,
                 "变厚度结果不应静默使用截面名义厚度");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < 2; ++i) {
        char name[64];
        int use_nodal = (i == 0);
        double section_thickness = use_nodal ? 0.5 : 0.2;
        double target_thickness = use_nodal ? 0.2 : 0.2;
        used = 0;
        STRUCT_REQUIRE(build_shell_strip(
                           text, sizeof(text), &used, 4, 2.0, 1.0,
                           target_thickness, target_thickness,
                           section_thickness, use_nodal, 1000.0, 0.0, 0.0,
                           0.0),
                       "构造均匀厚度等价性输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                           "9,1,0.5\n10,1,0.5\n*END STEP\n"),
                       "追加均匀厚度等价性载荷失败");
        snprintf(name, sizeof(name), "nodal_uniform_%d.inp", i);
        status = run_structure_case(name, text, &model, &spec, &result,
                                    &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        if (i == 0) {
            nl_displacement = result.displacements[8 * 3];
            STRUCT_CHECK(fabs(result.element_stress[0] - 5.0) < 1.0e-6,
                         "均匀节点厚度应力应与解析值一致");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        } else {
            STRUCT_CHECK(fabs(result.displacements[8 * 3] -
                              nl_displacement) < 1.0e-10,
                         "均匀节点厚度与等厚截面位移应一致");
            STRUCT_CHECK(result.element_stress != NULL &&
                             fabs(result.element_stress[0] - 5.0) < 1.0e-6,
                         "等厚截面应力应与解析值一致");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    used = 0;
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, 1, 1.0, 0.5,
                                     0.1, 0.2, 0.5, 1, 1000.0, 0.3, 0.0,
                                     1.0e-5),
                   "构造变厚度热膨胀输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                       "*BOUNDARY\n1,1,2\n2,1,1\n3,2,2\nNALL,3,6\n"
                       "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                       "*END STEP\n"),
                   "追加热膨胀边界和温度失败");
    status = run_structure_case("nodal_shell_thermal.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[2 * 3] - 1.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[3 * 3] - 1.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[3 * 3 + 1] - 5.0e-4) <
                         1.0e-12 &&
                     fabs(result.displacements[1 * 3 + 1] - 5.0e-4) <
                         1.0e-12,
                 "变厚度壳自由热膨胀位移应为 alpha*T*x/y");
    for (i = 0; i < 24; ++i) {
        if (fabs(result.element_stress[i]) > 1.0e-9) {
            break;
        }
    }
    STRUCT_CHECK(i == 24, "变厚度壳自由热膨胀应力应接近零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    used = 0;
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, 4, 2.0, 0.5,
                                     0.1, 0.2, 0.5, 1, 1000.0, 0.3, 2.0,
                                     0.0),
                   "构造变厚度离心条带输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*BOUNDARY\nNALL,2,2\nNALL,3,6\nLEFT,1,1\n"
                       "*STEP\n*STATIC\n*DLOAD\n"
                       "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                   "追加离心条带边界和载荷失败");
    status = run_structure_case("nodal_shell_centrif.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 1.0) < 1.0e-8,
                 "变厚度壳离心总反力应等于解析体力合力");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "变厚度壳离心自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    used = 0;
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, 1, 1.0, 1.0,
                                     0.1, 0.2, 0.5, 1, 1000.0, 0.3, 0.0,
                                     0.0),
                   "构造变厚度压力方块输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DLOAD\n"
                       "1,P,1.\n*END STEP\n"),
                   "追加压力方块边界和载荷失败");
    status = run_structure_case("nodal_shell_pressure.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum - 1.0) < 1.0e-9,
                 "变厚度壳压力总反力应等于压力乘面积");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    used = 0;
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, 2, 2.0, 1.0,
                                     0.1, 0.2, 0.5, 1, 1000.0, 0.0, 0.0,
                                     0.0),
                   "构造变厚度非线性壳输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                       "5,1,0.005\n6,1,0.005\n*END STEP\n"),
                   "追加线性壳载荷失败");
    status = run_structure_case("nodal_shell_linear.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    nl_displacement = result.displacements[4 * 3];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    used_nl = 0;
    STRUCT_REQUIRE(build_shell_strip(ngeom, sizeof(ngeom), &used_nl, 2, 2.0,
                                     1.0, 0.1, 0.2, 0.5, 1, 1000.0, 0.0, 0.0,
                                     0.0),
                   "构造变厚度非线性壳输入失败");
    STRUCT_REQUIRE(struct_append(
                       ngeom, sizeof(ngeom), &used_nl,
                       "*BOUNDARY\nLEFT,1,6\n*STEP,NLGEOM\n*STATIC\n"
                       "*CLOAD\n5,1,0.005\n6,1,0.005\n*END STEP\n"),
                   "追加非线性壳载荷失败");
    status = run_structure_case("nodal_shell_nlgeom.inp", ngeom, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[4 * 3] - nl_displacement) <
                     1.0e-3 * fabs(nl_displacement),
                 "小载荷下变厚度壳几何非线性结果应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *DSLOAD 表面压力在楔形实体和 S4/S8 壳上的映射与 DLOAD 等价性。
 */
void test_dsload_structures(void)
{
    static const char *const wedge_dsload =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n5,1,0,1\n6,0,1,1\n"
        "7,0.5,0,0\n8,0.5,0.5,0\n9,0,0.5,0\n"
        "10,0.5,0,1\n11,0.5,0.5,1\n12,0,0.5,1\n"
        "13,0,0,0.5\n14,1,0,0.5\n15,0,1,0.5\n"
        "*ELEMENT,TYPE=C3D15,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOPS\n1,S2\n"
        "*BOUNDARY\nNALL,1,2\n1,3,3\n2,3,3\n3,3,3\n7,3,3\n8,3,3\n9,3,3\n"
        "*STEP\n*STATIC\n*DSLOAD\nTOPS,P,200.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const s4_dsload =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*SURFACE,NAME=TOP\n1,S1\n"
        "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DSLOAD\nTOP,P,1.\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    static const char *const s4_dload =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DLOAD\n1,P,1.\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    static const char *const s4_bottom =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*SURFACE,NAME=BOT\n1,S2\n"
        "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DSLOAD\nBOT,P,1.\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    static const char *const s8_dsload =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "*ELEMENT,TYPE=S8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*SURFACE,NAME=TOP\n1,S1\n"
        "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DSLOAD\nTOP,P,2.\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    CcxModel model;
    CcxModel reference_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec reference_spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double reaction_sum;
    double max_diff;
    int i;
    int status;

    status = run_structure_case("dsload_wedge15.inp", wedge_dsload, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 15; ++i) {
        double expected = 0.0;
        if ((i >= 3 && i <= 5) || (i >= 9 && i <= 11)) {
            expected = -0.2;
        } else if (i >= 12) {
            expected = -0.1;
        }
        STRUCT_CHECK(fabs(result.displacements[i * 3 + 2] - expected) <
                         1.0e-10,
                     "C3D15 DSLOAD 均布压力位移场错误");
    }
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    STRUCT_CHECK(fabs(reaction_sum - 100.0) < 1.0e-7,
                 "C3D15 DSLOAD 竖向反力应等于压力乘顶面面积");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_structure_case("dsload_s4_top.inp", s4_dsload, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = run_structure_case("dload_s4_top.inp", s4_dload,
                                &reference_model, &reference_spec, &reference,
                                &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        double diff = fabs(result.reactions[i] - reference.reactions[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    STRUCT_CHECK(max_diff < 1.0e-12,
                 "S4 壳面 S1 压力反力应与等价 DLOAD P 一致");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum - 1.0) < 1.0e-9,
                 "S4 壳面 S1 压力总反力应等于压力乘面积");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&model);
    ccx_model_free(&reference_model);

    status = run_structure_case("dsload_s4_bottom.inp", s4_bottom, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum + 1.0) < 1.0e-9,
                 "S4 壳面 S2 压力方向应与 S1 相反");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("dsload_s8_top.inp", s8_dsload, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum - 2.0) < 1.0e-9,
                 "S8 壳面压力总反力应等于压力乘面积");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

